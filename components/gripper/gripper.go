// Package gripper implements devrel:so101:gripper, the hardware gripper (servo 6).
// It owns no serial connection: it drives its servo by sending servo_* DoCommands to
// the arm component it depends on, which may be remote.
package gripper

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"sync/atomic"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"

	"so_arm/internal/geometry"
	"so_arm/internal/servocmd"
)

var (
	SO101GripperModel = resource.NewModel("devrel", "so101", "gripper")
)

type SO101GripperConfig struct {
	// Arm names the devrel:so101:arm component that owns this gripper's serial bus.
	// The gripper issues no serial traffic of its own -- it drives its servo through
	// the arm's servo_* DoCommand family -- so the arm is a required dependency.
	Arm string `json:"arm"`

	// Default to 6
	ServoID int `json:"servo_id,omitempty"`

	// GripperType selects which meshes Geometries() serves: "follower" (moving
	// jaw, the default) or "leader" (thumb-loop handle + trigger).
	GripperType string `json:"gripper_type,omitempty"`

	// MeshDetail selects the gripper mesh resolution Geometries() serves:
	// "low" (decimated, the default -- keeps motion planning fast) or "high"
	// (full resolution).
	MeshDetail string `json:"mesh_detail,omitempty"`
}

// Validate ensures all parts of the config are valid, and reports the arm as a required
// dependency so viam-server constructs it first and hands this module the real arm object.
func (cfg *SO101GripperConfig) Validate(path string) ([]string, []string, error) {
	if cfg.Arm == "" {
		return nil, nil, fmt.Errorf(
			"must specify arm: the SO-101 gripper shares the arm's serial connection. " +
				"Set \"arm\" to your devrel:so101:arm component name (and remove \"port\")")
	}

	if cfg.ServoID == 0 {
		cfg.ServoID = 6
	}

	if cfg.ServoID < 1 || cfg.ServoID > 6 {
		return nil, nil, fmt.Errorf("servo_id must be between 1 and 6, got %d", cfg.ServoID)
	}

	if cfg.GripperType != "" && cfg.GripperType != geometry.LeaderGripper && cfg.GripperType != geometry.FollowerGripper {
		return nil, nil, fmt.Errorf("gripper_type must be %q or %q, got %q",
			geometry.LeaderGripper, geometry.FollowerGripper, cfg.GripperType)
	}

	if cfg.MeshDetail != "" && cfg.MeshDetail != geometry.HighDetail && cfg.MeshDetail != geometry.LowDetail {
		return nil, nil, fmt.Errorf("mesh_detail must be %q or %q, got %q",
			geometry.HighDetail, geometry.LowDetail, cfg.MeshDetail)
	}

	return []string{cfg.Arm}, nil, nil
}

type so101Gripper struct {
	resource.AlwaysRebuild

	name resource.Name
	// arm owns the serial bus. The gripper drives its servo exclusively through this
	// dependency's servo_* DoCommand family and holds no controller, port, or
	// calibration state of its own.
	arm         arm.Arm
	logger      logging.Logger
	gripperType string
	meshDetail  string
	servoID     int
	model       referenceframe.Model

	opMgr           *operation.SingleOperationManager
	inFlight        atomic.Int32
	motionSeq       atomic.Uint64
	deprecationOnce sync.Once

	// mu guards openPosition and closedPosition, the 0-100% set points Open and Grab drive to.
	mu             sync.Mutex
	openPosition   float64
	closedPosition float64

	speed        float32
	acceleration float32
}

func init() {
	resource.RegisterComponent(
		gripper.API,
		SO101GripperModel,
		resource.Registration[gripper.Gripper, *SO101GripperConfig]{
			Constructor: newSO101Gripper,
		},
	)
}

func newSO101Gripper(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (gripper.Gripper, error) {
	cfg, err := resource.NativeConfig[*SO101GripperConfig](conf)
	if err != nil {
		return nil, err
	}

	if cfg.ServoID == 0 {
		cfg.ServoID = 6
	}

	armDep, err := arm.FromProvider(deps, cfg.Arm)
	if err != nil {
		return nil, fmt.Errorf("failed to get arm %q for gripper: %w", cfg.Arm, err)
	}

	if err := probeServoSupport(ctx, armDep, cfg.Arm, cfg.ServoID); err != nil {
		return nil, err
	}

	gripperType := cfg.GripperType
	if gripperType == "" {
		gripperType = geometry.FollowerGripper
	}

	meshDetail := cfg.MeshDetail
	if meshDetail == "" {
		meshDetail = geometry.LowDetail
	}

	model, err := geometry.BuildGripperModel(gripperType, meshDetail, conf.ResourceName().ShortName())
	if err != nil {
		return nil, fmt.Errorf("failed to build gripper kinematic model: %w", err)
	}

	g := &so101Gripper{
		name:           conf.ResourceName(),
		logger:         logger,
		arm:            armDep,
		gripperType:    gripperType,
		meshDetail:     meshDetail,
		servoID:        cfg.ServoID,
		model:          model,
		opMgr:          operation.NewSingleOperationManager(),
		speed:          30,
		acceleration:   50,
		openPosition:   95.0,
		closedPosition: 0.0,
	}

	logger.Debugf("SO-101 gripper initialized with servo ID %d, open=%.1f%%, closed=%.1f%%",
		cfg.ServoID, g.openPosition, g.closedPosition)

	// A leader gripper is an input device: its trigger must be free to move, but the arm's
	// bring-up has just enabled torque on the whole bus (servo 6 included). Release it here,
	// after the arm, since the gripper depends on the arm and so is built after it. Best
	// effort: an arm that is still a remote on an older module simply does not know the
	// command, and the gripper must still build.
	//
	// This holds only until something enables torque on the whole bus again. The teleop
	// service re-releases the trigger after restoring leader torque; the arm's set_torque
	// and the calibration sensor's save_calibration do not, since neither knows servo 6 is
	// a trigger. Documented in docs/gripper.md.
	if gripperType == geometry.LeaderGripper {
		if _, err := g.servoDo(ctx, servocmd.CmdServoTorque, map[string]interface{}{"enable": false}); err != nil {
			logger.Warnf("leader gripper: could not release the trigger servo's torque: %v", err)
		}
	}
	return g, nil
}

func (g *so101Gripper) Name() resource.Name {
	return g.name
}

// probeServoSupport verifies at construction time that the configured arm actually speaks
// the servo_* protocol and offers this gripper's servo. Without it, a gripper pointed at a
// non-SO-101 arm (or a stale arm name) would build cleanly and fail only on the first move.
func probeServoSupport(ctx context.Context, a arm.Arm, armName string, servoID int) error {
	res, err := a.DoCommand(ctx, map[string]interface{}{"command": servocmd.CmdServoCapabilities})
	if err != nil {
		return fmt.Errorf(
			"arm %q does not support the servo_* command family (is it a devrel:so101:arm?): %w",
			armName, err)
	}
	for _, id := range servoIDsFromCapabilities(res) {
		if id == servoID {
			return nil
		}
	}
	return fmt.Errorf("arm %q does not offer servo %d (it reports %v)",
		armName, servoID, servoIDsFromCapabilities(res))
}

// servoIDsFromCapabilities reads the servo_ids list out of a capabilities response,
// tolerating both the local ([]int) and remote ([]interface{} of float64) encodings.
func servoIDsFromCapabilities(res map[string]interface{}) []int {
	switch ids := res["servo_ids"].(type) {
	case []int:
		return ids
	case []interface{}:
		out := make([]int, 0, len(ids))
		for i := range ids {
			if n, ok := servocmd.NumArg(map[string]any{"v": ids[i]}, "v"); ok {
				out = append(out, n)
			}
		}
		return out
	default:
		return nil
	}
}

// servoDo sends one servo_* command for this gripper's servo.
func (g *so101Gripper) servoDo(
	ctx context.Context, command string, args map[string]interface{},
) (map[string]interface{}, error) {
	cmd := map[string]interface{}{"command": command, "servo_id": g.servoID}
	for k, v := range args {
		cmd[k] = v
	}
	return g.arm.DoCommand(ctx, cmd)
}

// moveToPercent commands the servo. When wait is true it blocks until the servo settles.
func (g *so101Gripper) moveToPercent(ctx context.Context, percent float64, wait bool) error {
	if _, err := g.servoDo(ctx, servocmd.CmdServoMove,
		map[string]interface{}{"percent": servocmd.ClampPercent(percent)}); err != nil {
		return ctxErrOr(ctx, err)
	}
	if !wait {
		return nil
	}
	_, err := g.servoDo(ctx, servocmd.CmdServoWaitStop,
		map[string]interface{}{"timeout_ms": gripperSettleTimeoutMs})
	return ctxErrOr(ctx, err)
}

// moveTo supersedes any running motion call and moves the jaw to percent of its calibrated
// range. SetPercentOpen and the position DoCommands all move through it.
func (g *so101Gripper) moveTo(ctx context.Context, percent float64, wait bool) error {
	ctx, done, err := g.beginMotion(ctx)
	if err != nil {
		return err
	}
	defer done()
	return g.moveToPercent(ctx, percent, wait)
}

// beginMotion registers a motion call and supersedes any running one. The count goes up
// before opMgr.New so IsMoving has no false gap while one call hands over to the next.
// opMgr.New does not order competing waiters, so a call that wins the slot after a newer
// call or Stop has entered returns context.Canceled without moving.
func (g *so101Gripper) beginMotion(ctx context.Context) (context.Context, func(), error) {
	g.inFlight.Add(1)
	seq := g.motionSeq.Add(1)
	ctx, done := g.opMgr.New(ctx)
	release := func() {
		done()
		g.inFlight.Add(-1)
	}
	if g.motionSeq.Load() != seq {
		release()
		return nil, nil, context.Canceled
	}
	return ctx, release, nil
}

// ctxErrOr prefers ctx's own error, since a remote arm returns cancellation as a gRPC status.
func ctxErrOr(ctx context.Context, err error) error {
	if err != nil && ctx.Err() != nil {
		return ctx.Err()
	}
	return err
}

// setPoints returns the closed and open percentages Grab and Open drive to.
func (g *so101Gripper) setPoints() (closed, open float64) {
	g.mu.Lock()
	defer g.mu.Unlock()
	return g.closedPosition, g.openPosition
}

// warnDeprecated logs, once per gripper, that the position DoCommands are deprecated.
func (g *so101Gripper) warnDeprecated(key string) {
	g.deprecationOnce.Do(func() { g.logger.Warn(deprecationNotice(key)) })
}

// deprecationNotice is the text both the log warning and the "deprecated" response key carry.
func deprecationNotice(key string) string {
	return fmt.Sprintf("DoCommand %q is deprecated and will be removed in a future release; "+
		"use the gripper API's SetPercentOpen and GetPercentOpen instead", key)
}

// withDeprecation adds the "deprecated" key to a successful deprecated command's response.
func withDeprecation(key string, res map[string]interface{}) map[string]interface{} {
	res["deprecated"] = deprecationNotice(key)
	return res
}

// positionPercent reads the servo's current opening as a percentage.
func (g *so101Gripper) positionPercent(ctx context.Context) (float64, error) {
	res, err := g.servoDo(ctx, servocmd.CmdServoPosition, nil)
	if err != nil {
		return 0, err
	}
	pct, ok := servocmd.FloatArg(res, "percent")
	if !ok {
		return 0, fmt.Errorf("no position data available")
	}
	return pct, nil
}

// gripperSettleTimeoutMs bounds the wait for the gripper servo to stop moving. It replaces
// the fixed 500ms sleep the previous implementation used after every command.
const gripperSettleTimeoutMs = 2000

func (g *so101Gripper) Open(ctx context.Context, extra map[string]interface{}) error {
	ctx, done, err := g.beginMotion(ctx)
	if err != nil {
		return err
	}
	defer done()

	g.logger.Debug("Opening gripper")

	_, openPosition := g.setPoints()
	if err := g.moveToPercent(ctx, openPosition, true); err != nil {
		return fmt.Errorf("failed to open gripper: %w", err)
	}

	g.logger.Debug("Gripper opened")
	return nil
}

func (g *so101Gripper) Grab(ctx context.Context, extra map[string]interface{}) (bool, error) {
	ctx, done, err := g.beginMotion(ctx)
	if err != nil {
		return false, err
	}
	defer done()

	g.logger.Debug("Attempting to grab with gripper")

	closedPosition, _ := g.setPoints()
	if err := g.moveToPercent(ctx, closedPosition, true); err != nil {
		return false, fmt.Errorf("failed to close gripper: %w", err)
	}

	currentPercent, err := g.positionPercent(ctx)
	if err != nil {
		if ctx.Err() != nil {
			return false, ctx.Err()
		}
		g.logger.Warnf("Failed to read gripper position after grab: %v", err)
		return true, nil
	}

	positionDifference := currentPercent - closedPosition
	threshold := 15.0

	grabbed := positionDifference > threshold

	if grabbed {
		g.logger.Debugf("Gripper successfully grabbed an object (position difference: %.1f%%)", positionDifference)
	} else {
		g.logger.Debug("Gripper closed but may not have grabbed anything")
	}

	return grabbed, nil
}

// SetPercentOpen moves the jaw to percentOpen of the way from the Grab set point (0.0) to the
// Open set point (1.0), blocking like Open until the jaw settles, stalls or the wait times out.
// A newer motion call or Stop cancels it.
func (g *so101Gripper) SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]interface{}) error {
	if err := validatePercentOpen(percentOpen); err != nil {
		return err
	}
	closedPosition, openPosition := g.setPoints()
	if err := g.moveTo(ctx, closedPosition+percentOpen*(openPosition-closedPosition), true); err != nil {
		return fmt.Errorf("failed to set gripper opening: %w", err)
	}
	return nil
}

// PercentOpen reads the jaw's opening and maps it onto the SetPercentOpen scale, clamped to
// [0, 1]. On a leader gripper this is the operator's trigger position.
func (g *so101Gripper) PercentOpen(ctx context.Context, extra map[string]interface{}) (float64, error) {
	percent, err := g.positionPercent(ctx)
	if err != nil {
		return 0, err
	}
	closedPosition, openPosition := g.setPoints()
	if openPosition == closedPosition {
		return 0, fmt.Errorf("open and closed positions are both %.1f%%, so the opening is undefined", openPosition)
	}
	return math.Max(0, math.Min(1, (percent-closedPosition)/(openPosition-closedPosition))), nil
}

// Properties reports that this gripper supports SetPercentOpen and PercentOpen.
func (g *so101Gripper) Properties(ctx context.Context, extra map[string]interface{}) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: true}, nil
}

func validatePercentOpen(percentOpen float64) error {
	if math.IsNaN(percentOpen) || percentOpen < 0 || percentOpen > 1 {
		return fmt.Errorf("percent_open must be between 0.0 and 1.0, got %v", percentOpen)
	}
	return nil
}

// Stop cancels any in-flight gripper move, then halts only this gripper's servo. The previous
// implementation called a controller Stop that zeroed velocity on every servo on the shared
// bus, so stopping the gripper also killed any in-flight arm motion.
func (g *so101Gripper) Stop(ctx context.Context, extra map[string]interface{}) error {
	g.motionSeq.Add(1)
	g.opMgr.CancelRunning(ctx)
	_, err := g.servoDo(ctx, servocmd.CmdServoStop, nil)
	return err
}

func (g *so101Gripper) IsMoving(ctx context.Context) (bool, error) {
	// Fast path: mid-command is never wrong, and avoids bus traffic during a move.
	if g.inFlight.Load() > 0 {
		return true, nil
	}

	res, err := g.servoDo(ctx, servocmd.CmdServoMoving, nil)
	if err != nil {
		// A remote arm may run an older module build with no servo_moving; fall back to
		// the intent flag rather than fail a call teleop may poll repeatedly.
		g.logger.Debugf("servo_moving failed, falling back to intent flag: %v", err)
		return g.inFlight.Load() > 0, nil
	}
	moving, ok := res["moving"].(bool)
	if !ok {
		g.logger.Debug("servo_moving response missing 'moving', falling back to intent flag")
		return g.inFlight.Load() > 0, nil
	}
	return moving, nil
}

// jawAngle maps the gripper's current open percentage onto the URDF gripper-joint
// range. If the live position cannot be read it assumes the gripper is closed.
func (g *so101Gripper) jawAngle(ctx context.Context) float64 {
	percent, err := g.positionPercent(ctx)
	if err != nil {
		return geometry.GripperJointMin
	}
	pct := math.Max(0, math.Min(1, percent/100.0))
	return geometry.GripperJointMin + pct*(geometry.GripperJointMax-geometry.GripperJointMin)
}

// Geometries serves the gripper as meshes: a static body and a moving part posed by
// the live gripper opening, so the jaw/trigger articulates in the 3D viewer.
func (g *so101Gripper) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	return geometry.BuildGripperMeshes(g.gripperType, g.meshDetail, g.jawAngle(ctx))
}

// Status returns the current status of the resource as a map of key-value pairs.
func (g *so101Gripper) Status(ctx context.Context) (map[string]interface{}, error) {
	return map[string]interface{}{}, nil
}

// gripperSetPositionPercent resolves a set_position target percentage from either
// "percentage" (the key documented in the README and used by the simulated gripper
// and the teleop service) or "position_percentage" (the key get_position returns,
// kept so a single-key get/set round-trip — e.g. arm-recorder — still works).
// "percentage" takes precedence when both are supplied.
func gripperSetPositionPercent(cmd map[string]interface{}) (float64, bool) {
	if pct, ok := cmd["percentage"].(float64); ok {
		return pct, true
	}
	if pct, ok := cmd["position_percentage"].(float64); ok {
		return pct, true
	}
	return 0, false
}

// DoCommand handles the gripper's custom commands.
//
// The "set", "get", "set_position" and "get_position" commands are deprecated and will be
// removed in a future release; use SetPercentOpen and PercentOpen instead. They move and read
// through the same code as those methods, in native 0-100 percent.
func (g *so101Gripper) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	if cmd["get"] == true {
		g.warnDeprecated("get")
		percentPos, err := g.positionPercent(ctx)
		if err != nil {
			return nil, err
		}
		return withDeprecation("get", map[string]interface{}{"position": percentPos}), nil
	}

	if percentPos, ok := cmd["set"].(float64); ok {
		g.warnDeprecated("set")
		percentPos = servocmd.ClampPercent(percentPos)
		if err := g.moveTo(ctx, percentPos, servocmd.WaitArg(cmd)); err != nil {
			return nil, err
		}
		return withDeprecation("set", map[string]interface{}{"position": percentPos}), nil
	}

	switch cmd["command"] {
	case "get_position":
		g.warnDeprecated("get_position")
		percentPos, err := g.positionPercent(ctx)
		if err != nil {
			return nil, err
		}
		closedPosition, openPosition := g.setPoints()

		return withDeprecation("get_position", map[string]interface{}{
			// position_radians is now derived from the percentage rather than read as a
			// radian value, so single-key get/set round-trips (arm-recorder) keep working.
			"position_radians":    (percentPos/100.0*2.0 - 1.0) * math.Pi,
			"position_percentage": percentPos,
			"open_position":       openPosition,
			"closed_position":     closedPosition,
		}), nil

	case "set_position":
		g.warnDeprecated("set_position")

		// The raw servo_position form goes to the arm as raw ticks; the arm owns the
		// calibration needed to interpret them, so the gripper no longer converts.
		if servoPos, ok := servocmd.FloatArg(cmd, "servo_position"); ok {
			ctx, done, err := g.beginMotion(ctx)
			if err != nil {
				return map[string]interface{}{"success": false}, err
			}
			defer done()
			_, err = g.servoDo(ctx, servocmd.CmdServoMove, map[string]interface{}{"raw": int(servoPos)})
			if err = ctxErrOr(ctx, err); err != nil {
				return map[string]interface{}{"success": false}, err
			}
			return withDeprecation("set_position", map[string]interface{}{"success": true}), nil
		}

		targetPercent, ok := gripperSetPositionPercent(cmd)
		if !ok {
			return nil, fmt.Errorf("set_position command requires 'percentage', 'position_percentage', or 'servo_position' parameter")
		}

		if err := g.moveTo(ctx, targetPercent, servocmd.WaitArg(cmd)); err != nil {
			return map[string]interface{}{"success": false}, err
		}
		return withDeprecation("set_position", map[string]interface{}{"success": true}), nil

	case "set_torque":
		enable, ok := cmd["enable"].(bool)
		if !ok {
			return nil, fmt.Errorf("set_torque command requires 'enable' boolean parameter")
		}
		if _, err := g.servoDo(ctx, servocmd.CmdServoTorque, map[string]interface{}{"enable": enable}); err != nil {
			return nil, err
		}
		return map[string]interface{}{"success": true, "enable": enable}, nil

	case "controller_status":
		// The arm owns the controller now, so forward and re-shape to this component's
		// documented keys.
		res, err := g.arm.DoCommand(ctx, map[string]interface{}{"command": "controller_status"})
		if err != nil {
			return nil, err
		}
		out := map[string]interface{}{"servo_id": g.servoID}
		for _, k := range []string{"ref_count", "has_controller", "config"} {
			if v, ok := res[k]; ok {
				out[k] = v
			}
		}
		return out, nil

	case "calibrate_positions":
		g.mu.Lock()
		defer g.mu.Unlock()
		if openPos, ok := cmd["open_position"].(float64); ok {
			if openPos >= 0 && openPos <= 100 {
				g.openPosition = openPos
			}
		}
		if closedPos, ok := cmd["closed_position"].(float64); ok {
			if closedPos >= 0 && closedPos <= 100 {
				g.closedPosition = closedPos
			}
		}

		g.logger.Debugf("Gripper positions calibrated: open=%.1f%%, closed=%.1f%%", g.openPosition, g.closedPosition)

		return map[string]interface{}{
			"success":         true,
			"open_position":   g.openPosition,
			"closed_position": g.closedPosition,
		}, nil

	case "set_motion_params":
		if speed, ok := cmd["speed"].(float64); ok {
			if speed > 0 && speed <= 180 {
				g.speed = float32(speed)
			}
		}
		if acc, ok := cmd["acceleration"].(float64); ok {
			if acc > 0 && acc <= 500 {
				g.acceleration = float32(acc)
			}
		}

		return map[string]interface{}{
			"success":      true,
			"speed":        g.speed,
			"acceleration": g.acceleration,
		}, nil

	case "get_motion_params":
		return map[string]interface{}{
			"speed":        g.speed,
			"acceleration": g.acceleration,
		}, nil

	default:
		return nil, fmt.Errorf("unknown command: %v", cmd["command"])
	}
}

// Close releases nothing: the gripper owns no serial connection. The arm it depends on
// owns the bus and is torn down on its own schedule.
func (g *so101Gripper) Close(ctx context.Context) error {
	return nil
}

func (g *so101Gripper) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return nil, errors.ErrUnsupported
}

func (g *so101Gripper) GoToInputs(ctx context.Context, inputs ...[]referenceframe.Input) error {
	return errors.ErrUnsupported
}

// Kinematics returns the gripper's static model, whose leaf frame is the TCP between the jaw
// tips. See geometry.BuildGripperModel for why the gripper needs one at all.
func (g *so101Gripper) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return g.model, nil
}

func (g *so101Gripper) IsHoldingSomething(ctx context.Context, extra map[string]interface{}) (gripper.HoldingStatus, error) {
	return gripper.HoldingStatus{}, nil
}

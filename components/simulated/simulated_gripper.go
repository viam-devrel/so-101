package simulated

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"sync/atomic"
	"time"

	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"

	"so_arm/internal/geometry"
)

// SO101SimulatedGripperModel is the model triplet for the hardware-free simulated SO-101 gripper.
var SO101SimulatedGripperModel = resource.NewModel("devrel", "so101", "simulated-gripper")

const (
	// gripperTravelPctPerSec is how fast the simulated jaw opens/closes.
	gripperTravelPctPerSec = 200.0
	// gripperUpdateInterval is how often the background goroutine advances the jaw.
	gripperUpdateInterval = 10 * time.Millisecond
	// simGripperClosedPct and simGripperOpenPct are where Grab and Open drive the jaw.
	simGripperClosedPct = 0.0
	simGripperOpenPct   = 100.0
)

func init() {
	resource.RegisterComponent(gripper.API, SO101SimulatedGripperModel,
		resource.Registration[gripper.Gripper, *SO101SimulatedGripperConfig]{
			Constructor: newSimulatedSO101Gripper,
		},
	)
}

// SO101SimulatedGripperConfig configures a hardware-free simulated SO-101 gripper. It
// needs no serial port: it emulates open/close in software and serves the gripper
// meshes for the 3D viewer, useful for testing without a physical robot.
type SO101SimulatedGripperConfig struct {
	// GripperType selects which meshes are served: "follower" (moving jaw, the
	// default) or "leader" (thumb-loop handle + trigger).
	GripperType string `json:"gripper_type,omitempty"`

	// MeshDetail selects the gripper mesh resolution: "low" (decimated, the
	// default) or "high" (full resolution).
	MeshDetail string `json:"mesh_detail,omitempty"`
}

// Validate ensures the config is valid.
func (cfg *SO101SimulatedGripperConfig) Validate(path string) ([]string, []string, error) {
	if cfg.GripperType != "" && cfg.GripperType != geometry.LeaderGripper && cfg.GripperType != geometry.FollowerGripper {
		return nil, nil, fmt.Errorf("gripper_type must be %q or %q, got %q",
			geometry.LeaderGripper, geometry.FollowerGripper, cfg.GripperType)
	}
	if cfg.MeshDetail != "" && cfg.MeshDetail != geometry.HighDetail && cfg.MeshDetail != geometry.LowDetail {
		return nil, nil, fmt.Errorf("mesh_detail must be %q or %q, got %q",
			geometry.HighDetail, geometry.LowDetail, cfg.MeshDetail)
	}
	return nil, nil, nil
}

// simulatedSO101Gripper is a hardware-free SO-101 gripper. Open/Grab move the jaw toward
// a target opening; a background goroutine interpolates the opening over time so the
// jaw/trigger visibly animates in the 3D viewer, mirroring the simulated arm.
type simulatedSO101Gripper struct {
	resource.AlwaysRebuild

	name        resource.Name
	gripperType string
	meshDetail  string
	model       referenceframe.Model
	logger      logging.Logger

	opMgr           *operation.SingleOperationManager
	inFlight        atomic.Int32
	motionSeq       atomic.Uint64
	deprecationOnce sync.Once

	// lifetime management
	closed     atomic.Bool
	cancelCtx  context.Context
	cancelFunc func()
	workers    sync.WaitGroup

	// mu guards the fields below. currentPct/targetPct are 0 (closed) to 100 (open).
	mu              sync.Mutex
	currentPct      float64
	targetPct       float64
	lastUpdated     time.Time
	travelPctPerSec float64
}

func newSimulatedSO101Gripper(
	ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger,
) (gripper.Gripper, error) {
	conf, err := resource.NativeConfig[*SO101SimulatedGripperConfig](rawConf)
	if err != nil {
		return nil, err
	}

	gripperType := conf.GripperType
	if gripperType == "" {
		gripperType = geometry.FollowerGripper
	}

	meshDetail := conf.MeshDetail
	if meshDetail == "" {
		meshDetail = geometry.LowDetail
	}

	model, err := geometry.BuildGripperModel(gripperType, meshDetail, rawConf.ResourceName().ShortName())
	if err != nil {
		return nil, fmt.Errorf("failed to build gripper kinematic model: %w", err)
	}

	cancelCtx, cancelFunc := context.WithCancel(context.Background())
	g := &simulatedSO101Gripper{
		name:        rawConf.ResourceName(),
		gripperType: gripperType,
		meshDetail:  meshDetail,
		model:       model,
		logger:      logger,
		opMgr:       operation.NewSingleOperationManager(),
		cancelCtx:   cancelCtx,
		cancelFunc:  cancelFunc,
		lastUpdated: time.Now(),

		travelPctPerSec: gripperTravelPctPerSec,
	}
	g.startMotionSimulation()
	return g, nil
}

// startMotionSimulation launches the background goroutine that interpolates the jaw.
func (g *simulatedSO101Gripper) startMotionSimulation() {
	g.workers.Add(1)
	go func() {
		defer g.workers.Done()
		ticker := time.NewTicker(gripperUpdateInterval)
		defer ticker.Stop()
		for {
			select {
			case <-g.cancelCtx.Done():
				return
			case <-ticker.C:
				g.updateForTime(time.Now())
			}
		}
	}()
}

// updateForTime advances the current opening toward the target at gripperTravelPctPerSec.
func (g *simulatedSO101Gripper) updateForTime(now time.Time) {
	g.mu.Lock()
	defer g.mu.Unlock()

	elapsed := now.Sub(g.lastUpdated).Seconds()
	g.lastUpdated = now
	if g.currentPct == g.targetPct {
		return
	}

	step := g.travelPctPerSec * elapsed
	if math.Abs(g.targetPct-g.currentPct) <= step {
		g.currentPct = g.targetPct
	} else if g.targetPct > g.currentPct {
		g.currentPct += step
	} else {
		g.currentPct -= step
	}
}

// moveTo sets the target opening and, when wait is true, blocks until the jaw reaches it, the
// gripper is closed, or the context is canceled. A newer motion call or Stop cancels it.
func (g *simulatedSO101Gripper) moveTo(ctx context.Context, pct float64, wait bool) error {
	ctx, done, err := g.beginMotion(ctx)
	if err != nil {
		return err
	}
	defer done()

	g.mu.Lock()
	g.targetPct = pct
	g.mu.Unlock()
	if !wait {
		return nil
	}

	for {
		select {
		case <-ctx.Done():
			return ctx.Err()
		case <-g.cancelCtx.Done():
			return g.cancelCtx.Err()
		default:
			g.mu.Lock()
			done := g.currentPct == g.targetPct
			g.mu.Unlock()
			if done {
				return nil
			}
			time.Sleep(time.Millisecond)
		}
	}
}

// beginMotion registers a motion call and supersedes any running one. The count goes up
// before opMgr.New so IsMoving has no false gap while one call hands over to the next.
// opMgr.New does not order competing waiters, so a call that wins the slot after a newer
// call or Stop has entered returns context.Canceled without moving.
func (g *simulatedSO101Gripper) beginMotion(ctx context.Context) (context.Context, func(), error) {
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

func (g *simulatedSO101Gripper) Name() resource.Name {
	return g.name
}

// Open opens the simulated gripper, interpolating over time.
func (g *simulatedSO101Gripper) Open(ctx context.Context, extra map[string]interface{}) error {
	return g.moveTo(ctx, simGripperOpenPct, true)
}

// Grab closes the simulated gripper, interpolating over time. It always reports false: a
// simulated gripper never actually grasps an object.
func (g *simulatedSO101Gripper) Grab(ctx context.Context, extra map[string]interface{}) (bool, error) {
	return false, g.moveTo(ctx, simGripperClosedPct, true)
}

// SetPercentOpen moves the jaw to percentOpen of the way from the Grab position (0.0) to the
// Open position (1.0), blocking like Open.
func (g *simulatedSO101Gripper) SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]interface{}) error {
	if math.IsNaN(percentOpen) || percentOpen < 0 || percentOpen > 1 {
		return fmt.Errorf("percent_open must be between 0.0 and 1.0, got %v", percentOpen)
	}
	return g.moveTo(ctx, simGripperClosedPct+percentOpen*(simGripperOpenPct-simGripperClosedPct), true)
}

// PercentOpen reports the jaw's current opening on the SetPercentOpen scale.
func (g *simulatedSO101Gripper) PercentOpen(ctx context.Context, extra map[string]interface{}) (float64, error) {
	current, _ := g.position()
	p := (current - simGripperClosedPct) / (simGripperOpenPct - simGripperClosedPct)
	return math.Max(0, math.Min(1, p)), nil
}

// position returns the jaw's current and target openings, 0 (closed) to 100 (open).
func (g *simulatedSO101Gripper) position() (current, target float64) {
	g.mu.Lock()
	defer g.mu.Unlock()
	return g.currentPct, g.targetPct
}

// Properties reports that the simulated gripper supports SetPercentOpen and PercentOpen.
func (g *simulatedSO101Gripper) Properties(ctx context.Context, extra map[string]interface{}) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: true}, nil
}

// Stop cancels any in-flight move and halts the jaw where it currently is.
func (g *simulatedSO101Gripper) Stop(ctx context.Context, extra map[string]interface{}) error {
	g.motionSeq.Add(1)
	g.opMgr.CancelRunning(ctx)
	g.mu.Lock()
	defer g.mu.Unlock()
	g.targetPct = g.currentPct
	return nil
}

// IsMoving reports whether a motion call is in flight or the jaw is mid-travel.
func (g *simulatedSO101Gripper) IsMoving(ctx context.Context) (bool, error) {
	if g.inFlight.Load() > 0 {
		return true, nil
	}
	g.mu.Lock()
	defer g.mu.Unlock()
	return g.currentPct != g.targetPct, nil
}

// IsHoldingSomething always reports not-holding: a simulated gripper grasps nothing.
func (g *simulatedSO101Gripper) IsHoldingSomething(
	ctx context.Context, extra map[string]interface{},
) (gripper.HoldingStatus, error) {
	return gripper.HoldingStatus{}, nil
}

// Geometries serves the gripper meshes, with the moving part posed by the current
// opening so the jaw/trigger animates in the 3D viewer.
func (g *simulatedSO101Gripper) Geometries(
	ctx context.Context, extra map[string]interface{},
) ([]spatialmath.Geometry, error) {
	g.mu.Lock()
	pct := g.currentPct / 100.0
	g.mu.Unlock()
	jawAngle := geometry.GripperJointMin + pct*(geometry.GripperJointMax-geometry.GripperJointMin)
	return geometry.BuildGripperMeshes(g.gripperType, g.meshDetail, jawAngle)
}

// Status returns the current status of the resource as a map of key-value pairs.
func (g *simulatedSO101Gripper) Status(ctx context.Context) (map[string]interface{}, error) {
	return map[string]interface{}{}, nil
}

// DoCommand supports set_position (0-100%, interpolated) and get_position.
//
// The "set_position" and "get_position" commands are deprecated and will be removed in a future
// release; use SetPercentOpen and PercentOpen instead. They move and read through the same code
// as those methods, in native 0-100 percent.
func (g *simulatedSO101Gripper) DoCommand(
	ctx context.Context, cmd map[string]interface{},
) (map[string]interface{}, error) {
	switch cmd["command"] {
	case "set_position":
		g.warnDeprecated("set_position")
		pct, ok := cmd["percentage"].(float64)
		if !ok {
			return nil, fmt.Errorf("set_position requires a numeric 'percentage'")
		}
		clamped := math.Max(0, math.Min(100, pct))
		if err := g.moveTo(ctx, clamped, false); err != nil {
			return nil, err
		}
		return map[string]interface{}{
			"target_percentage": clamped,
			"deprecated":        deprecationNotice("set_position"),
		}, nil
	case "get_position":
		g.warnDeprecated("get_position")
		current, target := g.position()
		return map[string]interface{}{
			"position_percentage": current,
			"target_percentage":   target,
			"deprecated":          deprecationNotice("get_position"),
		}, nil
	default:
		return nil, fmt.Errorf("unknown command: %v", cmd["command"])
	}
}

// warnDeprecated logs, once per gripper, that the position DoCommands are deprecated.
func (g *simulatedSO101Gripper) warnDeprecated(key string) {
	g.deprecationOnce.Do(func() { g.logger.Warn(deprecationNotice(key)) })
}

// deprecationNotice is the text both the log warning and the "deprecated" response key carry.
func deprecationNotice(key string) string {
	return fmt.Sprintf("DoCommand %q is deprecated and will be removed in a future release; "+
		"use the gripper API's SetPercentOpen and GetPercentOpen instead", key)
}

// Kinematics returns the gripper's static model, whose leaf frame is the TCP between the jaw
// tips. See geometry.BuildGripperModel for why the gripper needs one at all.
func (g *simulatedSO101Gripper) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return g.model, nil
}

func (g *simulatedSO101Gripper) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return nil, errors.ErrUnsupported
}

func (g *simulatedSO101Gripper) GoToInputs(ctx context.Context, inputs ...[]referenceframe.Input) error {
	return errors.ErrUnsupported
}

func (g *simulatedSO101Gripper) Close(ctx context.Context) error {
	if g.closed.Swap(true) {
		return nil
	}
	g.cancelFunc()
	g.workers.Wait()
	return nil
}

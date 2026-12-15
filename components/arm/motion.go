package arm

import (
	"context"
	"errors"
	"fmt"
	"math"
	"strconv"
	"strings"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/utils"

	"so_arm/internal/controller"
	"so_arm/internal/geometry"
	"so_arm/internal/planning"
	"so_arm/internal/servo"
	"so_arm/internal/servocmd"
)

// currentJoints reads live joint positions in radians. It exists as a seam: the waypoint
// dwell's whole contract is about WHEN it reads relative to the goals it writes, and a
// concrete *controller.ControllerHandle cannot express that without serial hardware. Tests
// substitute readJoints; production leaves it nil and goes to the bus.
func (s *so101) currentJoints(ctx context.Context) ([]float64, error) {
	if s.readJoints != nil {
		return s.readJoints(ctx)
	}
	return s.controller.GetJointPositionsForServos(ctx, s.armServoIDs)
}

// anyServoMoving reports whether any arm servo is still executing its commanded profile.
// It is a seam for the same reason as currentJoints: the dwell's stall escape is about what
// the servos report mid-stream, which a concrete handle cannot express without hardware.
func (s *so101) anyServoMoving(ctx context.Context) (bool, error) {
	if s.servosMoving != nil {
		return s.servosMoving(ctx)
	}
	moving, _, err := s.controller.AnyServoMoving(ctx, s.armServoIDs)
	return moving, err
}

// readArmState returns joint positions and whether any arm servo is still executing its
// move, in ONE bus transaction (see GetJointPositionsAndMovingForServos). The dwell wants
// both on every poll, and every feetech transaction pays the same ~1ms command gap
// regardless of payload, so asking twice doubled its bus time.
//
// Tests drive the two seams separately, so it honours them separately when either is set.
func (s *so101) readArmState(ctx context.Context) ([]float64, bool, error) {
	if s.readJoints != nil || s.servosMoving != nil {
		positions, err := s.currentJoints(ctx)
		if err != nil {
			return nil, false, err
		}
		moving, err := s.anyServoMoving(ctx)
		return positions, moving, err
	}
	return s.controller.GetJointPositionsAndMovingForServos(ctx, s.armServoIDs)
}

// jointLimitsFor runs each servo's RangeMin/RangeMax through the same Normalize its
// positions use, so the limits share their zero (HomingTick) and drive-mode sign. Anything
// but a degrees calibration falls back to a full turn.
func jointLimitsFor(cal controller.SO101FullCalibration, ids []int) [][2]float64 {
	limits := make([][2]float64, len(ids))
	for i, id := range ids {
		limits[i] = [2]float64{-math.Pi, math.Pi}
		mc := cal.GetMotorCalibrationByID(id)
		if mc == nil || mc.NormMode != servo.NormModeDegrees {
			continue
		}
		lo, _ := mc.Normalize(mc.RangeMin)
		hi, _ := mc.Normalize(mc.RangeMax)
		lo, hi = lo*math.Pi/180, hi*math.Pi/180
		if lo > hi {
			lo, hi = hi, lo
		}
		limits[i] = [2]float64{lo, hi}
	}
	return limits
}

// calibratedJointLimitsDeg keys jointLimitsFor by joint ID, which is the servo ID in both
// so101.json and so101.urdf. A joint with no real calibration (missing, the 500/3500 default,
// or factory 0/4095) is left out so it keeps the model's own limits.
func calibratedJointLimitsDeg(cal controller.SO101FullCalibration, ids []int) map[string][2]float64 {
	limits := make(map[string][2]float64, len(ids))
	for i, l := range jointLimitsFor(cal, ids) {
		mc := cal.GetMotorCalibrationByID(ids[i])
		if mc == nil || mc.NormMode != servo.NormModeDegrees || (mc.RangeMin == 0 && mc.RangeMax == 4095) {
			continue
		}
		if def := controller.DefaultSO101FullCalibration.GetMotorCalibrationByID(ids[i]); def != nil && *mc == *def {
			continue
		}
		limits[strconv.Itoa(ids[i])] = [2]float64{utils.RadToDeg(l[0]), utils.RadToDeg(l[1])}
	}
	return limits
}

func (s *so101) EndPosition(ctx context.Context, extra map[string]interface{}) (spatialmath.Pose, error) {
	s.mu.RLock()
	defer s.mu.RUnlock()

	inputs, err := s.CurrentInputs(ctx)
	if err != nil {
		return nil, err
	}

	pose, err := geometry.ComputeOOBPosition(s.model, inputs)
	if err != nil {
		return nil, fmt.Errorf("failed to compute end position: %w", err)
	}

	return pose, nil
}

// MoveToPosition moves the arm's end-effector to the target pose.
//
// The SO-101 is a 5-DOF arm, so most six-DOF pose targets are unreachable. Rather than discard
// orientation wholesale, the planner gets an approach-axis cone (a referenceframe.PoseCloud)
// around the goal: the tool's pointing direction is held within orientation_tolerance_deg while
// roll about that axis stays free.
//
// Callers may bypass the cone via extra -- "goal_metric_type" restores the old
// orientation-agnostic behavior, "pose_cloud" supplies a raw cloud. See internal/planning.
//
// Requires viam-server >= 0.127.0; older servers silently ignore goal clouds, which makes
// planning revert to strict six-DOF scoring and fail.
func (s *so101) MoveToPosition(ctx context.Context, pose spatialmath.Pose, extra map[string]interface{}) error {
	if s.motion == nil {
		return errors.New("MoveToPosition requires a motion service, which was not available at construction")
	}

	// A motion command takes the arm out of hand-guided ("manual") mode.
	s.mu.Lock()
	exitErr := s.exitManualLocked(ctx, "motion command received")
	s.mu.Unlock()
	if exitErr != nil {
		return exitErr
	}

	dest, planExtra, path, err := planning.BuildMoveDestination(
		fmt.Sprintf("%v_origin", s.Name().Name), pose, s.goalCloud, extra)
	if err != nil {
		// Return the build error UNWRAPPED: path is the zero GoalPath, and wrapping a pose_cloud
		// parse error as a cone-planning failure would tell the caller to widen tolerances
		// they never set.
		return err
	}
	s.logger.Debugf("MoveToPosition goal cloud: %+v", dest.GoalCloud)

	_, err = s.motion.Move(ctx, motion.MoveReq{
		ComponentName: s.Name().Name,
		Destination:   dest,
		Extra:         planExtra,
	})
	return planning.WrapMoveErr(err, path, s.goalCloud)
}

// clampPositions clamps joint inputs (already in radians) to each joint's calibrated
// limits, warning on out-of-range values.
func (s *so101) clampPositions(positions []referenceframe.Input, quiet bool) ([]float64, bool, error) {
	if len(positions) != len(s.armServoIDs) {
		return nil, false, fmt.Errorf("expected %d joint positions for SO-101 arm, got %d", len(s.armServoIDs), len(positions))
	}

	jointLimits := jointLimitsFor(s.controller.GetCalibration(), s.armServoIDs)

	clamped := make([]float64, len(positions))
	var hits []string
	for i, pos := range positions {
		min, max := jointLimits[i][0], jointLimits[i][1]
		clamped[i] = math.Max(min, math.Min(max, float64(pos)))
		if clamped[i] != float64(pos) {
			hits = append(hits, fmt.Sprintf("servo %d %.1f° -> [%.1f°, %.1f°]",
				s.armServoIDs[i], pos*180/math.Pi, min*180/math.Pi, max*180/math.Pi))
		}
	}
	if len(hits) > 0 && !quiet {
		s.logger.Warnf("clamped to calibrated joint limits; the executed path will deviate from the planned one: %s",
			strings.Join(hits, "; "))
	}
	return clamped, len(hits) > 0, nil
}

// moveJoints commands a coordinated move from `from` to `to` (both radians, per arm servo),
// scaling every joint's speed and acceleration by its share of the longest travel so all
// joints arrive together. When wait is true it blocks until the arm stops.
//
// It returns this segment's dwell timeout: the same ramp-model duration the completion wait
// times against, floored low enough that a long waypoint stream cannot stall for a second
// per waypoint. A caller streaming waypoints hands it to dwellUntilNear; a caller issuing a
// single move ignores it.
//
// The caller must hold s.moveLock and manage s.isMoving.
func (s *so101) moveJoints(
	ctx context.Context,
	from, to []float64,
	speedDegsPerSec, accelDegsPerSecSq float64,
	caps []servo.JointLimits,
	wait bool,
) (int, error) {
	if len(from) != len(to) {
		return 0, fmt.Errorf("coordinated move needs matching position counts, got %d current and %d target",
			len(from), len(to))
	}
	travelsDeg, maxTravelDeg := servo.JointTravelsDeg(from, to)

	profiles := servo.CoordinatedProfiles(travelsDeg, speedDegsPerSec, accelDegsPerSecSq, caps)
	if profiles == nil {
		// Every joint is already at its target. Note this is a behavior change: the old
		// path still issued a write, so a caller re-asserting its current pose used to
		// reach the bus and now does not.
		//
		// Nothing was commanded, so a dwell on this waypoint is satisfied by the position
		// the arm is already in; the floor is the right timeout to hand back.
		s.logger.Debug("moveJoints: all joints already at target, nothing to command")
		return servo.DwellTimeoutMs(0, speedDegsPerSec, accelDegsPerSecSq), nil
	}

	servoProfiles := make([]controller.ServoProfile, len(profiles))
	for i, p := range profiles {
		servoProfiles[i] = controller.ServoProfile{SpeedSteps: p.SpeedSteps, AccUnits: p.AccUnits}
	}

	// Count moving joints pinned at the acceleration floor. Acc 1 delivers ~43 deg/s^2, so
	// a short-travel joint can need less than the register can express and will arrive
	// early. This is the diagnostic for that documented limitation.
	floored := 0
	for i, d := range travelsDeg {
		if d > 0 && profiles[i].AccUnits == servo.MinAccUnits {
			floored++
		}
	}

	// Time against the speed ACTUALLY COMMANDED, not the reference the caller requested.
	// A MoveOptions cap can reduce the shared reference well below the request -- the cap
	// tests in motion_profile_test.go reduce 50 deg/s to 20, a 2.5x slowdown against
	// moveTimeoutFactor = 2.0 -- so timing against the request would abort a move that is
	// proceeding perfectly correctly.
	effectiveSpeed := speedDegsPerSec
	maxSteps := 0
	for _, p := range profiles {
		if p.SpeedSteps > maxSteps {
			maxSteps = p.SpeedSteps
		}
	}
	if maxSteps > 0 {
		effectiveSpeed = float64(maxSteps) / servo.StepsPerDegree
	}

	// Use the acceleration actually achievable: the Acc register floors at ~43 deg/s^2, so
	// a cap-reduced reference below that is silently raised by the hardware and timing
	// against the lower value would over-estimate the duration.
	effectiveAccel := math.Max(accelDegsPerSecSq, servo.AccFloorDegsPerSecSq)
	dwellTimeout := servo.DwellTimeoutMs(maxTravelDeg, effectiveSpeed, effectiveAccel)

	if err := s.controller.MoveServosWithProfiles(ctx, s.armServoIDs, to, servoProfiles); err != nil {
		return 0, fmt.Errorf("failed to move SO-101 arm: %w", err)
	}

	if !wait {
		return dwellTimeout, nil
	}

	timeout := servo.MoveTimeoutMs(maxTravelDeg, effectiveSpeed, effectiveAccel)
	s.logger.Debugf("moveJoints: ref %.1f deg/s (effective %.1f), %.0f deg/s^2, max travel "+
		"%.1f deg, %d joint(s) at the acceleration floor, wait timeout %d ms",
		speedDegsPerSec, effectiveSpeed, accelDegsPerSecSq, maxTravelDeg, floored, timeout)
	return dwellTimeout, s.controller.WaitForServosToStop(ctx, s.armServoIDs, timeout)
}

// dwellPollInterval is how often the waypoint dwell re-reads joint positions. One read is a
// single SyncRead (~1ms on feetech-servo v0.6.1), and the interval only costs anything when
// the arm has NOT yet reached the lookahead -- the first read of each dwell is immediate.
// WaitForServosToStop's 50ms would put a hard 50ms floor on every waypoint it has to wait
// for, which on a path densified 10x from a 10 Hz recording is minutes of pure polling.
const dwellPollInterval = 10 * time.Millisecond

// minDwellPoll bounds how eagerly the adaptive wait below can re-read: a position read can
// fail outright under sustained max-rate polling, which in this dwell is fatal to the move.
const minDwellPoll = 2 * time.Millisecond

// dwellUntilNear holds an intermediate waypoint until every joint is within lookaheadDeg of it,
// then returns the last position read so the caller can use it as the next segment's travel
// reference.
//
// Deliberately NOT WaitForServosToStop: a servo keeps its velocity across a goal rewrite, so
// returning while the arm is still moving -- merely close enough -- is what makes a waypoint
// stream one continuous motion rather than a full stop at every waypoint. The lookahead is
// the leash: the commanded goal never runs more than lookaheadDeg ahead of the arm, which
// both bounds how much corner the stream can cut and sets the pace (see
// servo.DefaultLookaheadDeg).
//
// The wait between polls is PREDICTED, not fixed: a fixed tick quantises every waypoint to a
// multiple of itself. See docs/arm.md, "Waypoint streams".
//
// Best-effort on the timeout, like WaitForServosToStop: it logs and returns the last read
// rather than failing a move that is merely lagging. A read FAILURE is fatal, though --
// without position feedback the dwell degenerates into the flythrough it exists to replace,
// and every remaining segment would be scaled against a stale travel reference.
func (s *so101) dwellUntilNear(ctx context.Context, goal []float64, lookaheadDeg, speedDegsPerSec float64, timeoutMs int) ([]float64, error) {
	deadline := time.Now().Add(time.Duration(timeoutMs) * time.Millisecond)

	// polls counts completed polls rather than a flag cleared at the bottom of the loop: a
	// flag can be stranded true by any future early `continue`, which would silently disable
	// the stall escape for the whole dwell.
	for polls := 0; ; polls++ {
		current, moving, err := s.readArmState(ctx)
		if err != nil {
			return nil, fmt.Errorf("failed to read positions while holding a waypoint: %w", err)
		}
		if len(current) != len(goal) {
			return nil, fmt.Errorf("waypoint dwell read %d joint positions, want %d", len(current), len(goal))
		}

		_, remainingDeg := servo.JointTravelsDeg(current, goal)
		if remainingDeg <= lookaheadDeg {
			return current, nil
		}
		// A servo parks short of its goal and reports Moving=0. That droop exceeds any usable
		// lookahead at a low P gain, leaving the deadline as the only exit -- which is what
		// made a nod replay take 8x its recorded duration. See docs/arm.md, "Waypoint
		// streams". Not consulted on the first poll: Moving takes ~2ms to rise after a goal
		// write, so the value read there can still be the pre-write zero. It is READ on every
		// poll regardless -- it shares the position read's transaction, so it is free.
		if polls > 0 && !moving {
			s.logger.Debugf("waypoint dwell: servos stopped %.2f deg short of the "+
				"waypoint (lookahead %.2f deg), moving to the next waypoint",
				remainingDeg, lookaheadDeg)
			return current, nil
		}
		if time.Now().After(deadline) {
			// Debug, not Warn: on a dense path a lagging waypoint is routine, and one log
			// line per waypoint would bury everything else.
			s.logger.Debugf("waypoint dwell: still %.2f deg away after %dms (lookahead "+
				"%.2f deg), moving to the next waypoint", remainingDeg, timeoutMs, lookaheadDeg)
			return current, nil
		}

		// Sleep only as long as the arm is predicted to still need. Over-estimating the speed
		// polls early (harmless); under-estimating degrades to the cap, the old behaviour.
		wait := dwellPollInterval
		if speedDegsPerSec > 0 {
			wait = min(wait, time.Duration((remainingDeg-lookaheadDeg)/speedDegsPerSec*float64(time.Second)))
		}
		select {
		case <-ctx.Done():
			return nil, ctx.Err()
		case <-time.After(max(wait, minDwellPoll)):
		}
	}
}

// moveJointsUniform is the pre-coordination path, used as the fallback for when the
// travel-reference read fails and as the streamed-setpoint path. It commands every joint at
// one shared speed, which is why joints arrive at different times.
//
// streamed forces BOTH registers to 0 -- max speed, unlimited acceleration. See CLAUDE.md,
// "A streamed setpoint gets Speed 0 AND Acc 0".
func (s *so101) moveJointsUniform(ctx context.Context, to []float64, speedDegsPerSec, accelDegsPerSecSq float64, streamed, wait bool) error {
	// Writes an explicit UNIFORM profile rather than a bare position write. A coordinated
	// move leaves each servo's Speed and Acc registers at its own scaled value -- as low as
	// 1 step/s and Acc 1 -- and a position-only write does not touch either. So without
	// this the "uniform" fallback would inherit whatever the previous coordinated move left
	// behind, and would be uniform in neither speed nor acceleration.
	profile := controller.ServoProfile{
		SpeedSteps: servo.DegPerSecToStepsPerSec(speedDegsPerSec),
		AccUnits:   servo.DegPerSecSqToAccUnits(accelDegsPerSecSq),
	}
	if streamed {
		// 0 is MAX SPEED and UNLIMITED acceleration, not stopped and not still.
		profile.SpeedSteps, profile.AccUnits = 0, 0
	}
	profiles := make([]controller.ServoProfile, len(s.armServoIDs))
	for i := range profiles {
		profiles[i] = profile
	}
	if err := s.controller.MoveServosWithProfiles(ctx, s.armServoIDs, to, profiles); err != nil {
		return fmt.Errorf("failed to move SO-101 arm: %w", err)
	}
	if !wait {
		return nil
	}
	return s.controller.WaitForServosToStop(ctx, s.armServoIDs, servo.MaxMoveTimeoutMs)
}

func (s *so101) MoveToJointPositions(ctx context.Context, positions []referenceframe.Input, extra map[string]interface{}) error {
	ctx, done := s.opMgr.New(ctx)
	defer done()

	s.mu.Lock()
	exitErr := s.exitManualLocked(ctx, "motion command received")
	s.mu.Unlock()
	if exitErr != nil {
		return exitErr
	}

	s.moveLock.Lock()
	defer s.moveLock.Unlock()

	s.isMoving.Store(true)
	defer s.isMoving.Store(false)

	// A streamed caller clamps at its own rate, so it gets the clamp without the warning.
	streamed, _ := extra["streamed"].(bool)
	clamped, _, err := s.clampPositions(positions, streamed)
	if err != nil {
		return err
	}

	s.mu.RLock()
	speed := float64(s.defaultSpeed)
	accel := float64(s.defaultAcc)
	s.mu.RUnlock()

	// A streamed caller shapes the trajectory with its own update rate, so any profile the
	// servo applies between setpoints is pure lag and the coordination read buys nothing.
	// See docs/arm.md, "Motion and speed".
	if streamed {
		return s.moveJointsUniform(ctx, clamped, speed, accel, true, servocmd.WaitArg(extra))
	}

	// The position read is now unconditional, where it used to happen only when waiting.
	// Coordination needs a travel reference, and on v0.6.1 this read costs about 1ms
	// against roughly 12ms on v0.6.0 -- which is why the version bump is a correctness
	// dependency, not just a performance one.
	//
	// A read failure degrades to the old uniform-speed path rather than failing the move.
	// Before this change the read happened only when waiting and a failure was a warning;
	// making it fatal would mean a transient bus error aborts a streamed wait:false setpoint
	// that used to go through. (Teleop no longer calls this per cycle -- it streams through
	// MoveThroughJointPositionsStreamed -- but other wait:false callers still reach this read.)
	current, err := s.currentJoints(ctx)
	if err != nil {
		s.logger.Warnf("failed to read positions for coordinated move, falling back to "+
			"uniform speed: %v", err)
		// No arm.MoveOptions here, so caps is always nil -- kept for symmetry with
		// MoveThroughJointPositions' fallback.
		return s.moveJointsUniform(ctx, clamped, servo.UniformSpeedUnderCaps(speed, nil), accel, false, servocmd.WaitArg(extra))
	}

	// Single move: there is no next waypoint, so the dwell timeout is not wanted.
	_, err = s.moveJoints(ctx, current, clamped, speed, accel, nil, servocmd.WaitArg(extra))
	return err
}

func (s *so101) MoveThroughJointPositions(ctx context.Context, positions [][]referenceframe.Input, options *arm.MoveOptions, extra map[string]interface{}) error {
	// Registers the stream so Stop can cancel it. Not done in MoveToPosition: it calls back
	// into here through the motion service, and the op marker cannot cross gRPC.
	ctx, done := s.opMgr.New(ctx)
	defer done()

	s.mu.Lock()
	exitErr := s.exitManualLocked(ctx, "motion command received")
	s.mu.Unlock()
	if exitErr != nil {
		return exitErr
	}

	s.moveLock.Lock()
	defer s.moveLock.Unlock()

	s.isMoving.Store(true)
	defer s.isMoving.Store(false)

	s.mu.RLock()
	defaultSpeed := float64(s.defaultSpeed)
	defaultAccel := float64(s.defaultAcc)
	s.mu.RUnlock()
	caps, err := servo.JointLimitsFromMoveOptions(options, len(s.armServoIDs))
	if err != nil {
		return err
	}

	// MaxVelRads also becomes the reference speed, not just a per-joint cap. That is
	// deliberate double application: as the reference it sets the pace, and as a cap it
	// bypasses servo.ResolveSpeedDegsPerSec's 3 deg/s floor for very small values. Per arm.proto
	// the scalar is ignored entirely when the per-joint slice is set.
	speed := defaultSpeed
	if options != nil && len(options.MaxVelRadsJoints) == 0 && options.MaxVelRads > 0 {
		speed = servo.ResolveSpeedDegsPerSec(options.MaxVelRads, defaultSpeed)
	}

	// Same treatment as speed, plus one more reason: the lookahead is derived from BOTH, so
	// an accel that ignored MoveOptions would size it against a ramp the arm will not have.
	accel := defaultAccel
	if options != nil && len(options.MaxAccRadsJoints) == 0 && options.MaxAccRads > 0 {
		accel = servo.ResolveAccelDegsPerSecSq(options.MaxAccRads, defaultAccel)
	}

	// Derived per move, not per component: MoveOptions can cap the speed well below the
	// configured default. A configured value overrides it outright.
	lookahead := s.lookaheadDeg
	if lookahead == 0 {
		lookahead = servo.LookaheadDegFor(speed, accel)
	}

	// One read before the stream starts; from here on each waypoint's dwell supplies the
	// next segment's travel reference, so this is the only read a single-waypoint call
	// makes. GoToInputs routinely emits single-waypoint streams, which would otherwise have
	// no travel reference at all.
	// Fatal, unlike the single-move path: with no feedback there is no dwell, and an unpaced
	// stream executes only its final waypoint.
	from, err := s.currentJoints(ctx)
	if err != nil {
		return fmt.Errorf("failed to read positions to pace a waypoint stream: %w", err)
	}

	// lastKnown is where the arm actually was at the most recent read, and lastKnownAt when.
	// Together they let a waypoint's dwell be SKIPPED outright when it is already provably
	// satisfiable -- see below.
	lastKnown, lastKnownAt := from, time.Now()

	warned := false // one clamp warning per stream, not per waypoint
	for idx, jointPositions := range positions {
		clamped, hit, err := s.clampPositions(jointPositions, warned)
		if err != nil {
			return err
		}
		warned = warned || hit
		isLast := idx == len(positions)-1

		dwellTimeout, err := s.moveJoints(ctx, from, clamped, speed, accel, caps, isLast)
		if err != nil {
			return err
		}
		if ctx.Err() != nil {
			return ctx.Err()
		}
		if isLast {
			// moveJoints already waited for the arm to stop.
			break
		}

		// Skip the dwell when the arm's last known position is already inside the lookahead
		// of this new goal: the dwell's first read would return immediately, so it buys
		// nothing. On a densified stream that is the common case, cutting one read per
		// waypoint to one per lookahead's worth of travel.
		//
		// `speed * elapsed` bounds how far any joint could have moved in any direction since
		// that read, so the estimate can only overstate what remains -- and both terms grow
		// as waypoints are skipped, so it reads again on its own. Safe only because
		// servo.MinExecutableSpeedDegsPerSec stops a low-k joint being starved when the
		// commanded waypoint, rather than a live read, becomes the travel reference.
		_, projected := servo.JointTravelsDeg(lastKnown, clamped)
		if projected+speed*time.Since(lastKnownAt).Seconds() <= lookahead {
			from = clamped
			continue
		}

		from, err = s.dwellUntilNear(ctx, clamped, lookahead, speed, dwellTimeout)
		if err != nil {
			return err
		}
		lastKnown, lastKnownAt = from, time.Now()
	}
	return nil
}

func (s *so101) JointPositions(ctx context.Context, extra map[string]interface{}) ([]referenceframe.Input, error) {
	s.mu.RLock()
	defer s.mu.RUnlock()

	radians, err := s.controller.GetJointPositionsForServos(ctx, s.armServoIDs)
	if err != nil {
		s.logger.Warnf("Failed to read joint positions: %v", err)
		return nil, fmt.Errorf("failed to read joint positions: %w. Try running 'diagnose' command for more details", err)
	}

	if len(radians) != len(s.armServoIDs) {
		return nil, fmt.Errorf("expected %d joint positions for SO-101 arm, got %d", len(s.armServoIDs), len(radians))
	}

	positions := make([]referenceframe.Input, len(radians))
	copy(positions, radians)

	return positions, nil
}

func (s *so101) Stop(ctx context.Context, extra map[string]interface{}) error {
	// Cancel before zeroing velocity, and block until the move returns: a running waypoint
	// stream would otherwise write its next goal after the zero and the arm would resume.
	s.opMgr.CancelRunning(ctx)

	s.mu.Lock()
	exitErr := s.exitManualLocked(ctx, "stop command received")
	s.mu.Unlock()

	s.isMoving.Store(false)
	return errors.Join(exitErr, s.controller.Stop(ctx))
}

func (s *so101) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return s.JointPositions(ctx, nil)
}

func (s *so101) GoToInputs(ctx context.Context, inputSteps ...[]referenceframe.Input) error {
	return s.MoveThroughJointPositions(ctx, inputSteps, nil, nil)
}

func (s *so101) IsMoving(ctx context.Context) (bool, error) {
	// Fast path: mid-command is never wrong, and avoids bus traffic during a move.
	if s.isMoving.Load() {
		return true, nil
	}
	// The arm owns the bus, so a read error is the answer and propagates. The gripper
	// deliberately does the opposite (it may be talking to a remote arm) -- don't
	// "fix" one to match the other; see so101Gripper.IsMoving.
	moving, _, err := s.controller.AnyServoMoving(ctx, s.armServoIDs)
	return moving, err
}

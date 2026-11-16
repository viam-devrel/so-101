package arm

import (
	"context"
	"fmt"
	"math"
	"time"

	"go.viam.com/rdk/components/arm"

	"so_arm/internal/controller"
	"so_arm/internal/servo"
)

// streamStartGapDeg is how close the arm must already be to a stream's first point before
// it is written on the unbounded (Speed 0 / Acc 0) path. Same value as teleop's
// maxStreamStartGapDeg; not imported because components must not depend on services.
const streamStartGapDeg = 5.0

// streamSettleDwellMs bounds the dwell on a stream's last point. It exists only to get past
// the ~2ms it takes Moving to rise after a goal write, so WaitForServosToStop does not read
// the pre-write zero and return while the arm is still travelling.
const streamSettleDwellMs = 250

// MoveThroughJointPositionsStreamed writes each point as a goal at start + Time. The first
// is unbounded (Speed 0 / Acc 0); every later one is speed-profiled so each servo glides to it
// (see profiles). The producer owns the timing: a late point is written immediately, never
// dropped. Constraints.Velocities, when present per joint, set the per-joint target speeds;
// Constraints.Accelerations are ignored.
//
// Only the FIRST point is gated. A large jump between consecutive points, or a schedule
// slip that lets the goal race ahead of the arm, reaches the servos ungated (at up to full speed); no policy
// for either has been measured yet -- see docs/arm.md, "Streaming trajectories". extra is
// accepted and ignored.
func (s *so101) MoveThroughJointPositionsStreamed(
	ctx context.Context,
	batches <-chan []arm.TrajectoryPoint,
	responses chan<- arm.Response,
	extra map[string]interface{},
) error {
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
	speed := float64(s.defaultSpeed)
	accel := float64(s.defaultAcc)
	s.mu.RUnlock()

	var start, wall time.Time
	var gate, maxLate time.Duration
	var last []float64
	var vel []float64         // current point's target velocities (rad/s), nil when absent
	prev := time.Duration(-1) // no previous point yet
	idx, late := 0, 0
	for {
		// Not `range batches`: Stop cancels ctx but cannot close the channel, and
		// CancelRunning blocks until this returns.
		var batch []arm.TrajectoryPoint
		var ok bool
		select {
		case <-ctx.Done():
			return ctx.Err()
		case batch, ok = <-batches:
		}
		if !ok {
			break
		}
		for _, p := range batch {
			if err := servo.CheckTrajectoryTime(prev, p.Time); err != nil {
				return err
			}
			clamped, _, err := s.clampPositions(p.Positions, true)
			if err != nil {
				return err
			}
			if idx == 0 {
				wall = s.clock.Time()
				if err := s.closeStreamStartGap(ctx, clamped, speed, accel); err != nil {
					return err
				}
				start = s.clock.Time()
				gate = start.Sub(wall)
			}
			vel = nil
			if p.Constraints != nil {
				vel = p.Constraints.Velocities
			}
			due := start.Add(p.Time)
			// >= 1ms, not > 0: point 0 is due at start and the clock is read again after it.
			if behind := s.clock.Time().Sub(due); behind >= time.Millisecond {
				late++
				maxLate = max(maxLate, behind)
			}
			if err := s.clock.WaitUntil(ctx, due); err != nil {
				return err
			}
			var from []float64
			if idx > 0 {
				from = last
			}
			if err := s.writeStreamed(ctx, from, clamped, p.Time-prev, vel, speed, accel); err != nil {
				return err
			}
			prev, idx, last = p.Time, idx+1, clamped
		}
		if len(batch) == 0 {
			continue
		}
		select {
		case responses <- arm.Response{}:
		case <-ctx.Done():
			return ctx.Err()
		}
	}
	if idx == 0 {
		return nil
	}
	settleFrom := s.clock.Time()
	// Dwell first: it consults Moving only from its second poll, which is what the paced path
	// does to avoid ending a move on the pre-write zero.
	lookahead := s.lookaheadDeg
	if lookahead == 0 {
		lookahead = servo.LookaheadDegFor(speed, accel)
	}
	_, err := s.dwellUntilNear(ctx, last, lookahead, speed, streamSettleDwellMs)
	if err == nil {
		err = s.controller.WaitForServosToStop(ctx, s.armServoIDs, servo.MaxMoveTimeoutMs)
	}
	now := s.clock.Time()
	// One line per stream so a hardware run decomposes its wall time without a debugger.
	s.logger.Infof("streamed %d points over %v: gate %v, late %d (max %v), settle %v, wall %v",
		idx, prev, gate.Round(time.Millisecond), late, maxLate.Round(time.Millisecond),
		now.Sub(settleFrom).Round(time.Millisecond), now.Sub(wall).Round(time.Millisecond))
	return err
}

// closeStreamStartGap runs one blocking profiled move to `target` when any joint is more than
// streamStartGapDeg away. The streamed path removes every bound, so the FIRST point must not
// hand it a large position error.
func (s *so101) closeStreamStartGap(ctx context.Context, target []float64, speed, accel float64) error {
	current, err := s.currentJoints(ctx)
	if err != nil {
		return fmt.Errorf("failed to read positions before a streamed trajectory: %w", err)
	}
	_, gapDeg := servo.JointTravelsDeg(current, target)
	if gapDeg <= streamStartGapDeg {
		return nil
	}
	s.logger.Debugf("streamed trajectory starts %.1f deg away; profiled move to its first point", gapDeg)
	_, err = s.moveJoints(ctx, current, target, speed, accel, nil, true)
	return err
}

// Speed-profile constants for streamed points after the first. On the L2 circle at 50 mm/s,
// margin 1.3 with a 10 deg/s floor cut one tick of lag on every joint vs. Speed 0 / Acc 0,
// and a 3000 deg/s² acceleration limit gave that back (diff-ik results 2026-11, phase 3c1),
// so acceleration stays unlimited (Acc 0).
const (
	streamMargin  = 1.3
	streamMinDegS = 10.0
)

// writeStreamed writes one streamed goal: speed-profiled from `from` over dt when there is a
// previous goal, else (the first point) the unbounded 0/0 profile.
func (s *so101) writeStreamed(ctx context.Context, from, to []float64, dt time.Duration, vel []float64, speed, accel float64) error {
	if from != nil {
		if err := s.controller.MoveServosWithProfiles(ctx, s.armServoIDs, to, profiles(from, to, dt, vel)); err != nil {
			return fmt.Errorf("failed to move SO-101 arm: %w", err)
		}
		return nil
	}
	return s.moveJointsUniform(ctx, to, speed, accel, true, false)
}

// profiles gives each joint a goal speed of streamMargin × |Δq| / dt (floored at
// streamMinDegS) so the servo reaches the new point at about the time the next one is due,
// instead of slamming to it at max speed and stopping. When vel (rad/s, the point's target
// velocities) has a finite entry per joint, streamMargin × |vel| is used instead of the Δq/dt
// estimate. Acceleration is unlimited; the producer's Constraints.Accelerations are ignored
// because the Acc register floors at ~43 deg/s² and is shared for accel and decel.
func profiles(from, to []float64, dt time.Duration, vel []float64) []controller.ServoProfile {
	out := make([]controller.ServoProfile, len(to))
	for i := range to {
		v := math.Inf(1) // dt <= 0: no basis for a speed, so max speed (register 0)
		if len(vel) == len(to) && !math.IsNaN(vel[i]) && !math.IsInf(vel[i], 0) {
			v = max(streamMargin*math.Abs(vel[i])*180/math.Pi, streamMinDegS)
		} else if dt > 0 {
			v = max(streamMargin*math.Abs(to[i]-from[i])*180/math.Pi/dt.Seconds(), streamMinDegS)
		}
		steps := 0
		if !math.IsInf(v, 1) {
			steps = servo.DegPerSecToStepsPerSec(v)
		}
		out[i] = controller.ServoProfile{SpeedSteps: steps} // AccUnits 0: unlimited
	}
	return out
}

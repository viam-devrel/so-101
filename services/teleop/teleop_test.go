package teleop

import (
	"context"
	"errors"
	"fmt"
	"sync"
	"testing"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/generic"
	"go.viam.com/test"
)

type fakeArm struct {
	arm.Arm
	name resource.Name

	mu           sync.Mutex
	jp           []referenceframe.Input
	jpErr        error
	moved        []referenceframe.Input
	moveWait     interface{}
	moveStreamed interface{}
	moveErr      error
	torqueLog    []bool
}

func (f *fakeArm) Name() resource.Name { return f.name }

func (f *fakeArm) JointPositions(ctx context.Context, extra map[string]interface{}) ([]referenceframe.Input, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	if f.jpErr != nil {
		return nil, f.jpErr
	}
	return f.jp, nil
}

func (f *fakeArm) MoveToJointPositions(ctx context.Context, positions []referenceframe.Input, extra map[string]interface{}) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	if f.moveErr != nil {
		return f.moveErr
	}
	f.moved = positions
	f.moveWait = extra["wait"]
	f.moveStreamed = extra["streamed"]
	return nil
}

func (f *fakeArm) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	if cmd["command"] == "set_torque" {
		if enable, ok := cmd["enable"].(bool); ok {
			f.torqueLog = append(f.torqueLog, enable)
		}
	}
	return map[string]interface{}{}, nil
}

type fakeGripper struct {
	gripper.Gripper
	name resource.Name

	mu     sync.Mutex
	pct    float64
	getErr error
	setPct []float64
	// setWait records each SetPercentOpen call's extra["wait"].
	setWait []any
	setErr  error
	// torqueLog records set_torque calls; torqueErr makes them fail.
	torqueLog []bool
	torqueErr error
	// propsErr / noPercentOpen make Properties fail or report PercentOpenSupported=false.
	propsErr      error
	noPercentOpen bool
}

func (f *fakeGripper) Properties(context.Context, map[string]interface{}) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: !f.noPercentOpen}, f.propsErr
}

func (f *fakeGripper) Name() resource.Name { return f.name }

func (f *fakeGripper) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	switch cmd["command"] {
	case "set_torque":
		if f.torqueErr != nil {
			return nil, f.torqueErr
		}
		if enable, ok := cmd["enable"].(bool); ok {
			f.torqueLog = append(f.torqueLog, enable)
		}
		return map[string]interface{}{"success": true}, nil
	}
	return nil, fmt.Errorf("unknown command: %v", cmd["command"])
}

func (f *fakeGripper) PercentOpen(context.Context, map[string]interface{}) (float64, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.pct, f.getErr
}

func (f *fakeGripper) SetPercentOpen(_ context.Context, pct float64, extra map[string]interface{}) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	if f.setErr != nil {
		return f.setErr
	}
	f.setPct = append(f.setPct, pct)
	f.setWait = append(f.setWait, extra["wait"])
	return nil
}

func newTestTeleop(t testing.TB, la, fa *fakeArm, lg, fg *fakeGripper) *so101Teleop {
	tp := &so101Teleop{
		logger:            logging.NewTestLogger(t),
		leaderArm:         la,
		followerArm:       fa,
		rateHz:            20,
		maxConsecutiveErr: 10,
	}
	if lg != nil {
		tp.leaderGripper = lg
	}
	if fg != nil {
		tp.followerGripper = fg
	}
	return tp
}

func TestTeleopSyncOnce(t *testing.T) {
	t.Run("forwards joints non-blocking and gripper percentage", func(t *testing.T) {
		la := &fakeArm{name: arm.Named("l"), jp: []referenceframe.Input{0.1, 0.2, 0.3, 0.4, 0.5}}
		fa := &fakeArm{name: arm.Named("f"), jp: []referenceframe.Input{0.1, 0.2, 0.3, 0.4, 0.5}}
		lg := &fakeGripper{name: gripper.Named("lg"), pct: 0.42}
		fg := &fakeGripper{name: gripper.Named("fg")}
		tp := newTestTeleop(t, la, fa, lg, fg)

		err := tp.syncOnce(context.Background())
		test.That(t, err, test.ShouldBeNil)
		test.That(t, fa.moved, test.ShouldResemble, la.jp)
		test.That(t, fa.moveWait, test.ShouldEqual, false)
		test.That(t, fa.moveStreamed, test.ShouldEqual, true)
		test.That(t, fg.setPct, test.ShouldResemble, []float64{0.42})
		test.That(t, fg.setWait, test.ShouldResemble, []any{false}) // a blocking set would stall the loop
	})

	t.Run("arm-only when grippers absent", func(t *testing.T) {
		la := &fakeArm{name: arm.Named("l"), jp: []referenceframe.Input{1}}
		fa := &fakeArm{name: arm.Named("f"), jp: []referenceframe.Input{1}}
		tp := newTestTeleop(t, la, fa, nil, nil)
		err := tp.syncOnce(context.Background())
		test.That(t, err, test.ShouldBeNil)
		test.That(t, fa.moved, test.ShouldResemble, la.jp)
	})

	t.Run("leader read error propagates and skips follower write", func(t *testing.T) {
		la := &fakeArm{name: arm.Named("l"), jpErr: errors.New("serial timeout")}
		fa := &fakeArm{name: arm.Named("f")}
		tp := newTestTeleop(t, la, fa, nil, nil)
		err := tp.syncOnce(context.Background())
		test.That(t, err, test.ShouldNotBeNil)
		test.That(t, fa.moved, test.ShouldBeNil)
	})
}

func TestTeleopConfigValidate(t *testing.T) {
	t.Run("requires leader_arm and follower_arm", func(t *testing.T) {
		_, _, err := (&SO101TeleopConfig{FollowerArm: "f"}).Validate("p")
		test.That(t, err, test.ShouldNotBeNil)
		_, _, err = (&SO101TeleopConfig{LeaderArm: "l"}).Validate("p")
		test.That(t, err, test.ShouldNotBeNil)
	})

	t.Run("rejects negative rate", func(t *testing.T) {
		cfg := &SO101TeleopConfig{LeaderArm: "l", FollowerArm: "f", RateHz: -1}
		_, _, err := cfg.Validate("p")
		test.That(t, err, test.ShouldNotBeNil)
	})

	t.Run("rejects rate above max", func(t *testing.T) {
		cfg := &SO101TeleopConfig{LeaderArm: "l", FollowerArm: "f", RateHz: 1e12}
		_, _, err := cfg.Validate("p")
		test.That(t, err, test.ShouldNotBeNil)
	})

	t.Run("deps are arms plus configured grippers only", func(t *testing.T) {
		cfg := &SO101TeleopConfig{LeaderArm: "l", FollowerArm: "f"}
		req, _, err := cfg.Validate("p")
		test.That(t, err, test.ShouldBeNil)
		test.That(t, req, test.ShouldResemble, []string{"l", "f"})

		cfg2 := &SO101TeleopConfig{
			LeaderArm: "l", FollowerArm: "f",
			LeaderGripper: "lg", FollowerGripper: "fg",
		}
		req2, _, err := cfg2.Validate("p")
		test.That(t, err, test.ShouldBeNil)
		test.That(t, req2, test.ShouldResemble, []string{"l", "f", "lg", "fg"})
	})
}

func TestTeleopStartStopStatus(t *testing.T) {
	la := &fakeArm{name: arm.Named("l"), jp: []referenceframe.Input{0.1}}
	fa := &fakeArm{name: arm.Named("f")}
	tp := newTestTeleop(t, la, fa, nil, nil)
	tp.manageLeaderTorque = true

	resp, err := tp.DoCommand(context.Background(), map[string]interface{}{"command": "start"})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, resp["running"], test.ShouldBeTrue)

	// torque disabled on start
	la.mu.Lock()
	test.That(t, la.torqueLog, test.ShouldResemble, []bool{false})
	la.mu.Unlock()

	st, err := tp.DoCommand(context.Background(), map[string]interface{}{"command": "status"})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, st["running"], test.ShouldBeTrue)

	resp, err = tp.DoCommand(context.Background(), map[string]interface{}{"command": "stop"})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, resp["running"], test.ShouldBeFalse)

	// torque restored on stop (restored in runLoop's defer before wg.Wait returns)
	la.mu.Lock()
	test.That(t, la.torqueLog, test.ShouldResemble, []bool{false, true})
	la.mu.Unlock()
}

func TestTeleopTickErrorThreshold(t *testing.T) {
	la := &fakeArm{name: arm.Named("l"), jpErr: errors.New("boom")}
	fa := &fakeArm{name: arm.Named("f"), jp: []referenceframe.Input{0.5}}
	tp := newTestTeleop(t, la, fa, nil, nil)
	tp.maxConsecutiveErr = 3
	tp.running = true

	// first two failures: keep going, counter climbs
	test.That(t, tp.tick(context.Background()), test.ShouldBeFalse)
	test.That(t, tp.tick(context.Background()), test.ShouldBeFalse)
	test.That(t, tp.consecutiveErrors, test.ShouldEqual, 2)

	// third failure hits threshold -> signal stop
	test.That(t, tp.tick(context.Background()), test.ShouldBeTrue)
	test.That(t, tp.lastError, test.ShouldNotBeBlank)

	// a success resets the counter
	la.mu.Lock()
	la.jpErr = nil
	la.jp = []referenceframe.Input{0.5}
	la.mu.Unlock()
	tp.consecutiveErrors = 1
	test.That(t, tp.tick(context.Background()), test.ShouldBeFalse)
	test.That(t, tp.consecutiveErrors, test.ShouldEqual, 0)
	test.That(t, tp.cycles, test.ShouldEqual, uint64(1))
}

// stop() cancels the loop context mid-cycle; the cut-short cycle must not read as a failure.
func TestTeleopTickCancelledCycleIsNotAnError(t *testing.T) {
	la := &fakeArm{name: arm.Named("l"), jpErr: context.Canceled}
	fa := &fakeArm{name: arm.Named("f"), jp: []referenceframe.Input{0.5}}
	tp := newTestTeleop(t, la, fa, nil, nil)
	tp.running = true

	ctx, cancel := context.WithCancel(context.Background())
	cancel()
	test.That(t, tp.tick(ctx), test.ShouldBeTrue)
	test.That(t, tp.lastError, test.ShouldBeBlank)
	test.That(t, tp.consecutiveErrors, test.ShouldEqual, 0)
}

// A streamed setpoint has no speed cap and no ramp, so the mirror must not use one until
// the follower has actually caught up -- otherwise starting teleop with the arms in
// different poses snaps the follower across at full servo speed.
func TestTeleopMirrorsProfiledUntilTheFollowerCatchesUp(t *testing.T) {
	la := &fakeArm{name: arm.Named("l"), jp: []referenceframe.Input{1.0}}
	fa := &fakeArm{name: arm.Named("f"), jp: []referenceframe.Input{0.0}} // ~57 deg away
	tp := newTestTeleop(t, la, fa, nil, nil)

	test.That(t, tp.syncOnce(context.Background()), test.ShouldBeNil)
	test.That(t, fa.moveStreamed, test.ShouldEqual, false)
	test.That(t, tp.streaming, test.ShouldBeFalse)

	// Follower arrives within the gate.
	fa.mu.Lock()
	fa.jp = []referenceframe.Input{1.0}
	fa.mu.Unlock()

	test.That(t, tp.syncOnce(context.Background()), test.ShouldBeNil)
	test.That(t, fa.moveStreamed, test.ShouldEqual, true)
	test.That(t, tp.streaming, test.ShouldBeTrue)
}

// Once latched it stays latched: a running mirror legitimately runs a lag behind the leader,
// and dropping back to profiled moves mid-session would reintroduce the lag the streamed
// path exists to remove.
func TestTeleopStreamingLatches(t *testing.T) {
	la := &fakeArm{name: arm.Named("l"), jp: []referenceframe.Input{0.0}}
	fa := &fakeArm{name: arm.Named("f"), jp: []referenceframe.Input{0.0}}
	tp := newTestTeleop(t, la, fa, nil, nil)

	test.That(t, tp.syncOnce(context.Background()), test.ShouldBeNil)
	test.That(t, fa.moveStreamed, test.ShouldEqual, true)

	// The leader lunges far away; the mirror must keep streaming.
	la.mu.Lock()
	la.jp = []referenceframe.Input{2.0}
	la.mu.Unlock()

	test.That(t, tp.syncOnce(context.Background()), test.ShouldBeNil)
	test.That(t, fa.moveStreamed, test.ShouldEqual, true)
}

// start() must clear the latch, or a second session inherits the first one's catch-up.
func TestTeleopStartClearsTheStreamingLatch(t *testing.T) {
	la := &fakeArm{name: arm.Named("l"), jp: []referenceframe.Input{0.0}}
	fa := &fakeArm{name: arm.Named("f"), jp: []referenceframe.Input{0.0}}
	tp := newTestTeleop(t, la, fa, nil, nil)
	tp.streaming = true

	test.That(t, tp.start(context.Background()), test.ShouldBeNil)
	defer tp.stop()
	tp.mu.Lock()
	streaming := tp.streaming
	tp.mu.Unlock()
	test.That(t, streaming, test.ShouldBeFalse)
}

func TestTeleopCloseStopsLoop(t *testing.T) {
	la := &fakeArm{name: arm.Named("l"), jp: []referenceframe.Input{0.1}}
	fa := &fakeArm{name: arm.Named("f")}
	tp := newTestTeleop(t, la, fa, nil, nil)
	tp.manageLeaderTorque = true

	_, err := tp.DoCommand(context.Background(), map[string]interface{}{"command": "start"})
	test.That(t, err, test.ShouldBeNil)

	test.That(t, tp.Close(context.Background()), test.ShouldBeNil)

	tp.mu.Lock()
	test.That(t, tp.running, test.ShouldBeFalse)
	tp.mu.Unlock()
	// torque restored exactly once (false on start, true on close)
	la.mu.Lock()
	test.That(t, la.torqueLog, test.ShouldResemble, []bool{false, true})
	la.mu.Unlock()
}

func TestTeleopConstructorWiring(t *testing.T) {
	logger := logging.NewTestLogger(t)
	la := &fakeArm{name: arm.Named("l")}
	fa := &fakeArm{name: arm.Named("f")}
	deps := resource.Dependencies{
		la.name: la,
		fa.name: fa,
	}
	conf := resource.Config{
		Name:                "teleop",
		API:                 generic.API,
		Model:               SO101TeleopModel,
		ConvertedAttributes: &SO101TeleopConfig{LeaderArm: "l", FollowerArm: "f"},
	}

	svc, err := newSO101Teleop(context.Background(), deps, conf, logger)
	test.That(t, err, test.ShouldBeNil)
	tp := svc.(*so101Teleop)
	test.That(t, tp.rateHz, test.ShouldEqual, defaultTeleopRateHz)
	test.That(t, tp.manageLeaderTorque, test.ShouldBeTrue)
	test.That(t, tp.maxConsecutiveErr, test.ShouldEqual, defaultMaxConsecutiveErrors)
	test.That(t, tp.leaderGripper, test.ShouldBeNil)
	test.That(t, svc.Close(context.Background()), test.ShouldBeNil)
}

func TestTeleopStopReleasesTheLeaderGripperAfterRestoringTorque(t *testing.T) {
	la := &fakeArm{name: arm.Named("l"), jp: []referenceframe.Input{0.1}}
	fa := &fakeArm{name: arm.Named("f")}
	lg := &fakeGripper{name: gripper.Named("lg")}
	tp := newTestTeleop(t, la, fa, lg, nil)
	tp.manageLeaderTorque = true

	_, err := tp.DoCommand(context.Background(), map[string]interface{}{"command": "start"})
	test.That(t, err, test.ShouldBeNil)
	// Disabling the whole leader bus already frees the trigger: no gripper call on start.
	lg.mu.Lock()
	test.That(t, lg.torqueLog, test.ShouldBeEmpty)
	lg.mu.Unlock()

	_, err = tp.DoCommand(context.Background(), map[string]interface{}{"command": "stop"})
	test.That(t, err, test.ShouldBeNil)
	// The arm's whole-bus enable re-torqued servo 6; the gripper is released after it.
	la.mu.Lock()
	test.That(t, la.torqueLog, test.ShouldResemble, []bool{false, true})
	la.mu.Unlock()
	lg.mu.Lock()
	test.That(t, lg.torqueLog, test.ShouldResemble, []bool{false})
	lg.mu.Unlock()
}

func TestTeleopStopToleratesALeaderGripperWithoutSetTorque(t *testing.T) {
	la := &fakeArm{name: arm.Named("l"), jp: []referenceframe.Input{0.1}}
	fa := &fakeArm{name: arm.Named("f")}
	lg := &fakeGripper{name: gripper.Named("lg"), torqueErr: errors.New("unknown command: set_torque")}
	tp := newTestTeleop(t, la, fa, lg, nil)
	tp.manageLeaderTorque = true

	_, err := tp.DoCommand(context.Background(), map[string]interface{}{"command": "start"})
	test.That(t, err, test.ShouldBeNil)
	resp, err := tp.DoCommand(context.Background(), map[string]interface{}{"command": "stop"})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, resp["running"], test.ShouldBeFalse)
	la.mu.Lock()
	test.That(t, la.torqueLog, test.ShouldResemble, []bool{false, true})
	la.mu.Unlock()
}

func TestTeleopConstructorChecksGripperPercentOpen(t *testing.T) {
	build := func(lg, fg *fakeGripper) error {
		la := &fakeArm{name: arm.Named("l")}
		fa := &fakeArm{name: arm.Named("f")}
		deps := resource.Dependencies{la.name: la, fa.name: fa, lg.name: lg, fg.name: fg}
		conf := resource.Config{
			Name: "teleop", API: generic.API, Model: SO101TeleopModel,
			ConvertedAttributes: &SO101TeleopConfig{
				LeaderArm: "l", FollowerArm: "f", LeaderGripper: "lg", FollowerGripper: "fg",
			},
		}
		svc, err := newSO101Teleop(context.Background(), deps, conf, logging.NewTestLogger(t))
		if err == nil {
			test.That(t, svc.Close(context.Background()), test.ShouldBeNil)
		}
		return err
	}
	mk := func(n string) *fakeGripper { return &fakeGripper{name: gripper.Named(n)} }

	test.That(t, build(mk("lg"), mk("fg")), test.ShouldBeNil)

	fg := mk("fg")
	fg.noPercentOpen = true
	err := build(mk("lg"), fg)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, `follower_gripper "fg"`)
	test.That(t, err.Error(), test.ShouldContainSubstring, "SetPercentOpen")

	lg := mk("lg")
	lg.propsErr = errors.New("unimplemented")
	err = build(lg, mk("fg"))
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, `leader_gripper "lg"`)
}

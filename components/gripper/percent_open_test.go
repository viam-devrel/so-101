package gripper

import (
	"context"
	"errors"
	"math"
	"runtime"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"github.com/stretchr/testify/assert"
	"github.com/stretchr/testify/require"
	"go.uber.org/zap/zapcore"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"

	"so_arm/internal/geometry"
	"so_arm/internal/servocmd"
)

func newConfiguredTestGripper(
	t *testing.T, fa *fakeServoArm, gripperType string, logger logging.Logger,
) *so101Gripper {
	t.Helper()
	conf := resource.Config{
		Name:                "gripper",
		API:                 gripper.API,
		Model:               SO101GripperModel,
		ConvertedAttributes: &SO101GripperConfig{Arm: fa.name.Name, GripperType: gripperType},
	}
	g, err := newSO101Gripper(context.Background(), resource.Dependencies{fa.name: fa}, conf, logger)
	require.NoError(t, err)
	return g.(*so101Gripper)
}

// blockWaits makes every servo_wait_stop block until its ctx is cancelled or release is called.
func blockWaits(fa *fakeServoArm) (release func()) {
	ch := make(chan struct{})
	var once sync.Once
	fa.mu.Lock()
	fa.onWaitStop = func(ctx context.Context) error {
		select {
		case <-ctx.Done():
			return ctx.Err()
		case <-ch:
			return nil
		}
	}
	fa.mu.Unlock()
	return func() { once.Do(func() { close(ch) }) }
}

func (f *fakeServoArm) count(name string) int {
	n := 0
	for _, c := range f.issued() {
		if c == name {
			n++
		}
	}
	return n
}

func (f *fakeServoArm) lastMovePercent(t *testing.T) float64 {
	t.Helper()
	move := f.lastCommand(servocmd.CmdServoMove)
	require.NotNil(t, move, "no servo_move was sent")
	pct, ok := move["percent"].(float64)
	require.True(t, ok, "servo_move carried no percent: %v", move)
	return pct
}

func waitFor(t *testing.T, what string, cond func() bool) {
	t.Helper()
	deadline := time.Now().Add(2 * time.Second)
	for !cond() {
		if time.Now().After(deadline) {
			t.Fatalf("timed out waiting for %s", what)
		}
		time.Sleep(time.Millisecond)
	}
}

func recvWithin(t *testing.T, ch <-chan error, d time.Duration, what string) error {
	t.Helper()
	select {
	case err := <-ch:
		return err
	case <-time.After(d):
		t.Fatalf("%s did not return within %v", what, d)
		return nil
	}
}

func isMoving(t *testing.T, g gripper.Gripper) bool {
	t.Helper()
	moving, err := g.IsMoving(context.Background())
	require.NoError(t, err)
	return moving
}

func TestPropertiesReportPercentOpenSupport(t *testing.T) {
	g := newTestGripper(t, newFakeServoArm())
	props, err := g.Properties(context.Background(), nil)
	require.NoError(t, err)
	assert.True(t, props.PercentOpenSupported)
}

// 0.0 must land exactly where Grab drives and 1.0 exactly where Open drives, including after
// calibrate_positions moves those set points.
func TestSetPercentOpenMapsOntoTheOpenAndGrabSetPoints(t *testing.T) {
	ctx := context.Background()
	for _, tc := range []struct {
		name        string
		calibration map[string]any
	}{
		{name: "default set points"},
		{name: "calibrated set points", calibration: map[string]any{
			"command": "calibrate_positions", "open_position": 90.0, "closed_position": 5.0,
		}},
	} {
		t.Run(tc.name, func(t *testing.T) {
			fa := newFakeServoArm()
			g := newTestGripper(t, fa)
			if tc.calibration != nil {
				_, err := g.DoCommand(ctx, tc.calibration)
				require.NoError(t, err)
			}

			require.NoError(t, g.Open(ctx, nil))
			openTarget := fa.lastMovePercent(t)
			_, err := g.Grab(ctx, nil)
			require.NoError(t, err)
			closedTarget := fa.lastMovePercent(t)
			require.NotEqual(t, openTarget, closedTarget)

			require.NoError(t, g.SetPercentOpen(ctx, 0, nil))
			assert.Equal(t, closedTarget, fa.lastMovePercent(t))
			require.NoError(t, g.SetPercentOpen(ctx, 1, nil))
			assert.Equal(t, openTarget, fa.lastMovePercent(t))
			require.NoError(t, g.SetPercentOpen(ctx, 0.5, nil))
			assert.InDelta(t, (openTarget+closedTarget)/2, fa.lastMovePercent(t), 1e-9)

			assert.Equal(t, servocmd.CmdServoWaitStop, fa.issued()[len(fa.issued())-1],
				"SetPercentOpen must wait for the jaw like Open and Grab")
		})
	}
}

func TestPercentOpenReadsBackOnTheSameScale(t *testing.T) {
	ctx := context.Background()
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)

	for _, tc := range []struct{ servoPercent, want float64 }{
		{0, 0}, {47.5, 0.5}, {95, 1}, {100, 1},
	} {
		fa.mu.Lock()
		fa.percent = tc.servoPercent
		fa.mu.Unlock()
		got, err := g.PercentOpen(ctx, nil)
		require.NoError(t, err)
		assert.InDelta(t, tc.want, got, 1e-9, "servo at %.1f%%", tc.servoPercent)
	}

	for _, p := range []float64{0, 0.25, 0.5, 0.8, 1} {
		require.NoError(t, g.SetPercentOpen(ctx, p, nil))
		fa.mu.Lock()
		fa.percent = fa.commands[len(fa.commands)-2]["percent"].(float64)
		fa.mu.Unlock()
		got, err := g.PercentOpen(ctx, nil)
		require.NoError(t, err)
		assert.InDelta(t, p, got, 1e-9)
	}
}

func TestSetPercentOpenRejectsOutOfRange(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	for _, p := range []float64{math.NaN(), -0.01, 1.01, math.Inf(1), math.Inf(-1)} {
		assert.Error(t, g.SetPercentOpen(context.Background(), p, nil), "percentOpen %v", p)
	}
	assert.Empty(t, fa.issued(), "a rejected call must not touch the servo")
}

// The leader's trigger is moved by hand with torque off, so PercentOpen is the operator's
// opening. SetPercentOpen does what Open and Grab do on a leader: it writes the goal and
// leaves torque alone.
func TestLeaderGripperPercentOpen(t *testing.T) {
	ctx := context.Background()
	fa := newFakeServoArm()
	g := newConfiguredTestGripper(t, fa, geometry.LeaderGripper, logging.NewTestLogger(t))
	require.Equal(t, []string{servocmd.CmdServoTorque}, fa.issued(), "leader releases its trigger at build")

	fa.mu.Lock()
	fa.percent = 38
	fa.mu.Unlock()
	got, err := g.PercentOpen(ctx, nil)
	require.NoError(t, err)
	assert.InDelta(t, 0.4, got, 1e-9)

	require.NoError(t, g.SetPercentOpen(ctx, 0.5, nil))
	assert.InDelta(t, 47.5, fa.lastMovePercent(t), 1e-9)
	require.NoError(t, g.Open(ctx, nil))
	assert.Equal(t, 1, fa.count(servocmd.CmdServoTorque), "neither call may re-enable torque")
}

func TestSetPercentOpenIsCancelledByItsContext(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	blockWaits(fa)

	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	go func() { done <- g.SetPercentOpen(ctx, 1, nil) }()
	waitFor(t, "the settle wait", func() bool { return fa.count(servocmd.CmdServoWaitStop) == 1 })
	assert.True(t, isMoving(t, g))

	cancel()
	assert.ErrorIs(t, recvWithin(t, done, time.Second, "SetPercentOpen"), context.Canceled)
	assert.Zero(t, fa.count(servocmd.CmdServoStop), "only Stop halts the servo")
	assert.False(t, isMoving(t, g))
}

func TestStopCancelsAWaitingMove(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	blockWaits(fa)

	done := make(chan error, 1)
	go func() { done <- g.SetPercentOpen(context.Background(), 1, nil) }()
	waitFor(t, "the settle wait", func() bool { return fa.count(servocmd.CmdServoWaitStop) == 1 })

	require.NoError(t, g.Stop(context.Background(), nil))
	assert.ErrorIs(t, recvWithin(t, done, time.Second, "SetPercentOpen"), context.Canceled)
	assert.Equal(t, 1, fa.count(servocmd.CmdServoStop))
	assert.False(t, isMoving(t, g))
}

func TestIsMovingSpansAMotionCallAndClearsAfterIt(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	release := blockWaits(fa)

	done := make(chan error, 1)
	go func() { done <- g.SetPercentOpen(context.Background(), 0.3, nil) }()
	waitFor(t, "the settle wait", func() bool { return fa.count(servocmd.CmdServoWaitStop) == 1 })
	assert.True(t, isMoving(t, g))

	release()
	require.NoError(t, recvWithin(t, done, time.Second, "SetPercentOpen"))
	assert.False(t, isMoving(t, g))
}

// A new motion call cancels the one still waiting, rather than queueing behind it, and the
// superseded call neither stops the servo nor re-commands its own target on the way out.
func TestNewMotionCallSupersedesAWaitingOne(t *testing.T) {
	type call func(ctx context.Context, g *so101Gripper) error
	setPercentOpen := func(p float64) call {
		return func(ctx context.Context, g *so101Gripper) error { return g.SetPercentOpen(ctx, p, nil) }
	}
	doCommand := func(cmd map[string]any) call {
		return func(ctx context.Context, g *so101Gripper) error { _, err := g.DoCommand(ctx, cmd); return err }
	}
	for _, tc := range []struct {
		name    string
		first   call
		second  call
		wantPct float64
	}{
		{"SetPercentOpen over SetPercentOpen", setPercentOpen(1), setPercentOpen(0.2), 19},
		{"SetPercentOpen over Open", func(ctx context.Context, g *so101Gripper) error { return g.Open(ctx, nil) },
			setPercentOpen(0.2), 19},
		{"set_position over Grab", func(ctx context.Context, g *so101Gripper) error {
			_, err := g.Grab(ctx, nil)
			return err
		}, doCommand(map[string]any{"command": "set_position", "percentage": 40.0}), 40},
		{"set over SetPercentOpen", setPercentOpen(0.9),
			doCommand(map[string]any{"set": 60.0}), 60},
	} {
		t.Run(tc.name, func(t *testing.T) {
			fa := newFakeServoArm()
			g := newTestGripper(t, fa)
			release := blockWaits(fa)

			var sawStill atomic.Bool
			stopSampling := make(chan struct{})
			sampled := make(chan struct{})

			first := make(chan error, 1)
			go func() { first <- tc.first(context.Background(), g) }()
			waitFor(t, "the first wait", func() bool { return fa.count(servocmd.CmdServoWaitStop) == 1 })

			go func() {
				defer close(sampled)
				for {
					select {
					case <-stopSampling:
						return
					default:
						if moving, _ := g.IsMoving(context.Background()); !moving {
							sawStill.Store(true)
						}
					}
				}
			}()

			second := make(chan error, 1)
			go func() { second <- tc.second(context.Background(), g) }()
			assert.ErrorIs(t, recvWithin(t, first, time.Second, "the superseded call"), context.Canceled)
			waitFor(t, "the second wait", func() bool { return fa.count(servocmd.CmdServoWaitStop) == 2 })
			close(stopSampling)
			<-sampled

			release()
			require.NoError(t, recvWithin(t, second, time.Second, "the superseding call"))
			assert.Equal(t, tc.wantPct, fa.lastMovePercent(t))
			assert.Equal(t, 2, fa.count(servocmd.CmdServoMove), "the superseded call must not re-command")
			assert.Zero(t, fa.count(servocmd.CmdServoStop), "only Stop halts the servo")
			assert.False(t, sawStill.Load(), "IsMoving must stay true across the handover")
			assert.False(t, isMoving(t, g))
		})
	}
}

// A policy runner streams SetPercentOpen at a fixed rate, each call superseding the last.
func TestStreamedSetPercentOpenLatestWins(t *testing.T) {
	const n = 300
	logger, logs := logging.NewObservedTestLogger(t)
	fa := newFakeServoArm()
	g := newConfiguredTestGripper(t, fa, "", logger)
	release := blockWaits(fa)
	baseline := runtime.NumGoroutine()

	errs := make([]chan error, n)
	for i := range n {
		target := float64(i%100) / 100
		if i == n-1 {
			target = 0.37
		}
		errs[i] = make(chan error, 1)
		go func() { errs[i] <- g.SetPercentOpen(context.Background(), target, nil) }()
		waitFor(t, "the move to be sent", func() bool { return fa.count(servocmd.CmdServoMove) == i+1 })
	}
	for i := range n - 1 {
		assert.ErrorIs(t, recvWithin(t, errs[i], time.Second, "a superseded call"), context.Canceled)
	}
	assert.True(t, isMoving(t, g))

	release()
	require.NoError(t, recvWithin(t, errs[n-1], time.Second, "the last call"))
	assert.InDelta(t, 0.37*95, fa.lastMovePercent(t), 1e-9)
	assert.Equal(t, n, fa.count(servocmd.CmdServoMove), "exactly one target write per call")
	assert.Zero(t, fa.count(servocmd.CmdServoStop))
	assert.False(t, isMoving(t, g))
	assert.Zero(t, logs.FilterLevelExact(zapcore.InfoLevel).Len()+
		logs.FilterLevelExact(zapcore.WarnLevel).Len()+logs.FilterLevelExact(zapcore.ErrorLevel).Len(),
		"streaming must not log at info or above")
	waitFor(t, "superseded calls to exit", func() bool { return runtime.NumGoroutine() <= baseline })
}

func TestPositionDoCommandsWarnOncePerGripper(t *testing.T) {
	ctx := context.Background()
	logger, logs := logging.NewObservedTestLogger(t)
	g := newConfiguredTestGripper(t, newFakeServoArm(), "", logger)

	for _, cmd := range []map[string]any{
		{"command": "get_position"},
		{"command": "set_position", "percentage": 10.0},
		{"set": 20.0},
		{"get": true},
		{"command": "get_position"},
	} {
		_, err := g.DoCommand(ctx, cmd)
		require.NoError(t, err)
	}
	warnings := logs.FilterMessageSnippet("deprecated").All()
	require.Len(t, warnings, 1)
	assert.Equal(t, zapcore.WarnLevel, warnings[0].Level)
	assert.Contains(t, warnings[0].Message, `DoCommand "get_position"`)
	assert.Contains(t, warnings[0].Message, "will be removed")
	assert.Contains(t, warnings[0].Message, "SetPercentOpen")
	assert.Contains(t, warnings[0].Message, "GetPercentOpen")

	other, otherLogs := logging.NewObservedTestLogger(t)
	g2 := newConfiguredTestGripper(t, newFakeServoArm(), "", other)
	_, err := g2.DoCommand(ctx, map[string]any{"get": true})
	require.NoError(t, err)
	assert.Len(t, otherLogs.FilterMessageSnippet("will be removed").All(), 1, "the warning is per gripper")
}

// The deprecated write commands, given the native value SetPercentOpen(p) maps to, must
// produce the identical servo traffic: same goal write, same settle wait.
func TestDeprecatedSetCommandsMatchSetPercentOpen(t *testing.T) {
	ctx := context.Background()
	for _, p := range []float64{0, 0.5, 1} {
		ref := newFakeServoArm()
		require.NoError(t, newTestGripper(t, ref).SetPercentOpen(ctx, p, nil))
		native := ref.lastMovePercent(t)
		assert.InDelta(t, 95*p, native, 1e-9)

		for _, cmd := range []map[string]any{
			{"set": native},
			{"command": "set_position", "percentage": native},
			{"command": "set_position", "position_percentage": native},
		} {
			fa := newFakeServoArm()
			_, err := newTestGripper(t, fa).DoCommand(ctx, cmd)
			require.NoError(t, err)
			assert.Equal(t, ref.issued(), fa.issued(), "p=%v %v", p, cmd)
			assert.Equal(t, ref.lastCommand(servocmd.CmdServoMove), fa.lastCommand(servocmd.CmdServoMove), "p=%v %v", p, cmd)
			assert.Equal(t, ref.lastCommand(servocmd.CmdServoWaitStop), fa.lastCommand(servocmd.CmdServoWaitStop), "p=%v %v", p, cmd)
		}
	}
}

// Native values past the Open set point keep their existing meaning rather than being folded
// into the percent-open span.
func TestDeprecatedSetCommandsKeepTheirNativeRange(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	res, err := g.DoCommand(context.Background(), map[string]any{"set": 100.0, "wait": false})
	require.NoError(t, err)
	assert.Equal(t, 100.0, res["position"])
	assert.Equal(t, 100.0, fa.lastMovePercent(t))
	assert.Equal(t, []string{servocmd.CmdServoMove}, fa.issued(), "wait: false still skips the settle wait")
}

func TestDeprecatedGetCommandsAgreeWithPercentOpen(t *testing.T) {
	ctx := context.Background()
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)

	require.NoError(t, g.SetPercentOpen(ctx, 0.6, nil))
	fa.mu.Lock()
	fa.percent = fa.commands[len(fa.commands)-2]["percent"].(float64)
	fa.mu.Unlock()

	p, err := g.PercentOpen(ctx, nil)
	require.NoError(t, err)
	assert.InDelta(t, 0.6, p, 1e-9)

	res, err := g.DoCommand(ctx, map[string]any{"command": "get_position"})
	require.NoError(t, err)
	assert.InDelta(t, p*95, res["position_percentage"], 1e-9)
	res, err = g.DoCommand(ctx, map[string]any{"get": true})
	require.NoError(t, err)
	assert.InDelta(t, p*95, res["position"], 1e-9)
}

// holdFirstWait makes the first servo_wait_stop ignore cancellation until released, as a slow
// bus exchange or a gRPC hop to a remote arm would, so later calls pile up waiting for the slot.
// Every later wait returns at once.
func holdFirstWait(fa *fakeServoArm) (release func()) {
	ch := make(chan struct{})
	var n atomic.Int32
	fa.mu.Lock()
	fa.onWaitStop = func(ctx context.Context) error {
		if n.Add(1) == 1 {
			<-ch
			return ctx.Err()
		}
		return nil
	}
	fa.mu.Unlock()
	var once sync.Once
	return func() { once.Do(func() { close(ch) }) }
}

func (f *fakeServoArm) movePercents() []float64 {
	f.mu.Lock()
	defer f.mu.Unlock()
	var out []float64
	for _, c := range f.commands {
		if c["command"] == servocmd.CmdServoMove {
			out = append(out, c["percent"].(float64))
		}
	}
	return out
}

// opMgr.New does not order competing waiters, so without the sequence guard the older of two
// calls waiting for the slot could win it last and overwrite the newer target.
func TestOlderWaitingCallNeverOverwritesANewerOne(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	release := holdFirstWait(fa)

	a := make(chan error, 1)
	go func() { a <- g.SetPercentOpen(context.Background(), 1, nil) }()
	waitFor(t, "A to hold the slot", func() bool { return fa.count(servocmd.CmdServoWaitStop) == 1 })

	b := make(chan error, 1)
	go func() { b <- g.SetPercentOpen(context.Background(), 0.2, nil) }()
	waitFor(t, "B to enter", func() bool { return g.motionSeq.Load() == 2 })
	c := make(chan error, 1)
	go func() { c <- g.SetPercentOpen(context.Background(), 0.6, nil) }()
	waitFor(t, "C to enter", func() bool { return g.motionSeq.Load() == 3 })
	time.Sleep(10 * time.Millisecond)
	assert.Equal(t, []float64{95}, fa.movePercents(), "B and C must still be waiting for the slot")

	release()
	assert.ErrorIs(t, recvWithin(t, a, time.Second, "A"), context.Canceled)
	assert.ErrorIs(t, recvWithin(t, b, time.Second, "B"), context.Canceled)
	cErr := recvWithin(t, c, time.Second, "C")
	if cErr != nil {
		t.Log("C was interrupted after writing its goal by the stale B")
		assert.ErrorIs(t, cErr, context.Canceled)
	}
	assert.NotContains(t, fa.movePercents(), 19.0, "B must write nothing")
	assert.InDelta(t, 57.0, fa.lastMovePercent(t), 1e-9)
	assert.False(t, isMoving(t, g))
}

func TestConcurrentBurstEndsOnTheLastEnteredCall(t *testing.T) {
	const n = 50
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	release := holdFirstWait(fa)

	first := make(chan error, 1)
	go func() { first <- g.SetPercentOpen(context.Background(), 1, nil) }()
	waitFor(t, "the first call to hold the slot", func() bool { return fa.count(servocmd.CmdServoWaitStop) == 1 })

	var wg sync.WaitGroup
	for i := range n {
		target := float64(i) / 100
		wg.Add(1)
		go func() {
			defer wg.Done()
			_ = g.SetPercentOpen(context.Background(), target, nil)
		}()
		waitFor(t, "the call to enter", func() bool { return g.motionSeq.Load() == uint64(i+2) })
	}
	release()
	wg.Wait()
	<-first
	assert.InDelta(t, float64(n-1)/100*95, fa.lastMovePercent(t), 1e-9)
	assert.False(t, isMoving(t, g))
}

func TestStopMakesWaitingCallsStale(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	release := holdFirstWait(fa)

	a := make(chan error, 1)
	go func() { a <- g.SetPercentOpen(context.Background(), 1, nil) }()
	waitFor(t, "A to hold the slot", func() bool { return fa.count(servocmd.CmdServoWaitStop) == 1 })
	b := make(chan error, 1)
	go func() { b <- g.SetPercentOpen(context.Background(), 0.2, nil) }()
	waitFor(t, "B to enter", func() bool { return g.motionSeq.Load() == 2 })

	stopped := make(chan error, 1)
	go func() { stopped <- g.Stop(context.Background(), nil) }()
	waitFor(t, "Stop to enter", func() bool { return g.motionSeq.Load() == 3 })
	release()
	require.NoError(t, recvWithin(t, stopped, time.Second, "Stop"))
	assert.ErrorIs(t, recvWithin(t, b, time.Second, "B"), context.Canceled)
	assert.ErrorIs(t, recvWithin(t, a, time.Second, "A"), context.Canceled)
	assert.Equal(t, []float64{95}, fa.movePercents(), "nothing may be written after Stop")
	assert.False(t, isMoving(t, g))
}

func TestDeprecatedCommandResponsesCarryTheNotice(t *testing.T) {
	ctx := context.Background()
	fa := newFakeServoArm()
	fa.percent = 42.5
	g := newTestGripper(t, fa)

	for _, tc := range []struct {
		key  string
		cmd  map[string]any
		want []string
	}{
		{"get", map[string]any{"get": true}, []string{"position"}},
		{"set", map[string]any{"set": 30.0, "wait": false}, []string{"position"}},
		{"get_position", map[string]any{"command": "get_position"},
			[]string{"position_radians", "position_percentage", "open_position", "closed_position"}},
		{"set_position", map[string]any{"command": "set_position", "percentage": 30.0}, []string{"success"}},
		{"set_position", map[string]any{"command": "set_position", "percentage": 30.0, "wait": false}, []string{"success"}},
		{"set_position", map[string]any{"command": "set_position", "servo_position": 2100.0}, []string{"success"}},
	} {
		for call := range 2 {
			res, err := g.DoCommand(ctx, tc.cmd)
			require.NoError(t, err)
			notice, ok := res["deprecated"].(string)
			require.True(t, ok, "%v call %d: %v", tc.cmd, call, res)
			assert.Contains(t, notice, `DoCommand "`+tc.key+`"`)
			assert.Contains(t, notice, "will be removed in a future release")
			delete(res, "deprecated")
			assert.ElementsMatch(t, tc.want, keysOf(res), "%v: existing keys unchanged", tc.cmd)
		}
	}

	res, err := g.DoCommand(ctx, map[string]any{"command": "calibrate_positions", "open_position": 90.0})
	require.NoError(t, err)
	assert.NotContains(t, res, "deprecated")

	fa.mu.Lock()
	fa.doErr = errors.New("bus down")
	fa.mu.Unlock()
	res, err = g.DoCommand(ctx, map[string]any{"command": "set_position", "percentage": 30.0})
	require.Error(t, err)
	assert.NotContains(t, res, "deprecated", "not on error returns")
}

func keysOf(m map[string]any) []string {
	out := make([]string, 0, len(m))
	for k := range m {
		out = append(out, k)
	}
	return out
}

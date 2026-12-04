package simulated

import (
	"context"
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
)

func newSimGripperWithLogger(t *testing.T, gripperType string, logger logging.Logger) *simulatedSO101Gripper {
	t.Helper()
	conf := resource.Config{
		Name:                "testGripper",
		API:                 gripper.API,
		Model:               SO101SimulatedGripperModel,
		ConvertedAttributes: &SO101SimulatedGripperConfig{GripperType: gripperType},
	}
	g, err := newSimulatedSO101Gripper(context.Background(), nil, conf, logger)
	require.NoError(t, err)
	t.Cleanup(func() { require.NoError(t, g.Close(context.Background())) })
	return g.(*simulatedSO101Gripper)
}

func (g *simulatedSO101Gripper) target() float64 {
	g.mu.Lock()
	defer g.mu.Unlock()
	return g.targetPct
}

func simWaitFor(t *testing.T, what string, cond func() bool) {
	t.Helper()
	deadline := time.Now().Add(3 * time.Second)
	for !cond() {
		if time.Now().After(deadline) {
			t.Fatalf("timed out waiting for %s", what)
		}
		time.Sleep(time.Millisecond)
	}
}

func simRecv(t *testing.T, ch <-chan error, what string) error {
	t.Helper()
	select {
	case err := <-ch:
		return err
	case <-time.After(time.Second):
		t.Fatalf("%s did not return within 1s", what)
		return nil
	}
}

func simMoving(t *testing.T, g *simulatedSO101Gripper) bool {
	t.Helper()
	moving, err := g.IsMoving(context.Background())
	require.NoError(t, err)
	return moving
}

func simPercentOpen(t *testing.T, g *simulatedSO101Gripper) float64 {
	t.Helper()
	p, err := g.PercentOpen(context.Background(), nil)
	require.NoError(t, err)
	return p
}

func TestSimulatedGripperPercentOpenMapping(t *testing.T) {
	ctx := context.Background()
	g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))

	props, err := g.Properties(ctx, nil)
	require.NoError(t, err)
	assert.True(t, props.PercentOpenSupported)

	require.NoError(t, g.Open(ctx, nil))
	openTarget := g.target()
	_, err = g.Grab(ctx, nil)
	require.NoError(t, err)
	closedTarget := g.target()

	require.NoError(t, g.SetPercentOpen(ctx, 1, nil))
	assert.Equal(t, openTarget, g.target())
	assert.Equal(t, 1.0, simPercentOpen(t, g))
	require.NoError(t, g.SetPercentOpen(ctx, 0, nil))
	assert.Equal(t, closedTarget, g.target())
	assert.Equal(t, 0.0, simPercentOpen(t, g))
	require.NoError(t, g.SetPercentOpen(ctx, 0.5, nil))
	assert.Equal(t, (openTarget+closedTarget)/2, g.target())
	assert.InDelta(t, 0.5, simPercentOpen(t, g), 1e-9)

	for _, p := range []float64{math.NaN(), -0.01, 1.01} {
		assert.Error(t, g.SetPercentOpen(ctx, p, nil), "percentOpen %v", p)
	}
	assert.InDelta(t, 0.5, simPercentOpen(t, g), 1e-9, "a rejected call must not move the jaw")
}

func TestSimulatedLeaderGripperPercentOpen(t *testing.T) {
	g := newSimGripperWithLogger(t, geometry.LeaderGripper, logging.NewTestLogger(t))
	require.NoError(t, g.SetPercentOpen(context.Background(), 0.25, nil))
	assert.InDelta(t, 0.25, simPercentOpen(t, g), 1e-9)
}

// A cancelled call leaves the jaw travelling to its target (only Stop halts it), so IsMoving
// stays true until the jaw arrives.
func TestSimulatedSetPercentOpenIsCancelledByItsContext(t *testing.T) {
	g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	go func() { done <- g.SetPercentOpen(ctx, 1, nil) }()
	simWaitFor(t, "the move to start", func() bool { return g.target() == 100 })
	assert.True(t, simMoving(t, g))

	cancel()
	assert.ErrorIs(t, simRecv(t, done, "SetPercentOpen"), context.Canceled)
	simWaitFor(t, "the jaw to settle", func() bool { return !simMoving(t, g) })
	assert.Equal(t, 1.0, simPercentOpen(t, g))
}

func TestSimulatedStopCancelsAMove(t *testing.T) {
	g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))
	done := make(chan error, 1)
	go func() { done <- g.SetPercentOpen(context.Background(), 1, nil) }()
	simWaitFor(t, "the jaw to move", func() bool { return simPercentOpen(t, g) > 0 })

	require.NoError(t, g.Stop(context.Background(), nil))
	assert.ErrorIs(t, simRecv(t, done, "SetPercentOpen"), context.Canceled)
	assert.False(t, simMoving(t, g))
	assert.Less(t, simPercentOpen(t, g), 1.0)
}

func (g *simulatedSO101Gripper) setTravel(pctPerSec float64) {
	g.mu.Lock()
	defer g.mu.Unlock()
	g.travelPctPerSec = pctPerSec
}

func TestSimulatedNewMotionCallSupersedesARunningOne(t *testing.T) {
	g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))
	g.setTravel(1)
	first := make(chan error, 1)
	go func() { first <- g.SetPercentOpen(context.Background(), 1, nil) }()
	simWaitFor(t, "the first move", func() bool { return g.target() == 100 })

	var sawStill atomic.Bool
	stopSampling := make(chan struct{})
	sampled := make(chan struct{})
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
	go func() { second <- g.SetPercentOpen(context.Background(), 0.2, nil) }()
	assert.ErrorIs(t, simRecv(t, first, "the superseded call"), context.Canceled)
	simWaitFor(t, "the second target", func() bool { return g.target() == 20 })
	close(stopSampling)
	<-sampled
	g.setTravel(gripperTravelPctPerSec)
	require.NoError(t, simRecv(t, second, "the superseding call"))

	assert.False(t, sawStill.Load(), "IsMoving must stay true across the handover")
	assert.InDelta(t, 0.2, simPercentOpen(t, g), 1e-9)
	assert.False(t, simMoving(t, g))
}

func TestSimulatedStreamedSetPercentOpenLatestWins(t *testing.T) {
	const n = 300
	logger, logs := logging.NewObservedTestLogger(t)
	g := newSimGripperWithLogger(t, "", logger)
	baseline := runtime.NumGoroutine()

	// Slow the jaw so no superseded target can be reached before the next call arrives.
	g.setTravel(1)
	errs := make([]chan error, n)
	for i := range n {
		target := 0.5 + 0.4*float64(i%2)
		if i == n-1 {
			g.setTravel(gripperTravelPctPerSec)
			target = 0.37
		}
		errs[i] = make(chan error, 1)
		go func() { errs[i] <- g.SetPercentOpen(context.Background(), target, nil) }()
		simWaitFor(t, "the target to be set", func() bool { return g.target() == target*100 })
	}
	for i := range n - 1 {
		assert.ErrorIs(t, simRecv(t, errs[i], "a superseded call"), context.Canceled)
	}
	require.NoError(t, simRecv(t, errs[n-1], "the last call"))
	assert.InDelta(t, 0.37, simPercentOpen(t, g), 1e-9)
	assert.False(t, simMoving(t, g))
	assert.Zero(t, logs.FilterLevelExact(zapcore.InfoLevel).Len()+
		logs.FilterLevelExact(zapcore.WarnLevel).Len()+logs.FilterLevelExact(zapcore.ErrorLevel).Len(),
		"streaming must not log at info or above")
	simWaitFor(t, "superseded calls to exit", func() bool { return runtime.NumGoroutine() <= baseline })
}

func TestSimulatedPositionDoCommandsWarnOnce(t *testing.T) {
	logger, logs := logging.NewObservedTestLogger(t)
	g := newSimGripperWithLogger(t, "", logger)
	for _, cmd := range []map[string]any{
		{"command": "get_position"},
		{"command": "set_position", "percentage": 10.0},
		{"command": "get_position"},
	} {
		_, err := g.DoCommand(context.Background(), cmd)
		require.NoError(t, err)
	}
	warnings := logs.FilterMessageSnippet("deprecated").All()
	require.Len(t, warnings, 1)
	assert.Equal(t, zapcore.WarnLevel, warnings[0].Level)
	assert.Contains(t, warnings[0].Message, `DoCommand "get_position"`)
	assert.Contains(t, warnings[0].Message, "will be removed")
}

func TestSimulatedSetPositionMatchesSetPercentOpen(t *testing.T) {
	ctx := context.Background()
	for _, p := range []float64{0, 0.5, 1} {
		ref := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))
		require.NoError(t, ref.SetPercentOpen(ctx, p, nil))

		g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))
		res, err := g.DoCommand(ctx, map[string]any{"command": "set_position", "percentage": ref.target()})
		require.NoError(t, err)
		assert.Equal(t, ref.target(), g.target(), "p=%v", p)
		assert.Equal(t, ref.target(), res["target_percentage"])
		simWaitFor(t, "the jaw to settle", func() bool { return !simMoving(t, g) })

		res, err = g.DoCommand(ctx, map[string]any{"command": "get_position"})
		require.NoError(t, err)
		assert.InDelta(t, simPercentOpen(t, g)*100, res["position_percentage"], 1e-9)
		assert.InDelta(t, p, simPercentOpen(t, g), 1e-9)
	}
}

// Holding g.mu keeps call A, which already holds the slot, from setting its target or exiting,
// so later calls pile up waiting for the slot. opMgr.New does not order those waiters.
func TestSimulatedOlderWaitingCallNeverOverwritesANewerOne(t *testing.T) {
	g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))

	g.mu.Lock()
	a := make(chan error, 1)
	go func() { a <- g.SetPercentOpen(context.Background(), 1, nil) }()
	simWaitFor(t, "A to enter", func() bool { return g.motionSeq.Load() == 1 })
	time.Sleep(10 * time.Millisecond)
	b := make(chan error, 1)
	go func() { b <- g.SetPercentOpen(context.Background(), 0.3, nil) }()
	simWaitFor(t, "B to enter", func() bool { return g.motionSeq.Load() == 2 })
	c := make(chan error, 1)
	go func() { c <- g.SetPercentOpen(context.Background(), 0.6, nil) }()
	simWaitFor(t, "C to enter", func() bool { return g.motionSeq.Load() == 3 })
	time.Sleep(10 * time.Millisecond)
	g.mu.Unlock()

	assert.ErrorIs(t, simRecv(t, a, "A"), context.Canceled)
	assert.ErrorIs(t, simRecv(t, b, "B"), context.Canceled)
	if cErr := simRecv(t, c, "C"); cErr != nil {
		t.Log("C was interrupted after setting its target by the stale B")
		assert.ErrorIs(t, cErr, context.Canceled)
	}
	simWaitFor(t, "the jaw to settle", func() bool { return !simMoving(t, g) })
	assert.Equal(t, 60.0, g.target())
	assert.InDelta(t, 0.6, simPercentOpen(t, g), 1e-9)
}

func TestSimulatedConcurrentBurstEndsOnTheLastEnteredCall(t *testing.T) {
	const n = 50
	g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))

	g.mu.Lock()
	first := make(chan error, 1)
	go func() { first <- g.SetPercentOpen(context.Background(), 1, nil) }()
	simWaitFor(t, "the first call to enter", func() bool { return g.motionSeq.Load() == 1 })
	time.Sleep(10 * time.Millisecond)

	var wg sync.WaitGroup
	for i := range n {
		target := float64(i) / 100
		wg.Add(1)
		go func() {
			defer wg.Done()
			_ = g.SetPercentOpen(context.Background(), target, nil)
		}()
		simWaitFor(t, "the call to enter", func() bool { return g.motionSeq.Load() == uint64(i+2) })
	}
	g.mu.Unlock()
	wg.Wait()
	<-first
	simWaitFor(t, "the jaw to settle", func() bool { return !simMoving(t, g) })
	assert.Equal(t, float64(n-1), g.target())
}

func TestSimulatedDeprecatedCommandResponsesCarryTheNotice(t *testing.T) {
	g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))
	for _, tc := range []struct {
		key  string
		cmd  map[string]any
		want []string
	}{
		{"set_position", map[string]any{"command": "set_position", "percentage": 30.0}, []string{"target_percentage"}},
		{"get_position", map[string]any{"command": "get_position"}, []string{"position_percentage", "target_percentage"}},
	} {
		for call := range 2 {
			res, err := g.DoCommand(context.Background(), tc.cmd)
			require.NoError(t, err)
			notice, ok := res["deprecated"].(string)
			require.True(t, ok, "%v call %d: %v", tc.cmd, call, res)
			assert.Contains(t, notice, `DoCommand "`+tc.key+`"`)
			assert.Contains(t, notice, "will be removed in a future release")
			delete(res, "deprecated")
			got := make([]string, 0, len(res))
			for k := range res {
				got = append(got, k)
			}
			assert.ElementsMatch(t, tc.want, got)
		}
	}
	_, err := g.DoCommand(context.Background(), map[string]any{"command": "bogus"})
	require.Error(t, err)
}

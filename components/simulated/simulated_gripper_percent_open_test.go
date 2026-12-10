package simulated

import (
	"context"
	"maps"
	"math"
	"slices"
	"testing"
	"time"

	"github.com/stretchr/testify/assert"
	"github.com/stretchr/testify/require"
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
	_, target := g.position()
	return target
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

// startSimMove starts SetPercentOpen(p) in the background and waits until its target is set.
// The jaw travels the full range in 0.5s, so a move across most of it is still running.
func startSimMove(ctx context.Context, t *testing.T, g *simulatedSO101Gripper, p float64) <-chan error {
	t.Helper()
	done := make(chan error, 1)
	go func() { done <- g.SetPercentOpen(ctx, p, nil) }()
	require.Eventually(t, func() bool { return g.target() == p*100 }, 3*time.Second, time.Millisecond, "the move to start")
	return done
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

// Cancelling the caller's ctx ends the call but leaves the jaw travelling to its target; Stop
// ends the call and halts the jaw where it is. IsMoving is true during the move.
func TestSimulatedCancelOrStopEndsAMove(t *testing.T) {
	for _, viaStop := range []bool{false, true} {
		g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))
		ctx, cancel := context.WithCancel(context.Background())
		done := startSimMove(ctx, t, g, 1)
		assert.True(t, simMoving(t, g))
		if viaStop {
			require.NoError(t, g.Stop(context.Background(), nil))
		} else {
			cancel()
		}
		assert.ErrorIs(t, simRecv(t, done, "SetPercentOpen"), context.Canceled, "viaStop=%v", viaStop)
		require.Eventually(t, func() bool { return !simMoving(t, g) }, 3*time.Second, time.Millisecond, "the jaw to settle")
		if viaStop {
			assert.Less(t, simPercentOpen(t, g), 1.0)
		} else {
			assert.Equal(t, 1.0, simPercentOpen(t, g))
		}
		cancel()
	}
}

func TestSimulatedNewSetPercentOpenSupersedesARunningOne(t *testing.T) {
	g := newSimGripperWithLogger(t, "", logging.NewTestLogger(t))
	first := startSimMove(context.Background(), t, g, 1)
	second := startSimMove(context.Background(), t, g, 0.2)
	assert.ErrorIs(t, simRecv(t, first, "the superseded call"), context.Canceled)
	require.NoError(t, simRecv(t, second, "the superseding call"))
	assert.InDelta(t, 0.2, simPercentOpen(t, g), 1e-9)
	assert.False(t, simMoving(t, g))
}

func TestSimulatedDeprecatedPositionCommands(t *testing.T) {
	logger, logs := logging.NewObservedTestLogger(t)
	g := newSimGripperWithLogger(t, "", logger)
	for _, tc := range []struct {
		cmd  map[string]any
		want []string
	}{
		{map[string]any{"command": "get_position"}, []string{"position_percentage", "target_percentage"}},
		{map[string]any{"command": "set_position", "percentage": 50.0}, []string{"target_percentage"}},
	} {
		res, err := g.DoCommand(context.Background(), tc.cmd)
		require.NoError(t, err)
		assert.Contains(t, res["deprecated"], "will be removed in a future release", "%v", tc.cmd)
		delete(res, "deprecated")
		assert.ElementsMatch(t, tc.want, slices.Collect(maps.Keys(res)))
	}
	// set_position moves through the SetPercentOpen path, in native percent.
	require.Eventually(t, func() bool { return !simMoving(t, g) }, 3*time.Second, time.Millisecond, "the jaw to settle")
	assert.InDelta(t, 0.5, simPercentOpen(t, g), 1e-9)
	res, err := g.DoCommand(context.Background(), map[string]any{"command": "get_position"})
	require.NoError(t, err)
	assert.InDelta(t, 50.0, res["position_percentage"], 1e-9)
	warnings := logs.FilterMessageSnippet("deprecated").All()
	require.Len(t, warnings, 1, "one warning per gripper")
	assert.Contains(t, warnings[0].Message, `DoCommand "get_position"`)
}

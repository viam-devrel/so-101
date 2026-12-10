package gripper

import (
	"context"
	"errors"
	"maps"
	"math"
	"slices"
	"sync"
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

func newConfiguredTestGripper(t *testing.T, fa *fakeServoArm, gripperType string, logger logging.Logger) *so101Gripper {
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
	return len(slices.DeleteFunc(f.issued(), func(c string) bool { return c != name }))
}

func (f *fakeServoArm) lastMovePercent(t *testing.T) float64 {
	t.Helper()
	pct, ok := f.lastCommand(servocmd.CmdServoMove)["percent"].(float64)
	require.True(t, ok, "no servo_move with a percent was sent")
	return pct
}

func (f *fakeServoArm) setPercent(p float64) {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.percent = p
}

func recv(t *testing.T, ch <-chan error, what string) error {
	t.Helper()
	select {
	case err := <-ch:
		return err
	case <-time.After(time.Second):
		t.Fatalf("%s did not return within 1s", what)
		return nil
	}
}

func isMoving(t *testing.T, g gripper.Gripper) bool {
	t.Helper()
	moving, err := g.IsMoving(context.Background())
	require.NoError(t, err)
	return moving
}

// startBlockedMove starts SetPercentOpen(p) in the background and waits until it is blocked in
// the settle wait.
func startBlockedMove(ctx context.Context, t *testing.T, g *so101Gripper, fa *fakeServoArm, p float64) <-chan error {
	t.Helper()
	waits := fa.count(servocmd.CmdServoWaitStop)
	done := make(chan error, 1)
	go func() { done <- g.SetPercentOpen(ctx, p, nil) }()
	require.Eventually(t, func() bool { return fa.count(servocmd.CmdServoWaitStop) == waits+1 }, 2*time.Second, time.Millisecond, "the settle wait")
	return done
}

// 0.0 must land exactly where Grab drives and 1.0 exactly where Open drives, including after
// calibrate_positions moves those set points.
func TestSetPercentOpenMapsOntoTheOpenAndGrabSetPoints(t *testing.T) {
	ctx := context.Background()
	for _, calibration := range []map[string]any{
		nil,
		{"command": "calibrate_positions", "open_position": 90.0, "closed_position": 5.0},
	} {
		fa := newFakeServoArm()
		g := newTestGripper(t, fa)
		if calibration != nil {
			_, err := g.DoCommand(ctx, calibration)
			require.NoError(t, err)
		}
		props, err := g.Properties(ctx, nil)
		require.NoError(t, err)
		assert.True(t, props.PercentOpenSupported)

		require.NoError(t, g.Open(ctx, nil))
		openTarget := fa.lastMovePercent(t)
		_, err = g.Grab(ctx, nil)
		require.NoError(t, err)
		closedTarget := fa.lastMovePercent(t)

		require.NoError(t, g.SetPercentOpen(ctx, 0, nil))
		assert.Equal(t, closedTarget, fa.lastMovePercent(t))
		require.NoError(t, g.SetPercentOpen(ctx, 1, nil))
		assert.Equal(t, openTarget, fa.lastMovePercent(t))
		require.NoError(t, g.SetPercentOpen(ctx, 0.5, nil))
		assert.InDelta(t, (openTarget+closedTarget)/2, fa.lastMovePercent(t), 1e-9)
		assert.Equal(t, servocmd.CmdServoWaitStop, fa.issued()[len(fa.issued())-1],
			"SetPercentOpen must wait for the jaw like Open and Grab")
	}
}

func TestPercentOpenReadsBackClamped(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	// Default set points: Grab drives to 0%, Open to 95%.
	for _, tc := range []struct{ servoPercent, want float64 }{{0, 0}, {47.5, 0.5}, {95, 1}, {100, 1}} {
		fa.setPercent(tc.servoPercent)
		got, err := g.PercentOpen(context.Background(), nil)
		require.NoError(t, err)
		assert.InDelta(t, tc.want, got, 1e-9, "servo at %.1f%%", tc.servoPercent)
	}
}

func TestSetPercentOpenRejectsOutOfRange(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	for _, p := range []float64{math.NaN(), -0.01, 1.01, math.Inf(1)} {
		assert.Error(t, g.SetPercentOpen(context.Background(), p, nil), "percentOpen %v", p)
	}
	assert.Empty(t, fa.issued(), "a rejected call must not touch the servo")
}

// The leader's trigger is moved by hand with torque off, so PercentOpen is the operator's
// opening, and SetPercentOpen must not re-enable torque.
func TestLeaderGripperPercentOpen(t *testing.T) {
	ctx := context.Background()
	fa := newFakeServoArm()
	g := newConfiguredTestGripper(t, fa, geometry.LeaderGripper, logging.NewTestLogger(t))
	require.Equal(t, []string{servocmd.CmdServoTorque}, fa.issued(), "leader releases its trigger at build")

	fa.setPercent(38)
	got, err := g.PercentOpen(ctx, nil)
	require.NoError(t, err)
	assert.InDelta(t, 0.4, got, 1e-9)

	require.NoError(t, g.SetPercentOpen(ctx, 0.5, nil))
	assert.InDelta(t, 47.5, fa.lastMovePercent(t), 1e-9)
	assert.Equal(t, 1, fa.count(servocmd.CmdServoTorque), "SetPercentOpen must not re-enable torque")
}

// Cancelling the caller's ctx or calling Stop ends a move blocked in its settle wait; only Stop
// halts the servo. IsMoving is true during the move and false after it.
func TestCancelOrStopEndsAWaitingMove(t *testing.T) {
	for _, viaStop := range []bool{false, true} {
		fa := newFakeServoArm()
		g := newTestGripper(t, fa)
		blockWaits(fa)

		ctx, cancel := context.WithCancel(context.Background())
		done := startBlockedMove(ctx, t, g, fa, 1)
		assert.True(t, isMoving(t, g))
		if viaStop {
			require.NoError(t, g.Stop(context.Background(), nil))
		} else {
			cancel()
		}
		assert.ErrorIs(t, recv(t, done, "SetPercentOpen"), context.Canceled, "viaStop=%v", viaStop)
		assert.Equal(t, map[bool]int{false: 0, true: 1}[viaStop], fa.count(servocmd.CmdServoStop))
		assert.False(t, isMoving(t, g))
		cancel()
	}
}

// A newer SetPercentOpen cancels the one still waiting; the superseded call neither stops the
// servo nor re-commands its own target on the way out.
func TestNewSetPercentOpenSupersedesAWaitingOne(t *testing.T) {
	fa := newFakeServoArm()
	g := newTestGripper(t, fa)
	release := blockWaits(fa)

	first := startBlockedMove(context.Background(), t, g, fa, 1)
	second := startBlockedMove(context.Background(), t, g, fa, 0.2)
	assert.ErrorIs(t, recv(t, first, "the superseded call"), context.Canceled)
	release()
	require.NoError(t, recv(t, second, "the superseding call"))
	assert.Equal(t, 19.0, fa.lastMovePercent(t))
	assert.Equal(t, 2, fa.count(servocmd.CmdServoMove), "the superseded call must not re-command")
	assert.Zero(t, fa.count(servocmd.CmdServoStop), "only Stop halts the servo")
	assert.False(t, isMoving(t, g))
}

// The deprecated write commands, given the native value SetPercentOpen(p) maps to, produce
// the same servo traffic; native values past the Open set point keep their meaning.
func TestDeprecatedSetCommandsRouteThroughSetPercentOpen(t *testing.T) {
	ctx := context.Background()
	ref := newFakeServoArm()
	require.NoError(t, newTestGripper(t, ref).SetPercentOpen(ctx, 0.5, nil))
	for _, cmd := range []map[string]any{
		{"set": 47.5},
		{"command": "set_position", "percentage": 47.5},
		{"command": "set_position", "position_percentage": 47.5},
	} {
		fa := newFakeServoArm()
		_, err := newTestGripper(t, fa).DoCommand(ctx, cmd)
		require.NoError(t, err)
		assert.Equal(t, ref.commands, fa.commands, "%v", cmd)
	}

	fa := newFakeServoArm()
	_, err := newTestGripper(t, fa).DoCommand(ctx, map[string]any{"set": 100.0, "wait": false})
	require.NoError(t, err)
	assert.Equal(t, 100.0, fa.lastMovePercent(t))
	assert.Equal(t, []string{servocmd.CmdServoMove}, fa.issued(), "wait: false still skips the settle wait")
}

func TestDeprecatedPositionCommandsWarnOnceAndCarryTheNotice(t *testing.T) {
	ctx := context.Background()
	logger, logs := logging.NewObservedTestLogger(t)
	fa := newFakeServoArm()
	g := newConfiguredTestGripper(t, fa, "", logger)

	for _, tc := range []struct {
		cmd  map[string]any
		want []string
	}{
		{map[string]any{"command": "get_position"},
			[]string{"position_radians", "position_percentage", "open_position", "closed_position"}},
		{map[string]any{"get": true}, []string{"position"}},
		{map[string]any{"set": 30.0, "wait": false}, []string{"position"}},
		{map[string]any{"command": "set_position", "percentage": 30.0}, []string{"success"}},
		{map[string]any{"command": "set_position", "servo_position": 2100.0}, []string{"success"}},
	} {
		res, err := g.DoCommand(ctx, tc.cmd)
		require.NoError(t, err)
		assert.Contains(t, res["deprecated"], "will be removed in a future release", "%v", tc.cmd)
		delete(res, "deprecated")
		assert.ElementsMatch(t, tc.want, slices.Collect(maps.Keys(res)), "%v: existing keys unchanged", tc.cmd)
	}
	warnings := logs.FilterMessageSnippet("deprecated").All()
	require.Len(t, warnings, 1, "one warning per gripper")
	assert.Equal(t, zapcore.WarnLevel, warnings[0].Level)
	assert.Contains(t, warnings[0].Message, `DoCommand "get_position"`)

	fa.mu.Lock()
	fa.doErr = errors.New("bus down")
	fa.mu.Unlock()
	res, err := g.DoCommand(ctx, map[string]any{"command": "set_position", "percentage": 30.0})
	require.Error(t, err)
	assert.NotContains(t, res, "deprecated", "not on error returns")
}

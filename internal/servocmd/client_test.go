package servocmd

import (
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"testing"

	"github.com/stretchr/testify/assert"
	"github.com/stretchr/testify/require"

	"so_arm/internal/testfake"
)

// clientOver wires a Client to the real dispatcher. wire=true round-trips both the command and
// the response through JSON, so every number arrives as float64 -- the shape a remote arm's
// DoCommand delivers over gRPC.
func clientOver(ops ServoOps, wire bool) Client {
	return Client{Do: func(ctx context.Context, cmd map[string]any) (map[string]any, error) {
		if wire {
			cmd = jsonRoundTrip(cmd)
		}
		res, err := HandleServoCommand(ctx, cmd, ops, armServos)
		if err != nil || !wire {
			return res, err
		}
		return jsonRoundTrip(res), nil
	}}
}

func jsonRoundTrip(m map[string]any) map[string]any {
	b, err := json.Marshal(m)
	if err != nil {
		panic(err)
	}
	var out map[string]any
	if err := json.Unmarshal(b, &out); err != nil {
		panic(err)
	}
	return out
}

func TestClientRoundTripsEveryOp(t *testing.T) {
	for _, wire := range []bool{false, true} {
		t.Run(fmt.Sprintf("wire=%v", wire), func(t *testing.T) {
			ctx := context.Background()
			ops := &testfake.FakeServoOps{Percent: 42.5, Raw: 1900, Moving: true}
			c := clientOver(ops, wire)

			require.NoError(t, c.MoveServoPercent(ctx, 6, 95, 300))
			assert.Equal(t, 6, ops.MovedID)
			assert.Equal(t, 95.0, ops.MovedPercent)
			assert.Equal(t, 300, ops.MovedSpeed)

			require.NoError(t, c.MoveServoRaw(ctx, 6, 1834))
			assert.Equal(t, 1834, ops.MovedRaw)

			pct, raw, _, err := c.ServoPositionPercent(ctx, 6)
			require.NoError(t, err)
			assert.Equal(t, 42.5, pct)
			assert.Equal(t, 1900, raw)

			require.NoError(t, c.StopServo(ctx, 6))
			assert.Equal(t, 6, ops.StoppedID)

			require.NoError(t, c.WaitForServosToStop(ctx, []int{6}, 2000))
			assert.Equal(t, []int{6}, ops.WaitedIDs)
			assert.Equal(t, 2000, ops.WaitedMs)

			moving, _, err := c.AnyServoMoving(ctx, []int{6})
			require.NoError(t, err)
			assert.True(t, moving)

			require.NoError(t, c.SetServoTorque(ctx, 6, false))
			enabled, set := ops.Torque[6]
			assert.True(t, set)
			assert.False(t, enabled)
		})
	}
}

func TestClientSendsSpeedOnlyWhenSet(t *testing.T) {
	var sent map[string]any
	c := Client{Do: func(_ context.Context, cmd map[string]any) (map[string]any, error) {
		sent = cmd
		return map[string]any{}, nil
	}}
	require.NoError(t, c.MoveServoPercent(context.Background(), 6, 50, 0))
	assert.NotContains(t, sent, "speed")
	require.NoError(t, c.MoveServoPercent(context.Background(), 6, 50, 300))
	assert.Equal(t, 300, sent["speed"])
}

// The protocol addresses one servo per command.
func TestClientRejectsMultiServoCalls(t *testing.T) {
	c := clientOver(&testfake.FakeServoOps{}, false)
	require.Error(t, c.WaitForServosToStop(context.Background(), []int{5, 6}, 100))
	_, _, err := c.AnyServoMoving(context.Background(), nil)
	require.Error(t, err)
}

func TestClientPassesArmErrorsThrough(t *testing.T) {
	boom := errors.New("bus gone")
	c := Client{Do: func(context.Context, map[string]any) (map[string]any, error) { return nil, boom }}
	assert.ErrorIs(t, c.StopServo(context.Background(), 6), boom)
}

// An arm whose servo_moving reply lacks the key (an older module) must surface as an error so
// the gripper's fallback can take over.
func TestClientAnyServoMovingErrorsOnMissingKey(t *testing.T) {
	c := Client{Do: func(context.Context, map[string]any) (map[string]any, error) {
		return map[string]any{}, nil
	}}
	_, _, err := c.AnyServoMoving(context.Background(), []int{6})
	require.Error(t, err)
}

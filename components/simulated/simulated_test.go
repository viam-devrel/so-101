package simulated

import (
	"context"
	"math"
	"testing"
	"time"

	"github.com/stretchr/testify/assert"
	"github.com/stretchr/testify/require"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"

	"so_arm/internal/geometry"
	"so_arm/internal/servo"
	"so_arm/internal/testfake"
)

// newTestSimArm constructs a simulated SO-101 with the simulated clock disabled, so tests
// drive time deterministically via updateForTime. speedRadPerSec sets the joint speed in
// radians per second (1.0 makes interpolation arithmetic exact).
func newTestSimArm(t *testing.T, speedRadPerSec float64) *simulatedSO101 {
	t.Helper()
	simulateTime := false
	conf := resource.Config{
		Name:  "testSimArm",
		API:   arm.API,
		Model: SO101SimulatedModel,
		ConvertedAttributes: &SO101SimulatedArmConfig{
			SpeedDegsPerSec: speedRadPerSec * 180.0 / math.Pi,
			SimulateTime:    &simulateTime,
		},
	}
	// deps is nil: the joint-level simulation needs no motion service.
	a, err := newSimulatedSO101(context.Background(), nil, conf, logging.NewTestLogger(t))
	require.NoError(t, err)
	return a.(*simulatedSO101)
}

func waitForMoving(t *testing.T, a arm.Arm) {
	t.Helper()
	deadline := time.Now().Add(2 * time.Second)
	for time.Now().Before(deadline) {
		moving, err := a.IsMoving(context.Background())
		require.NoError(t, err)
		if moving {
			return
		}
		time.Sleep(time.Millisecond)
	}
	t.Fatal("arm never started moving")
}

func TestSimulatedConfigValidate(t *testing.T) {
	t.Run("default config declares the builtin motion dependency", func(t *testing.T) {
		deps, optional, err := (&SO101SimulatedArmConfig{}).Validate("")
		require.NoError(t, err)
		assert.Nil(t, optional)
		assert.Equal(t, []string{"rdk:service:motion/builtin"}, deps)
	})

	t.Run("custom motion service name is declared as a dependency", func(t *testing.T) {
		deps, _, err := (&SO101SimulatedArmConfig{Motion: "myMotion"}).Validate("")
		require.NoError(t, err)
		assert.Equal(t, []string{"rdk:service:motion/myMotion"}, deps)
	})

	t.Run("negative speed is rejected", func(t *testing.T) {
		_, _, err := (&SO101SimulatedArmConfig{SpeedDegsPerSec: -1}).Validate("")
		require.Error(t, err)
	})
}

func TestSimulatedConfigValidateMeshRatios(t *testing.T) {
	bad := &SO101SimulatedArmConfig{UseURDF: true, MeshDecimationRatios: []float64{1.5}}
	_, _, err := bad.Validate("")
	require.Error(t, err)
	require.Contains(t, err.Error(), "mesh_decimation_ratios")

	ok := &SO101SimulatedArmConfig{UseURDF: true, MeshDecimationRatios: []float64{0.1, 0.2}}
	_, _, err = ok.Validate("")
	require.NoError(t, err)
}

// TestSimulatedConfigValidateToleranceRanges pins that Validate rejects out-of-range
// orientation_tolerance_deg/position_tolerance_mm by delegating to
// planning.ValidateGoalCloudTolerances -- see internal/planning's own tests for the
// exhaustive range/NaN cases; this only pins the wiring.
func TestSimulatedConfigValidateToleranceRanges(t *testing.T) {
	c := &SO101SimulatedArmConfig{OrientationToleranceDeg: 181}
	_, _, err := c.Validate("")
	assert.Error(t, err)

	c = &SO101SimulatedArmConfig{PositionToleranceMM: -1}
	_, _, err = c.Validate("")
	assert.Error(t, err)

	// Negative control: without this, the two assertions above would pass even if Validate
	// errored unconditionally, i.e. they could not tell "tolerances validated" from
	// "Validate always fails".
	t.Run("valid bounds accepted", func(t *testing.T) {
		c := &SO101SimulatedArmConfig{OrientationToleranceDeg: 30, PositionToleranceMM: 5}
		_, _, err := c.Validate("")
		assert.NoError(t, err)
	})
}

func TestSimulatedUseURDF(t *testing.T) {
	t.Setenv("VIAM_MODULE_ROOT", testfake.RepoRoot())
	simulateTime := false
	conf := resource.Config{
		Name: "urdfSimArm", API: arm.API, Model: SO101SimulatedModel,
		ConvertedAttributes: &SO101SimulatedArmConfig{UseURDF: true, SimulateTime: &simulateTime},
	}
	a, err := newSimulatedSO101(context.Background(), nil, conf, logging.NewTestLogger(t))
	require.NoError(t, err)
	defer func() { require.NoError(t, a.Close(context.Background())) }()
	m, err := a.Kinematics(context.Background())
	require.NoError(t, err)
	require.Equal(t, 5, len(m.DoF()))
}

func TestSimulatedKinematics(t *testing.T) {
	sim := newTestSimArm(t, 1.0)
	defer func() { require.NoError(t, sim.Close(context.Background())) }()

	model, err := sim.Kinematics(context.Background())
	require.NoError(t, err)
	// The SO-101 arm has 5 revolute joints.
	assert.Len(t, model.DoF(), 5)

	inputs, err := sim.CurrentInputs(context.Background())
	require.NoError(t, err)
	assert.Equal(t, []referenceframe.Input{0, 0, 0, 0, 0}, inputs)
}

func TestSimulatedMoveToJointPositions(t *testing.T) {
	ctx := context.Background()
	sim := newTestSimArm(t, 1.0) // 1 radian/second
	defer func() { require.NoError(t, sim.Close(ctx)) }()

	// Joint 1 must travel 1.0 rad (the farthest), so the move takes 1 second. Joint 0
	// travels half as far, so it moves at half speed.
	target := []referenceframe.Input{0.5, -1.0, 0, 0, 0}

	moveErr := make(chan error, 1)
	go func() { moveErr <- sim.MoveToJointPositions(ctx, target, nil) }()
	waitForMoving(t, sim)

	// Time has not advanced yet; the arm has not moved.
	inputs, err := sim.JointPositions(ctx, nil)
	require.NoError(t, err)
	assert.Equal(t, []referenceframe.Input{0, 0, 0, 0, 0}, inputs)

	// Advance the simulated clock half a second: the move should be half complete.
	base := time.Time{}
	sim.updateForTime(base.Add(500 * time.Millisecond))
	inputs, err = sim.JointPositions(ctx, nil)
	require.NoError(t, err)
	assert.InDeltaSlice(t, []float64{0.25, -0.5, 0, 0, 0}, inputs, 1e-9)

	moving, err := sim.IsMoving(ctx)
	require.NoError(t, err)
	assert.True(t, moving)
	select {
	case <-moveErr:
		t.Fatal("MoveToJointPositions returned before the move completed")
	default:
	}

	// Advance to one second: the move should be complete and the call should return.
	sim.updateForTime(base.Add(time.Second))
	inputs, err = sim.JointPositions(ctx, nil)
	require.NoError(t, err)
	assert.InDeltaSlice(t, []float64{0.5, -1.0, 0, 0, 0}, inputs, 1e-9)

	select {
	case err := <-moveErr:
		require.NoError(t, err)
	case <-time.After(time.Second):
		t.Fatal("MoveToJointPositions did not return after the move completed")
	}

	moving, err = sim.IsMoving(ctx)
	require.NoError(t, err)
	assert.False(t, moving)
}

func TestSimulatedMoveRejectsWrongJointCount(t *testing.T) {
	ctx := context.Background()
	sim := newTestSimArm(t, 1.0)
	defer func() { require.NoError(t, sim.Close(ctx)) }()

	err := sim.MoveToJointPositions(ctx, []referenceframe.Input{0, 0, 0}, nil)
	require.Error(t, err)
}

func TestSimulatedStop(t *testing.T) {
	ctx := context.Background()
	sim := newTestSimArm(t, 1.0)
	defer func() { require.NoError(t, sim.Close(ctx)) }()

	moveErr := make(chan error, 1)
	go func() {
		moveErr <- sim.MoveToJointPositions(ctx, []referenceframe.Input{0.5, -1.0, 0, 0, 0}, nil)
	}()
	waitForMoving(t, sim)

	require.NoError(t, sim.Stop(ctx, nil))

	select {
	case err := <-moveErr:
		require.Error(t, err)
		assert.Contains(t, err.Error(), "stopped before reaching target")
	case <-time.After(time.Second):
		t.Fatal("MoveToJointPositions did not return after Stop")
	}
}

func TestSimulatedEndPosition(t *testing.T) {
	ctx := context.Background()
	sim := newTestSimArm(t, 1.0)
	defer func() { require.NoError(t, sim.Close(ctx)) }()

	pose, err := sim.EndPosition(ctx, nil)
	require.NoError(t, err)
	require.NotNil(t, pose)

	// Moving a joint should change the end-effector pose.
	sim.updateForTime(time.Time{})
	sim.mu.Lock()
	sim.currInputs = []float64{1.0, 0, 0, 0, 0}
	sim.mu.Unlock()

	moved, err := sim.EndPosition(ctx, nil)
	require.NoError(t, err)
	assert.False(t, pose.Point().X == moved.Point().X &&
		pose.Point().Y == moved.Point().Y &&
		pose.Point().Z == moved.Point().Z,
		"end position should change after a joint moves")
}

func TestSimulatedGet3DModels(t *testing.T) {
	ctx := context.Background()
	sim := newTestSimArm(t, 1.0)
	defer func() { require.NoError(t, sim.Close(ctx)) }()

	models, err := sim.Get3DModels(ctx, nil)
	require.NoError(t, err)
	// One mesh per geometry-bearing link in so101.json.
	require.Len(t, models, 5)
	for _, part := range []string{"base", "shoulder", "upper_arm", "lower_arm", "wrist"} {
		mesh, ok := models[part]
		require.True(t, ok, "missing mesh for %q", part)
		assert.Equal(t, "model/gltf-binary", mesh.ContentType)
		assert.NotEmpty(t, mesh.Mesh, "mesh bytes for %q should not be empty", part)
	}
}

func TestSimulatedTimeSimulation(t *testing.T) {
	ctx := context.Background()
	// With simulate_time left at its default (true), the background goroutine advances
	// the arm on its own, so MoveToJointPositions completes without manual updateForTime.
	conf := resource.Config{
		Name:  "testSimArm",
		API:   arm.API,
		Model: SO101SimulatedModel,
		ConvertedAttributes: &SO101SimulatedArmConfig{
			SpeedDegsPerSec: 2000, // fast, so the move finishes quickly
		},
	}
	a, err := newSimulatedSO101(ctx, nil, conf, logging.NewTestLogger(t))
	require.NoError(t, err)
	defer func() { require.NoError(t, a.Close(ctx)) }()

	target := []referenceframe.Input{0.3, -0.3, 0.2, 0, 0}
	require.NoError(t, a.MoveToJointPositions(ctx, target, nil))

	inputs, err := a.JointPositions(ctx, nil)
	require.NoError(t, err)
	assert.InDeltaSlice(t, []float64{0.3, -0.3, 0.2, 0, 0}, inputs, 1e-6)

	moving, err := a.IsMoving(ctx)
	require.NoError(t, err)
	assert.False(t, moving)
}

// TestSimulatedEEFrameMarker checks the visualize_ee_frame attribute gates the
// colored end-effector coordinate-frame mesh in Get3DModels.
func TestSimulatedEEFrameMarker(t *testing.T) {
	ctx := context.Background()

	// visualize_ee_frame defaults off: Get3DModels returns only the 5 link meshes.
	off := newTestSimArm(t, 1.0)
	defer func() { require.NoError(t, off.Close(ctx)) }()
	models, err := off.Get3DModels(ctx, nil)
	require.NoError(t, err)
	assert.Len(t, models, 5)
	assert.NotContains(t, models, "tool")

	// visualize_ee_frame on: the colored EE-frame marker is added at the "tool" frame.
	simulateTime := false
	onConf := resource.Config{
		Name:  "eeSimArm",
		API:   arm.API,
		Model: SO101SimulatedModel,
		ConvertedAttributes: &SO101SimulatedArmConfig{
			SimulateTime:     &simulateTime,
			VisualizeEEFrame: true,
		},
	}
	onArm, err := newSimulatedSO101(ctx, nil, onConf, logging.NewTestLogger(t))
	require.NoError(t, err)
	defer func() { require.NoError(t, onArm.Close(ctx)) }()

	models, err = onArm.Get3DModels(ctx, nil)
	require.NoError(t, err)
	assert.Len(t, models, 6)
	tool, ok := models["tool"]
	require.True(t, ok, `expected an EE-frame mesh keyed "tool"`)
	assert.Equal(t, "model/gltf-binary", tool.ContentType)
	assert.NotEmpty(t, tool.Mesh)

	// The "tool" link gains a geometry so the viewer draws it (and mounts the mesh):
	// 5 so101.json link geometries + the tool placeholder.
	offGeoms, err := off.Geometries(ctx, nil)
	require.NoError(t, err)
	assert.Len(t, offGeoms, 5)

	onGeoms, err := onArm.Geometries(ctx, nil)
	require.NoError(t, err)
	assert.Len(t, onGeoms, 6)
}

// The stream re-targets the interpolator per point without waiting; the call returns only
// once the arm has converged on the LAST point.
func TestSimulatedStreamedFollowsPointsAndAcksPerBatch(t *testing.T) {
	ctx := context.Background()
	sim := newTestSimArm(t, 1.0) // 1 rad/s
	defer func() { require.NoError(t, sim.Close(ctx)) }()

	epoch := time.Date(2026, 9, 4, 12, 0, 0, 0, time.UTC)
	var deadlines []time.Time // written by the call goroutine; read only after it returns
	sim.clock = servo.Clock{
		Now:        func() time.Time { return epoch },
		SleepUntil: func(ctx context.Context, d time.Time) error { deadlines = append(deadlines, d); return ctx.Err() },
	}
	p := func(at time.Duration, q float64) arm.TrajectoryPoint {
		return arm.TrajectoryPoint{Time: at, Positions: []referenceframe.Input{q, 0, 0, 0, 0}}
	}

	in := make(chan []arm.TrajectoryPoint)
	out := make(chan arm.Response)
	moveErr := make(chan error, 1)
	go func() { moveErr <- sim.MoveThroughJointPositionsStreamed(ctx, in, out, nil) }()

	in <- []arm.TrajectoryPoint{p(0, 0.1), p(10*time.Millisecond, 0.2)}
	<-out
	in <- []arm.TrajectoryPoint{} // no ack
	in <- []arm.TrajectoryPoint{p(20*time.Millisecond, 0.5)}
	<-out
	close(in)

	// Nothing moves until the simulated clock is pumped, and the call is still waiting.
	inputs, err := sim.JointPositions(ctx, nil)
	require.NoError(t, err)
	assert.Equal(t, []referenceframe.Input{0, 0, 0, 0, 0}, inputs)
	select {
	case <-moveErr:
		t.Fatal("returned before the arm arrived")
	default:
	}

	base := time.Time{}
	sim.updateForTime(base.Add(250 * time.Millisecond))
	inputs, err = sim.JointPositions(ctx, nil)
	require.NoError(t, err)
	assert.InDeltaSlice(t, []float64{0.25, 0, 0, 0, 0}, inputs, 1e-9, "heading for the last point")

	sim.updateForTime(base.Add(500 * time.Millisecond))
	select {
	case err := <-moveErr:
		require.NoError(t, err)
	case <-time.After(time.Second):
		t.Fatal("did not return after converging on the last point")
	}
	inputs, err = sim.JointPositions(ctx, nil)
	require.NoError(t, err)
	assert.InDeltaSlice(t, []float64{0.5, 0, 0, 0, 0}, inputs, 1e-9)
	assert.Equal(t, []time.Time{epoch, epoch.Add(10 * time.Millisecond), epoch.Add(20 * time.Millisecond)}, deadlines)
}

func TestSimulatedStreamedRejectsNonZeroFirstTime(t *testing.T) {
	ctx := context.Background()
	sim := newTestSimArm(t, 1.0)
	defer func() { require.NoError(t, sim.Close(ctx)) }()

	in := make(chan []arm.TrajectoryPoint)
	out := make(chan arm.Response)
	moveErr := make(chan error, 1)
	go func() { moveErr <- sim.MoveThroughJointPositionsStreamed(ctx, in, out, nil) }()

	in <- []arm.TrajectoryPoint{{Time: 10 * time.Millisecond, Positions: []referenceframe.Input{0.1, 0, 0, 0, 0}}}
	select {
	case err := <-moveErr:
		require.Error(t, err)
	case <-time.After(time.Second):
		t.Fatal("did not reject the first point")
	}
	moving, err := sim.IsMoving(ctx)
	require.NoError(t, err)
	assert.False(t, moving, "nothing was targeted")
}

// Stop must end a stream between points, not be erased by the next re-target.
func TestSimulatedStreamedStopEndsTheStream(t *testing.T) {
	ctx := context.Background()
	sim := newTestSimArm(t, 1.0)
	defer func() { require.NoError(t, sim.Close(ctx)) }()
	sim.clock = servo.Clock{
		Now:        func() time.Time { return time.Time{} },
		SleepUntil: func(ctx context.Context, _ time.Time) error { return ctx.Err() },
	}
	p := func(at time.Duration, q float64) arm.TrajectoryPoint {
		return arm.TrajectoryPoint{Time: at, Positions: []referenceframe.Input{q, 0, 0, 0, 0}}
	}

	in := make(chan []arm.TrajectoryPoint)
	out := make(chan arm.Response)
	moveErr := make(chan error, 1)
	go func() { moveErr <- sim.MoveThroughJointPositionsStreamed(ctx, in, out, nil) }()

	in <- []arm.TrajectoryPoint{p(0, 0.1)}
	<-out
	require.NoError(t, sim.Stop(ctx, nil))
	in <- []arm.TrajectoryPoint{p(10*time.Millisecond, 0.2)} // must not be applied

	select {
	case err := <-moveErr:
		require.ErrorContains(t, err, "stopped")
	case <-time.After(time.Second):
		t.Fatal("stream outlived Stop")
	}
	// The stopped target is the FIRST point, untouched by the second.
	sim.mu.Lock()
	target := append([]float64(nil), sim.operation.targetInputs...)
	sim.mu.Unlock()
	assert.InDelta(t, 0.1, target[0], 1e-9)
}

func TestSimulatedArmWithMountedGripperEndsAtTCP(t *testing.T) {
	t.Setenv("VIAM_MODULE_ROOT", testfake.RepoRoot())
	conf := resource.Config{
		Name: "robot", API: arm.API, Model: SO101SimulatedModel,
		ConvertedAttributes: &SO101SimulatedArmConfig{
			MountedGripper: &geometry.MountedGripper{Type: geometry.FollowerGripper, MeshDetail: geometry.LowDetail},
		},
	}
	a, err := newSimulatedSO101(context.Background(), nil, conf, logging.NewTestLogger(t))
	require.NoError(t, err)
	defer a.Close(context.Background())

	bare, err := geometry.ArmModelJSON("robot")
	require.NoError(t, err)
	tool, err := bare.Transform(make([]referenceframe.Input, 5))
	require.NoError(t, err)

	got, err := a.EndPosition(context.Background(), nil)
	require.NoError(t, err)
	assert.True(t, spatialmath.PoseAlmostEqualEps(spatialmath.Compose(tool, geometry.GripperTCPPose), got, 1e-6))
}

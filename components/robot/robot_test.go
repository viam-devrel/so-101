package robot

import (
	"context"
	"errors"
	"testing"

	"github.com/stretchr/testify/assert"
	"github.com/stretchr/testify/require"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/testutils/inject"
	"go.viam.com/rdk/utils"

	"so_arm/internal/geometry"
)

func newTestSimRobot(t *testing.T, cfg *SimulatedRobotConfig) resource.Resource {
	t.Helper()
	conf := resource.Config{Name: "so101", API: arm.API, Model: SimulatedRobotModel, ConvertedAttributes: cfg}
	res, err := newSimulatedRobot(context.Background(), nil, conf, logging.NewTestLogger(t))
	require.NoError(t, err)
	t.Cleanup(func() { assert.NoError(t, res.Close(context.Background())) })
	return res
}

func TestSimulatedRobotServesArmAndGripperUnderOneName(t *testing.T) {
	res := newTestSimRobot(t, &SimulatedRobotConfig{})
	a, err := resource.AsType[arm.Arm](res)
	require.NoError(t, err)
	g, err := resource.AsType[gripper.Gripper](res)
	require.NoError(t, err)
	assert.Equal(t, a.Name(), g.Name())
	assert.ElementsMatch(t, []resource.API{arm.API, gripper.API}, resource.APIsOf(res))
}

func TestSimulatedRobotArmEndsAtGripperTCP(t *testing.T) {
	res := newTestSimRobot(t, &SimulatedRobotConfig{})
	a, err := resource.AsType[arm.Arm](res)
	require.NoError(t, err)

	bare, err := geometry.ArmModelJSON("x")
	require.NoError(t, err)
	tool, err := bare.Transform(make([]referenceframe.Input, 5))
	require.NoError(t, err)
	got, err := a.EndPosition(context.Background(), nil)
	require.NoError(t, err)
	assert.True(t, spatialmath.PoseAlmostEqualEps(spatialmath.Compose(tool, geometry.GripperTCPPose), got, 1e-6))
}

// The arm model already carries the gripper meshes; the gripper sub must not draw a second jaw.
func TestSimulatedRobotGripperServesNoGeometry(t *testing.T) {
	res := newTestSimRobot(t, &SimulatedRobotConfig{})
	g, err := resource.AsType[gripper.Gripper](res)
	require.NoError(t, err)
	geoms, err := g.Geometries(context.Background(), nil)
	require.NoError(t, err)
	assert.Empty(t, geoms)
	require.NoError(t, g.Open(context.Background(), nil), "gripper still drives")
}

func TestRobotConfigFlattensArmAttributes(t *testing.T) {
	cfg, err := resource.TransformAttributeMap[*RobotConfig](utils.AttributeMap{
		"port": "/dev/ttyACM0", "speed_degs_per_sec": 40.0, "gripper_type": "leader",
	})
	require.NoError(t, err)
	assert.Equal(t, "/dev/ttyACM0", cfg.Port)
	assert.EqualValues(t, 40, cfg.SpeedDegsPerSec)
	assert.Equal(t, "leader", cfg.GripperType)

	_, _, err = (&RobotConfig{}).Validate("")
	require.Error(t, err, "arm validation still runs: port is required")

	cfg.GripperType = "claw"
	_, _, err = cfg.Validate("")
	require.ErrorContains(t, err, "gripper_type")
}

func TestSimulatedRobotConfigRejectsBadMeshDetail(t *testing.T) {
	_, _, err := (&SimulatedRobotConfig{GripperConfig: GripperConfig{MeshDetail: "ultra"}}).Validate("")
	require.ErrorContains(t, err, "mesh_detail")
}

func TestSimulatedRobotResolvesBothAPIsWhenConfiguredAsGripper(t *testing.T) {
	conf := resource.Config{Name: "so101", API: gripper.API, Model: SimulatedRobotModel, ConvertedAttributes: &SimulatedRobotConfig{}}
	res, err := newSimulatedRobot(context.Background(), nil, conf, logging.NewTestLogger(t))
	require.NoError(t, err)
	t.Cleanup(func() { assert.NoError(t, res.Close(context.Background())) })
	_, err = resource.AsType[arm.Arm](res)
	require.NoError(t, err)
	_, err = resource.AsType[gripper.Gripper](res)
	require.NoError(t, err)
}

func TestComposeClosesArmOnceWhenGripperFails(t *testing.T) {
	closes := 0
	a := inject.NewArm("a")
	a.CloseFunc = func(context.Context) error { closes++; return nil }
	res, err := compose(context.Background(), a, nil, errors.New("boom"))
	require.Error(t, err)
	assert.Contains(t, err.Error(), "boom")
	assert.Nil(t, res)
	assert.Equal(t, 1, closes)
}

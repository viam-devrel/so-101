package geometry

import (
	"fmt"
	"testing"

	"github.com/stretchr/testify/assert"
	"github.com/stretchr/testify/require"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"

	"so_arm/internal/testfake"
)

func armToolPose(t *testing.T, m referenceframe.Model) spatialmath.Pose {
	t.Helper()
	p, err := m.Transform(make([]referenceframe.Input, len(m.DoF())))
	require.NoError(t, err)
	return p
}

// The merged model's frame is the gripper TCP: the arm's tool pose composed with the gripper's TCP
// offset (zero for the jawless leader), for both kinematic sources.
func TestWithGripperEndsAtGripperTCP(t *testing.T) {
	t.Setenv("VIAM_MODULE_ROOT", testfake.RepoRoot())
	for _, useURDF := range []bool{false, true} {
		for _, gt := range []string{FollowerGripper, LeaderGripper} {
			arm, err := ArmModel(useURDF, nil, false, "robot")
			require.NoError(t, err)
			merged, err := WithGripper(arm, MountedGripper{Type: gt, MeshDetail: LowDetail}, "robot")
			require.NoError(t, err)

			require.Len(t, merged.DoF(), len(arm.DoF()), "the gripper adds no DoF")
			tcp := GripperTCPPose
			if gt == LeaderGripper {
				tcp = spatialmath.NewZeroPose()
			}
			want := spatialmath.Compose(armToolPose(t, arm), tcp)
			assert.True(t, spatialmath.PoseAlmostEqualEps(want, armToolPose(t, merged), 1e-6),
				"urdf=%v %s: got %v want %v", useURDF, gt, armToolPose(t, merged), want)
		}
	}
}

// viam-server rebuilds the model from OriginalFile bytes; the gripper links must survive that.
func TestWithGripperSurvivesSerialization(t *testing.T) {
	t.Setenv("VIAM_MODULE_ROOT", testfake.RepoRoot())
	for _, useURDF := range []bool{false, true} {
		t.Run(fmt.Sprintf("urdf=%v", useURDF), func(t *testing.T) {
			arm, err := ArmModel(useURDF, nil, false, "robot")
			require.NoError(t, err)
			testSerialization(t, arm)
		})
	}
}

func testSerialization(t *testing.T, arm referenceframe.Model) {
	merged, err := WithGripper(arm, MountedGripper{Type: FollowerGripper, MeshDetail: LowDetail}, "robot")
	require.NoError(t, err)

	transmitted, err := referenceframe.KinematicModelFromProtobuf("robot", referenceframe.KinematicModelToProtobuf(merged))
	require.NoError(t, err)
	assert.True(t, spatialmath.PoseAlmostEqualEps(armToolPose(t, merged), armToolPose(t, transmitted), 1e-6))

	zero := make([]referenceframe.Input, len(merged.DoF()))
	before, err := merged.Geometries(zero)
	require.NoError(t, err)
	after, err := transmitted.Geometries(zero)
	require.NoError(t, err)
	assert.Len(t, after.Geometries(), len(before.Geometries()), "transmitted model lost geometry")
}

func TestGripperLinkIDsDoNotCollideWithArm(t *testing.T) {
	t.Setenv("VIAM_MODULE_ROOT", testfake.RepoRoot())
	for _, useURDF := range []bool{false, true} {
		t.Run(fmt.Sprintf("urdf=%v", useURDF), func(t *testing.T) {
			arm, err := ArmModel(useURDF, nil, false, "robot")
			require.NoError(t, err)
			testLinkIDs(t, arm)
		})
	}
}

func testLinkIDs(t *testing.T, arm referenceframe.Model) {
	armIDs := map[string]bool{}
	for _, l := range arm.(*referenceframe.SimpleModel).ModelConfig().Links {
		armIDs[l.ID] = true
	}
	for _, gt := range []string{FollowerGripper, LeaderGripper} {
		links, err := gripperLinks(gt, LowDetail, eeFrameMeshKey)
		require.NoError(t, err)
		for _, l := range links {
			assert.False(t, armIDs[l.ID], "%s gripper link %q collides with an arm link", gt, l.ID)
		}
	}
}

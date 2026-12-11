package geometry

import (
	"math"
	"testing"

	"github.com/stretchr/testify/require"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"

	"so_arm/internal/testfake"
)

// TestURDFModelSurvivesSerialization is the guard for the module-boundary bug: a component ships
// its kinematics to viam-server as ModelConfig().OriginalFile.Bytes (KinematicModelToProtobuf) and
// the server rebuilds the model from those bytes (KinematicModelFromProtobuf). The URDF model's
// tool-frame graft and frame rename are in-memory edits to the parsed LinkConfigs; if OriginalFile
// still points at the raw URDF, the transmitted model is the UN-grafted arm (native end effector
// ~98mm past so101.json's TCP) even though the in-process model is correct. That mismatch put the
// motion service's EE -- and the gripper parented to the arm -- in the wrong place while every
// in-process unit test stayed green. This round-trips the model through the exact gRPC
// (de)serialization and asserts the result matches the JSON TCP and keeps its meshes. Do NOT
// weaken it to an in-process Transform check -- the boundary is the whole point. Runs both the
// typed-model and bytes-only paths.
func TestURDFModelSurvivesSerialization(t *testing.T) {
	t.Setenv("VIAM_MODULE_ROOT", testfake.RepoRoot())

	for _, legacy := range []bool{false, true} {
		name := "typed"
		if legacy {
			name = "bytes"
		}
		t.Run(name, func(t *testing.T) { urdfSerializationCase(t, legacy) })
	}
}

// urdfSerializationCase round-trips via the typed Model (rdk >= v1.14 prefers it) or, when
// legacy, with it stripped so only OriginalFile bytes remain (what viam-server < 1.14 reads).
func urdfSerializationCase(t *testing.T, legacy bool) {
	roundTrip := func(t *testing.T, m referenceframe.Model) referenceframe.Model {
		t.Helper()
		resp := referenceframe.KinematicModelToProtobuf(m)
		if legacy {
			resp.Model = nil
		} else {
			require.NotEmpty(t, resp.GetModel().GetLinks(), "typed model missing")
		}
		out, err := referenceframe.KinematicModelFromProtobuf("follower-sim", resp)
		require.NoError(t, err, "server-side reconstruction from transmitted kinematics")
		return out
	}

	jsonModel, err := ArmModelJSON("follower-sim")
	require.NoError(t, err)

	urdfModel, err := ArmModel(true, nil, false, "follower-sim")
	require.NoError(t, err)
	transmitted := roundTrip(t, urdfModel)

	// The transmitted URDF EE must match the JSON TCP (position AND orientation) at several
	// configs -- this is the frame the gripper follows.
	configs := [][]float64{
		{0, 0, 0, 0, 0},
		{0.3, -0.4, 0.5, -0.2, 0.6},
		{-0.5, 0.6, -0.3, 0.4, -0.6},
	}
	for _, cfg := range configs {
		ins := toInputs(cfg)
		jp, err := jsonModel.Transform(ins)
		require.NoError(t, err)
		tp, err := transmitted.Transform(ins)
		require.NoError(t, err)
		posD := jp.Point().Sub(tp.Point()).Norm()
		oriD := spatialmath.QuatToR3AA(
			spatialmath.OrientationBetween(jp.Orientation(), tp.Orientation()).Quaternion(),
		).Norm()
		require.Lessf(t, posD, 1e-3,
			"config %v: transmitted URDF EE %v != JSON TCP %v (%.3fmm) -- graft lost over gRPC boundary",
			cfg, tp.Point(), jp.Point(), posD)
		require.Lessf(t, oriD, 1e-4,
			"config %v: transmitted URDF EE orientation drifted %.6frad from JSON TCP", cfg, oriD)
	}

	// Collision meshes must survive the boundary too (SVA JSON embeds GeometryConfig.MeshData).
	g, err := transmitted.Geometries(make([]referenceframe.Input, len(transmitted.DoF())))
	require.NoError(t, err)
	require.Equal(t, 5, len(g.Geometries()), "transmitted model lost its per-link collision meshes")

	// visualize_ee_frame's placeholder box must also survive (it was lost the same way): 6 geoms.
	urdfEE, err := ArmModel(true, nil, true, "follower-sim")
	require.NoError(t, err)
	tEE := roundTrip(t, urdfEE)
	gEE, err := tEE.Geometries(make([]referenceframe.Input, len(tEE.DoF())))
	require.NoError(t, err)
	require.Equal(t, 6, len(gEE.Geometries()), "transmitted model lost the visualize_ee_frame marker geometry")
}

// TestJointLimitsSurviveSerialization: calibrated limits must reach viam-server, which rebuilds
// the model from the transmitted bytes, on both the JSON and URDF paths.
func TestJointLimitsSurviveSerialization(t *testing.T) {
	t.Setenv("VIAM_MODULE_ROOT", testfake.RepoRoot())
	for _, useURDF := range []bool{false, true} {
		base, err := ArmModel(useURDF, nil, false, "arm")
		require.NoError(t, err)
		m, err := WithJointLimits(base, map[string][2]float64{"4": {-104.8, 99.5}}, "arm")
		require.NoError(t, err)

		out, err := referenceframe.KinematicModelFromProtobuf("arm", referenceframe.KinematicModelToProtobuf(m))
		require.NoError(t, err)
		dof := out.DoF()
		require.InDelta(t, -104.8*math.Pi/180, dof[3].Min, 1e-9, "urdf=%v", useURDF)
		require.InDelta(t, 99.5*math.Pi/180, dof[3].Max, 1e-9, "urdf=%v", useURDF)
		require.Equal(t, base.DoF()[0], dof[0], "urdf=%v: untouched joint changed", useURDF)

		g, err := out.Geometries(make([]referenceframe.Input, len(dof)))
		require.NoError(t, err)
		bg, err := base.Geometries(make([]referenceframe.Input, len(dof)))
		require.NoError(t, err)
		require.Len(t, g.Geometries(), len(bg.Geometries()), "urdf=%v: geometry lost", useURDF)
	}
}

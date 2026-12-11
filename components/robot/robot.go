// Package robot provides devrel:so101:robot and devrel:so101:simulated-robot: an SO-101 arm and
// gripper as one composite resource, whose kinematics end at the gripper TCP.
package robot

import (
	"context"
	"errors"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"

	so101arm "so_arm/components/arm"
	so101gripper "so_arm/components/gripper"
	"so_arm/components/simulated"
	"so_arm/internal/geometry"
	"so_arm/internal/servocmd"
)

var (
	RobotModel          = resource.NewModel("devrel", "so101", "robot")
	SimulatedRobotModel = resource.NewModel("devrel", "so101", "simulated-robot")
)

func init() {
	apis := []resource.API{arm.API, gripper.API}
	resource.RegisterMultiAPI(apis, RobotModel,
		resource.Registration[resource.Resource, *RobotConfig]{Constructor: newRobot})
	resource.RegisterMultiAPI(apis, SimulatedRobotModel,
		resource.Registration[resource.Resource, *SimulatedRobotConfig]{Constructor: newSimulatedRobot})
}

// GripperConfig is the gripper half of a robot's attributes.
type GripperConfig struct {
	GripperType string `json:"gripper_type,omitempty"`
	MeshDetail  string `json:"mesh_detail,omitempty"`
}

func (c GripperConfig) validate() error {
	_, _, err := (&simulated.SO101SimulatedGripperConfig{GripperType: c.GripperType, MeshDetail: c.MeshDetail}).Validate("")
	return err
}

func (c GripperConfig) mounted() geometry.MountedGripper {
	m := geometry.MountedGripper{Type: c.GripperType, MeshDetail: c.MeshDetail}
	if m.Type == "" {
		m.Type = geometry.FollowerGripper
	}
	if m.MeshDetail == "" {
		m.MeshDetail = geometry.LowDetail
	}
	return m
}

// RobotConfig is the hardware arm's attributes plus the gripper's, flattened.
type RobotConfig struct {
	so101arm.SO101ArmConfig `json:",squash"`
	GripperConfig           `json:",squash"`
}

func (cfg *RobotConfig) Validate(path string) ([]string, []string, error) {
	if err := cfg.GripperConfig.validate(); err != nil {
		return nil, nil, err
	}
	return cfg.SO101ArmConfig.Validate(path)
}

// SimulatedRobotConfig is the simulated arm's attributes plus the gripper's, flattened.
type SimulatedRobotConfig struct {
	simulated.SO101SimulatedArmConfig `json:",squash"`
	GripperConfig                     `json:",squash"`
}

func (cfg *SimulatedRobotConfig) Validate(path string) ([]string, []string, error) {
	if err := cfg.GripperConfig.validate(); err != nil {
		return nil, nil, err
	}
	return cfg.SO101SimulatedArmConfig.Validate(path)
}

func newRobot(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (resource.Resource, error) {
	cfg, err := resource.NativeConfig[*RobotConfig](conf)
	if err != nil {
		return nil, err
	}
	m := cfg.mounted()
	armCfg := cfg.SO101ArmConfig
	armCfg.MountedGripper = &m
	a, err := so101arm.NewSO101(ctx, deps, conf.ResourceName(), &armCfg, logger)
	if err != nil {
		return nil, err
	}
	bus, ok := a.(interface{ ServoOps() servocmd.ServoOps })
	if !ok {
		return compose(ctx, a, nil, errors.New("arm does not expose its servo bus"))
	}
	g, err := so101gripper.NewGripperOnBus(ctx, conf.ResourceName(), m.Type, m.MeshDetail, bus.ServoOps(), a.DoCommand, logger)
	return compose(ctx, a, g, err)
}

func newSimulatedRobot(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (resource.Resource, error) {
	cfg, err := resource.NativeConfig[*SimulatedRobotConfig](conf)
	if err != nil {
		return nil, err
	}
	m := cfg.mounted()
	armConf := conf
	armCfg := cfg.SO101SimulatedArmConfig
	armCfg.MountedGripper = &m
	armConf.ConvertedAttributes = &armCfg
	a, err := simulated.NewArm(ctx, deps, armConf, logger)
	if err != nil {
		return nil, err
	}
	gConf := conf
	gConf.ConvertedAttributes = &simulated.SO101SimulatedGripperConfig{GripperType: m.Type, MeshDetail: m.MeshDetail}
	g, err := simulated.NewGripper(ctx, deps, gConf, logger)
	return compose(ctx, a, g, err)
}

// compose closes the arm if the gripper failed, so the serial port is not left open.
func compose(ctx context.Context, a arm.Arm, g gripper.Gripper, gripperErr error) (resource.Resource, error) {
	if gripperErr != nil {
		return nil, errors.Join(gripperErr, a.Close(ctx))
	}
	res, err := resource.Compose(arm.AsSub(a), gripper.AsSub(noGeometryGripper{g}))
	if err != nil {
		return nil, errors.Join(err, a.Close(ctx), g.Close(ctx))
	}
	return res, nil
}

// noGeometryGripper hides the gripper's geometry: the arm model already carries its meshes.
type noGeometryGripper struct{ gripper.Gripper }

func (noGeometryGripper) Geometries(context.Context, map[string]interface{}) ([]spatialmath.Geometry, error) {
	return []spatialmath.Geometry{}, nil
}

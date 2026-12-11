[← Part of the SO-101 module](../README.md)

# Models devrel:so101:robot and devrel:so101:simulated-robot

These models serve the whole SO-101 as **one resource** that is both an `arm` and a `gripper`. The arm and gripper keep their usual behavior, but their kinematics run through the gripper to its TCP: `EndPosition` and `MoveToPosition` are at the point between the jaw tips (follower: `(6.835, 0, 99.9)` mm from the `tool` frame, a pure translation so +Z stays the approach axis; leader: the `tool` frame itself), so you no longer need a separate `frame` offset for the gripper.

`devrel:so101:robot` drives the hardware, and `devrel:so101:simulated-robot` needs no hardware. Each is built from the existing [arm](arm.md) and [gripper](gripper.md) (or [simulated](simulated.md)) models, so their behavior, DoCommands, and calibration are the same.

**Requires** a viam-server release that supports multi-API (composite) kinematic resources. TBD: set on rdk release.

## Configuration

Hardware:

```json
{
  "port": "/dev/ttyUSB0"
}
```

Simulated (every attribute is optional):

```json
{}
```

In the machine config, add the resource with the `arm` API and the model `devrel:so101:robot` (or `devrel:so101:simulated-robot`). It is then available under the same name as both an arm and a gripper. Configuring it under the `gripper` API works too.

## Attributes

A robot accepts every [`devrel:so101:arm`](arm.md#attributes) attribute (or every [`devrel:so101:simulated`](simulated.md#attributes) attribute for the simulated model), plus the gripper's model options:

| Name           | Type   | Inclusion | Description                                                                                                                         |
| -------------- | ------ | --------- | ----------------------------------------------------------------------------------------------------------------------------------- |
| `gripper_type` | string | Optional  | Which gripper is mounted: `follower` (moving jaw, default) or `leader` (thumb-loop handle + trigger).                              |
| `mesh_detail`  | string | Optional  | Gripper mesh resolution: `low` (decimated, the default) or `high` (full resolution). The meshes are collision geometry, so `low` keeps planning fast. |

The gripper has no `arm`, `servo_id`, or port attributes of its own: it shares the robot's serial connection.

## Frames

The frame system contains `<name>`, `<name>:tool`, and `<name>:tcp`. `<name>` resolves to the TCP. Do not add a compensating `translation` to the robot's `frame`: the TCP offset is already in the model.

## Teleop

Set `leader_arm` and `leader_gripper` to the same robot name (likewise for the follower). A leader `robot` must have no `frame`: rdk's builtin motion-service teleop executor (for example `viam:teleop`, not this module's `devrel:so101:teleop`) commands every framed arm, which drives the leader stiff. A leader robot also needs `"gripper_type": "leader"`: the default is follower, which would skip the trigger torque release and add a 99.9 mm TCP offset to a jawless gripper. See [teleop](teleop.md).

## Limitations

- The 3D viewer shows the jaw frozen closed, because the gripper's collision meshes are part of the arm model. `Geometries()` on the gripper side is empty.
- The [calibration sensor](calibration.md) stays a separate entry on the same port.
- Reconfiguring the robot closes and reopens the serial port, when it is the port's only holder.

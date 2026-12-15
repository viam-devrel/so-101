[← Part of the SO-101 module](../README.md)

# Model devrel:so101:teleop

A generic service that mirrors a configured **leader** SO-101 arm's joint positions (and gripper opening) onto a configured **follower** arm in real time, enabling hand-guided teleoperation. While the loop is running the leader's servo torque is disabled so the arm can be back-driven by hand; the follower continuously chases the latest leader pose.

Leader and follower must be separate SO-101 arm components, typically on separate serial ports (one USB cable per arm).

## Configuration

```json
{
  "leader_arm": "arm-leader",
  "follower_arm": "arm-follower",
  "leader_gripper": "gripper-leader",
  "follower_gripper": "gripper-follower"
}
```

## Attributes

| Name                     | Type   | Inclusion    | Description                                                                                                                                                                          |
| ------------------------ | ------ | ------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `leader_arm`             | string | **Required** | Name of the arm component to read joint positions from.                                                                                                                             |
| `follower_arm`           | string | **Required** | Name of the arm component to drive.                                                                                                                                                  |
| `leader_gripper`         | string | Optional     | Name of the leader gripper component. When both `leader_gripper` and `follower_gripper` are set, gripper opening is mirrored (`PercentOpen` → non-blocking `SetPercentOpen`) in addition to joint positions.                         |
| `follower_gripper`       | string | Optional     | Name of the follower gripper component.                                                                                                                                              |
| `rate_hz`                | number | Optional     | Mirror loop frequency in Hz. Default `100`. Must be > 0 and ≤ 1000.                                                                                                                  |
| `manage_leader_torque`   | bool   | Optional     | When `true`, disables the leader arm's servo torque on start and restores it on stop, so the leader can be moved by hand. Default `true`. |
| `auto_start`             | bool   | Optional     | When `true`, starts the mirror loop immediately when the service is configured. Default `false`.                                                                                     |
| `max_consecutive_errors` | int    | Optional     | Number of consecutive read/write failures after which the loop stops automatically and reports the error via `status`. Default `10`.                                                 |

## DoCommand

### Start

Start the mirror loop:

```json
{ "command": "start" }
```

Response:

```json
{ "running": true }
```

### Stop

Stop the mirror loop:

```json
{ "command": "stop" }
```

Response:

```json
{ "running": false }
```

### Status

Query the current loop state:

```json
{ "command": "status" }
```

Response:

```json
{
  "running": true,
  "cycles": 142,
  "consecutive_errors": 0,
  "last_error": "",
  "rate_hz": 100
}
```

Raising the rate is the single most effective smoothness lever — measured 30 → 100 Hz cut
chatter ~3.5× and tracking error ~28%, more than any servo gain change, and those figures
were measured at unlimited acceleration, which is how teleop now drives the follower. Lower
it only if the serial bus or host cannot keep up; the mirror loop's ticker drops ticks rather
than backing up, so a rate the bus cannot sustain degrades silently to the rate it can.

`streaming` reports whether the mirror has an open trajectory stream to the follower. Until the follower is within 5° of the leader, each cycle makes one blocking `MoveToJointPositions` at the arm's configured speed and acceleration. Once it is, the mirror opens a single `MoveThroughJointPositionsStreamed` call and sends the leader's pose as one point per cycle, timed by the wall clock, and keeps streaming however far the leader later runs ahead. Starting with the arms far apart is safe, but the follower will travel to meet the leader as soon as the loop starts. If the follower ends the stream (a `Stop`, or a point outside its joint limits), that cycle counts as an error and the next one gates again.

`cycles` is the total number of successful mirror cycles since the last start. `consecutive_errors` resets to zero on any successful cycle. When `max_consecutive_errors` is reached the loop sets `running` to `false` and records the triggering error in `last_error`. A normal `stop` leaves `last_error` empty.

## Notes

- Joint targets reach the follower through the standard `MoveThroughJointPositionsStreamed` API, so any Viam arm can follow, including simulated ones such as `viam-labs:mujoco-sim`. On the SO-101 arm, every point after the first is speed-profiled to arrive about when the next is due (see [arm.md](arm.md)).
- When `manage_leader_torque` is enabled (the default), torque is restored on the leader when the loop stops for any reason — including reaching the error threshold or calling `Close` on the service. If a `leader_gripper` is configured, its trigger is then released again, since restoring the arm's torque also locks servo 6. A gripper on an older module build without `set_torque` logs a warning and stays locked.
- Gripper mirroring requires both grippers to report `PercentOpenSupported` (a gripper module with `SetPercentOpen`/`PercentOpen` and viam-server >= 1.19); otherwise the service fails to construct, naming the gripper.
- The mirror maps between each gripper's own Grab/Open set points: `PercentOpen` is clamped to [0, 1], so with default set points the follower tops out at the open set point (95% by default). Running `calibrate_positions` on either gripper rescales the mirror.
- To use without gripper mirroring, omit both `leader_gripper` and `follower_gripper`.


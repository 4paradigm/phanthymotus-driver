# Cruzr Y1 Driver

This first implementation keeps ROSA calls in a small worker on the navigation
board and exposes the initial control cards through the repository's shared MCP
and domain-42 runtime. The worker binds only to `127.0.0.1:15741`; the driver
container uses host networking to reach it. It calls the documented ROSA
`Chassis`, `JointGroupController` and `LightGroupController` interfaces. It does
not assume any undocumented Cruzr Y1 robot-side ROS topic names.

## Implemented cards

| Card | Implemented operations | Notes |
|---|---|---|
| `loco` | `drive`, `brake`, `park`, `enter_free_drive`, `info` | `drive` and free-drive require `confirm_motion: true`; a drive request is a single watchdog-bounded velocity command, not navigation. |
| `arm` | `enable`, `disable`, `set_positions`, `info` | Joint positions use degrees at the card boundary and convert to radians in the worker. `set_positions` returns `state: moving` with an `action_id`; the worker waits for measured positions within 0.02 rad and sends the terminal result through ACP. Motion and enabling require explicit confirmation. |
| `light` | `set_effect`, `turn_off`, `info` | Only the documented cyan breathing example and off are exposed. |
| `camera_head` | `start`, `stop`, `info` | Uses the documented `camera-head-rgbd` Camera entity and `color` stream, publishing JPEG frames on Agent Core domain 42. |
| `camera_left_arm`, `camera_right_arm` | `start`, `stop`, `info` | Use the documented wrist RGB-D camera entity IDs and the same `color` stream contract. Chassis stereo/ToF cameras remain profile-driven until their stream IDs are confirmed from `list_supported_stream_profiles`. |
| `camera_head_depth`, `camera_left_arm_depth`, `camera_right_arm_depth` | `start`, `stop`, `info` | Use each RGB-D camera's documented `depth` stream and publish `image/depth-zlib` (`16UC1`). |
| `joints` | `start`, `stop`, `info` | Polls the documented `dual-arms.observe_states()` stream and publishes the latest arm joint positions, velocities and efforts as JSON. |
| `imu` | `start`, `stop`, `info` | Polls `imu-chassis-front.get_latest_measurement()` and preserves the documented acceleration, angular velocity, orientation and magnetic-field fields. |
| `lidar` | `start`, `stop`, `info` | Starts `lidar-chassis-front`, polls `get_latest_scan()`, and publishes `sensor_msgs/LaserScan` on `sensor/lidar2d`. |
| `estop` | `start`, `stop`, `info` | Polls `dual-arms.observe_statuses()` and reports the documented per-joint estop/fault flags. |

All physical command tools declare their `x-resource`. Arm calls are serialized.
`set_positions` is an ACP action: the initial call returns after validation and
the worker later reports `completed` or `error` for the same `action_id` after
it sees target feedback. The chassis `drive` API acknowledges a short velocity
command and its watchdog stops it after the configured timeout.

The camera card follows the public Cruzr Y1 camera guide: the board worker opens
`camera-head-rgbd`, starts the `color` stream, captures fresh frames, and the
container converts the documented RGB encodings to `sensor_msgs/CompressedImage`
with `format: jpeg`. The card is deliberately limited to color until the depth
profile and the repository's fixed `image/depth-zlib` geometry contract are
verified on the robot.

## Board worker

Install `deploy/worker` on the Cruzr Y1 navigation board, where the official
Python SDK is available, then run `install.sh` there. The service uses the
official SDK package reference from the developer guide and listens on loopback
only. The MCP container is intended to run on the same host; the worker is not
exposed to the robot LAN.

The worker API is a small HTTP JSON RPC contract implemented by this driver:

- `GET /health` reports worker readiness.
- `POST /rpc` accepts `{ "id", "method", "params" }` and returns the matching
  `id` with either `result` or `error`.

The worker serializes ROSA calls through one asyncio loop. Its HTTP listener is
loopback-only; do not change the bind address to a LAN interface. Arm feedback
waits are bounded to 40 seconds; a timeout reports an error while the hardware
controller may still be completing its target.
The current chassis service ID defaults to `chassis`, matching the guide's
examples, but the product reference does not confirm that product-specific
value. The worker supports overriding it with
`CRUZR_Y1_CHASSIS_SERVICE_ID`; verify the actual ID on the robot before testing
the base card. The arm group `dual-arms` and light group `light-group-chassis`
are listed in the Cruzr Y1 product reference.

## Build and local checks

From the repository root:

```sh
./build.sh ubtrobot/cruzr_y1
PYTHONPATH=ubtrobot/cruzr_y1 python3 -m unittest discover \
  -s ubtrobot/cruzr_y1 -p 'test_*.py' -v
python3 scripts/check_service_yml.py ubtrobot/cruzr_y1
```

The ROSA package repository referenced by the official documentation returned
“Repository not found” in this development environment, so the worker dependency
installation and Docker image build still need to be verified in an environment
with access to that vendor repository. Unit tests cover the MCP card contracts
and worker RPC client without importing ROSA or contacting a robot.

## Not yet implemented / hardware verification required

Read-only sensor cards for odometry and battery, built-in navigation
skills, lift control and gripper integration are not exposed yet. Their live
payloads, stream subscriptions and exact lifecycle semantics need the official
package and a connected Cruzr Y1. The published
reference also differs from the quickstart sample in built-in-skill package and
skill IDs; any navigation/skill card must resolve those IDs from
`SkillCatalog` on the robot before exposing them.

The configured linear and angular caps are conservative driver-side settings,
not measured performance guarantees. Do not use the motion cards on a robot
until the ROSA package is available and the stop, watchdog, direction, joint
order, limits, and feedback have been checked in a cleared test area with an
operator ready to use the physical e-stop.

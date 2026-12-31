# PiPER arm control and monitoring

The canvas provides **Arm control** (`arm_control`), **Joints** (`joints`),
**End-effector feedback** (`eef_feedback`), **On camera** (`piper_camera_live`),
**Depth camera** (`piper_camera_depth`) and **External RealSense** (`ext_camera`).
The sensors are read-only. They share the existing driver lifecycle and
keep monitoring when the control card stops. No Parameters or
`state/parameters` stream is published; **Get status** returns feedback, limits,
motor state, faults, capabilities and actual task outcomes.

| Action | Input and meaning |
| --- | --- |
| Move relative | `translation_mm=[dx,dy,dz]`, along the initial measured SDK end axes; pure translation while TCP is uncalibrated |
| Move to pose | Calibrated-only `pose_mm_deg=[x,y,z,roll,pitch,yaw]`, absolute base-frame tip target |
| Set joints | Six `joints_deg`, with absolute or relative degree mode |
| Reset | Configured `intent_control.reset_joints_deg`; otherwise the official six-zero target; joint trajectory, gripper unchanged |
| Set gripper | `set_gripper_opening`, `width_mm`, effective SDK/deployment bounds, normally 0–70 mm, default 20 mm adjusted to bounds |
| Read feedback | `read_feedback`, no inputs. Returns measured opening (mm), signed torque (N·m), enable state, fault code, timestamp and sample age (ms). Missing, stale or future-dated feedback returns `unavailable`. |
| Stop | Cancel current preparation/movement and attempt a measured hold; retain motor torque |
| Get status | Passive actual feedback and per-action task/completion-delivery records |

Absolute arrays permit `null` to retain a fresh measured component and require
at least one numeric target. Relative arrays require numbers; use 0 for no
increment. Zero relative requests complete without preparation or movement.
Default speed is 1%, permitted range 1–10%; relative Move is limited to a total
10 mm translation. Inputs may be native JSON arrays or JSON-array text.
Set position, Open gripper and Close gripper are removed; old requests return an
interface-refresh error. Preserved legacy saved poses are not used for Reset.

Move remains linear. Absolute tip Pose/rotation stay hidden and rejected until
the installed TCP is physically calibrated and verified. Candidate point-to-point
stays closed until device/firmware/source/configuration-bound acceptance passes.
See [UNIFIED_CONTROL.md](UNIFIED_CONTROL.md) and
[PATH_VALIDATION.md](PATH_VALIDATION.md) for the complete contract.

Every nonzero control request uses guarded stationary-teaching exit and measured
hold before target resolution. Freshness, faults, limits, mode, enabling,
cancellation and one-task-at-a-time checks apply throughout preparation and
execution. Target rejection does not automatically clear faults, retry or change
path. Move, Pose, Set joints and Reset wait at most **60 seconds** after target
submission for actual stable arrival. Low-speed large moves can still exceed this
limit. Reset is a trajectory, not firmware reset, zero calibration or error
clearing; its target and source appear in Get status. Physical return paths and
stopping latency require separate supervised acceptance.

## Three-view live video on ALOHA

Set `enabled` to `true` under `three_view` in the PiPER driver configuration
to expose **Three-View Live** (`piper_three_view`). The card relays three
existing `sensor_msgs/CompressedImage` JPEG streams; `three_view.sources` names
them per view (`front`, `left`, `right`), and the defaults are the ALOHA camera
bridge's `/aloha_lab/camera/{front,left,right}/jpeg`. Keep JPEG forwarding
enabled on all three source cameras.

The monitor shows `front_live`, `left_wrist_live`, and `right_wrist_live`
as soon as the driver receives frames. The three feeds use the standard
`image/jpeg` format for continuous ROS compressed images and stay live when
the canvas project is stopped. Frames older than 2 s, stamped more than 0.1 s
in the future, or not a complete JPEG are dropped; `info` reports per view how
many frames were relayed and dropped by reason, so a source on a different
clock shows up there instead of as a silently empty feed.

## Monitoring and ACP

Joints publishes the official PiPER chain at 10 Hz, with measured radians and
stale-feedback freezing. `model` returns `{"urdf":"..."}`. Finger translation is
not animated by the current Core; real opening width is available in Get status.
End-effector feedback publishes the measured SDK pose at up to 10 Hz using
ROS2 `std_msgs/msg/String` and the `data/json` format. Named instances publish
on `/<namespace>/piper/<instance_id>/state/eef_feedback`. Legacy single-arm
calls without an instance ID use `/<namespace>/piper/state/eef_feedback`.

```json
{"timestamp": 1797858000.123, "timestamp_ms": 1797858000123, "frame_id": "base_link", "reference": "sdk_end_pose", "position_m": [0.2, 0.0, 0.25], "orientation_xyzw": [0.0, 0.0, 0.0, 1.0]}
```

`timestamp` is the SDK feedback time in Unix seconds (the oldest constituent
CAN frame where available). `timestamp_ms` carries the same measurement time
in Unix milliseconds, matching FR3 and CRA sensor timestamp conventions.
Position is in metres and orientation is a unit
XYZW quaternion using the SDK roll/pitch/yaw convention Rz Ry Rx. The pose
reference is the SDK end pose; a calibrated gripper-tip TCP is a separate
reference. The sensor shares the existing CAN listener and can be started or
stopped independently through its sensor lifecycle. Invalid, stale (>0.5 s)
and duplicate samples are suppressed; inspect sensor Info for the latest
publication or connection error.

### Dual-arm end-effector feedback

Configure both physical CAN interfaces in the deployment YAML. For example,
if `can_a` is wired to the left arm and `can_b` to the right:

```yaml
can_interface: can_a
eef_feedback_can_interfaces:
  left: can_a
  right: can_b
```

`can_interface` selects the arm used by the existing Arm control and Joints
cards. End-effector feedback shares that CAN receiver when its interface matches
one side and opens independent read-only receivers for other configured sides.
The deployment uses one driver and one `eef_feedback` instance per selected arm.
To monitor both arms, add two cards and select **Left** on one and **Right**
on the other. Each instance exposes one output at
`/<namespace>/piper/<instance_id>/state/eef_feedback` (hyphens in the instance
ID become underscores). The pose payload includes `arm: left` or `arm: right`.
Configure the arm before starting the card. Stop the instance before changing
its arm. Restarting the same instance retains its topic.

Each side publishes at up to 10 Hz using its own feedback timestamp. Each
instance's Info reports its arm, CAN interface, data age and errors. A missing
or stale side leaves the other running. Consumers can pair samples by
`timestamp_ms`. With `eef_feedback_can_interfaces: null`, instances use the
single configured CAN interface and the arm selector is hidden.

On camera publishes the existing JPEG topic when its configured live stream and
camera permission are enabled. Optional photo capture/import remains available.
Depth camera publishes `image/depth-zlib` on the sibling `/camera/depth` topic:
640×480 little-endian `uint16` millimetres, zero for invalid depth, at up to
15 Hz (6 Hz on USB 2). A single-frame queue keeps the newest SDK frame, and
the selected profile controls the rate. Depth uses the sensor's native
coordinates. Its `camera_info` carries the RealSense factory intrinsics once
frames arrive.

Long-running requests return a unique `action_id`; their real completed, error
or cancelled result is POSTed to Core. Receipt timeout is 90 seconds, allowing
preparation and delivery around the 60-second movement wait. Delivery checks
`ok` and matching ID, retries at most four times and records Core receipt state.
Delivery retries never repeat hardware commands; older deliveries cannot replace
newer task outcomes. Fast actions return their terminal result synchronously.
Records are bounded and in memory, not durable across driver replacement.

[Core PR #330](https://github.com/4paradigm/phanthymotus/pull/330) supplies correct
model routing, early-receipt buffering, manual-result updates and activity
presentation. The driver remains independently buildable. Use a Core containing
those fixes for the complete canvas experience. A `trigger` activity label is
presentation; Get status is a synchronous query and its completion does not
change the previous movement result.

## Build and packaging

```bash
# Native/cross ARM64 build; does not start a service or contact hardware.
bash agilex/piper/build-arm64.sh agilex-piper:arm64-local
# Existing amd64 build remains available.
bash agilex/piper/build-local.sh agilex-piper:amd64-local
```

The ARM64 production base reuses the project's pinned ROS base. The amd64 helper
selects the pinned official multi-architecture Humble base. Existing ROS/APT
packages are reused; explicit build assertions/fallback installation prevent
silently assuming dependencies exist. See [IMAGE_ACCOUNTING.md](IMAGE_ACCOUNTING.md)
for exact base digests, dependency inventory, image-layer sizes and reproducible
measurement commands. `Dockerfile.arm64-dev` is a digest-pinned operator-only
source overlay; it is not the clean production release build.

PiPER SDK commit `8d4dc29bd6e753066dedee235c008e90ecb2ab4a` and SHA-256
`89dfa296331abc04b8d7ca5ebbc4dbe21bed44e521e85e8c4716a81e41305c29`
remain fixed. **SDK COS publication is deferred at the operator's request**;
[SDK_ARTIFACT.md](SDK_ARTIFACT.md) records that remaining merge finding. No ZIP,
credential or site configuration is committed.

## Device access and optional camera

`deploy/service.yml` uses host networking for host SocketCAN and loopback DDS,
with all Linux capabilities dropped and `no-new-privileges`. SocketCAN alone
requires no device mounts. Configure the CAN interface on the host.

RealSense hotplug changes the V4L2 and USB node numbers. The standard fragment
therefore mounts `/dev:/dev:ro` with `c 81:* rw` and `c 189:* rw`, and provides
a private writable `/dev/shm` for POSIX semaphores and DDS. The read-only
directory mount still permits device I/O across both classes. Enumeration
can see other cameras on the host. Reserve the selected serial for this driver
before starting capture, including on machines shared with other containers.
Sites requiring device isolation should omit these grants and use explicit
device mappings, updating them when USB node numbers change.

### Deployment evidence

On the ARM64 Jetson, an isolated container with all capabilities dropped received
a CAN frame without sending one. A second isolated container with only the exact
camera node opened it and completed V4L2 QUERYCAP without starting capture. CAN TX
was unchanged. These passive probes establish minimum access.

The [Jetson Orin NX run on 40689a27](https://github.com/4paradigm/phanthymotus-driver/pull/980#issuecomment-7905353665)
used image `release.261221.40689a2`, a D435 on USB 3.2, privileged mode off,
all capabilities dropped and the two rules above. All three streams advanced
and Core reported 3/3 stopped. Physical unplug and reconnect to the original
serial remain unverified. Repeat those checks for each candidate image.

A worker still alive after SIGKILL retains its serial. The supervisor reports
an error and checks for exit before restarting. After an explicit stop, retry
start once the OS releases the worker. If it remains stuck, check the USB
device and kernel logs before scheduling a service restart.

### Legacy camera overrides

The standard fragment disables the legacy cards (`PIPER_CAMERA_ENABLED=0`).
The two Compose overrides below are for legacy cards only. Their device
mappings add no access to the standard fragment. They also set the legacy
enable flags. Neither override is required for `ext_camera`.

For legacy single-camera V4L2 deployments (`piper_camera_live` / `piper_photo`),
merge `deploy/camera.compose.yml` into the site's Compose configuration and set
`PIPER_CAMERA_DEVICE` to the explicitly bound color V4L2 path, matching
`camera.device` in the driver configuration. For example, a site already
configured for `/dev/piper-camera-2` can use:

```bash
PIPER_CAMERA_DEVICE=/dev/piper-camera-2 docker compose \
  -f /opt/phanthy-motus/docker-compose.yml \
  -f /path/to/piper/deploy/camera.compose.yml config
```

This command only renders the configuration. Apply the reviewed configuration
through the site's normal deployment process. Keep the color serial/interface
binding; generic `video-index0` may select a depth interface. These overrides
map exact device nodes, so after re-enumeration to a new device number,
recreate only the PiPER service to refresh the mapping.

### External RealSense (`ext_camera`) and legacy `piper_camera_depth`

`ext_camera` is a multi-instance RealSense sensor card matching `franka/fr3` and
`realman/rm75_6f_v`: select a RealSense by serial (`realsense://<serial>`) and
one channel (`rgb`, `depth`, or `infrared`) per card. Multiple cards on the same
serial share one spawned capture worker (`mp.get_context("spawn")`) so USB stalls
are isolated from the CAN arm driver. Because `deploy/service.yml` grants non-privileged `/dev:/dev:ro`, `c 81:* rw`,
`c 189:* rw`, and `/dev/shm` tmpfs, `ext_camera` starts idle and opens a
RealSense only after the operator selects a serial (`realsense://<serial>`) and
starts the card; the capture worker retries the same serial in code on
disconnect (physical USB replug remains an on-site verification item).

The legacy single-instance `piper_camera_depth` card remains available behind
both `PIPER_CAMERA_ENABLED=1` and `PIPER_DEPTH_ENABLED=1` (via `deploy/depth.compose.yml`, which still requires
`PIPER_DEPTH_VIDEO_DEVICE`, `PIPER_DEPTH_METADATA_DEVICE`, and
`PIPER_DEPTH_USB_DEVICE` to be set when that override is merged; with multiple
RealSense devices visible, set `camera.depth.serial` to the SDK serial). Each
RealSense camera needs one capture owner: do not run `piper_camera_depth` and
`ext_camera` against the same RealSense serial simultaneously.

Image-only upgrades preserve old Compose grants. When adopting this fragment,
remove any old `privileged` entry from the site service as well.
Existing deployments are not rewritten by a source/PR update.

Device discovery runs asynchronously at startup. Tool requests refresh the
cached list after 30 seconds, or 60 seconds for an empty list. Active capture
retries its selected serial independently of this cache.

## Verification and operational records

```bash
python -m pytest -q tests/test_piper_deployment.py tests/test_piper_arm64_build.py
python scripts/check_service_yml.py agilex/piper
python3 agilex/piper/deploy/diagnose.py --output readonly.json
```

The passive diagnostic reads current status/model/camera metadata; it does not
start, reconnect, prepare or move the robot. Optional photos require an explicit
request. Keep physical trajectory and Stop-latency acceptance separate from
simulated tests, image builds and passive deployment checks. Current motion
behavior, firmware limits and hardware acceptance remain documented in
[UNIFIED_CONTROL.md](UNIFIED_CONTROL.md) and the existing acceptance records.

Earlier ten-card menus, Set position and Parameters instructions are preserved
in [LEGACY_OPERATIONS.md](LEGACY_OPERATIONS.md). They are not the current public
interface. Existing legacy code and its regression coverage are retained.

## Four-colour scene inspection

Configure an `ext_camera` card for the fixed overhead camera and select its
RGB channel. Connect the card's `image/jpeg` output to `scene_inspect`.
Scene Inspect subscribes to the topic Core supplies through that canvas link. Start the canvas and call `inspect` to read one recent
frame. The tool returns a timestamp, image dimensions and detected red,
yellow, green and blue blocks. Each object ID is scoped to that observation. Decision Core can call
`resolve_object` with the selected ID to retrieve its structured result
without emitting a second text message. Inspect again after the scene
changes. IDs from a previous inspection or camera session are rejected.
The text summary is published once per inspection on
`/<namespace>/piper/scene_inspect/text` (ROS2 `std_msgs/msg/String`,
canvas format `text/plain`) for diagnostics or a compatible Decision Core
input. Starting the card and receiving camera frames do not emit prompts.

Positions, bounding boxes and angles describe the image. This card is
read-only. Verify the classifier with the installed lighting before relying
on its detections. Metric localisation and pick-and-drop need calibrated
camera geometry and a separate execution step.

### Pick and Drop with base-frame XY

Start with one physical arm configured as the Driver's primary
`can_interface`. Connect the fixed overhead RGB output to Scene Inspect, VOP,
and Pick and Drop. Connect the matching depth camera and VOP objects outputs
to Pick and Drop as well, along with `joints` from the same PiPER Driver. Set `camera_topic` and `depth_topic` to the actual
calibrated camera topic names in the deployment config.

Pick and Drop matches the selected observation stamp to its RGB input and
requires a depth frame and a VOP detection within 200 ms of that RGB frame.
The VOP detection must overlap the selected Scene Inspect bounding box.
Depth currently gates synchronization. Metric XY still comes from the
calibrated block-top projection. Each planning phase uses a fresh `sensor/skeleton` joint sample from the
connected PiPER joints card. The Driver cross-checks this against direct CAN
feedback before planning and checks the measured start before execution.
SDK pose remains an internal Driver read. Call `inspect`, then pass the selected `object_id`
and the destination `x_mm` and `y_mm` to `pick_and_drop.preview_placement`.
Optional `arm` must match the configured primary arm. Optional `rotation_deg`
rotates the placement about the base Z axis relative to the grasp, positive
clockwise viewed from above.
XY is the requested block centre in the selected arm's `base_link`, in mm.
Review the planned TCP poses, then pass the `preview_id` and
`confirm_motion: true` to `execute`. The card reports progress via the
existing Driver completion path and exposes the last result in Info.

Populate the deployment's `pick_and_drop` mapping with measured values:

| Key | Value |
| --- | --- |
| `arm`, `can_interface` | Physical side and the primary control CAN interface |
| `camera_topic`, `image_size_px` | Calibrated overhead RGB topic and [width, height] |
| `image_to_block_top_xy_mm` | Row-major 3×3 homography from image pixels to base XY in mm at the block top plane |
| `workspace_xy_mm` | Verified tabletop limits [min X, max X, min Y, max Y], with clearance for the tool |
| `heights_mm` | Measured TCP Z values [grasp, release, travel] above the base |
| `tool_rpy_deg` | Calibrated vertical grasp orientation [roll, pitch, yaw] |
| `block_grasp` | [open width mm, measured grasp width mm, minimum absolute torque N·m, minimum block spacing mm] |

This first implementation uses fixed-size blocks and a fixed grasp
orientation. Use a rectified overhead image or a projection validated across
the configured workspace. The installed gripper TCP must be verified in
`intent_control`. Start in the calibrated workspace at travel height or
higher, with the gripper empty and the travel corridor clear. A recent
observation, a fresh preview, and the Driver's existing motion permission
are required. Validate calibration with previews before executing on hardware.
The release result confirms the gripper action. It does not measure the
final block position visually.

For planar rectangular blocks, optionally set `pick_and_drop.rectangle_grasp`
to `[jaw_yaw_offset_deg, opening_clearance_mm, contact_compression_mm]`.
The offset is TCP yaw minus the direction across the jaws in the base XY
plane. The inspector supplies the top outline and the card projects its corners
before measuring width. Preview reports the chosen short-side span and yaw, or
rejects an unreliable outline or a block wider than the configured opening
allows. Contact compression must be in [0, 0.5) mm, consistent with the
existing gripper position tolerance. Use the same calibrated block-top plane
and fixed approach roll/pitch when measuring these values.

Preview reports `path_mode: moveit` and `planning_phase: on_execute`.
It shows calibrated endpoints. Execution requests the pick phase from the
current measured joints before sending an arm command. After confirmed grasp,
a second request sequence starts from the newly measured joints and includes
the attached payload geometry. Approaches and transport use joint-space
planning, and descent, lift and retreat use collision-checked Cartesian
segments. The card keeps the same Driver motion reservation throughout.
If place planning fails, it reports that the object may still be held.

Configure `pick_and_drop.moveit`:

| Key | Value |
| --- | --- |
| `planning_frame` | `base_link` |
| `group`, `tool_link` | PiPER MoveIt arm group and the link matching the SDK end pose used by TCP calibration |
| `namespace` | Optional namespace for `plan_kinematic_path`, `compute_cartesian_path`, `get_planning_scene`, and `check_state_validity` |
| `touch_links` | Gripper links allowed to contact the payload |
| `required_collision_objects` | Optional scene object IDs to verify. Omit or set to `[]` for the empty-workspace trial. |
| `payload_size_mm`, `payload_pose_mm_deg` | Conservative box size and its pose relative to the planning tool link |

Run MoveIt2 on the Driver's Core ROS domain with the correct robot and tool
models. For the cleared-table trial, leave the MoveIt world empty. The
physical table height, grasp/release heights and travel height still come
from site calibration. MoveIt checks the arm and attached payload against
its configured scene. A physically present table without a model is outside
the collision check, including clearance for the arm links.
Keep the existing Driver as the sole CAN control client. The arm must already
be enabled, in CAN control and stationary before execution.
The production image installs MoveIt message support. The offline development
overlay needs a base image that already contains those messages.

### Internal joint trajectory execution

The Pick and Drop card owns both planning phases and execution. Its internal
trajectory follower reuses the primary Driver CAN receiver and motion
permission. It validates ordered positions `joint1` through `joint6`, enforces
the effective joint limits, checks the measured start, and waits for fresh
stable feedback at each segment endpoint. Cancel uses the Driver's existing
best-effort hold.

The adapter retains the MoveIt waypoints and retimes their positions for the
Driver's bounded piecewise-linear interpolation. It does not reproduce the
MoveIt velocity/acceleration profile. Before each phase moves, the adapter checks each executable segment with
MoveIt's state-validity service, including endpoints and intermediate states
at up to 0.25 degree joint spacing. This is a sampled check. Validate
clearances and support contacts in the installed planning scene before
hardware commissioning.

### Shared world coordinates and arm selection

For a two-arm setup, connect these cards on one canvas:

| Source | Destination |
| --- | --- |
| Calibrated front RGB | Scene Inspect, VOP and Pick and Drop RGB |
| Matching raw depth | Pick and Drop depth |
| VOP objects (`<front RGB topic>/objects`) | Pick and Drop objects |
| `joints` and `pick_other_joints` | Both Pick and Drop joints inputs |
| Scene Inspect text | Decision Core, when using language commands |

Call `scene_inspect.inspect` and pass the returned object's ID to
`pick_and_drop.preview_placement`. The two cards share the inspection
in the same Driver process. The optional `eef_feedback` card monitors the
selected arm. VOP and MoveIt2 run as external services. The Driver contains
both planning phases and the execution logic.

The existing `/piper_front/piper/camera/live` RGB source can be used with
the corresponding `/piper_front/piper/camera/depth` if the physical pair
matches the calibration. For `ext_camera`, use two instances with the
same RealSense serial, one RGB and one depth. Its RGB topic must match
the calibrated `sources.front` in the site profile. Verify the camera
identity and image geometry before changing a topic binding.

Set `pick_and_drop.world_profile` to the mounted, commissioned
`dual_world.json` from PiPER Dual-Arm System. World mode uses the saved front
color intrinsics and `world_from_front` to locate the selected block from
synchronized RGB-D. Connect the camera recorded as `sources.front` to Scene
Inspect, VOP and Pick and Drop. Set `depth_topic` to the corresponding raw
depth output for that calibrated camera pair.

Configure `pick_and_drop.front_rgbd_calibration` with RealSense v2
calibration for that exact pair and the active resolutions. It uses the same
format as Franka's camera calibration:

- `version: 2`, `depth_aligned_to: depth`, `depth_scale_m: 0.001`, plus
  `serial_number` and `session_id` identifying the commissioned calibration.
- `rgb_intrinsics` and `depth_intrinsics`, each with `width`, `height`,
  `fx`, `fy`, `ppx`, `ppy`, `model`, and five `coeffs`. The RGB values
  must match `dual_world.json` front intrinsics and OpenCV Brown-Conrady
  distortion (or zero distortion coefficients).
- `depth_to_color.rotation` in RealSense column-major order and
  `depth_to_color.translation` in metres. For the color and depth sensors
  of one RealSense, obtain the transform from the active-resolution depth
  profile's `get_extrinsics_to(color_profile)`. For separate cameras, a
  commissioned transform between the two optical frames is required.

Keep the RGB-D profile matched to the connected camera pair. Pick and Drop
aligns the synchronized depth frame to RGB and uses the median of valid
depth samples near the selected object's center. Inspect again if a matching
depth frame is unavailable. `block_top_world_z_mm` is the nominal measured
top height in world, and `block_top_tolerance_mm` (default 10 mm) bounds
the allowed height deviation. The preview adjusts the grasp TCP height by
that deviation and reports `measured_block_top_z_mm`. World XY, workspace
limits, TCP heights and tool orientation are in the commissioned frame.
`base_tcp_poses_mm_deg` shows the poses sent to the selected arm's planner.

Configure `pick_and_drop.arms.left` and `pick_and_drop.arms.right` with the
physical `can_interface`, the existing per-arm ownership `data_dir`, verified
`intent_control` TCP and per-arm `moveit` configuration. The MoveIt service
namespaces must differ. `pick_and_drop.arm` is the default side and also
operates the existing Arm control and Joints cards. The Driver exposes
`pick_other_joints` for the other side. Connect both joints streams to the
same Pick and Drop card. Selecting a side routes planning and CAN commands to
that arm, one operation at a time.

For a site deployment, add `deploy/pick.compose.yml` to the existing
Compose project. Set `PIPER_PICK_CONFIG` to the absolute path of the full
site config based on `config.yaml` and `PIPER_PICK_LEFT_DATA` and
`PIPER_PICK_RIGHT_DATA` to the two existing ownership directories. Set
`world_profile` to `/opt/phanthy-motus/data/piper_dual/dual_world.json`
and the two `arms.*.data_dir` values to the corresponding absolute paths.
The overlay mounts the site config and world profile read-only.

Mount the calibration file read-only and the two original per-arm ownership
directories read-write. Before switching to this Driver, stop the dual-arm
calibration service that owns those CAN interfaces. The front camera service
can remain running separately. Do not start a second CAN controller for either arm.

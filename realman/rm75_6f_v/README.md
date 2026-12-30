# RealMan RM75-6F-V Driver

This Linux ARM64 image exposes RM75 controller data and bounded joint motion to
Phanthy Motus through MCP. It calls the official RealMan API2 Python SDK
directly; it does not build or run the official ROS2 `rm_driver`.

```text
Card / Agent Core -> MCP Driver -> RealMan API2 SDK -> arm controller
```

The deployment service connects to `192.168.1.18:8080` with motion enabled by
default; set `RM75_ARM_IP` on the host to select a different controller. Before
starting it, verify the network, physical E-stop, work area and joint order.
Every movement still requires explicit per-call confirmation:

```bash
confirm_motion=true
```

Set `safety.max_speed_percent` to a whole number from 1 to 100 (default 10).
`joint_control`, `abs_move` and `weigh` use the lower of this limit and 10%.
Invalid values such as `0`, `true` or `3.9` stop the driver at startup before
it registers any cards, including read-only cards such as `connection`.

Available tools are:

- `connection`: SDK connection state.
- `joint_states`: seven joint angles in radians, plus raw SDK degrees; also
  publishes a 10 Hz `sensor/skeleton` stream for the Canvas URDF renderer.
- `robot_info`, `software_info`, `arm_all_state`, `controller_state`: read-only
  API2 queries.
- `model`: simplified RM75-6F-V URDF for live skeleton display. Its seven
  movable joint names exactly match the `joint_states` skeleton stream.
- `joint_control`: bounded joint-space motion and controlled stop.
- [`vision_pick_and_drop`](pick_place/README.md) uses RGB-D images and VOP
  detections to observe the scene and move an object to a target or by an offset.
- [`weigh`](WEIGH.md) uses its own RGB-D and VOP inputs to pick and weigh one
  object, then opens the gripper at the recorded grasp pose. Set
  `weigh.vision.enabled` to `true` at a commissioned station and pass
  `confirm_motion=true` for each run. Use `read(action_id)` for the result.
  The RM75 driver converts SDK `ctypes.Array` values to lists in
  `hardware.py` (`_sdk_jsonable`) to preserve all six force and torque readings.
- `abs_move`: `move` reads the current TCP as A and moves to
  the requested base-frame B using
  joint-space planning by default, with an explicit TCP-linear mode available.
  Relative `move_offset`, absolute `movel`, and waypoint `movep` are not exposed.
- `teach`: drag teaching recording (`rm_start_drag_teach` / `rm_stop_drag_teach`),
  named local 50 ms 7-DOF trajectory persistence, dynamic velocity/acceleration
  validation, two-stage start-pose verification (`rm_movej`), and low-follow
  CANFD stream playback (`rm_movej_canfd(..., follow=False)`) with pause, resume,
  and controlled software deceleration stop (`rm_set_arm_slow_stop`).
- `ext_camera`: multi-instance upper-computer USB camera card. A RealSense
  instance can publish RGB, depth, or left infrared without going through the
  RealMan controller.

## Upper-computer RealSense camera

The camera is connected to the Linux upper computer that runs this Driver,
not to the RM75 controller. Camera capture and arm control therefore have
independent data paths:

```text
ext_camera -> pyrealsense2 -> upper-computer RealSense USB camera
joint_control -> RealMan API2 -> RM75 controller TCP port 8080
```

`ext_camera` is a multi-instance sensor. Configure each card with an
`instance_id`, a RealSense selected by serial number, and one `channel`:

| channel | topic | format |
| --- | --- | --- |
| `rgb` | `/{namespace}/ext_camera/{instance_id}/rgb` | `image/jpeg` |
| `depth` | `/{namespace}/ext_camera/{instance_id}/depth` | `image/depth-zlib` |
| `infrared` | `/{namespace}/ext_camera/{instance_id}/infrared` | `image/jpeg` |

Hyphens in `instance_id` become underscores in the ROS topic. Discovery and
capture use `pyrealsense2`; the selected camera is bound by its stable serial
number rather than a dynamic `/dev/videoN` path in Canvas. The target Linux
ARM64 wheel uses its V4L2 backend internally, so deployment must expose the
current video nodes as described below. Existing single-camera
Canvas projects that saved an old `/dev/videoN` selection are migrated
automatically when they next start.

Depth is 640x480 little-endian uint16 millimetres compressed with zlib. Zero
is invalid/unrepresentable depth. Infrared is the left Y8 stream rendered as a
grayscale JPEG; it is reflected near-infrared intensity, not temperature.
RGB, depth and infrared instances on one camera share one SDK pipeline. The
pipeline captures each physical stream once and fans it out to every card that
selected that channel, so three cards do not compete for the D435.

The image pins `pyrealsense2==2.56.5.9235`, matching the repository's verified
Linux ARM64 / Python 3.10 runtime. The image does not install the `v4l-utils`
command-line package. Do not run `realsense-viewer` or another capture process
against the same D435 while the card is active.

Deployment binds `/dev:/dev:ro` and grants character-device read/write access
for V4L2 major 81 and USB major 189, including newly allocated minor numbers.
No `/dev/videoN` or USB bus address is configured. Docker can start without a
camera; later connections and node renumbering are visible through the directory
bind. The service does not use privileged mode and drops MKNOD. The read-only
mount protects directory entries; device I/O is still read/write under cgroup
rules. A separate writable, container-private 128 MiB tmpfs is mounted at
`/dev/shm` for Python multiprocessing semaphores and DDS shared memory. Without
this override, a read-only `/dev` can cause camera start to fail with
`[Errno 30] Read-only file system` before the capture process starts.
This deliberately exposes host device names and permits access to all
video/USB devices, not just one camera; the SDK selection remains serial-bound.

Both the Web Console and run-pr-image.sh use this same service fragment.
Redeploy the new image once to replace older exact-node mappings; no per-node
environment variables or host scanning script are needed afterwards.

Each tools-list request refreshes camera discovery, so a camera connected after
Driver startup can appear in its configuration schema. Existing active cards
keep their serial number: after a disconnect or frame timeout the worker closes
its pipeline, waits two seconds, then recreates the SDK context and retries the
same camera. It never substitutes another connected serial. Errors remain
visible and `fresh` stays false until new frames arrive. Stopping the last card
cancels retries. Frame counters restart when a new capture session is opened.
A UI which caches tool schemas may need its device/tool list refreshed.

The observed target hardware is an Intel RealSense D435 (USB ID `8086:0b07`).
On USB 3, the shared pipeline uses RGB 1280x720 and depth/infrared 640x480 at
15 fps. A USB 2 connection falls back to 640x480 at 6 fps for all streams.

For a supervised hardware check, create separate RGB, depth and infrared card
instances, start them, then confirm that `frames_published` increases and the
three topics render independently. USB disconnect becomes an explicit error until the same camera reconnects.

The deployment enables its motion capability, and every `set` call must still
include `confirm_motion=true`. `joint1_deg` through `joint7_deg` are absolute
targets in degrees. An omitted joint defaults to its measured position at the
start of the request, while the supplied targets are sent together as one API2
`movej` trajectory so the controller plans all joints concurrently. The
Driver rejects non-finite values, targets outside the
official RM75 limits, speed above 10 percent, disabled
joints, and any reported arm or joint error. It sends non-blocking API2
`rm_movej`, monitors the measured joints until they reach the target, and
registers `stopmotion` as the Agent Core `on_interrupt_motion` hook so it
bypasses an active ACP barrier. The card does not expose a
fixed `timeout_seconds`: after a 2-second startup grace period, the driver asks
for a controlled slow stop and reports `motion_stalled` through ACP if the
maximum joint error has not improved by at least 0.05 degrees for 10 seconds.
It also derives an internal deadline from commanded distance and speed, capped
at 300 seconds, as a final safeguard.

The first supervised hardware test should change exactly one joint by no more
than 1 degree at 1 percent speed. A reachable physical E-stop and a clear work
area are required. Software interlocks do not replace the robot safety system.

Physical motion and `abs_move` are enabled in the default deployment;
`abs_move` can be disabled with `RM75_CARTESIAN_ENABLED=0`. Verify the active
TCP, arrival device, and workspace envelope before use. Every
`abs_move.move` request must also set both
`cartesian_enabled=true` and `confirm_motion=true`. `move` reads the
measured TCP as A and accepts B pose fields (`x/y/z` in millimetres and `rx/ry/rz` in
degrees). Any omitted B axis keeps the measured A value, so callers
can provide only `x/y/z` to preserve the current orientation. At least one B
field is required. It validates the composed B pose against the configured
workspace envelope. `motion_mode=joint` (the default) submits `rm_movej_p` and
is intended for general repositioning or large orientation changes;
`motion_mode=linear` submits `rm_movel` and is intended for a verified straight
approach or retreat. Planning failure, an unreachable pose, collision stop,
timeout, or an operator stop ends the action and releases the motion lock.
After a controller-event timeout or cancellation, `info` may report
`controller_trajectory_state: draining`. The action is already terminal, but a
new controller trajectory is rejected until the previous untagged SDK event is
consumed; this prevents a late event from completing the next action.
The controller's collision level, electronic fences, virtual walls, and
physical safety system remain responsible for collision protection; the driver
has no environment model and does not plan a detour around obstacles.

## Drag teaching and CANFD trajectory playback (`teach`)

`teach` provides local 7-DOF trajectory recording and playback compatible with
both Gen-3 (e.g. RM75-6FB `V1.7.5`) and Gen-4 RealMan controllers without
relying on Gen-4-only controller trajectory file APIs:

- **Off by default**: the `teach` card is always registered to match
  `driver.yaml`, while teaching, recording, deletion and playback actions stay
  locked until `RM75_TEACH_ENABLED=1` is set in the deployment environment
  (read-only `info`/`list_trajectories` still work and disabled motion calls
  return an actionable `RM75_TEACH_ENABLED=1` error instead of unknown-tool).
  For a PR image:
  `curl -fsSL https://motus.phanthy.com/run-pr-image.sh | sudo RM75_TEACH_ENABLED=1 bash -s -- <image>`.
- **Persistent data mount**: `deploy/service.yml` mounts
  `${RM75_TEACH_DATA_DIR:-/opt/phanthy-motus/data/teach/realman}` read-write at
  `/opt/phanthy-motus/data/teach/realman` nested inside the read-only
  `/opt/phanthy-motus/data:ro` mount (Docker orders nested bind mounts by path
  depth so the inner writable mount wins; `RM75_TEACH_DATA_DIR` changes only the
  host-side directory, while the container path stays fixed to `config.yaml`).
- **Approach & playback speed**: moves to and from the start pose use `rm_movej` at 5/8/10%
  (`slow`/`normal`/`fast`) and never exceed `safety.max_speed_percent`. Playback
  defaults to `0.5x` (verified margin; `0.25x` and `1x` also available) and is
  bounded by the joint limits below.
- **Controller limits fail closed**: before entering drag or starting playback,
  `teach` reads `rm_get_joint_drive_min_pos` and `rm_get_joint_drive_max_pos`
  and intersects them with `JOINT_LIMITS_DEG`. Any read error or conflicting
  limit aborts immediately without falling back to default limits.
- **Velocity, acceleration, and discontinuity guards**: recordings are checked
  for feedback gaps (`teach.max_gap_ms`, default `400`), raw sample jumps and
  per-joint velocity. Peak acceleration is stored as metadata. Before any
  approach, playback takes the tightest of the rated, drive and controller joint
  limits, scaled by `teach.max_playback_speed_percent`
  (default `30`) and `teach.max_playback_accel_percent` (default `50`). It then plans one
  rest-to-rest rate profile over a smooth path through the recording and streams
  frames sampled from that profile (`rm_movej_canfd(..., follow=False)` at
  `30 Hz`). Commanded joint speed and acceleration therefore stay within those
  limits at every speed tier, including start, stop, pause and resume; fast parts
  run slower than requested (`rate_clamped`, `min_scheduled_rate`). Smoothing
  rounds a corner by at most 1/8 of its second difference (about `0.2°` at
  `600°/s²`); the start and end poses are exact. These are command limits: the
  acceleration of the physical arm is not measured. Playback stops if the arm
  deviates more than `teach.tracking_tolerance_deg` (default `5°`; measured
  `0.64°` at `0.25x` and `2.30°–4.03°` at `1x` on an RM75-6FB `V1.7.5`, with
  `SPEED_TIERS` limited to `0.25x`/`0.5x`/`1x`) from every frame of the last 0.8 s.
- **Recording that ends by itself**: at `teach.max_recording_s` the take is saved
  and shown as `last_recording` in `info`; a later `stop_trajectory` returns it.
  No completion is sent, because no action is pending.
- **Two-stage start-pose protection**: if any joint deviates from the recorded
  start pose by more than `teach.max_auto_approach_deg` (default `10°`),
  one-shot automatic playback is rejected. Operators must clear the workspace
  and either move near the start pose first or explicitly set
  `allow_large_approach=true` together with `pause_at_start=true` to confirm
  start arrival before `resume`.
- **Controlled stop, ambiguous-command latching & sibling-card safety**:
  drag entry (`rm_start_drag_teach`), start approach (`rm_movej`), and CANFD
  streaming (`rm_movej_canfd`) mark arm ownership as active/uncertain *before*
  transmitting the SDK command. If communication drops (`-1`/`-2`/timeout)
  before a reply arrives, the SDK handle is invalidated for clean reconnect and
  arm ownership stays latched (`state: unknown`, `stop_state: unknown` /
  `stop_failed`) until `stop_motion` or `stop_trajectory` confirms drag exit
  and two consecutive stationary polls (`rm_set_arm_slow_stop` is a software
  controlled deceleration, **not** a hardware physical E-stop). When `teach` is
  idle and a sibling exclusive card (such as `weigh` or `vision_pick_and_drop`)
  owns the arm, `teach.stop_motion` does not issue SDK writes or interfere with
  that card.

The HTTP service listens on port `15718` and provides `/health` and `/mcp`.
The normal Agent Core runtime still initializes its ROS/DDS transport, but robot
communication itself goes directly through API2 TCP port `8080`.

Only the Python SDK wrapper is stored in Git. The operator's licensed Linux
ARM64 `libapi_c.so` must be installed on the robot host at
`/opt/realman/rm_api2/libs/linux_arm/libapi_c.so`; `service.yml` mounts that
directory read-only at the path expected by API2. The expected SHA-256 is
`5b9d236a5cf901cdf05418d9ef5815a77a8c717af0ff037e7aad9247beb76fb9`.
Verify the operator-provided file before starting the enabled Driver:

```bash
echo "5b9d236a5cf901cdf05418d9ef5815a77a8c717af0ff037e7aad9247beb76fb9  /opt/realman/rm_api2/libs/linux_arm/libapi_c.so" \
  | sha256sum -c -
```

The image can still be smoke-tested manually with `RM_DRIVER_ENABLED=0` without
the library, but the deployment service defaults to a live, motion-capable
connection. An enabled connection fails with an explicit mount error when the
library is absent. Set `RM_API2_LIB_DIR` to override the host directory.
Following the standard ACP contract in `README_dev.md`, `joint_control.set` immediately returns a
unique `action_id`; its background monitor later reports exactly one
`completed`, `error`, or `cancelled` terminal result to `/api/acp/complete`.
The callback reads `AGENT_CORE_URL` inside the worker-thread function and
verifies TLS against the Agent Core CA (see the deployment prerequisite
below); it never falls back to unverified HTTPS. Agent Core
owns pending-action barrier release and completion-event delivery.

### Agent Core CA prerequisite

Completion callbacks POST over TLS with certificate verification enabled, so
every RM75 deployment must provide the Agent Core CA on the host at

```text
/opt/phanthy-motus/data/certs/cert.pem
```

`service.yml` mounts that directory read-only and points `AGENT_CORE_CA_CERT`
at the file; override either with `RM75_CA_DIR` / `RM75_AGENT_CORE_CA_CERT`
when the host layout differs. When the CA file is missing, each asynchronous
joint/gripper/Cartesian completion callback fails with
`AGENT_CORE_CA_CERT is required` while motion itself continues — verify the
path before enabling the deployment.

The immediate card result contains only `state` and `action_id`. Completion
callbacks keep the standard status and a short reason; full final joint evidence
is available from `joint_control.info` in `last_completion`. Its `callback` is
`accepted` only when Core acknowledges the same ID, or `failed` with an error.
Acceptance confirms HTTP receipt, not pending-action matching or a visible UI
trigger. No extra `/api/event` notifications are sent. This Driver cannot repair
a stalled Core decision loop; a missing UI trigger alone is not proof of motion
or callback failure.

The component installs `python3-pip` to install the pinned camera wheels,
`python3-yaml` because the shared runtime loads `config.yaml`, and
`ros-humble-rmw-fastrtps-cpp` because the shared runtime creates the Agent Core
ROS 2 participant. The camera layer installs the ARM64 `pyrealsense2` wheel,
NumPy 1.23.5 and headless OpenCV 4.11.0.86 through pip. The wheel supplies its
own RealSense implementation but dynamically loads `libusb-1.0.so.0`. The build
downloads Ubuntu's signed `libusb-1.0-0` runtime package and extracts only that
shared object into `/opt/realman/libusb`; it does not execute or suppress package
maintainer scripts and does not claim the package is installed in dpkg.
The SDK uses V4L2 directly without `v4l-utils`; no compiler, desktop OpenCV backend or
ROS build tooling is installed. Every download/extraction step must succeed and
the apt layer must finish with an empty `dpkg --audit`; package-install failures
and partially configured package states are never accepted.
See `vendor/SOURCE.md` for provenance notes.

The RM75 API2 TCP path itself does not require privileged mode or host devices.
The bundled upper-computer camera receives only the USB bus access required by
RealSense enumeration and capture, as described above.
Skeleton publication skips disconnected/busy SDK clients, retries failed samples
at most every two seconds, and logs once per outage until a successful sample.
An already-running SDK TCP query still holds the SDK lock until it returns.

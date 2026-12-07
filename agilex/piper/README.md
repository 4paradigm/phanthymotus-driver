# PiPER arm control and monitoring

The canvas provides **Arm control** (`arm_control`), **Teach** (`piper_teach`), **Joints** (`joints`),
**On camera** (`piper_camera_live`) and **Depth camera** (`piper_camera_depth`).
The three sensors are read-only. They share the existing driver lifecycle and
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

## Teach

**Teach** (`piper_teach`) records measured six-axis waypoints for the left arm,
right arm, or both. Configure the second deployment-owned SocketCAN interface
to enable the dual-arm selector. Bind the primary and secondary to separate
per-arm data directories. Updated Linux drivers claim each SocketCAN interface
in its network namespace, regardless of data directory. Keep the existing
per-arm directory binding and stop any older driver serving the same interface
before migrating that arm. The example uses site-specific interfaces and paths.

```yaml
can_interface: can0
data_dir: /opt/phanthy-motus/data/piper/left
teach:
  primary_side: left
  secondary:
    can_interface: can1
    data_dir: /opt/phanthy-motus/data/piper/right
```

For a paired recording, put both arms in drag teaching on the hardware and
select **Both** in **Start recording**. The card saves samples only when every
selected arm has fresh feedback. **Save recording** finalizes the selection,
as does a normal exit from teaching on any selected arm. The recording holds
the operation gate, samples every 200 ms, and is bounded to 30 seconds. A gap
over 0.5 seconds discards the recording. **Get status** shows the recording
time, point count and selected arms. **List trajectories** and **Delete
trajectory** manage recordings in the primary `data_dir/teach`. Existing
single-arm recordings remain readable on their original CAN adapter.

**Check playback start** reports feedback and readiness for every recorded
arm. Exit teaching, put each selected arm in CAN control with all six joints
enabled, and position it within 0.5° per joint of the recorded start. Confirm
the workspace is clear before selecting **Play**. Both arms are validated
before movement starts. For each recorded sample, the driver submits the
targets at 1% speed and waits for the selected arms to confirm arrival before
advancing. Paired playback requires physical clearance between the arms
throughout the path. It preserves waypoint order, with timing determined by
controller feedback. The trajectories record joint positions only.

**Pause** takes effect at a confirmed waypoint, **Resume** rechecks the held
positions, and **Stop** cancels the shared operation. A playback fault on one
arm interrupts the pair. Stop during recording discards the unsaved recording.
Stop waits for in-flight target submissions on both arms before it returns.
ACP reports one terminal playback outcome after a fresh position and controller
idle check on every selected arm. Physical clearance, coordinated playback and
stop latency require separate supervised acceptance.

**Check zero** reads each configured arm's six joint angles, deviation from
factory zero, and effective-limit violations, including during hand-guided
teaching. **Return to zero** moves one selected arm to the SDK's six joint
zeros at 1% speed. With supported firmware, the same action holds the current
pose and switches to CAN control if drag recording or playback has already
stopped. Otherwise, put the arm in CAN control using the robot controls. The
arm must have all six motors enabled and be in range and idle, with motion
permission enabled and the path clear. Move an out-of-range joint back inside
its effective limit under on-site hand-guided supervision before commanding a
return. The existing arrival and Stop handling applies, and encoder calibration
and the gripper stay unchanged.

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
with all Linux capabilities dropped and `no-new-privileges`. It grants no host
`/dev` mount, privileged mode, device wildcard or NET_ADMIN. Configure and bring up
the CAN interface on the host before starting the driver. The standard fragment
keeps camera permission at 0 and needs no camera node to exist.

For camera-enabled deployments, merge `deploy/camera.compose.yml` into the site's
Compose configuration and set `PIPER_CAMERA_DEVICE` to the explicitly bound color
V4L2 path, matching `camera.device` in the driver configuration. For example,
a site already configured for `/dev/piper-camera-2` can use:

```bash
PIPER_CAMERA_DEVICE=/dev/piper-camera-2 docker compose \
  -f /opt/phanthy-motus/docker-compose.yml \
  -f /path/to/piper/deploy/camera.compose.yml config
```

This command only renders the configuration. Apply the reviewed configuration
through the site's normal deployment process. The override enables camera access
and maps exactly that selected path with read/write device permission. It does
not expose USB buses, other cameras or host device directories. Keep the color
serial/interface binding; generic `video-index0` may select a depth interface.
After re-enumeration to a new device number, recreate only the PiPER service to
refresh the device mapping. Broad hotplug access is deliberately not granted.

### Optional RealSense depth

Depth needs camera consent as well, so add `deploy/depth.compose.yml` on top of
`camera.compose.yml`. librealsense opens the depth interface by its current
device number, so the override maps exactly three nodes of that camera: set
`PIPER_DEPTH_VIDEO_DEVICE` (its Z16 capture node, found with
`v4l2-ctl --list-devices` and `--list-formats-ext`), `PIPER_DEPTH_METADATA_DEVICE`
(the metadata node beside it) and `PIPER_DEPTH_USB_DEVICE` (its
`/dev/bus/usb/BBB/DDD`). As with color, recreate the service after
re-enumeration. With more than one RealSense visible, set `camera.depth.serial`
to the value reported by `rs.camera_info.serial_number`. The SDK serial can
differ from the USB enumeration serial. When only one device is visible, the
serial may be omitted. Only the depth sensor is opened, so the color
V4L2 stream and photo capture keep working beside it.

Each depth interface needs one capture owner. For a camera already acquired
by a workcell RGB-D driver, use that driver's existing canvas outputs.
For direct PiPER capture, verify that the frame count and last valid frame
time reported by `piper_camera_depth` `info` keep advancing.

Image-only upgrades preserve old Compose grants. When adopting this fragment,
remove old `privileged` and `/dev:/dev` entries from the site service as well.
Existing deployments are not rewritten by a source/PR update.

On the ARM64 Jetson, an isolated container with all capabilities dropped received
a CAN frame without sending one. A second isolated container with only the exact
camera node opened it and completed V4L2 QUERYCAP without starting capture. CAN TX
was unchanged. These passive probes establish minimum access; they do not certify
camera streaming/replug, physical motion or full deployment acceptance.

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

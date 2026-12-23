# PiPER arm control and monitoring

### Gamepad teleoperation (opt-in, dry-run by default)

Enable `teleop_control.enabled: true` with the shipped joint limits. Connect one
same-host #937 `data/teleop-gamepad` source to **Teleop Control**.
`start` binds the topic in **dry-run preview** without opening CAN or sending
motion commands. Release L1/R1 once, then hold the configured deadman
(`deadman_side`: `any` default, or `left`/`right` for dual-arm routing) to drive
Cartesian end-effector motion via pure-NumPy damped least-squares CLIK over
`resource/upstream/piper_description.urdf` (`tip_offset_z_m: 0.1358` gripper tip
default; set `0.0` for the Joint 6 flange):
- `LY` / `-LX`: base-frame X / Y translation; `R2` / `L2`: +Z / -Z translation
- `D-Pad X` / `RY` / `RX`: Roll / Pitch / Yaw angular velocity
- `Circle` / `Square` / `Cross`: open / close / toggle gripper; `Triangle`: toggle boost
- `PS`: request a software stop (`ps_stop`); not a physical emergency stop.

The first disconnected heartbeat does not select a device. After a disconnect,
a disarmed preview accepts a newer connection epoch from the same device,
instance and space only with buttons released. A source change during hardware
control ends the session. Stop and start to bind another device; reconnecting
does not restore motion permission or arm the session automatically.

**Single-card dual mode (opt-in, alternating only).** One driver registers
one `teleop_control` consuming one gamepad stream. The primary runtime and
other existing cards still address the left interface. Example (verify actual
wiring, tool geometry, joint limits and site boundaries before use):

```yaml
can_interface: can_a
teleop_control:
  enabled: true
  mode: dual
  arms:
    left: {can_interface: can_a}
    right: {can_interface: can_b}
```

Use distinct SocketCAN interfaces and remove single-side overrides. Optional
per-arm `tip_offset_z_m` and `workspace` replace their shared settings. Only
use matched arms with the same configured joint and gripper limits. The
secondary runtime uses a separate lock under `data_dir/teleop-right`. These
file locks do not exclude unrelated controllers using other data directories.
Both interfaces must be exclusively assigned to this deployment.

Start binds one subscription for both previews. With both sides disarmed,
teaching exit accepts a required `side` (left or right) and the two existing
confirmations. Arm each side separately with the same confirmations and
released gamepad. Neither side accepts hardware movement until both sessions
are armed and stable. L1 selects left, R1 right. Release both and wait for
`info.ready_to_select` before switching. Pressing both inhibits both. After
release, selection requires stable feedback for at least 0.5 s and controller
idle; this is not an independent safety-rated stop. A streaming failure requests
peer cancellation. Disarm and Stop apply to both sides. Inspect `info.arms`
and `trace.arms` separately, particularly for unconfirmed stops. There is no
inter-arm collision detection or synchronized motion. Use only isolated,
non-overlapping workspaces; never use for common loads.

**Alternative: separate single-arm instances.** Run one stock entry
point per arm with separate `CONFIG_PATH` files, CAN interfaces, MCP ports,
ROS namespaces and data directories. Enable teleop explicitly on both. Set
`PIPER_TELEOP_SIDE=left` on one and `right` on the other, or use the
matching YAML `teleop_control.deadman_side` values. Conflicting settings
fail startup. The standard entry point suffixes the registration ID by side.
A custom launcher calling `run_driver` directly must set distinct IDs and
set the side in YAML or the environment. Verify physical left/right ownership independently:
CAN names do not imply a side. Never share the source with an `any` instance.

Connect the same gamepad topic to both cards. L1 selects left, R1 right.
Pressing both suppresses both requests; release both before switching sides.
Each instance needs its own authorization and checks. These are independent
consumers, not a synchronized stop or collision interlock. Confirm standstill
before switching and use only separately safeguarded, non-overlapping work
areas. Do not use for coordinated motion or shared loads.

If teaching is stopped but still owns the arm, use the separate manual
`teleop_control.exit_teaching_and_hold` action before arming. Both physical
confirmations and deployment motion permission are required. It does not home,
enable motors, or start teleoperation. See [teaching exit](TEACHING_EXIT.md).

Explicit `arm(workspace_clear=true, take_control=true)` engages guarded 20 Hz
CAN joint streaming on the shared `PiperRuntime` (same CAN handle, `operation`
mutex, `motion_enabled` permission gate, `checked_state(ready=True)`, and
`send_target` with `speed_percent: 20` [1..30], `max_hardware_step_deg: 1.5`,
bounded lead `max_lead_deg: 2.0`, and `max_tracking_error_deg: 4.5` plus a
0.45 s per-joint stall watchdog; unchanged joint targets are not re-sent).
Optional `invert_x` / `invert_y` booleans flip base-frame X/Y stick signs for
front-facing operators, and optional `workspace.base_top_m` caps the base guard
cylinder height.
Each axis must make progress toward its own outstanding target. Another
axis moving cannot mask a stall. A stall ends the session, not just one
direction of movement; inspect `hardware_state` and `hardware_reason`.
`info.limits` reports signed J1–J6 soft margins (degrees), modeled base,
floor and reach margins (mm), and minimum Jacobian singular value. Negative
means beyond that software boundary, not necessarily a physical collision.
Check the source: preview or last loop feedback (age since local loop sample,
not encoder time). `trace` retains up to 40 feedback samples with previous
targets, requested twists and guards until the next arm request. Repeated
idle samples are coalesced; the trace is not a fixed-duration recording.
`hardware_gripper_enabled` defaults to `false` so initial real-arm trials stay
six-axis only. When enabled, arming syncs the initial open/closed toggle state
from live gripper feedback and requires the gripper motor to be already enabled
(disarm/stop never drops an active grasp). Pending gripper inputs are discarded
on release. Input faults
during control are latched across incoming frames. Joint and gripper submissions
recheck the deadman, input age and permission after feedback reads. Releasing
during a submission can end the session (`deadman_released_during_submission`).
A target must meet both the step and feedback lead limits after SDK rounding;
incompatible bounds end the session.

After a joint submission attempt, release, input timeout (150 ms), PS stop,
permission revocation, stale feedback (>0.5 s), divergence/stall, `disarm` or
`stop` trigger a best-effort measured-pose hold. This retains motor torque;
submission is not confirmation of physical standstill. A failed hold enters
`stop_unconfirmed` and blocks re-arming until inspected and cleared via `stop`.

`start` returns lifecycle `state: "ready"` (`stop` returns `"idle"`); `info`
reports `state`, `input_state`, `input_error`, joints, Cartesian pose (`mm`,
`deg`), active workspace/singularity guards, `limited_joints`, `manipulability`,
`hardware_state`, `tracking_error_deg`, `max_tracking_error_seen_deg`,
`hold_submitted`, `recent_events`, gripper opening, slew-limited twist, and
input age. Read `constraint_state` separately: `inactive` (no current preview),
`clear`, `damped` (near singularity), `limited` (constrained request), or
`blocked` (step suppressed). These describe solver output, not motion permission
or physical progress. A hardware exit is reported by `hardware_state` and
`hardware_reason`; it never auto-rearms.

Body: `teleop_control.joint_margin_deg` defaults to 2 degrees inside the effective
joint limits. The former `workspace.joint_margin_deg` is accepted instead, not
alongside it. Site: `teleop_control.workspace` accepts base-frame tip height
`z_min_m` (0.05), XY radius `r_min_m` (0.15), and shoulder distance `r_max_m`
(0.54). See `info.workspace.configured_fields` for explicit site settings.
Defaults are compatibility guards, not measurements of a particular workstation.

The solver projects predicted boundary crossings, retries a translation-error
rejection once at half rate, and checks modeled tip margins after IK and after
hardware command rounding. Preview and hardware share the direction and
0.5 mm modeled cross-track checks regardless of the reach sphere. Hardware scales
the entire step to the tightest joint step or feedback lead allowance before
per-axis SDK rounding checks. The next slew starts from the scaled request.
A rejected translation reports `path_guard`; this is not a guarantee of physical
TCP accuracy. An already negative workspace margin may not get worse.
These are discrete target checks only: no swept-volume, other-arm, cable,
person or full-tool collision detection. Verify installation, tool geometry,
lag and stopping behavior under supervision before real use.

The canvas provides **Arm control** (`arm_control`), **Joints** (`joints`),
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

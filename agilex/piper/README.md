# PiPER arm control and monitoring

## Optional dual-arm ActuCore IK (#544)

One driver instance owns both SocketCAN buses. The existing `joints` card combines
two measured snapshots. Connect **Joints → IK → PiPER Dual Arm Servo** on the
canvas. Leave IK's arm group, tip and URDF override empty. The driver advertises
`arm_l` at offset 0 and `arm_r` at offset 6, each with six angles in radians.
One IK command carries both targets. A single-arm action keeps the other six
measured angles. Gripper opening is outside this stream. The original manual
`arm_control` and wrist camera remain attached to the left runtime.

1. In a deployment copy of `config.yaml`, enable `dual_arm.enabled` and verify
   the physical assignments of `left_can_interface` and `right_can_interface`.
   The pair overrides the single-arm `can_interface`. Keep other CAN writers off
   both buses. Only one driver should own the pair.
2. The world origin is the left base. The configured right base is 740 mm
   along −Y, facing the same direction. Verify equal height and no fore/aft
   offset before live use. The `right_xyz_rpy` order is [x,y,z,roll,pitch,yaw]
   in metres and radians (Rz Ry Rx). Each TCP is
   the reference finger origin midpoint, 135.8 mm along local link6 Z. Verify
   the actual tool and base frames. The IK chain does not model the full
   gripper envelope, payload, table or surroundings.
3. Keep `dry_run: true` for initial verification. Start Joints, check both arms
   in IK `get_pose` and inspect `arm_servo.info` for the descriptor and frame
   counters. Dry run uses real feedback, does not simulate subsequent movement
   and never sends motor commands. Missing data, skew over 50 ms or age over
   200 ms suppresses the paired skeleton. IK fetches the retained model on
   `/<namespace>/piper/arm_servo/urdf`.
4. Live operation requires verified calibration, explicit motion permission on
   both runtimes and both arms already stationary, enabled and in CAN control.
   Streaming never prepares, enables or exits teaching. `calibration_verified`
   and `dry_run` are deployment settings. Default limits (20 Hz, 0.25° per
   step, 250 ms watchdog) have only been tested offline. Both targets are
   checked before sequential SDK writes. CAN writes cannot be atomic.
   Pause or stop before manual operations. A stream timeout requests a measured
   hold, and a failed hold blocks servo restart until driver restart and
   inspection. Software hold cannot replace hardware emergency stop.

With streaming stopped, the explicit `arm_servo.exit_teaching_and_hold`
action requires current operator confirmation (`workspace_clear: true`),
live configuration, motion permission and both arms already enabled.
It checks both controllers and firmware compatibility for teaching arms,
then performs the existing measured-pose handoff left first, right second.
An arm already in CAN mode receives no mode command. A partial switch
cannot be rolled back automatically. Inspect both arms if takeover fails.
Success leaves streaming off. Start a new stream separately after verification.

Run `python -m pytest tests/test_piper_arm_servo.py` from the driver repository.
Add the #544 checkout's `actucore` directory to PYTHONPATH for the optional
IK integration test. The test uses two recording SDKs and simulated mounts.

The canvas provides **Arm control** (`arm_control`), **Joints** (`joints`),
**On camera** (`piper_camera_live`), **Depth camera** (`piper_camera_depth`),
and **External RealSense** (`ext_camera`).
The four sensors (`joints`, `piper_camera_live`, `piper_camera_depth`,
`ext_camera`) are read-only. They share the existing driver lifecycle and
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

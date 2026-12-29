# PiPER arm control and monitoring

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

## Optional Force interact card

Enable `force_interact.enabled` only for supervised acceptance until hardware
validation is recorded. The card defaults to disabled. `read_effort` uses the
existing CAN connection. Joint and gripper effort are estimates from motor
feedback, not wrist force measurements. Verify SDK units, idle noise, a
deliberate pull and stop behavior on the installed firmware before deployment.

Enabling the card alone permits telemetry only. Under force_interact,
configure each direction separately (handover_give and handover_receive).
Each mapping requires a measured threshold_nm floor, confirm_samples
minimum (2–20), confirm_duration_s and torque_nm cap. The same dominant
source must exceed the threshold for both the sample count and duration.
Measure the duration against transient bumps and intentional pulls.
Set open_width_mm for give and close_width_mm for receive in the respective
profile. Use a reachable opening calibrated for the intended object under
load. Requests can reduce travel only. A blockage before this target remains
an error because contact alone cannot distinguish a grasp from an obstruction.
Passive read_effort remains available after stop on an existing connection.
Record machine, firmware, payload, pose, idle noise, trigger traces and
stop latency for both stop actions before deployment. Recalibrate when
the setup changes. Polling and baseline sizes remain estimates.

Start the card with the arm pre-positioned. Each `handover_give` (open) or
`handover_receive` (close) requires manual motion permission and explicit
`workspace_clear=true`. Confirm that fingers are clear of the gripper.
Each baseline and trigger sample requires new timestamps from all six
high-speed motor frames and the gripper. An SDK with only an aggregate
timestamp supports passive telemetry but cannot trigger a handover.
Both directions require a deployment-only `stall_timeout_s` in each profile.
Measure the longest normal startup and travel pause separately for opening
and closing under supervision. Select a
no-progress window above that pause within 0.05–4.5 s. These software
bounds span one polling interval up to the 5 s travel budget minus 0.5 s
for settling. They do not replace measurements on the deployed gripper.
Without fresh progress outside the 0.5 mm arrival tolerance, the driver
attempts a hold and reports an error. Echoed torque cannot confirm contact.
Only reaching the target returns `target_width`,
which does not verify object retention.
The driver checks travel direction before waiting and again before motion.
Stale feedback or a motor fault (including `collision_status` or
`stall_status`) aborts the wait even during a sustained pull. These flags
never count as contact. Verify on the installed firmware that normal
handover does not trip protection. Do not bypass a fault to complete it.
The shared PiPER completion path reports
fast outcomes directly and delivers longer tasks via ACP with a 120 s timeout
to cover up to 90 s waiting plus gripper travel and delivery.
`stopmotion` interrupts the active handover. Arm control's Stop also
interrupts a handover during the wait or gripper travel. The force card's
`stop` also closes the card
and revokes manual permission. A cancellation may send one measured-width
hold only while motion permission remains. Revocation blocks the hold too.
Check actual standstill after cancellation. A stop request cannot guarantee
that the controller has abandoned its last target.

Verify all six high-speed IDs (0x251–0x256) update within 500 ms on the
installed firmware. This requirement applies to effort reads and handover
only. The manual trigger arms a wait for a future event with a fixed
target width. Review that width before confirming workspace clearance.
There is no separate preview token for this action.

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

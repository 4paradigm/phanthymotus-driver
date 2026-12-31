# PiPER arm control and monitoring

## Gamepad teleoperation (input-only on start)

`teleop_control` is disabled by default. Set `teleop_control.enabled: true`
in the site configuration to register the card. Connect one same-host
`data/teleop-gamepad` source to **Teleop Control**: either an external publisher
or the optional PiPER sensor below, never both on the same topic.
The [PiPER gamepad contract](gamepad_contract.py) extends `motus.teleop.command/1` from
`common/teleop_contract.py` (without modifying `common/`) with kind
`gamepad`), eight required axes, eleven buttons and a shared monotonic clock.
The 150 ms input watchdog is an estimate, not a measured braking distance.
`start` binds the topic for **input monitoring only** without opening CAN,
running virtual simulation, or sending motion commands. Release L1/R1
once, then hold L1 or R1 to verify live `input_state` and requested
`twist` (once armed, drives Cartesian end-effector motion via pure-NumPy damped
least-squares CLIK over `resource/upstream/piper_description.urdf`,
`tip_offset_z_m: 0.1358` default at the URDF `joint7`/`joint8` finger-joint
origin from `gripper_base` — not a site-calibrated fingertip TCP; measure and
set `tip_offset_z_m` for the installed fingers/tool, or `0.0` for the Joint 6 flange):
- `LY` / `-LX`: base-frame X / Y translation; `R2` / `L2`: +Z / -Z translation
- `D-Pad X` / `RY` / `RX`: Roll / Pitch / Yaw angular velocity (base frame)
- `D-Pad Y`: standalone J6 alignment trim (up positive, down negative)
- `Circle` / `Square` / `Cross`: open / close / toggle gripper; `Triangle`: toggle boost
- `PS`: request a software stop (`ps_stop`); not a physical emergency stop.

Optional `teleop_control.rotation_frame: arm` (default `base`, fixed at startup):
for pure right-stick rotation (zero translation), the solver prioritizes
orientation in the **measured `J1` vertical arm plane** around the wrist center
(`joint5` origin) instead of locking the fingertip to a 0.5 mm pivot — avoiding
`J4`/`J6` counter-spin near `J5 ≈ 0°` and recruiting `J2`/`J3` near wrist
limits, while capping modeled fingertip sweep at `0.20 m/s` (engineering cap,
not a payload-verified rating) and enforcing the same fingertip workspace
guards. Synced `target_pos` hands off seamlessly when resuming left-stick
translation (left stick owns TCP position; right stick owns gripper
orientation). Pulling `RY` down pitches the gripper nose toward base `−Z`;
pushing `RY` up pitches up; pushing `RX` right/left tilts a downward-angled
gripper to the arm's right/left. Translation, D-pad horizontal Roll, and
`D-Pad Y` `J6` trim keep the `0.5 mm` fingertip pivot (base frame for
translation/Roll; mixing Roll and right-stick tilt requires release and
recenter). Diagonal tilt is capped to the selected angular speed, with vector
slew limiting. Before takeover, `info.twist` is a stick preview
(last three slots: Roll, RY, RX scaled to rad/s); during streaming and in trace
it is base-relative. The status angle compares tool +Z to base −Z, not a
calibrated table normal. Vertical reach depends on pose, TCP and site limits.
If a joint starts inside its soft margin, Cartesian targets may hold that joint
or retreat toward the interior, never push deeper. This is not automatic recovery:
a request may still be rejected by the pivot, path or workspace guards.
Effective joint limits still apply. Verify directions, TCP and clearance unloaded.

For wrist trim, first hold **only** the selected deadman with all controls
centered. Then press Up or Down. Do not combine with translation, other
rotations, the other deadman, or gripper buttons. Release both deadmen and
center the D-pad after each trim, direction change or conflict before starting
a new gesture. Never use trim to bypass a stop or a joint limit.

Trim uses the same guarded joint submission and measured hold path as Cartesian
control. It changes only J6, up to the lower of normal angular speed and 10°/s
(0.5° per 20 Hz tick before slew, step and lead limits; entering trim clears
the Triangle boost toggle). This is an
engineering estimate for alignment, **not** a verified speed under load.
`wrist_direction` is the requested sign, not measured motion. The modeled
axial TCP stays fixed; fingers and eccentric loads still sweep space. Verify
clearance, signs, release and limits unloaded before grasping.

### Optional standalone USB DualSense input

Only USB 054c:0ce6 with Linux hid-generic mapping is supported. Verify the
event node first (numbers may change). Find the corresponding USB report node
with `ls /sys/class/input/event8/device/device/hidraw/`. Grant only this pair
read-only in the site compose override, for example on #018:

```yaml
devices:
  - /dev/input/event8:/dev/input/event8:r
  - /dev/hidraw0:/dev/hidraw0:r
```

Set `piper_gamepad: {enabled: true, device: /dev/input/event8}` in the site config.
No extra permissions are enabled by default.
`deploy/service.yml`'s default `device_cgroup_rules` allow only V4L2 (`c 81:*`)
and USB (`c 189:*`), not `/dev/input/*` (`c 13:*`) or `/dev/hidraw*`
(dynamic kernel major, e.g. `c 241:*`; verify with `stat -c '%t' /dev/hidraw0`). Enabling
`piper_gamepad` without the `devices:` compose override (which installs
per-device cgroup allow rules) therefore fails loudly with `EPERM` on `start`,
even though `/dev:/dev:ro` is mounted.

Connect **piper_gamepad** → **teleop_control**. Start with controls released.
The sensor polls evdev at 50 Hz on `/<namespace>/piper/gamepad` and never opens CAN.
Set distinct `ROS_NAMESPACE` values for co-located drivers. Reconnect saved
canvas links that still reference the former global `/piper/gamepad` topic.
The sensor timer and teleop subscription each use a session-owned single-thread
executor in the Core context. Stop invalidates callbacks, joins the spin thread and only then
removes and destroys the node. A dual pair shares one subscription.
Check axis signs, triggers, PS and L1/R1 disarmed with motion permission off
before use. A held control need not generate evdev changes. Each published
sample requires a new USB report sequence from that same controller. Missing
or repeated reports never refresh a command. A disconnect, event loss, read
failure or >150 ms without new reports requires inspection, Stop and a new
Start. A deadman released and re-pressed between samples inhibits activation
without shutting down the sensor: release both, then press again. No Bluetooth
or automatic reconnect. Disable the sensor
and remove its device mapping when switching to an external publisher.

### Monitor → teleop_status

Start the connected **teleop_control** card; no extra card or Arm is required.
Select **最新** on `/<namespace>/piper/teleop_status` (`data/json`, 2 Hz).
The first cells show guidance, selected input (not proof of motion), permission
and UTC update time. **If the timestamp stops advancing, the entire panel is
historical**, even if it still says armed. Check the canvas and service logs.
The monitor is advisory, never a stop mechanism.

One stream covers both arms. The smallest signed margin is to a **soft**
joint limit, not the effective hardware bound. Feedback is cached, not polled:
after disarm or after 500 ms without a worker sample it is marked historical.
A submitted hold is not proof of standstill. Check the site before attempting
recovery; never restart to bypass a limit or unconfirmed stop. Status uses a
separate Core-domain timer so a stopped input executor can still be reported.
Check `info.status_error` (left arm in dual mode) for publication failures.

### Input lifecycle

The first disconnected heartbeat does not select a device. After a disconnect,
a disarmed session accepts a newer connection epoch from the same device,
instance and space only with buttons released. A source change during hardware
control ends the session. Stop and start to bind another device; reconnecting
does not restore motion permission or arm the session automatically.
Arm requires a fresh released input. A press during initialization or a
delayed press stamped before takeover requires another release. Boost toggled
while monitoring does not carry into a hardware session. PS is a software
stop request only; keep an independent physical stop available.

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

Start binds one subscription for both arms. With both sides disarmed,
teaching exit accepts a required `side` (left or right) and the two existing
confirmations. Arm each side separately with the same confirmations and
released gamepad. Neither side accepts hardware movement until both sessions
are armed and stable. L1 selects left, R1 right. Release both and wait for
`info.ready_to_select` before switching. Pressing both inhibits both. Pressing a
deadman before both arms are armed and settled records `input_release_required`
with `input_error` (for example `waiting_for_peer_settle`) without disarming. After
release, selection requires stable feedback for at least 0.5 s and controller
idle; this is not an independent safety-rated stop. A streaming failure requests
peer cancellation. An expired peer sample or revoked peer permission blocks
submission even if the other worker has not run yet. Disarm and Stop apply
to both sides. If Stop times out, `state: "stopping"` blocks restart: check the
arms and retry Stop; do not disconnect a bus during a pending hold. Inspect `info.arms`
and `trace.arms` separately, particularly for unconfirmed stops. There is no
inter-arm collision detection or synchronized motion. Use only isolated,
non-overlapping workspaces; never use for common loads. The secondary
`PiperRuntime` (`can_b`) is scoped to `teleop_control`: `piper_status`,
`joints` and `arm_control` monitor only the primary runtime. The passive
diagnostic checks both teleop states for `stop_unconfirmed`; inspect
`teleop_control.info.arms` and `trace.arms` for individual feedback.

Migration: unset any leftover `PIPER_TELEOP_SIDE` environment variable (when
teleop is enabled, `build_plugins` logs a warning and skips registering
`teleop_control` on any invalid `teleop_control` configuration or leftover
`PIPER_TELEOP_SIDE`, so `arm_control`, `joints`, `model`, and cameras remain
available) and remove `deadman_side` before enabling teleop. Replace separate
side instances with one dual card, not two single-arm consumers of the same
gamepad. Verify physical left/right wiring.

If teaching is stopped but still owns the arm, use the separate manual
`teleop_control.exit_teaching_and_hold` action before arming. Both physical
confirmations and deployment motion permission are required. It does not home,
enable motors, or start teleoperation. Teaching exit, disarm and stop use
`x-completion`: wait for the terminal result, not merely `running`.
Stop and disarm signal cancellation before waiting for cleanup; see
[teaching exit](TEACHING_EXIT.md).

Explicit `arm(workspace_clear=true, take_control=true)` engages guarded 20 Hz
CAN joint streaming on the shared `PiperRuntime` (same CAN handle, `operation`
mutex, `motion_enabled` permission gate, `checked_state(ready=True)`, and
`send_target`). See `config.yaml` for tracking limits, `speed_percent`
(default 20%, max 30% unloaded ceiling vs `move_joint`'s 10% cap), and their
unloaded PiPER #018 basis.
Unchanged joint targets are not re-sent. The stall watchdog is an engineering
estimate, not a measured hardware limit: while joint error persists at or above
`min(0.7 × max_lead_deg, 1°)`, require 0.15° of progress toward the target
within 0.45 s. Validate startup lag and low-speed response per site and load.
`arm` also accepts optional per-session `enable_gripper`, `invert_x`, and
`invert_y` booleans (defaulting to the YAML config;
reverted on `disarm`/`stop`), and optional `workspace.base_top_m` caps the base
guard cylinder height.
Each axis must make progress toward its own outstanding target. Another
axis moving cannot mask a stall. A stall ends the session, not just one
direction of movement; inspect `hardware_state` and `hardware_reason`.
`info.limits` reports signed J1–J6 soft margins (degrees), modeled base,
floor and reach margins (mm), and minimum Jacobian singular value. Negative
means beyond that software boundary, not necessarily a physical collision.
`limits` reports `source: "last_feedback"` (age since local loop sample, not
encoder time), and is `null` before hardware feedback arrives. `trace` retains
up to 40 feedback samples with previous
targets, requested twists and guards until the next arm request. Repeated
idle samples are coalesced; the trace is not a fixed-duration recording.
`hardware_gripper_enabled` defaults to `false` so initial real-arm trials stay
six-axis only. When requested, the gripper must already be enabled, healthy
and reporting fresh feedback. Otherwise takeover fails before movement.
A gripper feedback fault during control ends the session. Pending gripper
commands are discarded on release (`gripper_dropped` in recent events);
Disarm and Stop do not command the
gripper to open. Input faults during control are latched across incoming
frames. Joint and gripper submissions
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
reports `state`, `input_state` (`idle`, `waiting`, `ready`, `active`, or fault
states), `input_error`, and the last accepted feedback, not the submitted
targets. `joints_deg` comes from the encoders. `pose_mm_deg`, `manipulability`
and `limits` are modeled from the same sample, not independent TCP
measurements. `gripper_mm` is measured width when enabled; `gripper_closed`
is the lower-half-of-range heuristic, not grasp confirmation. Cross uses this
heuristic only for the first command after Arm; thereafter it reverses the
last successfully submitted direction, even for a wide grasp. Cross can open
a loaded gripper: support the object and use explicit Circle/Square if unsure.
These fields
are null until sampled, retained for diagnosis after Disarm and cleared on
Stop or a new Arm. Also inspect active guards, `limited_joints`,
`hardware_state`, `tracking_error_deg`, `max_tracking_error_seen_deg`,
`hold_submitted`, `recent_events`, slew-limited or requested `twist`, and
input age. Read `constraint_state` separately: `inactive` (unless hardware is
streaming with active input), `clear`, `damped` (near singularity), `limited`
(constrained request), or `blocked` (step suppressed). These describe solver
output, not motion permission or physical progress. A hardware exit is reported
by `hardware_state` and `hardware_reason`; it never auto-rearms.

Body: `teleop_control.joint_margin_deg` defaults to 2 degrees inside the effective
joint limits. The former `workspace.joint_margin_deg` is accepted instead, not
alongside it. Site: `teleop_control.workspace` accepts base-frame tip height
`z_min_m` (0.05), XY radius `r_min_m` (0.15), and shoulder distance `r_max_m`
(0.54). See `info.workspace.configured_fields` for explicit site settings.
Defaults are compatibility guards, not measurements of a particular workstation.

The solver projects predicted boundary crossings, retries a translation-error
rejection once at half rate, and checks modeled tip margins after IK and after
hardware command rounding. Both checks enforce direction and 0.5 mm modeled
cross-track bounds regardless of the reach sphere. Hardware scales
the entire step to the tightest joint step or feedback lead allowance before
per-axis SDK rounding checks. The next slew starts from the scaled request.
During a continuous pure rotation, keep the modeled tip within 0.5 mm of
the original pivot. Check angular progress and off-axis error before and
after rounding. If full and reduced steps cannot preserve the request,
stop that step (`path_guard` or a workspace guard) rather than re-anchor
on a drifting tip. These checks do not guarantee physical TCP accuracy.
An already negative workspace margin may not get worse.
These are discrete target checks only: no swept-volume, other-arm, cable,
person or full-tool collision detection. Verify installation, tool geometry,
lag and stopping behavior under supervision before real use.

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

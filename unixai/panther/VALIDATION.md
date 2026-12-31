# Panther spatial/audio validation — 2026-11-21

Branch: `feat/add_phanther_spatial`, based on main `25c56b0f`.
Repository edits are confined to `unixai/panther`.

## Camera mount estimate and base_servo follow-up

Read-only live URDF/static-TF inspection located the body/head chain ending
in `link_rgbd`, and the separate Orbbec root `camera_link`. No measured transform
between those origins was found. The configurable `estimated_body_mount`
assumes coincident CAD/source origins by default and composes both capture-time
chains inside this driver. It does not broadcast a new host TF or edit the
vendor URDF. Native connected TF takes precedence. Packets explicitly retain
`source=configured_cad_estimate` and `accuracy_validated=false`.

The 20-second read-only estimate probe produced 79 body-mount packets,
39 color frames, 40 depth frames, 1972 camera IMU packets and 197 odometry
packets. The last estimated optical origin in `base_link` was approximately
[0.289892, -0.013848, 1.645219] metres. This numerical chain validation does not
verify head-axis modelling, mounting accuracy or moving-map quality.

Read-only parameter queries confirmed vendor
`/movebase3_drive_controller.cmd_vel_timeout=0.5` seconds,
Nav2 `local_costmap.robot_radius=0.37` metres, and Orbbec
`depth_registration=true`, `enable_depth_scale=true`, `time_domain=global`.
No parameter was changed. Real stream start verifies the controller timeout.

`tests/probe_base_servo.py` exercised the real spawned domain-42 receiver,
JSON/ControlSink/lease handling and robot-domain Twist encoding against only
`/panther_validation/base_servo/input` and `/panther_validation/base_servo/output`.
Its output boundary was a private recorder, not the actual base command topic.
It received 70 output frames (21 nonzero), observed zero output 51.7 ms after
the final nonzero frame, and confirmed pause/stop plus receiver/thread cleanup.
That interval is not a physical braking or generation-to-stop measurement.
Twelve base-servo regressions also passed inside the robot image. ActuCore's
actual `control_stream.negotiate` accepted the descriptor; its 10 Hz TTL is
200 ms, within this sink's bounds.

Focused regressions cover stale/future/old-session commands, TTL/observation
expiry, unsupported axes, sequence/priority checks, immediate zero, acceleration
bounds, receiver exit, independent watchdog, unconfirmed stop ownership and
manual/Nav2 arbitration. Estimated-mount composition/native precedence is
also covered. No real base movement, visual arrival, braking-distance test,
installation calibration or new production deployment was performed.

Final local validation: 51 focused tests plus 48 existing Panther regressions
passed (99 total); Compose validation and `git diff --check` passed. The final
extra regression confirms that zero input without a matched reader cannot
claim a confirmed stop. All submitted files are under `unixai/panther`.

## PR519 sensor contracts follow-up

The new `tests/probe_sensor_inputs.py` ran as a temporary read-only process
inside the existing driver image, with changed Python modules loaded from
`/tmp/panther-sensor-validation` via the existing read-only host-tmp mount.
It did not replace production files, start/restart camera services, publish
commands, drive the robot or publish to the production Agent Core topics.

The first 20-second run received/encoded 39 color frames, 39 depth frames,
1969 camera IMU packets and 197 odometry packets. JPEG decoded to 480x640x3;
zlib depth decoded to 480x640 LE uint16 with 261751 valid pixels, valid depth
1366–11576 mm in the sampled last frame. Color and depth shared identical
rectified K: fx 522.753742, fy 522.827600, cx 323.204007, cy 242.011975.
Source K and distortion were read live; these numbers are evidence for this
device only, not calibration defaults. Original source capture headers were
retained. Numeric reports contain no image or audio recordings.

Camera IMU TF supplied rotation and translation from
`camera_accel_gyro_optical_frame` to `camera_color_optical_frame`.
In these initial runs the independent TF trees were disconnected: body-mount
sidecars correctly reported unavailable and omitted their matrix. No installation
estimate was enabled in these runs. Clock mapping remains explicitly unverified;
these stationary format checks do not validate motion accuracy or fusion.

The repeat run after depth-unit normalization received 40 color frames,
39 depth frames, 1965 camera IMU packets and 197 odometry packets. JPEG/depth
decoding and shared K passed again; all 12 numerical/port tests also passed
inside the robot image. Optional-IMU watchdog isolation was subsequently
covered by an additional local lifecycle test.

Thirteen focused local tests cover common-ray geometry, calibration rejection,
crop/resize K, depth stride/endianness/units/invalid values, IMU vectors/TF/time,
odometry pose/time/null semantics, unavailable mount clearing and public ports.
The complete local Panther-focused run passed 37 tests, plus the existing
48-test Panther suite (85 total); Compose checks and `git diff --check` passed.
No new image
has been built or deployed for this follow-up.

## Speaker volume follow-up, local validation

Added per-stream `get_volume` / `set_volume` with integer range 0–100,
default 100 (unchanged PCM). Five focused tests cover signed PCM attenuation,
silence/unity, invalid input, idle configuration without starting hardware,
worker command/acknowledgement and retained settings, and mic schema isolation.
The focused suite now passes 24 tests; the existing Panther suite passes 48.
These volume changes have not been deployed or tested on physical hardware.
Microphone capture and Agent Core rendering remain unchanged.

## Audio, real hardware

An independent temporary container used the existing driver image with the new
`audio.py`, host PulseAudio socket/cookie mounts, and a private domain-42 topic.
It did not replace or restart the production driver container.

- Mic: AISpeech Mic Arry 8 USB source, S16LE mono 16000 Hz.
- 87 valid packets, 2048 bytes each, 178176 bytes / 5.568 seconds received.
- Ambient microphone signal RMS 182.04, peak 1252; zero malformed packets.
- Speaker: C-Media USB sink, 16 test packets, zero dropped packets, queue drained.
- Sink-monitor recording detected the quiet 440 Hz playback: peak 963.
- No room audio recording was saved; only signal statistics were retained.

Probe: `tests/probe_audio.py`. Physical audibility and ASR/TTS conversation
quality still need an operator's listening check.

## Mapping, real hardware, no driving

Only `/lidar_front/scan` produced actual scans. The vendor dual-lidar merger
reported `rear_missing` and published no `/scan` samples. The new card's explicit
single-lidar relay restored the vendor SLAM input without changing sensor frame,
timestamps or any existing card implementation.

The final code completed the stationary workflow:
`start_mapping -> tag_place -> stop_mapping -> load_map -> localized`.
The final map was 216 x 123 cells at 0.05 m/cell. The `stationary_start` tag,
native map artifacts, occupancy snapshot and SQLite records were saved and
reloaded. Pose came from the fresh `map -> base_link` TF chain; the vendor
`/pose` topic did not provide continuous stationary updates.

Two stationary test maps remain on the robot:
`validation_20261121_184417` and `validation_20261121_184846`.
Native files are under `/home/unix_ai/map_dir`; isolated test archives/SQLite
are under `/tmp/panther-spatial-validation`. These are interface-validation
maps of the stationary surroundings, not a commissioned navigation map.
Deployment defaults use `/opt/phanthy-motus/data/maps` and
`/opt/phanthy-motus/data/controlled_spatial.db`, matching Tianyi/G1's mount.

The tentative rear-port udev rule and device alias were removed after hardware
clarification, and the temporary rear-driver recovery process was stopped.
The driver does not install a rear-device rule or infer lidar hardware from
USB serial interface numbers.

Probe: `tests/probe_spatial.py`. It never sends a velocity or navigation goal.

## Navigation lifecycle, isolated ROS integration

`tests/probe_navigation.py` ran against a private fake Nav2 action server on
ROS domain 91, action `/panther_validation/navigate_to_pose`.
All five cases passed: succeeded, aborted, rejected, cancelled, timed out.
Each emitted exactly one completion callback with its matching action ID.
No goal was sent to the physical robot's Nav2 server.

Actual driving, obstacle avoidance, arrival accuracy and interruption during
physical movement remain to be verified on a complete map with an operator.

## Image growth and base image reuse

The Dockerfile diff against `upstream/main` adds five explicit ROS Humble
runtime packages to Panther. Each supports a runtime path exercised by the driver.

| Added package | Runtime use |
|---|---|
| `ros-humble-nav2-msgs` | Send and track `NavigateToPose` goals against the robot's Nav2 server |
| `ros-humble-lifecycle-msgs` | Check that the Nav2 navigator is active before sending a goal |
| `ros-humble-rcl-interfaces` | Read the controller's `cmd_vel_timeout` before arming continuous base control |
| `ros-humble-std-srvs` | Call the vendor SLAM reset and localization mode services |
| `ros-humble-tf2-ros` | Resolve map-frame localization and camera/IMU transforms |

Panther reuses the shared `ros-base` image, which builds on Humble's
`ros-base` and adds the shared audio interfaces. Apt reuses installed
packages that satisfy the requested versions. Explicitly declaring the
runtime dependencies lets the driver build against supported base revisions
whose installed package sets may differ. Keeping these declarations in
Panther confines any additional packages to this driver. The Nav2 stack
itself already runs on the robot, so the driver needs only its client
interfaces.

Missing or upgraded packages and their required dependencies can increase the
Panther image. The Dockerfile uses `--no-install-recommends` and removes apt
lists in the same layer. The source copies package the new runtime modules.
The PulseAudio discovery and vendor map mounts and the driver metadata do not
add image layers. The incremental byte count has not been measured in a
before-and-after build using the same base digest and architecture.

## Shared command freshness

Panther republishes accepted velocities until the earliest deadline set by the
command TTL, observation age, or watchdog. The driver needs that deadline in
monotonic time. `ControlSink` already owns freshness, so the shared change
returns the deadline on accepted outcomes and lets Panther opt into its
existing stricter timestamp bounds. Consumers that use the default options
keep their existing timestamp policy and apply callback signature. The
shared source is copied into existing images and adds no runtime dependency.
The shared tests exercise the deadline and the stricter checks without ROS.

## Local checks

Review follow-up (2026-11-21): 54 focused tests and 48 existing Panther tests
passed (102 total), and `scripts/check_service_yml.py unixai/panther` passed.
Regression coverage checks that `controlled_spatial.start` returns `ready`
while preserving detailed mapping status under `data`, and that audio, map
publisher and base-servo spawned entry points install `common.logsafe` before
child setup. These checks require no ROS installation or physical movement.
The log wrapper protects Python stdout/stderr; this is not a guarantee for
arbitrary native-library writes or a repair for existing Docker logs.
This follow-up adds no Docker packages, mounts or card declarations.

- Existing Panther regression suite: 48 passed.
- New focused tests: 19 passed (store/schema compatibility, exact tag lookup,
  stale pose/input rejection, map isolation, cancellation/timeout ownership,
  single-lidar relay, occupancy geometry and sensor/mapping binary payload).
- All 16 pre-existing MCP card declarations are identical to main.
- Python sources parse, YAML parses, `git diff --check` passes.
- Production image has not been rebuilt or deployed; Dockerfile includes the
  added message services and Nav2/TF runtime dependencies for the next build.

## Head gestures and shared head arbitration — 2026-12-21

- **Machine**: Beijing 3F UniX AI Panther Pro (`10.100.129.74`).
- **Tested image**: `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/unixai/panther:release.261218.49b9173` (commit `ef0c68f`), with `/work/config.yaml` temporarily set to `head_gesture.enabled: true` in the container. Demo video attached in PR #914: https://github.com/user-attachments/assets/0b9f5b27-c1fa-4171-b7e9-09e5b85bb35a
- **Controller & URDF findings**:
  - `ros2 param get /head_forward_position_controller joints` returned `['joint_head0', 'joint_head1']`.
  - Physical `head look` verification confirmed `+yaw_deg` (`joint_head0`) turns left and `+pitch_deg` (`joint_head1`) nods downward, matching the driver's channel mapping.
  - Live `/robot_description` reported `joint_head0` limits `[-19.94, 85.94] deg` (matching bundled `resource/panther.urdf` `[-0.349, 1.482] rad` = `[-20.0, 84.9] deg`), so symmetric yaw amplitudes `>= 20 deg` were correctly rejected by the URDF safety check (`joint_head0 target -20.00 deg is outside URDF limit [-19.94, 85.94] deg`).
- **Observed on canvas**:
  - `nod` (default `12 deg`): smooth nod without jitter; completion callback delivered.
  - `shake` (`15 deg`): smooth left/right shake within limits; completed cleanly.
  - `scan` (`15 deg`, `scan_hold_s=1.0 s`): `head_forward_position_controller` held its last setpoint steadily across each `1.0 s` pause with no drop/drift/rebound; returned to home and completed.
  - `reset`: completed from both deflected poses and when already at `(0, 0) deg`.
  - Mid-`scan` interruption via `head` `stop` (shared `_stop_head` path) stopped motion cleanly.
  - Mid-`scan` preemption via `head look` cancelled the gesture and smoothly transitioned without competing publishers.
  - Existing `head` card regression (`look`, `home`, `stop`) completed normally (`queued` -> completion) with no spurious `"previous head motion is still stopping"` errors.
- **Final-revision hardware verification — 2026-12-22**:
  - **Machine**: Beijing 3F UniX AI Panther Pro (`10.100.129.74`).
  - **Tested image**: `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/unixai/panther:release.261222.7fad4d0` (commit `f920c13`), running with shipped defaults (`plugins.head_gesture.enabled: true`, no container config patching).
  - **Observed on canvas**:
    - All three speed tiers (`low=0.3x/6 deg/s`, `medium=0.6x/12 deg/s`, `high=1.0x/20 deg/s`) executed smoothly and completed cleanly.
    - `reset` smoothly returned to home at `low` (`6 deg/s`).
    - Mid-gesture `cancel` from the `head_gesture` card dropdown stopped motion immediately.
    - Existing `head` card regression (`look`, `home`, `stop`, with `yaw_deg` schema bounds `[-19.9, 84.9] deg`) completed normally.
  - **Scope note**: post-`f920c13` edits are limited to gating `head_gesture` registration on `plugins.head.enabled`, removing the unread `"tool"` key in `active`, comments, tests, and this doc update — zero change to any motion, timing, limit, or controller-publishing code verified on `f920c13`. Runtime freshness/controller abort paths (`2.0 s` `/joint_states`, `3.5 s` controller cache — deliberate 2-missed-poll trade-off leaving the controller holding its last setpoint with `status="error"`), `CompletionGate` ordering, and registration-time fallbacks are covered by offline unit tests in `unixai/panther/tests/test_head_gesture.py`.
  - `plugins.head_gesture.enabled` is shipped `true` matching every other Panther motion card except continuous 50 Hz `servo`.

## Host static localization adaptation - 2026-12-23

- **Machine**: Beijing 3F UniX AI Panther Pro (`10.100.129.74`).
- **Hardware run on `ae319a3`** (one Panther, saved map): `load_map` returned `localized`; `navigate_to_tag` completed a 0.67 m goal with about 0.23 m overshoot; the next 3.6 m goal aborted about 0.7 m short. Self returns at base_link x 0.15..0.27, y -0.18..-0.08 passed the old `self_filter_box_m` and blocked the Nav2 controller and spin recovery.
- **Filter box change**: the wider box covers all 676 near-body returns in 10 recorded `/scan` frames. On image `release.261223.cfaf1de`, 10 `/scan` frames had zero near-body returns and `p0`/`p1`/`p2` goals completed, relying on temporary on-robot Nav2 parameters (`GoalAngleCritic.threshold_to_consider=0.2`, `vx_max=0.2`). **Building a new map is not verified on hardware yet.**
- **Navigation speed limit (2026-12-28, `d9aa4df`, image `release.261223.fde313d`)**: Nav2 `vx_max` 0.4 as shipped on the robot; `GoalAngleCritic.threshold_to_consider` still set to 0.2 by hand. Four consecutive goals completed without recovery and the operator saw no overshoot. Speeds are from logged poses; stop errors are the reported pose at rest against the tag.
  - `speed: 0.5` was rejected and no goal was sent.
  - `p0`, speed omitted, 0.7 m away: at most 0.15 m/s, stopped 0.04 m from the tag (about 0.23 m overshoot before this change).
  - `p1`, `speed: 0.2`, 3.8 m: 0.16-0.21 m/s, then about 0.15 m/s near the goal, 28 s, stopped 0.11 m from the tag.
  - `p2`, speed omitted, 3 m: about 0.4 m/s, then about 0.15 m/s near the goal, 18 s, stopped 0.14 m from the tag.
  - Back to `p0`, speed omitted, 6.8 m path: about 0.4 m/s, then about 0.15 m/s near the goal, 33 s, stopped 0.02 m and 4 degrees from the tag. A laser-to-map match put the robot 0.19 m from the tag, so localization error is larger than the reported stop error.
  - Long route `p0` to `p4`, default speed: 12.7 m in 44 s, stopped 0.07 m and 4 degrees from the tag (laser match about 0.15 m).
  - `stop_nav` at 0.40 m/s on the way back: navigation ended as `cancelled`, the base was still after 2.4 s, slid 0.49 m and did not move afterwards. A new goal from that point then completed, 7.0 m in 30 s. `stop_nav` uses normal Nav2 deceleration and is not an emergency stop.
- **New map (2026-12-28, same image)**: `start_mapping` switched the host to mapping mode, a small area was driven by keyboard teleoperation, and `stop_mapping` saved and archived the map and switched back to static localization. The archived `free_thresh` is 0.196 and the vendor original stayed 0.25. `load_map` of the new map returned `localized`, with the reported pose 0.18 m and 1 degree from a laser match. After `tag_place`, `navigate_to_tag` returned to the tag over 2.6 m, stopping 0.03 m and 1.5 degrees from it. Walls near the start were drawn twice in places, so mapping drift is visible even on this small map.
- **Filter box correction (after these runs)**: the box used above, x -0.225..0.28 and y -0.325..0.325, did not match the chassis. The vendor `mh3_movebase` mesh spans x -0.277..0.277 and y -0.227..0.227, so the box is now x -0.28..0.28 and y -0.23..0.23. In 90 live `/scan` frames no near-body return fell outside it. On `d4b26e1` (image `release.261228.d4b26e1`), `load_map` of the new map with the shorter waits returned `localized`, and `navigate_to_tag` completed without recovery, stopping 0.17 m and 2 degrees from the tag. It took 7.0 m and 53 s for a goal 2.9 m away, see the next item.
- **Known detour on a repeated goal**: the `RotationShimController` plugin installed on the robot skips its initial turn when a goal lies within 0.1 m of the previous path's end, whatever the robot's current pose. MPPI then has to turn while driving. In the Nav2 log of 2026-12-28 this matched all 9 goals: 7 new goals turned first, 2 repeated goals did not. The threshold is compiled into the plugin, which is not in this repository.
- **After these runs**: `start_mapping` now also rolls back when the host mode switch itself fails and waits 8 s for the mapping service, and `unload_map` switches the host to idle. **These two changes are not verified on hardware yet.** In the recorded mapping run the mapping service was ready about 0.6 s after its node started.
- **Not tested**: routes longer than about 13 m, and passages narrower than about 0.9 m.
- **Covered offline**: host socket detection and `/unix_slam/*` fallback when absent; `_host_mode` protocol, empty-reply, `ok: false`, and connection errors; `list_maps`; `load_map` (success without `_call`, unknown map, switch failure clearing `active_map` and blocking navigation, unsettled `_localize` returning `localizing` and blocking navigation); `start_mapping` (duplicate, missing-scan, and active-nav guards; switch to `idle` on failure; combined error when that also fails); `stop_mapping` (archive-before-switch order, missing `<name>.yaml` guard, switch-failure cleanup); archived `free_thresh` clamping (`0.25 -> 0.196` leaving vendor original and `0.196` untouched); and `unload_map`.

## Closed-loop relative base motion (`loco_relative_move`) — 2026-12-24

- **Machine**: Beijing 3F UniX AI Panther Pro (`10.100.129.74`).
- **Tested image**: `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/unixai/panther:release.261223.65d5c5a` (commit `65d5c5a`), running with shipped defaults (`plugins.loco_relative_move.enabled: true`, `movebase3_drive_controller` active, `/cmd_vel` matched, `/odom` fresh).
- **Measured quantitative moves (body frame, pure `/odom` closed-loop, no obstacle avoidance)**:
  - Forward `+0.50 m` (`slow`, `panther_relmove_35bcbbd4b17b`): actual `x=0.4888 m, y=0.0006 m, yaw=-0.17 deg`, error **`1.12 cm` / `0.17 deg`**, `0` corrections, `5.18 s`, `stop_confirmed=true` (11 zeros).
  - Backward `-0.50 m` (`normal`, `panther_relmove_58d12c644b3c`): actual `x=-0.4867 m, y=0.0006 m, yaw=-0.42 deg`, error **`1.33 cm` / `0.42 deg`**, `0` corrections, `3.95 s`, `stop_confirmed=true` (11 zeros).
  - Strafe left `+0.20 m` (`normal`, `panther_relmove_0d8441c7c274`): actual `x=0.0008 m, y=0.1894 m, yaw=-0.39 deg`, error **`1.07 cm` / `0.39 deg`**, `0` corrections, `3.05 s`, `stop_confirmed=true` (11 zeros).
  - Strafe right `-0.20 m` (`normal`, `panther_relmove_d5baeed7acf7`): actual `x=0.0001 m, y=-0.1896 m, yaw=0.01 deg`, error **`1.04 cm` / `-0.01 deg`**, `0` corrections, `3.34 s`, `stop_confirmed=true` (10 zeros).
  - Rotate left `+90 deg` (`normal`, `panther_relmove_dfb167ed4462`): actual `x=0.0003 m, y=-0.0069 m, yaw=90.16 deg`, error **`0.69 cm` / `-0.16 deg`**, `0` corrections, `5.30 s`, `stop_confirmed=true` (10 zeros).
  - Rotate right `-90 deg` (`normal`, `panther_relmove_ae6cd3fb4cdd`): actual `x=0.0020 m, y=0.0008 m, yaw=-89.57 deg`, error **`0.21 cm` / `-0.43 deg`**, `0` corrections, `5.21 s`, `stop_confirmed=true` (11 zeros).
- **Arbitration, interruption & canvas UI**:
  - Calling `base_drive.move` while `loco_relative_move` (`panther_relmove_85c1d26da7d2`, `x=0.5, slow`) was running was rejected via `_base_gate` (`loco_relative_move owns the chassis; stop it and confirm zero velocity first`).
  - Calling `loco_relative_move.stop` 1 s into that move halted cleanly at `x=0.0969 m` (`status=cancelled`, `reason=cancelled_by_request`, `stop_confirmed=true`, 11 zeros, `1.74 s`).
  - Verified `loco_relative_move` card rendered and dispatched on the Web Canvas (`panther_relmove_5ac124725225`).
- **Final-revision hardware verification — 2026-12-24**:
  - **Machine**: Beijing 3F UniX AI Panther Pro (`10.100.129.74`).
  - **Tested image**: `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/unixai/panther:release.261224.eebd8c1` (commit `d07025d`), running with shipped defaults (`cmd_vel_timeout <= 0.5 s` check passed on `start`, `DEFAULT_POS_JUMP_SLACK_M=0.05 m`, `DEFAULT_YAW_JUMP_SLACK_DEG=5.0 deg`, speed-scaled stall budget `max_stall_travel_m=0.40 m` / `0.8 s` floor):
    - Forward `+0.50 m` (`normal`, `panther_relmove_4d2c5a9f82f8`): actual `x=0.4886 m, y=-0.0009 m, yaw=-0.31 deg`, error **`1.14 cm` / `0.31 deg`**, `0` corrections, `settled=true`, `3.99 s`, `stop_confirmed=true` (11 zeros).
    - Backward `-0.50 m` (`normal`, `panther_relmove_cc9844e337b3`): actual `x=-0.4905 m, y=0.0006 m, yaw=-0.48 deg`, error **`0.95 cm` / `0.48 deg`**, `0` corrections, `settled=true`, `4.41 s`, `stop_confirmed=true` (11 zeros).
    - Fast forward `+0.30 m` (`fast`, `panther_relmove_41630b0949b3`): actual `x=0.2912 m, y=0.0 m, yaw=0.04 deg`, error **`0.88 cm` / `-0.04 deg`**, `0` corrections, `settled=true`, `3.55 s`, `stop_confirmed=true` (10 zeros).
    - Fast backward `-0.30 m` (`fast`, `panther_relmove_d57052a54f1e`): actual `x=-0.2890 m, y=-0.0001 m, yaw=0.06 deg`, error **`1.10 cm` / `-0.06 deg`**, `0` corrections, `settled=true`, `3.15 s`, `stop_confirmed=true` (11 zeros).
    - Strafe left `+0.30 m` (`normal`, `panther_relmove_2285ad35b006`): actual `x=0.0006 m, y=0.2915 m, yaw=-0.45 deg`, error **`0.86 cm` / `0.45 deg`**, `0` corrections, `settled=true`, `3.37 s`, `stop_confirmed=true` (11 zeros).
    - Strafe right `-0.30 m` (`normal`, `panther_relmove_e0715bdd8638`): actual `x=0.0004 m, y=-0.2876 m, yaw=0.12 deg`, error **`1.24 cm` / `-0.12 deg`**, `0` corrections, `settled=true`, `3.08 s`, `stop_confirmed=true` (11 zeros).
    - Rotate left `+90 deg` (`normal`, `panther_relmove_06f913491804`): actual `x=0.0033 m, y=-0.0025 m, yaw=89.64 deg`, error **`0.42 cm` / `0.36 deg`**, `0` corrections, `settled=true`, `6.18 s`, `stop_confirmed=true` (11 zeros).
    - Rotate right `-90 deg` (`normal`, `panther_relmove_170325ad4e22`): actual `x=0.0006 m, y=0.0002 m, yaw=-89.63 deg`, error **`0.06 cm` / `-0.37 deg`**, `0` corrections, `settled=true`, `5.27 s`, `stop_confirmed=true` (11 zeros).
    - Cross-card `base_drive.stop` preemption (`panther_relmove_b6d4f6b9bd77`, `x=0.5, slow` -> `base_drive.stop` at 1 s): halted at `x=0.0761 m`, returning `state=idle, stopped=true, stop_confirmed=true, reason=cancelled_by_base_drive` (11 zeros, `1.57 s`).
    - Sub-tolerance `move(x=0.02, y=0, yaw_deg=0)` previously confirmed on `b02e76c` (`release.261224.5db1e1c`): returned synchronously `state=idle, noop=true, requested_below_tolerance=true, stop_confirmed=true` without commanding motion.
  - **On-site Master acceptance — 2026-12-25**: verified live on Beijing 3F Panther Pro (`10.100.129.74`) with image `release.261224.645e70a` (commit `1d30819`) via Web Canvas and MCP; the only post-acceptance change is renaming the public cancel action from `cancel` to `stop_move` (and updating `x-hooks`) to match `unitree/g1`, `agilex/bunker-mini`, `rokae/helios`, `noetix/bumi`, and `primebot/q1`.

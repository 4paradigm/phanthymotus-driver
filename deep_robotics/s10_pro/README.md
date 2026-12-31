# S10 Pro driver

This is the final S10 Pro bundle. It combines the upstream isolated ROS reader
and skeleton mapping with the validated native TCP control cards, ACP
completion callbacks, four camera lanes, split raw/map LiDAR streams, lights,
charging and navigation.

| Card | Input | Output |
| --- | --- | --- |
| Battery | `/BATTERY_DATA` (`drdds/msg/BatteryData`) | `soc`, `soh`, `current`, `voltage`, `cell_vol`, `temperature`, `cycle` as JSON |
| Joints | `/JOINTS_DATA_10HZ` (`drdds/msg/JointsData`) and `/IMU` | `joints_info` JSON with joint names/angles/speeds/torques/temperatures; `joints` skeleton with 16 joints and IMU orientation |
| Cameras | AOS RTSP streams on `10.21.33.103:8554` | Four JPEG streams on the existing `camera_front`, `camera_rear`, `camera_left`, and `camera_right` topics |
| `camera_front_depth` | Front RGB, `/LIDAR/POINTS` and automatically loaded robot-specific calibration | One completed front-view depth stream on `/{namespace}/camera_front/depth`, `image/depth-zlib`, 640x480 uint16 millimetres |
| LiDAR | 22 historical/live PointCloud2 candidates; `/ACCUMULATED_POINTS_MAP` remains the map source | Split `lidar_cloud` and `lidar_map` `sensor/pointcloud` streams with bounded latest-frame workers; only one fresh cloud source is active at a time |
| IMU | `/IMU` (`sensor_msgs/msg/Imu`) | Tianyi-style JSON preview and a `motus.imu/1` six-axis stream for future visual-inertial odometry |
| `loco_servo` | `control/velocity` (`motus.control/1`, twist) | bounded continuous velocity commands to the native S10 TCP controller; dry-run by default |
| Odom | `/MOTION_INFO`, optional LIO and the existing body IMU feed | `state/odom` with measured body velocities, followed by a `data/json` motion snapshot |
| `mic` | AOS ALSA capture device, local or SSH-forwarded | `/{namespace}/mic/audio`, `audio/pcm-16k` (`audio_msgs/msg/AudioChunk`), for the Perception ASR card |
| `speaker` | connected `audio/pcm-16k` input topic | plays TTS PCM on the AOS ALSA playback device, locally or over SSH |

The microphone captures mono S16LE at 16 kHz in 32 ms frames and publishes
independently of ASR. It starts with the driver bundle and can also be
started/stopped from its card. Connect its `/{namespace}/mic/audio` output to
any compatible audio consumer. The speaker subscribes to the topic supplied by
the canvas and does not require TTS; it accepts both `audio/pcm-16k` and
`pcm_16k_16bit_mono` AudioChunk markers, including the Agent Core
`/remote_control/mic` stream. It ignores the audio end-of-stream marker.
`S10_AUDIO_MODE=auto` uses local ALSA when the configured AOS address is
bound on this host (onboard deployment), otherwise it runs `arecord`/`aplay` on
AOS over SSH (external Jetson deployment). The default AOS endpoint is
`10.21.33.103`, with `user` and the configured S10 SSH password; override with
`S10_AUDIO_SSH_HOST`, `S10_AUDIO_SSH_USER`, and `S10_AUDIO_SSH_PASSWORD`.
Capture and playback both default to the verified AOS onboard codec
`plughw:CARD=rockchipes8388,DEV=0` (ALSA card 0); the USB `Speaker` device is
playback-only on this robot. These device settings are used in both local and
SSH modes; override them independently when the AOS card names differ.
On each mic start, the driver selects the ES8323 differential mic PGA inputs,
enables `Main Mic`, and sets both capture-channel gains to +12 dB (ALSA step 4).
It captures both hardware channels and publishes the stronger right channel as
mono PCM; an AOS speech check measured roughly 3x the RMS on the right channel.
The driver reads the codec's low-level noise-gate state and turns
the gate off only when it is enabled; an already-disabled gate is left alone.
The AOS factory ALSA state selected Line 1 and enabled a gate that reduced the
published signal to near-zero; `mic info` includes latest-frame PCM peak, RMS,
and nonzero-sample ratio plus a rolling 3.2-second peak/RMS/nonzero ratio to
distinguish live audio from a silent input after a short speech test.
The mic bridge keeps at most four 32 ms frames (128 ms) and replaces the oldest
queued frame if its publisher falls behind. Raw `arecord`/SSH output has no
hardware capture timestamp, so mic messages use a pipe-arrival estimate in
the header and consumers must treat capture time as untrusted. `mic info` reports bridge
frames dropped during the current capture session.
`S10_AUDIO_CAPTURE_DEVICE` and `S10_AUDIO_PLAYBACK_DEVICE` override the
respective ALSA devices. Set `S10_AUDIO_MODE=local` or `ssh` to force a mode.
Deployment maps `/dev/snd` for local operation; external operation transports
PCM over SSH and does not use the Jetson's unrelated local sound card.

`model` returns a mesh-free kinematic URDF used by the joint renderer. It has
the 16 actuated joints and limits, but deliberately no STL dependency. A fixed
arrow marks mechanical +X/front. The source joint order and angle mapping live
in `s10_skeleton.py`.
The skeleton represents posture and does not track global translation.

Battery values retain the vendor message units: voltage is 10 mV and current
is signed 10 mA. `soc` is percent. Missing SOH and cell voltages remain null or
empty. Both IMU ports omit temperature. Missing or invalid IMU source time
prevents an algorithm packet. Point coordinates remain in the input LiDAR frame;
there is no mounting transform, temporal accumulation or object recognition.
Joint latency and LiDAR coordinate refinements remain separate local work.

Motion and lighting use the vendor `basic_server` JSON framing on port `30003`.
The deployed S10 service currently uses plain TCP (`S10_BASIC_SERVER_TRANSPORT=tcp`)
because the execution startup gate below ensures TLS is disabled before use.
The TLS client options remain available for standalone diagnostics; they do not
override the execution gate. In TLS mode the client verifies the `server.local`
endpoint using the S10 certificate SHA-256 pin in `config.yaml`; deployments can
override the name/pin or provide a CA with `S10_BASIC_SERVER_TLS_CA`. The robot
server requests a client certificate, so set `S10_BASIC_SERVER_TLS_CLIENT_CERT`
and `S10_BASIC_SERVER_TLS_CLIENT_KEY` to the vendor-issued identity files.
Motion uses native S10 commands and reports long-running completion through
`/api/acp/complete`; locomotion movement accepts `yaw_rate_deg_s` in degrees per
second and a bounded duration. Head and tail lights are independent cards.
When Agent Core starts an execution card (`loco`, `loco_servo`, navigation,
charging, or a light) for real execution, the driver checks AOS `robot_server` TLS state first by
SSH and runs the vendor's guarded `Network.toml` procedure. If SCE confirms TLS
is already disabled, startup proceeds without restarting the service. If the
procedure cannot confirm plaintext or reports that the robot must be rebooted,
the card start fails with the reason shown in the frontend; no execution command
is sent. After a successful check, this driver uses TCP for basic_server.
Dry-run loco_servo skips this transport handshake.
`loco_servo` is the streaming counterpart for visual navigation policies. It
subscribes on Core domain 42 through a loopback-only bridge process. The card defaults to dry run. Start/restart preserve the settings saved by the
card; action schemas carry no stale defaults that could overwrite the gear form.
Explicitly set `dry_run=false` to enable native output; real motion still
requires `S10_MOTION_ENABLED=1`. Dry run validates and counts input without
checking/changing the native transport, entering a mode/gait or writing velocity.
Live startup first waits up to 10 seconds for the Core process to create its DDS
subscription. After transport and subscriber setup, the driver requests navigation
mode (`Mode=1`) and navigation-flat gait (`GaitParam=0x3002`). It waits up to
15 seconds for fresh gait feedback and, on firmware reporting
`BasicStatus.ControlUsageMode`, fresh mode feedback. A system that reports only
DDS gait and posture can confirm the gait; its mode change remains unverified.
Only then does the card admit newly stamped commands. Stop or pause cancels
preparation. After a failed or cancelled transition, the card attempts to
restore known prior settings and reports unresolved fields as `restore_pending`.
Motion remains gated while recovery is pending. Missing, stale (over one
second) or non-standing `MotionState` (other than `1` or `17`) holds/refuses
motion.

The card gear and `config`/`start` actions expose:

| Setting | Default | Effect |
| --- | --- | --- |
| `dry_run` | true | Check, shape and count commands without native output |
| `speed_preset` | normal | Forward/backward caps of 0.30 (slow), 0.60 (normal), and 1.00 (fast) m/s |
| `rotate_only` | false | Advertise zero translation limits and execute yaw only |
| `linear_acceleration` | 0.3 | Nominal m/s² at 10 Hz for vx |
| `angular_acceleration` | 2.0 | Nominal rad/s² at expected10Hz |
| `wz_limit` | 1.0 | Execution yaw cap, rad/s; does not multiply commands |
| `min_vx` | 0 | Measured minimum stable speed, planner metadata only; no forced speed floor |
| `min_wz` | 0 | Minimum stable yaw magnitude for Navi in either direction (rad/s), from 0 to `wz_limit`. Zero disables the floor. Restart Navi to read a change. |

Presets set the declared and enforced `vx` operating limit below the native
1.67 m/s ceiling. The servo declares both `vy` bounds as zero and rejects
commands containing lateral motion. Saved cards may still provide `min_vy`,
which is read as zero. The native yaw ceiling is 1.0 rad/s. Restart Navi after
changing a preset so it reads the new descriptor.

A short S10 Pro test in gait `0x3002` on 2026-11-27 showed lateral
displacement in both directions at 0.12 m/s and almost none at 0.06 m/s.
Both settings also produced forward travel. At the 0.12 m/s planning
floor, the box-detour simulation stalled.

The servo descriptor estimates the footprint in `base_link` at `half_width: 0.25 m`
and `half_length: 0.31 m`. [DEEP Robotics lists a standing width of approximately 0.40 m](https://www.deeprobotics.cn/products/detail/2.html);
the bundled `resource/S10_kinematic.urdf` collision geometry spans about
0.3994 m laterally (`±0.1997 m`) and 0.6174 m longitudinally (`±0.3087 m`,
wheel-to-wheel) in the nominal standing pose. The estimate adds 0.05 m per side
to `half_width` for gait sway and rounds `half_length` up to 0.31 m. Navi
adds its configured clearance on top. The dimensions of the robot during gait
and with payloads require separate measurement.

Configuration changes stop old real motion before applying settings, reset the
confirmed output baseline to zero and require newly stamped commands. Pause and
resume also reject pre-transition commands. Acceleration is a nominal per-frame
slew limit, not a verified physical acceleration controller; an explicit zero
axis stops immediately, including stopping forward travel while still turning.
The S10 receive watchdog sends zero when a reader tick sees 1000 ms or more
without an applied command. The reader polls every 50 ms. The descriptor caps
command TTL at 1000 ms. The reader sends zero at the first poll after an applied
command reaches its effective TTL or its observation reaches 1000 ms, whichever
comes first. Time already elapsed before receipt counts against both limits.
The watchdog counts a strike after 1000 ms without an applied command. Incoming
commands also have to pass sequence/priority arbitration and base ownership checks.
Runtime permission revocation disarms the stream and sends zero.

A rejected/failed native zero remains `stop_pending`, even after disarming.
The reader retries zero until the native send succeeds. Explicit locomotion and
navigation actions return `STOP_UNCONFIRMED` if their handoff zero fails.
Explicit stop requests remain available during preparation and handoff.
This confirms a BasicServer send, not a measured physical standstill.
Dry-run changes and restarts cannot hide a failed stop; status remains paused and
reports the stop error. `info` reports effective settings, the descriptor,
accepted/dry-run/refused counters and the last command verdict/output. Settings
persist across stop/start; canvas/deployment configuration supplies them again
after container recreation. `loco_servo` in config.yaml contains the defaults.
The `navigation.route` action sends a sequence of up to 64 vendor `Item` targets
in one native task request; each point has map coordinates, yaw, and point type,
while the route shares gait, speed, direction, obstacle, and navigation mode.
ACP assigns `base` to `loco`, `loco_servo`, navigation, and charging, and `map`
to navigation and map management; lights and speaker use independent `head_light`,
`tail_light`, and `mouth` resources. Long-running locomotion and navigation calls
return unique `action_id` values and post one terminal completion. A zero-duration
loco command is a synchronous stop and creates no ACP pending action. The continuous
servo has no ACP completion because it is a persistent stream: navigation pauses it
before taking the base, and the servo refuses to start while a navigation task owns it.

## S10 Pro relative motion (`loco_relative_move`)

**Experimental; this revision has not passed hardware acceptance.** Earlier
IMU-only trials showed unintended translation. Do not repeat them without
investigating the cause. `loco_relative_move.allow_live` is false
in `config.yaml`. By default movement requests return `LIVE_DISABLED`; this is
not a simulated success. Even with live motion enabled, `rotation_test_only`
restricts this card to 5–15° per `rotate` request in either direction, caps the
command at 0.20 rad/s, uses a 5 s deadline and blocks `move`. Only an explicit
configuration boolean `false` removes this restriction. Both modes also require
`S10_MOTION_ENABLED=1`. For a supervised rotation trial, use a robot-local copy
of the image config via `CONFIG_PATH` with `allow_live: true`, `rotation_test_only:
true` and `lio_enable_command: null`. Remove the override after the trial.
Check both flags via `status`; the limits do not apply to other chassis cards.
`rotation_test_bias_m_s: [vx, vy]` is a robot-local standing offset for supervised
rotation trials only. Full motion never inherits it. `standing_bias_m_s` requires
a separate calibration against a fixed reference for that robot and gait.
Leave unset unless stationary and repeatable in this gait; never estimate it
from a moving robot. Slow steady translation cannot be ruled out by velocity
alone. The optional check requires 11 consecutive standing navigation-flat
samples spanning at least 0.4 s, offset magnitude ≤0.045 m/s, raw speed <0.05 m/s,
residual ≤0.008 m/s and |yaw rate| <0.02 rad/s. Before driving and while settling,
these optional checks also require ≥4 poses spanning ≥0.4 s on one LIO segment,
within 1 cm / 0.5° of the latest pose. They never change published velocities or
subtract an offset from the unexpected-motion guard.

From rest, execute `stand_up` first, wait for `standing_confirmed`, then execute
`prepare` to select navigation mode and gait. `move` and
`rotate` never invoke it or start LIO. All LIO service writes are disabled
by default. The card does not plan paths or
avoid obstacles. It shares `loco`'s 10 Hz
velocity worker, not a second TCP connection. No canvas input wires are needed.

**Safety model.** `common.motion.relative.MotionSafety` checks one pose with
one `odom_stamp`, one yaw and speed limits derived from the job speeds. The
S10 samples MotionInfo velocity, body IMU and LIO independently. A fresh IMU
must not advance the LIO clock or count the same velocity report twice. LIO
source/segment continuity, separate heading increments, launch confirmation
and post-zero pulse checks also determine which limits apply. Combining them
under one timestamp would hide stale channels or miscount repeated samples.
The S10 therefore keeps the checks local rather than fabricating a shared
odometry sample. Any future extraction must preserve those timing semantics.

| Action | Contract |
| --- | --- |
| `stand_up` | Step 1, `confirm=true`: stand once if resting, then verify standing and quiet feedback for 0.5 s. No mode, gait, LIO or velocity writes. |
| `prepare` | Step 2, `confirm=true`: requires standing. Select navigation mode and navigation-flat gait, then verify stationary feedback and stable LIO. Optional shared LIO start requires deployment permission. No posture or velocity writes. |
| `move` | `x_m` positive forward / negative backward, magnitude 0.1–3 m along the initial body X axis. Optional `yaw_deg` follows a settled move when explicitly enabled (see below). Lateral motion is unsupported. A nonzero legacy `y_m` is rejected, never silently converted into an X move. |
| `rotate` | `angle_deg` positive left, negative right, magnitude 5–360°. Heading only, not a return to the starting position. After verified response and settling, IMU and LIO must both finish within 3° of the target. No translation commands or position correction. Independent motion safety limits remain active. |
| `status` | Current or last action, ID, `speed`, `stage`, `corrections`, `settled`, `pose_source`, measured displacement and IMU angle, `error_m`, `error_deg`, `lio_yaw_deg` and `peak_turn_drift_m`. `stop_pending` means the final zero could not be sent. |
| `check_rotation` | Read-only snapshot of permissions, base ownership, worker and first feedback blocker. `ready` is not an authorization or a substitute for field safety checks. The actual request rechecks all gates. |
| `check_lio` | Read-only, including with live motion disabled. Reports `/LIO_ENABLE` discovery (not activation), selected publisher and last raw receipt age for each LIO topic. `no_frames` means no callback since discovery. `lio_ready` requires a continuous, fresh control pose, not just DDS discovery. It does not indicate chassis readiness. |
| `enable_lio` | Explicit `confirm=true` schedules a bounded readiness check. Requires a verified `lio_enable_command` in deployment configuration (default `null`, independent of `allow_live`). Never accepts a command from the caller. |
| `stand_down` | Explicit `confirm=true` only, while idle and stationary on flat gait. May follow `stand_up` directly without `prepare`. Send at most one posture command and confirm fresh low posture and quiet feedback for 0.4 s. No write if already resting. Use `stand_up` then `prepare` before moving again. |
| `stop_move` | Stop or cancel only this card, or retry its failed zero. Never change posture implicitly. Both interrupt hooks call it. `loco.stop_move` also interrupts this worker. |

**Experimental combined move (off by default; [supervised test results](VALIDATION.md)).**
`allow_move_rotate: true` in full mode exposes `yaw_deg` on `move`, as in
[Panther #1029](https://github.com/4paradigm/phanthymotus-driver/pull/1029).
[Q5 #1050](https://github.com/4paradigm/phanthymotus-driver/pull/1050) also
uses one `move` and base owner. Unlike those controllers, this is **not** a
final XY/yaw pose goal. On S10 a turn physically moves the chassis. For
example, `{"action":"move","x_m":0.3,"yaw_deg":30,"speed":"normal","confirm":true}`
means forward 30 cm, settle, then turn left 30° relative to the heading at
the waypoint. Allow room for the entire turn and subsequent drift. No lateral
command, continuous arc, automatic trim or final XY correction is requested.

- Missing or zero `yaw_deg` retains the old straight move. Nonzero requires
  both 0.1–1 m absolute X and 10–90° absolute yaw. Both are validated before
  the first write. Use `rotate(angle_deg)` for pure turns. Disabled or
  restricted deployments never silently execute the straight part alone.
- `translate` → `handoff` → `rotate`: one ID, one 50 s deadline, one terminal
  ACP. Translation must settle within 5 cm and satisfy strict turn admission,
  then a zero write must succeed. `turn_ready_waited` records whether zero was
  held for stricter feedback within the original settling budget. No relaxed
  settling sample alone can authorize a yaw write.
  Await distinct feedback received after that write for at most 350 ms at
  zero, on the original LIO stream and segment. Movement >1 cm, heading change
  >0.5°, loss of stationarity or feedback faults abort the handoff. Cancel
  prevents any further segment. Both turn headings must settle within 3°.
- `status`/ACP `segments` holds each leg's measurements. On `motion_result`,
  `target`, `measured`, `unit` refer to the current leg. `move_error_m` is
  waypoint error, `turn_drift_m` is additional displacement from that point,
  `net_x_m`, `net_y_m`, `net_imu_deg`, `net_lio_deg` are relative to the original
  start. `target_met` is not a stop acknowledgement. Combined raw events use
  `motus.motion_event/2` and include `segment`; single actions retain v1.

**Canvas actions.** Hidden fields may still be posted. Posture actions, `prepare` and `enable_lio`
ignore old targets and speed; `move` ignores hidden `angle_deg`, `rotate` ignores
old distances and `yaw_deg`. Only the selected action can run; explicit boolean `confirm=true`
is still required. Remove and re-add an old card if the Y input remains visible.
Repeating the same setup action while running reports the current stage and `current_action_id`
without a second action or callback. A click within 2 s after termination returns
`debounced` with the last outcome and `retry_after_ms`; an unacknowledged posture
or mode/gait command retains its original wait window. Later requests recheck
live feedback, skipping already satisfied steps. A successful `stand_up` allows
an immediate `prepare` without this debounce; it never starts step 2 automatically.

**Shared LIO commissioning.** This driver does not change the AOS boot sequence.
For S10 Pro LIO 1.0.19, a single `/LIO_ENABLE` (`drdds/srv/StdSrvInt32`) request
with integer `command=1` was verified to restore both streams on a stationary
robot. This is the only accepted value of `lio_enable_command`; `null` disables
all writes. Do not opt in if another task or operator manages LIO.

Mode changes can stop an active stream. For a supervised session, set
`lio_enable_command: 1`, `lio_enable_on_prepare: true` and leave
`lio_enable_on_start: false` in the robot-local `loco_relative_move` section.
This checks LIO **after** the final mode/gait change, with `prepare` still
owning the base. Without this opt-in it waits for externally managed poses.
Standalone `enable_lio` is a scheduling request, not an ACP action. Poll
`check_lio.request` for service progress and `check_lio.lio_ready` for usable
poses; scheduling or service success alone does not mean localization is ready.
Standalone `enable_lio` or startup opt-in uses a 250 ms ROS
timer. Do not combine those with prepare-time enabling: all three share one
write budget. No startup request or `prepare` is implicit in a motion action.

`check_lio.request` reports `waiting` and its reason. Before writing, the driver
checks the exact service type, one publisher each for both LIO topics and
`/MOTION_INFO`, no incoming LIO frames for 3 s, fresh clear `Charge`/`HES`,
advancing motion feedback and the last 20 samples (<0.05 m/s and <0.02 rad/s).
Historical pre-switch timestamps do not prevent detecting a stopped stream.
An occupied base, detected movement, emergency stop, charging or incoming frames
prevent the write. `stop_move` cancels an unsent request. Repeated calls do not
extend the deadline. On `timeout` no request was sent; after resolving the cause,
issue a new explicit request. There is no indefinite background retry.

At most one service write is attempted per driver instance. `pending`, `replied`
(raw `vendor_result`) or `unconfirmed` (exception or no reply in 6 s) describe
transport only. Only `check_lio.lio_ready` verifies continuous, fresh poses.
No disable, reset or retry after ambiguous delivery is sent.

Both `stand_up` and `prepare` require live permission, exclusive control, clear `HES` and `Charge`,
valid IMU and motion feedback, and a battery report no older than 5 s with at
least 5% remaining (a Driver threshold, not a vendor operating recommendation). Use only on clear level
ground, unplugged, under supervision. The observed resting state 0 requires
fresh low height and gait 0; unknown postures are rejected. Each missing
step is sent once, in order, only after stable feedback. `status.stage` shows
`stand_up`, `verify_standing`, `standing` for step 1 and `mode`, `gait`, `lio`
or `ready` for step 2. Each action has a 20 s setup budget. No command
is repeated. If the robot is down, `prepare` returns `STAND_UP_REQUIRED`. The subsequent LIO check has 30 s. Completion requires 1 s of post-setup poses
on one continuous segment within 1 cm and 0.5°. A service reply alone never
completes preparation. Timeout, cancellation or lost feedback stops subsequent
steps. `stand_down` does not require a minimum battery level or a fresh battery
report, including during posture verification. It shares the live, posture and ownership checks
and never preempts a moving chassis. On ordinary flat gait it requires fresh
IMU and MotionInfo, using the all-gait speed history for a calibrated machine;
it does not start LIO or write mode/gait. The navigation-ready path keeps its
fresh LIO check. Assist mode, stair gaits and mode/gait changes before the
write are rejected. A pending descent
blocks another relative request for up to 15 s if interrupted. `stop_move` cannot
undo an already sent posture or setting command;
there is no automatic rollback or stand-down. Use hardware emergency stop
if necessary. Recheck `check_lio` and `check_rotation` after preparation.

`move` and `rotate` additionally require explicit boolean `confirm=true`, stationary
standing feedback, freshly reported navigation mode and navigation-flat gait,
clear `HES` and `Charge`, and exclusive control of the base. Stop any other
controller first. Both actions require valid stamped `/MOTION_INFO` velocity
and `/IMU` attitude, plus a continuous LIO pose pair from the reader below.
The controller measures displacement relative to the initial LIO heading,
not cumulative mileage, commanded velocity or double-integrated acceleration.
`NO_CONTINUOUS_LIO` blocks both actions even after an earlier successful preparation.

Both accept an optional `speed` tier. Linear/angular caps are `slow` 0.10 m/s
and 0.25 rad/s, `normal` (default) 0.15 and 0.30, `fast` 0.20 and 0.40.
Restricted trials retain the previous slow ceiling of 0.18 rad/s.
The trial cap applies even to `fast`. Translation ramps from zero. Rotation
uses the yaw-only plan below. Translation and restricted trials apply
proportional and braking-distance limits. Within the last **20 cm or 12°**
respectively, a second cap scales the tier by remaining distance or angle
divided by the zone size (clamped to 30–100%). These caps do not apply to
full-mode turns and are not calibrated stopping distances. Translation includes a
small heading correction (≤0.08 rad/s) only when IMU and LIO agree on drift
direction. Y is always zero, including during heading correction and trims.
On `rotate`, `heading_target_met` is null before the stationary angle check
(including early guard stops), then true or false. Use `turn_displacement_m`
for measured displacement (`error_m` is retained as a legacy alias on turns).
The translation accuracy setting never determines heading success. A guard
abort still ends the action in error regardless of the instantaneous heading.
For translation, `actual_y_m` is a drift measurement only: more than 5 cm of cross-track error
aborts a move (`LATERAL_DRIFT`). Rotation always commands X=Y=0. The initial radial limit is 5 cm. In full mode only, after a verified yaw
response and at least 2° of signed progress on both IMU and LIO within that
limit, the active radial limit stays 40 cm up to 20° and then grows as
`0.40 + 0.45 * radians(abs(target_deg) - 20)` metres. This experimental
threshold is ≈0.95 m at 90°, ≈1.66 m at 180° and ≈3.07 m at 360°.
It is neither measured travel nor a physical stopping bound. This is a workspace guard, not a precision
target: allow room for the whole body, additional drift and post-stop movement.
Restricted trials keep 5 cm. The active `turn_drift_limit_m` normally freezes
at zero. For a full-mode turn ≤15° with confirmed motion and ≥2° signed IMU
progress before zero, a lagging LIO can corroborate the turn within 250 ms
of zero. Both fresh headings must then show ≥2° progress and be within final
tolerance while still inside 5 cm. Only then is a 10 cm coast-only radius
allowed. Exceeding the active limit aborts (`ROTATION_DRIFT`) even during settling. This guard is
not a physical travel limit; it cannot eliminate sensor delay or coasting.

`motion_response` compares the preceding primary command with fresh
`/MOTION_INFO` X or yaw rate. Normally it requires two consecutive same-direction
reports outside the standing deadband (0.03 m/s or 0.05 rad/s; with verified
standing calibration, 0.015 m/s X residual or 0.02 rad/s). During a turn,
two same-direction yaw pulses separated by quiet samples also count if within
0.6 s, with no intervening opposite pulse and ≥0.5° of same-direction change
on **both** IMU and LIO between pulses. `turn_pulse_pairs` counts these pairs,
not physical footfalls. Two consecutive opposite reports abort (`MOTION_REVERSED`)
except for one conflicting weak pair per confirmed forward move: both reverse
residuals ≤0.04 m/s, with 5–35 mm of fresh positive LIO X progress between
samples. Limit that tick to ≤0.03 m/s without acceleration, then require a new
forward report above the deadband on the next driving tick or abort. No such
exception for initial response, turns, reverse travel or trims.

Admission still requires stationarity. For a small fluctuation between admission
and first drive, full mode sends zero only while waiting up to 1 s for 0.2 s
of quiet feedback, within 5 mm and 0.5° of the start. Sensor age, segment,
velocity and deadline checks remain active. No restart after a motion fault.
Actual travel behind the starting pose by
more than 5 cm or 3° aborts even with matching velocity (`POSE_REVERSED`).
A missing or lost response for 1.5 s aborts (`NO_MOTION_RESPONSE`); after a
confirmed response, deliberately sub-deadband approach commands still require
pose progress but do not time out for low speed alone. A short move without
confirmed response cannot pass or start a trim, even if the pose looks correct.

Large turns keep one initial pose, accumulated angle and deadline across gait
adjustments. Like `loco.move` the controller streams velocity at 10 Hz, but
never infers completion from duration. Both paths use `_velocity_frame` with
radians per second. Only `loco.move` sends navigation mode and gait each time;
`rotate` requires them already confirmed, never reconfigures the chassis and
never emits nonzero X/Y. In full mode every nonzero frame requests the same
signed yaw rate: 0.25, 0.30 or 0.40 rad/s. Theoretical `nominal_turn_s` is
absolute target radians divided by tier rate. The nonzero command budget
`turn_drive_budget_s` is 2.5 times nominal plus 1.5 s for response, capped
by the overall 50 s deadline. This permits intermittent progress, not blind
timed driving. `turn_command_s` measures the interval from the first yaw
request to the first normal zero request or confirmed guard zero, if observed.

The IMU angle remaining triggers zero when within the predicted coast margin
(minimum 2°). An initial velocity rise estimates a first-order time constant
`estimated_coast_s` bounded to 0–0.9 s (fallback 0.1 s). The estimate uses
signed measured yaw speed capped at tier rate, plus an allowance for common
feedback delay and half a control tick. During the first 0.3–0.8 s of a
confirmed turn, if both fresh headings exceed the integrated first-order
prediction by more than 1.5°, use the 0.1 s fallback for braking only
(`coast_estimate_rejected`). Keep the original estimate for the zero-only
settling budget. This model is not a hardware calibration.
The final ±3° check is independent. For full-mode turns up to 15°, the
controller can finish confirming a delayed response for at most 0.35 s
following a normal zero request. This requires a report with velocity, IMU
and LIO receipt times after the first yaw request and no later than zero,
showing ≥0.02 rad/s and ≥0.2° on both headings in the requested direction.
This is only a prerequisite: the usual velocity pair, dual progress, stable
window and final angle checks still apply. `turn_confirmed_after_zero` records
late confirmation. This read-only check never widens the drift limit, extends
the action deadline, restarts yaw or recovers a guard stop. Missing evidence
still fails the action.
The trial ramp and pre-confirmation cap remain 0.25 rad/s² and 0.08 rad/s.
Confirmation requires yaw response and ≥0.5° of signed progress on both IMU and
LIO. Only a new pair of timestamps with ≥0.5° additional common progress
refreshes the progress watchdog. `turn_evidence`, `turn_confirmed_ms`,
`confirmed_progress_deg` and `launch_yaw_rate_rad_s` distinguish measured
progress from a rate-only response and the signed full-mode launch request.
`turn_phase`, `peak_yaw_command_rad_s` and `stop_aim_deg` describe the plan,
not the measured outcome. In restricted trials only, the caution cap is
0.08 rad/s during unconfirmed or paused turns, horizontal speed ≥0.075 m/s
or peak displacement ≥2.5 cm. In full mode, displacement does not modulate
speed; the independent safety stops still apply. No automatic
restart follows a stop. Before confirmation, fresh horizontal speed and absolute
longitudinal speed change both ≥0.09 m/s with <0.5° common signed progress
trigger `launch_surge` even if a yaw-rate pulse is present. `frame_imu_deg`
and `frame_lio_deg` describe the rejected frame, not the accepted pose.
A fresh post-command change of ≥0.04 m/s in longitudinal
velocity from the first stationary control tick, with |wz| <0.03 rad/s and
both heading changes <0.2°, triggers `translation_without_yaw` in `motion_guard`.
This is an additional veto, not a bias correction. A single report exceeding
0.10 m/s or an absolute measured yaw rate above 1.00 rad/s (0.70 rad/s in
restricted trials) aborts immediately, except that an established
turn with recent dual-heading progress treats horizontal speed between
0.10 and 0.25 m/s as advisory (`turn_speed_warnings`,
`peak_horizontal_speed_m_s`). The independent 0.25 m/s ceiling remains.
Launch, lost progress and post-zero observation normally retain 0.10 m/s.
In full mode only, the separate `launch_surge` veto requires ≥3 cm of
travel with insufficient paired yaw progress. This does not override the
speed limit, `translation_without_yaw`, or the initial radius.
On the first confirming full-mode frame only, up to 0.15 m/s is advisory if
there was already a verified velocity response, fresh signed rate ≥0.08 rad/s,
both headings have advanced ≥1° total and ≥0.5° on this frame, and the
position is within 3.5 cm. Without prior confirmation, the current signed
rate may complete the first consecutive pair on the same frame: up to
0.11 m/s is advisory only when the previous tick was one positive pulse,
|rate| ≥0.15 rad/s, IMU ≥1° and LIO ≥0.5° with fresh paired clocks and
≤1.5 cm displacement. An isolated pulse cannot complete the pair.
During the first 0.5 s of full-mode demand, `lagged_launch` permits one
unchanged post-launch LIO pose aged ≤125 ms at ≤0.11 m/s with two same-sign
rates ≥0.15 rad/s, IMU ≥2° advancing ≥0.5°, LIO ≥0.5°, disagreement ≤2° and
radius ≤1.5 cm. It neither confirms the turn nor widens the initial radius.
The next tick must have all clocks advancing and ≥0.5° new signed LIO progress
within 150 ms, or stop.
For up to 0.8 s after normal zero on a verified full-mode turn, horizontal
speed up to 0.18 m/s is advisory only with all reports newer than zero,
both headings in tolerance, |yaw rate| ≤0.30 rad/s and peak displacement
from the zero pose ≤8 cm. Each pulse above 0.10 m/s clears the stationary
window and sets `coast_spike_observed`. No restart or timeout extension.
Within the same zero-only window, `counter_pulse` permits one opposite yaw
rate of 0.30–0.42 rad/s at horizontal speed >0.10 and ≤0.11 m/s, with a
quiet prior rate, fresh paired headings still at target, ≤1° heading change,
≤2 cm step and ≤8.5 cm peak from first zero. The next tick must show fresh
feedback, ≤0.10 m/s and ≤0.15 rad/s within 150 ms or the action fails.

`lio_problem` records the selected stream's rejection reason. Only when
already quiet and at target after a verified turn and a successful zero write,
a pose rejected solely for age (≤300 ms on both clocks) can cause one extra
zero-only tick (`lio_waited`). No old pose is published as fresh. The next
sample must arrive within 150 ms with new reports on all clocks, same source
and segment, and rebuild the full stable window within existing deadlines.
No recovery while driving, on missing publishers or across localization resets.

A fixed-rate large turn may cross its radial limit **after** zero while
heading stays in tolerance and the stop pose is near the first-zero vector.
In that bounded, zero-only settling the controller keeps ownership and
observes up to 3 cm past the active limit (`coast_radius_used`); it never
widens the drive limit, reports success early or permits a trim. New travel
≥8 cm from the zero pose or heading leaving tolerance still aborts.
Following that zero write,
`guard_stop` keeps ownership for about 1.2 s of read-only coast observation,
then reports `UNEXPECTED_MOTION`, never success or automatic resumption.
Loss of feedback ends observation early. If the active drift limit is crossed
**after** the fault zero, `motion_guard.drift_exceeded_after_zero` records it
without truncating the read-only measurements. `stop_angle_deg` is the last accepted
angle before zero and `coast_angle_deg` the change since that reading, not a
confirmed final angle. On a planned or speed-guard stop, `turn_stop_xy_m` and
`turn_stop_pose_age_ms` describe the last accepted LIO position and its age
at the first zero request (guard: after the write). `turn_coast_xy_m` is the
subsequent change from that position in the initial body axes. `turn_coast_peak_m`
is the maximum norm of that change, not the difference of two radii. This
interval includes feedback latency; it is not a measured physical braking
distance. `turn_trace` retains at most 24 observations as
`[elapsed_ms, prior_yaw_command, vx, vy, wz, imu_deg, lio_deg, x_m, y_m,
velocity_age_ms, imu_age_ms, pose_age_ms]` (rates in m/s or rad/s). A rejected
speed report is in `motion_guard`, not counted as a validated pose.
`first_turn_speed_warning` and `motion_guard.frame` preserve the first advisory
and rejected turn samples independently of the rolling trace. Both include
start-relative XY, cumulative headings, prior yaw demand, measured velocity,
receipt ages and source elapsed times (ms, velocity/IMU/LIO order). These
are diagnostic snapshots, not evidence of reaching the target.

See [hardware validation](VALIDATION.md) for versioned observations and remaining checks.

**Built-in results, no downstream card needed.** 查看数据流 opens the first
`data/json` port `/<namespace>/state/motion_result` directly. `target` and
`measured` are signed: body X in cm or IMU turn in degrees (`unit`). `abs_error`
is the planar error for moves and absolute IMU residual for turns. Check
`state`, `reason`, `settled`, `stop_confirmed` and `lio_deg` separately. On
interruption the pose is the last observation, **not** a settled endpoint.
The snapshot updates during motion, repeats at 1 Hz when idle and survives
setup/posture actions until the next move/turn or Driver restart. Repeated
snapshots of the same `action_id` are not new actions. Until the first run
there is no result. A saved Canvas card may need its output ports refreshed.

**Optional raw stream.** The second `data/json` port
`/<namespace>/state/motion_events` emits `std_msgs/String` on the Core domain,
best effort. One idle `phase=heartbeat` per second warms DDS discovery and
is not an action. Consumers must discard heartbeats before reading poses or
counting sequences. `motus.motion_event/1` supplies `action_id`, contiguous `seq`
(starting at 0), `phase` (`start`, `tracking`, `coasting`, `terminal`),
`action`, `speed`, `target_x_m`, `target_yaw_deg`, `elapsed_s`, `pose_source`,
raw world `x_m`, `y_m`, `lio_yaw_rad`, and `imu_yaw_rad`. Terminal observations
add `state`, `reason`, `settled` and `stop_confirmed`. These are last accepted
observations, not external ground truth. Only `move` and `rotate` produce this
stream. A bounded queue separates DDS publication from velocity dispatch;
gaps are possible. No subscriber, new control path or model is required.

`move` and `rotate` retain flat fields and expose `requested`, `actual` and
`target_error` (not the MCP refusal field `error`). Angle residuals are target
minus measured. For turns `requested.x_m` and `target_error.position_m` are
null; actual X/Y remain available for reporting.

The ACP callback waits for the runtime's admission-response hook off the base
worker (2 s fallback, not proof of remote receipt). `elapsed_s` measures from
admission to terminal handling, `zero_commands_sent` counts successful stop
writes including settling and final zero but not pre-launch holds. For velocity
actions `stop_confirmed` only confirms that the final zero was sent locally;
check `settled` and the terminal state separately before assuming a physical
stop or target success. Failed zero writes still latch base ownership.

Acceptance returns an `action_id`. Wait for the ACP terminal `completed`,
`cancelled` or `error`. For translation or restricted trials, the controller
estimates closing speed from LIO X or unwrapped IMU yaw over ≥0.18 s. It reserves travel for feedback age plus a
provisional 0.45 s response allowance and limits speed against the remaining
braking space. Zero is normally requested at 2–5 cm (1–5 cm on a verified
slow reverse approach) or 2–3° remaining depending on
closing speed and delay. `stop_x_m` and
`stop_pose_age_ms` describe the observation at that request; `coast_x_m` is
the signed change since then, not a physical brake-distance measurement.
Reverse travel uses the same low-speed envelope in the last 6 cm for all
presets (at most 0.03 m/s, still limited by braking and remaining distance).
Blend the reverse gain between 10 and 6 cm remaining to avoid locking in a
low incoming speed. During the primary approach the reverse command magnitude
cannot increase again after entering this envelope. If a verified reverse crawl
stalls within tolerance at less than 0.015 m/s closing speed, taper the request
during the last 0.3 s of the existing 0.8 s stall window without extending it.
With confirmed response, a 2 cm virtual offset (`reverse_plan_offset_m`)
shapes the proportional request and shifts the 0.03→0.01 m/s taper to the
last 3→1 cm. The braking calculation never uses more than the true remaining
distance. This is not an additional drive after the stop. Verify reverse
settling for at least 0.8 s after zero before accepting a quiet window.
`reverse_trace` holds the latest 48 observations as `[elapsed_ms, prior_vx_command,
x_m, measured_vx, imu_pitch_deg, pose_age_ms]`; `peak_reverse_x_m` is the most
negative X from the zero request onward. `rebound_m` is the current forward
change from that point, not necessarily motion of the chassis centre.
With observed reverse response and low measured speeds, discount up to 2 cm
of gait lead, never pose age; neither the target nor the final tolerance changes.
For a reverse crawl commanded at ≤0.03 m/s with fresh deceleration ≥0.005 m/s
between reports, measured reverse speed 0.06–0.10 m/s and closing speed below
0.10 m/s, discount up to 2 cm instead, based on two ~2 cm rebounds. This
acts like a virtual offset during braking, not a longer commanded distance.
A secondary calibrated case allows only 1 cm of discount: previous raw
reverse speed >0.10 m/s, current raw speed <0.105 m/s, residual reverse
speed ≤0.09 m/s, slowdown ≥0.003 m/s and fresh LIO rearward travel. The
10→6 cm command cap tapers toward 0.03 m/s at every reverse distance.
`reverse_lead_credit_m` records the peak effective discount in this band.
`reverse_stop_credit_m` records the effective credit on the actual zero frame
for the deceleration and verified crawl paths. Only a verified, fresh crawl
with negative X velocity and closing speed ≤0.06 m/s may reduce the 2 cm
floor to 1 cm. Credits never stack; pose age, original target, accuracy checks,
travel limits and zero latch still apply.
`stop_trigger` distinguishes approach, crossing and a stalled crawl.

A running move/turn stays on its initial LIO topic. Loss of that source or a
change in segment still aborts. During preparation before LIO verification,
a backward stage report freezes progress for at most 0.6 s, resets the still
window and never repeats a command. Persistent regression aborts.

The worker holds zero and requires at least 0.4 s of new, stationary feedback
with stable poses (within 1 cm and 0.5° of the window start). The 2 s settling
window adds twice the estimated coast time (up to 1.8 s) for fixed-rate turns
with a valid estimate, without extending the global deadline. The settling
deadline permits up to 0.6 s more **at zero only** to finish an existing
unbroken stationary window. On a calibrated standstill, once the settling
deadline passes while already quiet, inside tolerance and near the measured
bias, up to 1 s of additional **zero-only** observation (`quiet_recovery`) may
finish the window; any moving sample or trim still aborts. A confirmed
translation crawling at ≤0.03 m/s command inside the 5 cm position tolerance
without another 1 cm of progress for 0.8 s stops for this same final check
instead of pushing on. On short reverse moves the stall window still accepts
5 mm of fresh progress, and the 10→6 cm blend never accelerates on the last
burst. Neither path can trigger a trim. On `SETTLE_TIMEOUT`, check
`settle_wait` and `last_velocity`
(raw X, Y in m/s and yaw rate in rad/s) before considering another attempt.
`target_met` checks only the requested task: planar error ≤5 cm on a move,
or both IMU and LIO errors ≤3° on a turn. A move does not require a separate
±3° final heading check. Safety guards, response and stopping still apply.
At target after zero, a calibrated full-mode action can use a residual of
0.012 m/s instead of 0.008 m/s with the same velocity history, stable LIO
and quiet window. Admission and restricted trials remain unchanged.
Error/cancel results may contain only the last validated pre-stop pose;
check `settled` before interpreting them. These are feedback estimates, not
external accuracy measurements.

By default a missed final tolerance fails without restarting. Only after
commissioning, `allow_translation_trim: true` permits at most two additional
slow approaches (≤0.05 m/s) for a settled `move` shortfall over 5 cm and at
most 7 cm. No trim for turns, overshoot, heading failure or lost feedback.
The original deadline and all guards remain active across these adjustments.
Feedback older than 250 ms, a changed LIO segment, excessive tilt/heading
drift, a control gap, no progress for 2 s during tracking, or a 50 s timeout
abort the action. On a terminal path it attempts zero velocity.
A TCP send is **not physical stop confirmation**;
if the link fails use the hardware emergency stop. Do not retry blindly.

Before hardware commissioning, verify mode/gait and safety feedback fields,
IMU yaw sign, LIO origin, units and body axes against this particular robot.
Confirm the vendor loss-of-command watchdog, emergency stop, and exclusive
operator control in a clear, level test area. Compare feedback against an
external ruler and angle marks, not against the same odometry. Verify stop
and interrupt behavior at short range before longer distances. Do not test
sensor failures by disconnecting a moving robot.

Offline test: `python3 -m pytest -q tests/test_s10_relative_move.py` from the
repository root. The tests use synthetic observations and a fake transport.

## Odom outputs

One `odom` card provides both streams. Keep existing navigation connections
on output 0. The table uses the default `s10_pro` namespace.

| Output | Topic | Format | What to read |
| --- | --- | --- | --- |
| 0 | `/s10_pro/state/odom` | `state/odom` | Measured body velocities `vx`, `vy`, `wz` in `twist`, the original timestamp and vendor fields. `pose` is null. |
| 1 | `/s10_pro/state/odometry` | `data/json` | S10 measurements in the Tianyi `loco_state` layout, including velocity, motion status, body IMU, LIO pose, displacement, mileage and errors. |

### Inspect the streams on the canvas

1. Open the project with the `odom` card. **查看数据流** on the card opens
   output 0. Check that `stamp_ms` advances as MotionInfo arrives. Read
   `vendor.stamp_source` on that message to see which clock supplied it.
2. Open **监控** and find `/s10_pro/state/odometry`. If `ROS_NAMESPACE` is
   customized, use that namespace in place of `s10_pro`.
3. Choose **最新** to inspect the current snapshot. Snapshots start with
   the first MotionInfo message. Check `pose_source` to see which LIO
   stream supplied the position.
4. Switch to **日志** and compare consecutive snapshots. An advancing
   `timestamp_ms` can reflect a new speed sample alone. Check
   `sample_timestamps_ms.pose` and `sample_timestamps_ms.length` separately
   to confirm that position and mileage have fresh samples.

### Which contract applies to each output?

`info.odom_interface.topic` identifies output 0 by its actual topic, including
the configured namespace. Only this output implements `motus.odom/1`.
Its `pose` stays null even when LIO is available, so `pose_drift: none`
describes the absence of a pose on this port. Output 1 shows an LIO estimate
that can drift. Use `pose_source` and `frame_id` from that snapshot when
interpreting its position.

Output 1 keeps the 22 top-level fields of Tianyi 2.0's `loco_state` so the
same monitor layout can display both robots. The S10 adapter uses MotionInfo,
the existing body IMU feed and LIO. It preserves the S10 motion thresholds
and the measured coordinate frame. The nested `imu.availibilityBitMap` uses
Tianyi's spelling and bit assignments to flag valid fields in this snapshot.
The adapter omits `imu.uptime_ms` because the S10 feed has no equivalent
uptime. The snapshot uses the latest body measurement from the shared
`/IMU` subscription, including orientation and per-field covariance checks.
Its IMU timestamp is the host receipt time. The 30 Hz preview limit and
algorithm packet checks on the [IMU card](#imu-outputs) do not filter these
body samples.

### Timing and availability

The nominal MotionInfo stream is 20 Hz (50 ms median interval on the S10
test unit). The 10 Hz acceleration settings apply to command generation.

Consumers can cache the interface at startup. Its `timing.stamp_source`
stays at `received` to declare the host receipt clock available as a fallback.
For each velocity sample, use `stamp_ms` and read `vendor.stamp_source` for
the actual clock. `resolve_stamp_ms` keeps a usable robot timestamp
(`robot`) and falls back to receipt time (`received`) for a missing or
skewed timestamp.

The `info` action reports outputs in wire order, sample age, observed rates
and errors. If the second publisher cannot start, only output 0 is listed.
Snapshot and publication failures set `errors.output` with the failing stage
and exception type. A new successful motion publication clears the error.
Repeated failures are logged at most once per stage per minute.

`info.state` is `running` with fresh valid body velocity and `waiting` while
waiting for it. An output failure takes precedence and sets `error`.
`velocity_available` and `pose_available` report the two inputs separately.
Without a valid pose the original velocity port continues to run and the
JSON snapshot has `available: false`. The second stream's diagnostics list
the MotionInfo trigger and its publisher count separately from the active
`pose_source`, its publisher count and any `pose_reason`. Cached LIO mileage
keeps its original timestamp and carries `errors.length` when stale.

`info.sampling.pose_speed_hz` counts MotionInfo-triggered snapshots in the
last two seconds. `pose_hz`, `imu_hz` and `length_hz` count distinct sample
timestamps observed in those snapshots. With MotionInfo at 20 Hz and no LIO,
`pose_speed_hz` can be 20 while `pose_hz` and `length_hz` are both zero.

- `available` requires fresh position, attitude and measured velocity.
  Position and RPY come from two consecutive valid odometry samples.
  If `available` is false while `position` is populated, check
  `errors.speed`. Check `imu.available` separately for the body IMU.
  `mode` and `body_height` remain null in this snapshot.
- A snapshot can have `available: true` while `length` is null. Check
  `errors.length` before using the total. If only `errors.storage`
  reports `lio_mileage_save_failed`, the live total is still usable,
  but a restart can lose the latest changes until a save succeeds.
- `motion_status` is moving at a horizontal speed of at least 0.05 m/s
  or an absolute yaw rate of at least 0.02 rad/s. These thresholds apply
  only to the label. Missing speed yields unknown.
- The driver listens for existing `/LIO_ODOM` and `/LIO_ODOM_HIGH_FREQUENCY`
  streams. The `odom` card never calls `/LIO_ENABLE` or subscribes to `/ODOM`.
  See `loco_relative_move` above for the separate opt-in commissioning path.
  Both LIO streams accept native `map` with an empty child, or `odom` or `lio_odom` with
  child `base_link`. The driver checks the native clock against MotionInfo.
  Snapshot timestamps use receipt time on the driver host. Map localization
  alone does not start the LIO reader. Without a fresh LIO pose, `position`,
  `rpy` and `displacement` are null and velocity keeps updating.
- Pose and speed expire after 500 ms. The body IMU expires after 250 ms.
  When MotionInfo stops, the timer emits one invalid snapshot after expiry.
  It retains the last mileage with its original sample time and an error.
  The next MotionInfo sample rearms the notice. Polling `info` still reports
  the current age. The first port only publishes on MotionInfo.

### Compare mileage and displacement

In **监控 → 日志**, record `length`, `position` and
`displacement.origin.stamp_ms` at each stop. Use samples with fresh pose
and mileage and no `errors.length`. The total can include earlier trips.
Subtract the starting `length` to measure the current trip.

The table shows approximate readings for a 1 m outbound leg and a 1 m
return on level ground, starting at the current LIO segment origin.

| Stop | `length` (m) | Travel since start (m) | `displacement.distance` (m) |
| --- | ---: | ---: | ---: |
| Start | 12.0 | 0.0 | 0.0 |
| Turnaround | 13.0 | 1.0 | 1.0 |
| Back at start | 14.0 | 2.0 | 0.0 |

Opening the monitor does not reset the segment origin. If the trip starts
elsewhere in the same segment, compare the first and last `position`
coordinates to check the return point. For horizontal error in metres,
use `hypot(x_end - x_start, y_end - y_start)`.

If `length` changes during a stop, log the change separately from each
travel leg. Compare `motion_status` and the horizontal positions across
the stop. The label alone cannot distinguish slight movement from LIO
position noise.

Check that `displacement.origin.stamp_ms` stays the same when comparing
distances from the origin. If LIO stops, `errors.length` reports
`stale_lio_mileage` for a cached total. Wait for that error to clear and
start a new measurement. Travel during the gap is excluded.

- `length` sums horizontal LIO steps of at least 2 cm from the last accepted
  point. Only one source contributes at a time. A slow movement can reach
  this threshold across several samples. The `stationary` label does not
  freeze the total, so a position fluctuation of 2 cm or more can also count.
- The driver saves changes to `/opt/phanthy-motus/data/s10_pro/lio_mileage.json`
  once a second and attempts a final save on shutdown. Shutdown waits up to
  one second for the reader, so a slow write may leave the final increment
  unsaved. Override the path with `S10_LIO_MILEAGE_FILE` and keep the
  directory on a persistent volume to retain totals across deployments.
  The adjacent `.lock` file stays on disk. Its OS lock permits a single writer.
  If a save fails after initialization, the in-memory total keeps updating.
  `errors.storage` reports `lio_mileage_save_failed` until a retry succeeds.
  A restart before that retry can lose unsaved progress. If the initial total
  cannot be read or the lock is held elsewhere, `length` stays null and
  `lio_mileage_storage_unavailable` is reported. The driver leaves the file
  intact. Resolve the file or lock issue before restarting the reader.
- `displacement.distance` is the 3D distance from the current segment origin.
  A pose gap over 500 ms, a publisher or frame change, or a clock reset
  starts a new segment. Two consecutive valid samples establish the new
  origin. The driver keeps the accumulated mileage and skips the gap.
  Source and monotonic receipt intervals must agree within 200 ms.
  A constant offset between clocks cancels out in this comparison.

### Publishing cost

The second output adds one CoreBridge publisher process per driver instance.
Each output has its own one-message queue. Keeping them separate prevents
a new JSON snapshot from replacing a pending velocity message. The driver
enqueues the velocity first, then builds and serializes the snapshot.
This uses additional CPU and memory. The LIO reader runs in a separate
thread that starts only when the driver discovers a matching LIO topic.
It keeps the latest high-rate pose with its own timestamp. Averaging
positions across a turn would smooth the path used to compute mileage.

## Runtime

The shared MCP server binds all host interfaces on port 15745. `ROS_NAMESPACE` defaults to
`s10_pro`; output topics follow `/<namespace>/<stream>` (for example
`/s10_pro/state/imu`).
The IMU and odom cards share persistent robot subscriptions. Stopping either
card leaves these feeds available to passive monitors. IMU stop cancels its
preview timeout notice until the next start. The odom timer invalidates stale
fields independently. Freshness uses local monotonic receipt time.
An empty odom call returns the same status and interface as `info`.
If either secondary publisher fails to start, the affected card advertises
only its first port and reports the failure in `info`.

Fast DDS profile selection is process-global. The robot-domain participant is
intentionally reachable on the validated S10-facing subnet (and loopback) so it
can consume vendor ROS topics. The Core-domain participant is domain 42 and is
loopback-profiled; media/state publishers and the `loco_servo` subscriber are
isolated child processes. RTSP pulls use independent threads; lidar conversion
and Core-domain publication use bounded queues so media work does not block
robot control/state callbacks.
The camera cards use the AOS RTSP endpoints supplied by the vendor: front wide
`/video4`, rear wide `/video0`, left wide `/video2`, and right wide `/video6`.
The validated vendor streams are H.264 at 1024x576 and 30 fps. The driver
pulls each stream over RTSP/TCP with FFmpeg, caps output at 15 fps,
scales frames to at most 640 pixels wide, and extracts MJPEG frames,
and publishes them to the existing Core-domain JPEG topics. Camera input is
RTSP-only: the robot ROS graph is scanned for point clouds, never image topics.
The driver also reports each camera's body-frame mount position in
`camera_info[].vendor.mounting.position_m`, based on the vendor Hardware
Development Manual v1.0.2 sections 1.6 and 1.9. These values are converted
from millimetres to metres. The manual provides no camera orientation, so
orientation remains unknown.
Each camera card has one setting, `undistort` (default `true`), saved per lane
in `/opt/phanthy-motus/data/s10_pro/camera_undistort.json`. When it is on, the
lane's FFmpeg command gains a `remap` stage at the 1024x576 source resolution
and the published JPEG is already rectified; `camera_info` then declares
`pinhole`, the calibrated K and zero D, with the half-FOV derived from that K
(about 0.79 rad horizontal). When it is off the raw, barrel-distorted stream is
published and its geometry is declared `unknown`: no pinhole angle fits it (the
calibrated K's is about 10 degrees short at the edges). Changing the switch reconnects only that lane;
restart downstream vision cards so they re-read the declaration, and do not
chain a separate undistortion card behind a rectified camera.
The per-camera K/D are the chessboard calibrations in
`resource/calibration/s10_pro_camera_intrinsics.json` (measured 2026-11-07/08,
RMS 0.21-0.22 px). They are per model, not per unit, and are not editable from
the card. Re-measure with `tools/calibrate_chessboard.py` (a workstation tool
needing NumPy and OpenCV that ships separately from the image) and replace the
matching camera entry. These replace the earlier rough front-camera wall estimate of
`0.423 rad`.
A one-frame low-latency pipeline reconnects after stream interruption. The
previous ROS image-topic receive path has been removed because the vendor camera service
does not publish camera images over DDS. The final image includes the `ffmpeg`
runtime for RTSP demuxing.

## IMU outputs

Both outputs share a single body `/IMU` subscription and carry JSON in
`std_msgs/msg/String`. Opening the IMU card does not start a camera.

| Index | Topic | Format | Purpose |
| --- | --- | --- | --- |
| 0 | `/{namespace}/state/imu` | `data/json` | Latest measurements for the dashboard, up to 30 Hz |
| 1 | `/{namespace}/camera/rgbd/imu` | `sensor/imu` | `camera_imu`, reserved for future visual-inertial odometry (VIO) development |

**查看数据流** opens the first output. In **监控**, select **最新** or **日志**
on `…/state/imu`. The preview follows Tianyi's IMU card. A complete reading
has four fields, in this order.

```json
{"available":true,"timestamp_ms":1793343577638,"linear_acceleration":{"x":0.0,"y":0.0,"z":9.8},"angular_velocity":{"x":0.1,"y":0.2,"z":0.3}}
```

The preview reports acceleration in m/s² and angular velocity in rad/s. It
omits a missing or invalid vector. If neither group is usable it publishes
`available=false` with a reason. A half-second timer reports a missing stream
once after at least 500 ms without input. The preview uses receipt time in
milliseconds if source time is invalid. The algorithm stream always requires
measurement time.

### Compatibility with the original IMU topic

Direct ROS subscribers can keep using `/{namespace}/imu` as a ROS String.
The driver forwards the original flat JSON including `orientation_*`,
`angular_velocity_*`, `linear_acceleration_*`, `sec`, `nanosec` and any
covariance arrays from the source. It uses the same body subscription and
a separate latest-only bridge queue of depth one. Each incoming sample
is serialized independently of the 30 Hz preview. This costs one additional
publisher process and one serialization per sample. The compatibility topic
is available directly over ROS and keeps the card at two visible ports.

**Canvas migration.** Connections that resolve output 0 by index now receive
`/{namespace}/state/imu`. Update consumers of flat keys such as
`angular_velocity_z` to read `angular_velocity.z`. Consumers that need
orientation or covariance can subscribe directly to `/{namespace}/imu`.
The depth pose cache still reads each body measurement. The native TCP
read actions are unchanged.

On Agent Core versions without a dedicated IMU renderer, **监控** shows at most
the first 120 characters of each algorithm message. Subscribe to the second
topic as a ROS 2 String to inspect the full JSON. No VIO consumer or dashboard
changes ship here.

### Six-axis algorithm output

The driver sends a `motus.imu/1` packet for each valid body IMU measurement.
The first 19 fields follow the [Tianyi development branch's algorithm packet
with both translations](https://github.com/4paradigm/phanthymotus-driver/blob/73e58c92129416aacef0100e37a9948e13f2a369/x-humanoid/tianyi2.0/rgbd_camera.py#L758-L770).
The S10 uses its own source, frame names, clock and mount model. It appends
`clock_mapping` with `verified: false` and `uncertainty_ns: null`. No joint
calibration has been verified, so the packet omits `calibration_id`.

A separate 40-entry nonblocking FIFO preserves order during
short stalls. Both the angular velocity (rad/s) and the linear acceleration
(m/s²) must be complete and finite. Per [ROS 2 sensor_msgs/Imu](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/Imu.msg),
a zero covariance matrix means unknown uncertainty. A first element of
`-1` in either vector's covariance marks it unavailable and prevents a
six-axis packet. Orientation covariance has no effect on the two vectors.

Both vectors come from one message and use its original ROS timestamp in nanoseconds.
`clock_id=s10_pro_imu_ros_header` identifies the sensor time domain.
The RTSP path timestamps the RGB image at publication. The mapping between
image capture time and IMU source time remains unverified. Keep both separate
from LiDAR-derived depth time. The `info` response reports this in
`imu_status.clock_mapping` and keeps `imu_status.fusion.state` at `unavailable`.
The driver compares source and arrival intervals. Within a driver instance,
measurement timestamps must strictly increase, including after an outage.
Duplicate and older samples report `duplicate_or_reordered_stamp` and leave
the epoch and delay baseline unchanged. After a gap over 500 ms, the first
valid newer sample starts a new epoch. If the source clock resets backwards,
this output resumes when it passes the last accepted timestamp or when the
driver is reinitialized.
The 1,000 ppm drift limit is a design tolerance. A gradual increase in
latency of up to 1 ms per second can be absorbed by the delay baseline.
This guard never modifies the source time. The info response
reports the current `imu_status.epoch`, input rejections (`rejected_samples`),
and separate `sample_failures`, `encoding_failures` and `bridge_failures`
counters. `validated_samples` counts samples that pass validation before
encoding and enqueue. Only successful local enqueues count as `published`.
Unexpected exceptions log their stage and type at most once per stage every
10 seconds. A change to a rejection reason is logged at most once per
reason every 10 seconds. The log omits the input payload.
A downstream subscriber must check actual reception independently.
Inspect `imu_status.fusion` on the info response before using motion with images.

Two archived S10 Pro `/IMU` captures (1,203 samples each) both reported
an empty `header.frame_id`. For this case the driver labels the assumed
forward/left/up axes at the IMU origin as `s10_pro_imu_flu_model`.
It also accepts `base_link` and `body` as forward/left/up. A change between
accepted frames starts a new epoch. Any other frame stops that sample at
the second output with `unsupported_input_frame`. Inspect the received name
in `info.imu_status.input_frame_id`. The driver does not infer a transform
for an unknown frame. The preview continues.

The default front mount uses the [S10 manual](https://developer.deeprobotics.cn/docs/s10/guide/hardware/mechanics/)
for positions in the body frame. The stock front optical
frame is right/down/forward. The rotation maps source vectors to optical
coordinates. The translation in metres is the rotated difference between
IMU and optical centre positions. Vectors retain their source components.
The fields `rotation_source` and `translation_source` identify these choices.

## Front-camera completed depth

The Pro bundle includes one additional sensor card, `camera_front_depth`.
It projects original LiDAR XYZ into the rectified front-camera optical view,
fills supported short gaps and completes the remainder with a LiDAR-calibrated
YOLO26n-depth ONNX prediction. All computation runs in the driver; no perception
service, additional camera or visual_depth card, or user-entered topic is needed.
It reuses the existing front RTSP capture through a single latest-JPEG cache,
without opening a second stream. There is only one output on the existing
depth topic; there is no separate raw, monocular or `depth_filled`
output. It publishes only after the card's `start` action; driver
bundle startup only advertises the card.

### First-use configuration

Front-camera rectification must remain enabled (the default); the RGB card
does not need to be placed on the canvas.
The driver uses per-unit front-camera extrinsics when available. On a
matching standard mount, **允许使用未验证的标准外参** is enabled by default
and allows startup with the packaged transform. The image includes these
calibration files:

- `resource/calibration/s10_pro_camera_intrinsics.json`: unchanged K/D and source
  resolutions for all four cameras, with original CD1 measurement provenance.
- `resource/calibration/s10_pro_standard_front.json`: the standard front mounting
  transform, body/cloud and optical axes, units and input/output bindings.

The user confirmed on 2026-11-17 that target S10Pro robots have matching front
cameras/lenses, horizontal front-facing upright mounting, and lidar_link
coincident with the body origin and X-forward/Y-left/Z-up axes. Under these
conditions the packaged values are the default fallback. Their
reprojection on an individual robot is unverified. No NOS machine-id lookup is
needed to select it. An altered mounting or lens requires its own calibration.

At each fresh start, the driver first reads
`/opt/phanthy-motus/data/s10_pro/camera_front_extrinsics.json` (override with
`S10_FRONT_CAMERA_EXTRINSICS`), a driver deployment interface. An existing
per-unit record has precedence. If the default path is absent and no maintenance
matrix is configured, the driver reads the packaged record and exposes
`calibration_warning` in both the card status and camera metadata. Setting
`allow_standard_extrinsics` to `false` disables both the fallback and deployment
files marked as the shared standard mount. An explicit override reports an
error if missing or invalid.
The image's intrinsics are loaded from JSON as well; missing/corrupt resources
produce a camera error and refuse enabled rectification, rather than guessing K
or emitting unrectified video under rectified metadata.
The version-1 JSON object requires:

| Field | Required meaning |
| --- | --- |
| `version` | Integer `1` |
| `camera_id` | `deeprobotics/s10_pro/camera_front` |
| `front_camera_stream` | Exact configured front RTSP URL; normally `rtsp://10.21.33.103:8554/video4` |
| `cloud_topic` | `/LIDAR/POINTS`; no automatic map/display fallback |
| `cloud_frame_id` | Calibrated source frame, checked against each message's `header.frame_id` |
| `camera_optical_frame_id` | Target optical frame named by the calibration; this does not assert a manufacturer TF exists |
| `translation_unit` | `m` |
| `camera_axes` | `x_right_y_down_z_forward` |
| `camera_optical_from_cloud` | Measured directed numeric 4x4 rigid transform |

No identity matrix or visual estimate is used as a missing-file fallback.
A missing standard/deployment record returns `CALIBRATION_MISSING`; wrong
camera/stream/topic/units/axes or invalid matrices return `CALIBRATION_INVALID`.
Start errors remain visible in `info`; a present invalid deployment record never
falls back. Stop/start reloads the extrinsics; repeated healthy start is
idempotent. The packaged standard transform retains the hardware-manual position
and operator-confirmed orientation. Reprojection and exposure synchronization
remain unverified; sharing the files does not change that status.

### Point-cloud input and recovery

The front depth card consumes the original PointCloud2 messages from the driver's
robot-domain DDS subscription for the calibrated topic. The display can select
another LiDAR source independently. Stopping the depth card releases its worker
and leaves the shared acquisition running.

After three seconds without a valid cloud, the card starts a read-only SSH
subscriber on NOS for the calibrated topic. It uses the existing NOS SSH
credentials and pinned host key. If direct DDS recovers before the first valid
SSH cloud, the card keeps DDS and closes the reader. Once a valid SSH cloud
takes over, the card uses SSH until stop or reconfiguration. Each start tries
the shared DDS input first. A continuing frame or layout mismatch retains its
calibration or payload diagnostic.

`info.input.transport` identifies the selected input. `info.input.relay` shows
the SSH reader's status while it connects, streams or retries.

Canvas settings expose `min_depth_m`, `max_depth_m`, `rate_hz`, and
`allow_standard_extrinsics`.
If the saved depth configuration is unreadable or invalid, startup reports
`CONFIGURATION_INVALID`. Save a valid configuration to restore the card.
Recovery uses the deployment settings for fields omitted from that request.
The existing maintenance `config` API and saved settings remain compatible:

| Setting | Meaning | Default |
| --- | --- | --- |
| `cloud_topic` | One raw `sensor_msgs/PointCloud2` topic whose XYZ values are in metres | `/LIDAR/POINTS` |
| `cloud_frame_id` | The exact calibrated `header.frame_id` of that source | Obtained from deployment calibration |
| `camera_optical_from_cloud` | Measured rigid 4x4 transform | Obtained from deployment calibration; no guessed default |
| `min_depth_m` / `max_depth_m` | Accepted positive optical-Z range, in metres | `0.1` / `50.0` |
| `allow_standard_extrinsics` | Allow the shared front mounting transform with unverified per-unit reprojection | `true` |
| `rate_hz` | Maximum number of clouds submitted per second | `5.0`, configurable up to `15.0` |

The transform uses column vectors:
`[X_camera, Y_camera, Z_camera, 1] = camera_optical_from_cloud * [X_cloud, Y_cloud, Z_cloud, 1]`.
Camera optical axes are X right, Y down, Z forward; translation is in metres.
The rotation must be orthonormal with determinant +1, and the last row must be
`[0, 0, 0, 1]`. The source frame and transform must come from calibration of the
selected stream on this robot. The driver does not infer them from the display
cloud, map cloud, vendor mounting positions, or an assumed identity transform.
On the inspected CD1, `/LIDAR/POINTS` is already transformed and merged from
both RoboSense Airy lidars in `lidar_link`. Do not apply the individual lidar
mounting transforms a second time. The topic default alone does not establish
the source-to-camera transform.

The card's `config` action accepts the same fields either directly or inside a
`config` object; API callers can supply the transform as a nested numeric array
or a JSON string. Valid settings are saved atomically to
`/opt/phanthy-motus/data/s10_pro/camera_front_depth.json` (override with
`S10_FRONT_DEPTH_CONFIG`). Saving a configuration stops this depth card and
returns `restart_required: true`; start it again to use the new settings.
Invalid maintenance configuration leaves the previous configuration and running
session intact. A complete maintenance calibration is accepted only when the
separate deployment record is absent; a present valid deployment record owns
the source topic, frame and transform. Automatic values are not written into
maintenance settings. `info` reports the effective settings, counters, last
error/code and `camera_info`. Metadata records `extrinsics_source` and
`reprojection_verified: false`: loading a valid matrix is not a reprojection test.

### Output and interpretation

The output is `sensor_msgs/CompressedImage` with
`format="16UC1; compressedDepth zlib"`: zlib level-1 compression of a fixed
640x480, row-major, little-endian uint16 millimetre buffer. Zero means unknown.
At each observed pixel the closest positive camera Z wins. The single output
then fills bounded two-dimensional patches in two fixed paths: horizontal then
vertical, and vertical then horizontal. Each bracket has at most 16 missing
pixels. Second-stage brackets may use first-stage segments, carrying the minimum
and maximum of all their original measured supports; that full depth range must
remain within both 150mm and 6% of the nearest support. An observed depth boundary
in either path vetoes filling; predictions disagreeing by more than the smaller
of 60mm and 2% of the nearer prediction are also rejected. Original measured
pixels are preserved. There is no iteration or extrapolation in this local
stage; unsupported gaps are left for monocular completion. The patch estimate is interpolation in optical Z,
not a fitted physical surface or a guarantee of correct occlusion at unmeasured
pixels. Sparse returns cannot establish the silhouette of every obstacle.
The worker runs the official YOLO26n-depth ONNX model with CPU ONNX Runtime.
Its RGB letterbox padding is removed before resizing to the depth grid. A
robust log-affine metric correction is fitted using only original LiDAR
pixels, followed by a 17x17 local log-residual correction. One fifth of
reference pixels is held out of both stages: the frame is rejected if median
relative error exceeds 25% or its 90th percentile exceeds 50%. At least 64
training points, 16 held-out points and six occupied 80x80 spatial cells are
required. Near returns are not classified or removed by distance alone.
Measured pixels take priority, followed by local filling and model completion.
Within 500 mm, both forms of completion require at least three original LiDAR
pixels at or below 550 mm in a 17x17 neighborhood and an RMS depth difference
of at most 10%.
Local or monocular estimates with too little support are published as unknown.
Invalid model values and generated values outside the configured depth range
remain zero. There is no temporal accumulation or motion compensation.

The card displays the one completed map without source-region overlays.
Internal metadata records `depth_source: lidar_monocular_fusion` and keeps
`interpolated_pixels_are_measured: false`. The holdout check validates supported
regions, not the accuracy of wholly unobserved areas or camera/LiDAR occlusion.
`info.stats` separates measured coverage, local filled coverage and final
`output_coverage`, and reports `monocular_pixels`, inference time, calibration
coefficients, reference/holdout counts and held-out error percentiles. Raw
projection and monocular prediction remain internal to the worker. Only
the final depth grid is zlib-compressed.
`worker_wait_ms` measures time from local cloud receipt
until the worker starts the job. `receive_to_enqueue_ms` measures from that
same instant through handoff to the core-domain publisher, before DDS delivery.

By default the build downloads the upstream [YOLO26n depth export](https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n-depth.onnx)
from the project COS mirror (`S10_DEPTH_MODEL_URL`), and can be overridden with
`--build-arg S10_DEPTH_MODEL_URL=<model-url>` in Buildx. The builder verifies
the source SHA-256
`6583ec12521a7e75eacb209db63393158c7e0e772cda9fdad8c8c0fe74af2a1e`
before preparing the bundled CPU model. The driver runs it with ONNX
Runtime, Pillow and NumPy on the rectified RGB frame selected for fusion.

The existing depth renderer requires 640x480, while front RGB is 640x360.
The depth declaration supplies its own K using pixel-centre scaling:
`fx_depth = fx_rgb`, `fy_depth = fy_rgb * 4/3`, `cx_depth = cx_rgb`, and
`cy_depth = (cy_rgb + 0.5) * 4/3 - 0.5`. The corresponding pixel mapping is
`u_depth = u_rgb`, `v_depth = (v_rgb + 0.5) * 4/3 - 0.5`.
`camera_info.vendor` declares this mapping, optical-Z units, sparsity, invalid
values, the configured extrinsics, and `depth_aligned_to_rgb: false`.

The depth header maps the monotonic LiDAR source capture stamp onto the driver
host's `host_realtime` clock domain (`clock_reference` with
`timestamp_semantics="source_capture_mapped"` and
`timestamp_source="lidar_source_mapped"`), dropping unmappable, duplicate,
backward, or drifted frames without resetting the clock map on a single bad
cloud. Ten consecutive mapping faults — which is what a restarted LiDAR
publisher or an offset drifted out of the transport window produces, and which
would otherwise reject every later cloud while clouds keep arriving and the
source watchdog stays quiet — re-anchor the mapping on the next cloud instead.
`stats.clock_faults` and `stats.clock_re_anchors` report both counts; the
original LiDAR stamp is reported in `stats.last_source_stamp`. Each published depth frame is
paired with a dynamic ground-projected `motus.camera_mount/1` transform on
`/{namespace}/camera_front/depth/body_mount` (`parent_frame="base_link"`,
`origin="ground_projected"`, `accuracy_validated=false`) derived from the
configured LiDAR-to-camera extrinsics, live `/MOTION_INFO` body height, and
live `/IMU` roll/pitch; missing or stale pose telemetry emits
`status="unavailable"`. The frame ID comes from the calibration's
`camera_optical_frame_id` (the historical driver label `s10_pro_camera_front_optical`
for maintenance-only configurations). RTSP JPEG timestamps are publication times.
Metadata still declares `temporal_synchronization: false`, unknown RGB/depth
capture skew and unknown source scan deskew. This output alone is not
synchronized RGB-D input for VO.

Only the explicitly configured raw topic is subscribed. There is no automatic
source switching, and the display LiDAR's coordinate changes are not reused.
Mismatched frames, zero/invalid/repeated/backward source stamps, malformed
clouds, and results older than three seconds since local receipt are rejected.
The selected front JPEG must have the same rectification generation and arrive
within 350ms of cloud receipt. This is receipt matching, not exposure sync.
A source clock reset re-anchors itself after ten consecutive rejected clouds;
no card restart is needed. Projection, inference, fusion and compression run in
one bounded worker process, with one pending input and one pending result;
each cloud samples at most 200,000 points uniformly. Source data is limited to
64 MiB and two million points. Effective output rate can be below `rate_hz`.
Stopping or reconfiguring the card discards in-flight results and releases its
SSH reader and worker while leaving shared DDS acquisition running. Changing front-camera undistortion invalidates
pending depth, and disabling it blocks further depth publication. The depth
card does not clear errors from the RGB capture pipeline.

An owned one-second watchdog reports input health in `info.input`: `waiting`,
`live`, `stale`, `no_publisher`, or `idle`, plus the observed frame, publisher
count and age of the last valid cloud. After three seconds without valid input,
`CLOUD_PUBLISHER_UNAVAILABLE` means the driver sees no publisher;
`CLOUD_DATA_TIMEOUT` means input is silent or publisher discovery is unavailable.
The watchdog is released on stop or reconfiguration. A valid returning cloud
recovers input health. A frame mismatch is `CLOUD_FRAME_MISMATCH` and cannot
replace the calibration's source frame.

On the inspected robot, the factory raw writers advertise only SHM/loopback
locators. Jetson therefore cannot discover them through the physical subnet,
even in domain 0 with compatible sensor QoS. Changing Jetson subscriber QoS or
silently choosing `/ALIGNED_POINTS` cannot fix that publishing boundary.

## Image and deployment

Build with the repository's normal driver build workflow. `driver.yaml` declares
`../../common` as a build-context extra; the Dockerfile expects the staged
`common/` directory. It pins the ROS Humble base image by digest, builds the six
required vendor message definitions plus shared `audio_msgs/AudioChunk` in a
build stage, and copies only their
runtime interfaces into the final image. See `vendor/SOURCE.md` for provenance.
The final image is larger than the base image because this driver needs the
Fast DDS RMW package, ALSA command-line tools (`alsa-utils`), PyYAML,
`openssh-client`, and `sshpass`. FFmpeg is also required for RTSP camera input.
The CPU depth card adds ONNX Runtime, Pillow, NumPy, a native projection library,
and the prepared YOLO26n-depth model (about 20 MB). The build downloads the
checksum-verified source model from the project COS mirror (`S10_DEPTH_MODEL_URL`). Only the
prepared model and runtime dependencies enter the final stage.
The SSH client supports NOS depth and map access. Password-based deployments
also use `sshpass`. The image
includes the current AOS/NOS ED25519 host key pin in `resource/ssh_known_hosts`;
SSH uses strict checking and accepts an alternate pinned file via
`S10_SSH_KNOWN_HOSTS`. Apt
recommends and pip caches are disabled/removed to keep this growth limited to
the component.

`deploy/service.yml` is a service fragment for the normal platform deployment.
It maps `/dev/snd` so the cards can access ALSA devices on the deployment host
and preconfigures the interface auto-detection,
robot subnet, AOS control endpoint, and NOS map-management endpoint for a
standard S10 deployment. Override these values only for a different robot
network or changed robot credentials.
`main.py` generates the robot and Core Fast DDS profiles at startup.

This bundle uses the repository's shared registration helper. That helper does
not verify the registration endpoint's TLS certificate, and its MCP listener is
not loopback-only. The service uses host networking, so deploy only on a
firewalled, isolated host/network where port 15745 is not reachable by
untrusted clients. Per-driver CA pinning and loopback binding require a shared
runtime change and are not provided by this component.

The deployment values for `NETWORK_INTERFACE`, `ROBOT_NETWORK_CIDR`, and the
basic-server host must describe the isolated S10 network on the target host.

The same image supports AOS and an external Jetson without a deployment-mode
switch. `NETWORK_INTERFACE=auto` asks the kernel for the source address used to
reach the configured S10 basic-server host, then requires that address to map
to exactly one local interface. Thus AOS commonly resolves to `eth0`, while a
Jetson connected to the robot-side gigabit LAN commonly resolves to `eno1`.
The Jetson interface must have an unused static address in `10.21.33.0/24` and
the server remains `10.21.33.103`; do not use the NOS `10.21.31.0/24`
service/PPS network for the robot-facing port. Ambiguous or missing routes fail
startup instead of selecting an arbitrary interface.

`10.21.33.103` is the AOS TCP control/sensing endpoint, while `10.21.33.106`
is the NOS map-management endpoint. `controlled_spatial` auto-selects local
`drmap` only when the NOS management IP is assigned to this host and both
`drmap` and its map directory are present. Otherwise the fixed allowlisted
operations run over SSH to the NOS host as
`user` (overridable with `S10_DRMAP_SSH_USER`). The service fragment defaults
`S10_DRMAP_PASSWORD` to the robot's reported default password; override it via
the deployment environment after changing the robot credential. SSH verifies
the pinned AOS/NOS host key before sending this credential; host-key changes
fail closed. The vendor's body-mapping guide documents a recommended maximum
area of `50m x 50m`, a static environment, a loop-closure route, unobstructed
LiDAR, online LiDAR/IMU, and a stationary standing robot in normal mode, agile
mode, basic gait before mapping starts. `controlled_spatial` exposes `map_disk`,
`map_list`, and read-only `mapping_status`, plus confirmed `map_activate`,
`map_apply`, `mapping_start`, and `mapping_stop`. The guide documents
`drmap map activate MAP_NAME` after mapping and `drmap map apply MAP_NAME`
followed by a localization restart when switching an existing map; the card
preserves those two workflows separately. Start accepts an optional map name,
`no_activate`, and
`no_rviz`, matching the documented `drmap mapping start` options. A map started
with `no_activate` can later be activated through the card's confirmed
`map_activate` action.
Stopping mapping is documented to restart localization automatically; status
uses `drmap mapping status` plus both systemd services and
`/tmp/mapping_path.env` for operator verification. The vendor CLI has no
semantic tag/POI command in the target firmware. The driver therefore stores
G1/Tianyi-compatible named tags in the persistent
`/opt/phanthy-motus/data/s10_pro/tags.json` volume, using the current localized
pose and scoping tags by selected map. Named navigation points use the
documented map-coordinate route contract. The SSH
management host is set with `S10_DRMAP_SSH_HOST` and
defaults to `10.21.33.106`.

The single `controlled_spatial` card uses the currently loaded map and is the
full-stack mapping/localization/navigation card: mapping lifecycle, map
listing/activation, tags, native pose initialization, goal/route execution,
status, cancellation, and perception status. The separate `navigation` card is
not registered, matching the Tianyi/G1 contract. The S10 software development
guide documents the TCP `Item[]` route contract and navigation status/location
fields; the vendor [body-mapping guide](https://support.deeprobotics.cn/docs/?lang=zh-CN#/259676041)
documents `drmap mapping start/stop`, map listing and disk checks, service
status, start options, and result files. `controlled_spatial` combines those
documented operations with driver-managed tags because the vendor CLI does not
expose a tag API.

## Validation

Run from repository root:

```sh
python3 -m pytest -q tests/test_s10_pro_control.py tests/test_s10_pro_audio.py
```

The latest local run passed 99 tests. Tests use synthetic messages, fake native
TCP clients, and fake Core-domain subscribers; they do not send robot commands.
They cover interface auto-detection, AOS/NOS separation, control confirmation,
valid/invalid continuous-control messages, tested `loco` speed-limit parity,
start-time confirmation, sanitized remote output, watchdog stopping, and
subscriber failure stopping, PCM chunk contracts, AOS TLS-gate success/failure,
and frontend-visible reboot errors. The service-fragment isolation check also
passes. These checks do not send robot commands or execute the TLS script on the
robot. A new Bot build and robot-level validation are still required before
claiming deployment acceptance. ALSA capture/playback still needs validation on
the target host.

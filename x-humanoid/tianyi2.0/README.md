# Tianyi 2.0 Pro Driver

Phanthy Motus driver bundle for the Tianyi 2.0 Pro humanoid robot. The driver
bridges robot-side ROS2 topics on domain 0 to Agent Core topics on domain 42 and
exposes the capabilities as MCP tools.

## Hardware depth for visual navigation

`camera_head` and `camera_depth` share one calibrated RGB-D source. The sole
hardware depth output is `/{namespace}/camera/head/depth` on domain 42,
with format `image/depth-zlib` on `sensor_msgs/CompressedImage`. Its payload
is zlib-compressed 640x480 little-endian uint16 millimetres; zero is invalid
depth. Consumers must support `image/depth-zlib`.

Both RGB and depth follow `plugins.camera_depth.hz` (default 8 Hz). The source
keeps the newest frame from each active stream and limits its publication by
capture time. The source camera and available CPU/network determine the actual rate. The shared
source rectifies RGB and depth into a common valid centered 4:3 field with
updated pinhole intrinsics. It preserves capture timing and requires the
camera's global time mode. See [RGB-D input for generic visual odometry](#rgb-d-input-for-generic-visual-odometry)
for calibration, startup diagnostics and input contracts.

On the canvas, connect head RGB to `vop`, `vop` to `navi`, `camera_depth` to
`navi`'s depth input, `loco_state` to its odometry input, and `navi` to
`loco_servo`. After redeploying, refresh the cards' port metadata and reconnect
any old `/camera/head/depth/visual_depth` binding to
`/{namespace}/camera/head/depth` with `image/depth-zlib`. The old suffixed topic
has no publisher. No `lidar_depth` or `visual_depth` processing card is needed
for this hardware-depth path. Restart the connected camera/VOP/Navi chain so
its startup snapshots use the current dimensions and calibration.

The image cards report their calibrated geometry through `camera_info` and
wait for both native camera calibrations and their own first published image
before reporting startup success. Software calibration and payload tests do not establish physical
distance accuracy. Keep the servo paused while checking reported target
distance against lens-to-target tape measurements at 1, 1.5, and 2 metres,
both centrally and off-centre, before testing approach/stop behaviour.

## Locomotion state card

`loco_state` starts with the driver and publishes JSON on
`/{namespace}/loco/state` and source-timestamped `motus.odom/1` on
`/{namespace}/state/odom` (format `state/odom`). Its input schema is an empty
object. The namespace comes from `ros_namespace` or the hostname.
`nav_state` remains available with its existing map-localized pose output.

The new card uses its own read-only, persistent HTTP transport in
`loco_state.py`, leaving `nav_client.py` and existing cards unchanged. It reads
the chassis address from `SLAMTEC_URL` or `slamtec.base_url`. Each polling lane
owns its keep-alive connection; a failed or server-closed connection is
discarded and recreated on the next request.

| Lane | Default cadence | Reading | Endpoint | Meaning |
| --- | --- | --- | --- | --- |
| Fast | 20Hz target | Pose | `/api/core/slam/v1/localization/odopose` | Odometry-frame position and roll/pitch/yaw, distinct from map localization |
| Fast | 20Hz target | Velocity | `/api/core/motion/v1/speed` | Measured body-frame `vx`, `vy`, `omega`; unmeasured vertical velocity is null |
| Slow | 5Hz | IMU | `/api/core/slam/v1/imu` | Chassis IMU; only fields enabled in `availibilityBitMap` are forwarded |
| Slow | 1Hz | Total mileage | `/api/core/statistics/v1/odometry` | Vendor-reported total travelled distance in metres; not displacement from a task origin |

`position` and `velocity` are XYZ arrays; `rpy` is roll/pitch/yaw and
`yaw_speed` comes from `omega`. `v` is the signed measured forward speed `vx`,
`w` is measured `omega`, and `length` is the chassis total mileage. These
aliases and units are also available under `vendor` on the standard port.
IMU quaternion order is WXYZ. IMU values retain
the vendor units; the supplied API does not specify units for those fields.
IMU `euler_angle` retains vendor XYZ order without assuming a roll/pitch/yaw convention.
Its `timestamp` is chassis uptime and is exposed as `imu.uptime_ms`, separately
from the host Unix `timestamp_ms` and per-source `sample_timestamps_ms`.
The REST requests are separate observations, not a synchronized hardware sample.

Unavailable R1 fields `mode` and `body_height` are `null`. `motion_status` is
derived from measured speed and does not claim to be a controller operating mode.
Failed requests produce current errors and null readings instead of reusing a
previous successful pose or speed. `available` requires valid odometry pose and
speed; IMU validity is reported separately in `imu.available`.
Mileage validity is independent too: a missing mileage endpoint sets `length`
to null and reports `errors.length`, while valid pose and twist remain usable.

`plugins.loco_state.hz` defaults to a 20Hz fast-lane target (maximum 50Hz),
`imu_hz` to 5Hz, `length_hz` to 1Hz, and `request_timeout` to 0.2 seconds per
request. HTTP latency can lower a lane's actual rate, but slow IMU or mileage
requests cannot block pose/speed publication. MCP `stop` returns the canvas
lifecycle marker `{"state": "idle"}` while leaving this always-active observer
running, matching R1; driver shutdown stops all telemetry and diagnostic workers and their connections.

The same standard port publishes REST measured body `twist` at every fast poll,
with top-level `stamp_ms` equal to that speed reply's receive time. The declared
`timing.stamp_source` is `received`; acquisition latency remains unknown and no
`max_measurement_delay_ms` is claimed. Diagnostic callbacks retain that original
REST stamp and clear cached twist after 250 ms or a future timestamp; a failed
REST reading produces null axes. Diagnostic timing loss does not erase healthy
REST motion feedback. No second odometry port is added.

A separate read-only TCP connection on port 1445 subscribes to
`base/deadreckon_with_gyro_yaw` and integrates every diagnostic displacement
(metres) and yaw increment (radians), then publishes the latest source sample at
`plugins.loco_state.hz`. The diagnostic queue is drained at least 20 Hz even
when publication is slower. Planar integration treats XY as body-frame increments;
this convention still requires a measured moving-robot acceptance test. The
first timestamp group establishes a fresh origin. Pose position is `[x, y, 0]`,
quaternion is XYZW, and covariance is null. The diagnostic integration remains
independent of the REST feedback: `pose.stamp_ms` is mapped diagnostic source
time, and `vendor.motus_slam.stamp_ns` preserves its exact nanoseconds. REST
pose is telemetry only and never replaces this pose.

The diagnostic event's uptime timestamp is mapped to host realtime using five
bounded `/api/platform/v1/timestamp` request intervals. The offset is checked
every 0.5 seconds and follows accepted observations with a continuous ramp in
source time, limited to 1% rate correction and at least 250 ms per ramp. This
keeps normal clock drift from expiring a fixed segment offset. Each ramp begins
no earlier than the latest mapped source timestamp, so published timestamps and
pending equal-timestamp groups are not rewritten. Integrated pose is unchanged. High-latency or inconclusive
probes do not refresh the mapping and are retried on the next diagnostic drain;
two seconds without an accepted clock probe invalidates it. An interval proving
the mapping is outside its budget invalidates the segment immediately.
HTTP clock requests run in a dedicated read-only helper process so camera-bundle
thread scheduling cannot inflate the measured request interval. The helper
returns its original request start/end and monotonic observation time; the
parent retains calibration, the bounded offset history and all existing checks. IPC
receipt is never treated as a fresh observation. A timed-out, broken or
misordered helper channel retires the current segment and is closed/reaped.
The diagnostic TCP subscription and increment integration are unchanged.
Mapping evidence uses `chassis_clock_request_interval_slew`, version `2`, with
the actual integer `offset_ns` for each capture. The arithmetic remains
`source_ms * 1e6 + offset_ns == stamp_ns`; the declared bound stays 50 ms, and
accepted probe intervals must remain inside the existing 25 ms verification
envelope. Invalid probes do not alter the ramp or refresh its two-second TTL.
These clock checks govern the Tianyi producer. PR #371 accepts numeric pose
timestamps across changes in the reported clock offset.

`info().slam_odometry.timing` separates request/header/body time, total probe
time, increment-read time and publication time. `last_loss` preserves the
pre-failure timings across recovery. This instrumentation is not an accuracy
claim or permission to reuse an expired clock mapping.
Each sample retains the original
source milliseconds and the mapping in `vendor.motus_slam.measurement`;
`pose.stamp_ms` is mapped source time, never TCP or HTTP receipt time. The user-selected 50 ms
uncertainty is a software clock-mapping budget, not a bound on sensor acquisition
latency or hardware synchronization. REST pose and speed receive times remain
separate observations and are never used as a SLAM pose fallback.

`info().odom_interface` declares `slam_pose = {"available": true,
"profile": "motus_slam/1"}`, `provides = ["vx", "vy", "wz"]`,
`pose_drift = "unbounded"` and `timing.stamp_source = "received"` for control feedback.
`info().slam_odometry` reports the current tracking/lost state and reason,
`synchronization = "bounded_software"` and `clock_mapping_budget_ms = 50`.
The message uses the existing `motus.odom/1` JSON format, not ROS
`nav_msgs/Odometry`. `pose.frame_id` identifies a unique odometry segment and
`child_frame_id` is `base_link`; `frame = "body"` describes the twist.

Connect `state/odom` to the SLAM card's odometry input. Tianyi supplies the full
`motus_slam/1` capability declaration and source-time diagnostics. PR #371's
ordinary pose decoder reads `pose.stamp_ms`, falling back to top-level
`stamp_ms` when the pose has no independent timestamp. It accepts numeric poses
without clock evidence or a capability declaration; a missing declaration
appears in the card diagnostics. Repeated REST updates retain the diagnostic
pose timestamp.

For static input without a mount, PR #371 assumes the cloud coordinates already
match the pose child. Check the physical clock relationship and camera mount
before using a raw Orbbec cloud with chassis odometry. An explicitly dynamic
mount needs a numeric transform for the cloud.

Timestamp rollback, reordered increments, gaps over 100 ms, data older
than 250 ms, disconnects, or failed clock checks publish `lost` with null pose
and strict `vendor.motus_slam` loss metadata; independently healthy REST twist
remains available for control. Recovery creates a new segment and origin, preventing interpolation
across a reset. A stationary ten-minute native-cloud load probe in 50 ms
software mode completed without loss or segment resets. Moving-robot mapping
and production deployment still require acceptance; the observed publication
interval reached 200 ms, independently of the clock-mapping budget.
The diagnostic source has emitted distinct events with identical millisecond
timestamps, including different IMU payloads. These are source event timestamps,
not proven unique hardware acquisition times. In bounded software mode, equal
source timestamps form a group; every increment is composed in subscription
order, including equal timestamps split across reads. The newest group is held
until a later timestamp closes it, then one final pose is emitted with the
original group timestamp. No intermediate timestamps are invented and identical
increments are not deduplicated. This adds one group of buffering and relies on
the requested `exact_once` subscription delivering ordered increment records;
the SDK does not expose a per-message sequence to independently detect replay.
`vendor.motus_slam` includes `timestamp_semantics = "diagnostic_event_group"`
and `source_events_in_group`. The 50 ms clock-mapping budget does not bound
hardware acquisition latency or this buffering delay. Reconnect still starts a
new trajectory segment.

`displacement` is calculated from the first valid odometry pose during this
driver instance. It contains `origin`, XYZ `translation` in the odom frame,
`distance` (Euclidean translation from that origin, metres), and `yaw` (heading
change wrapped to [-pi, pi], radians). Standard consumers find it under
`vendor.displacement`. Returning to the origin makes `distance` approach zero;
the vendor's total `length` still counts the path travelled. Neither value is
computed by integrating velocity. On a pose failure displacement is null and
the original reference is retained for recovery. Canvas start/stop does not
reset that reference; restarting the driver creates a new one. If the chassis
itself resets its odometry frame, restart the driver to establish a new origin.

Odometry position, RPY, IMU, mileage, displacement, errors, and separate request
timestamps remain under `vendor` too. Short-distance displacement and pose
scale/drift need hardware validation against a measured distance before they
can be used as a precision target. This follows the upstream
[Robot Odometry specification](https://github.com/4paradigm/phanthymotus-driver/blob/main/README_dev.md#robot-odometry-motusodom1).

## Locomotion servo card

`loco_servo` is a separate actuator for an incoming `control/velocity` stream.
It defaults to `/actucore/navi/cmd` on agent-core's domain 42 and accepts JSON
`std_msgs/String` messages using the shared `motus.control/1` twist contract:

```json
{
  "schema": "motus.control/1", "mode": "twist", "dof": 6,
  "values": [0.1, 0, 0, 0, 0, 0.2],
  "source": "navi", "seq": 1, "priority": 0,
  "stamp_ms": 1792370000000,
  "obs_stamp_ms": 1792370000000,
  "ttl_ms": 200
}
```

The timestamps above are examples: producers must supply current Unix
milliseconds and increasing sequence numbers. The six values are body-frame
`[vx, vy, vz, wx, wy, wz]` in m/s and rad/s. This implementation supports `vx`
and `wz` only; lateral, vertical and roll/pitch commands must be zero. This
restriction does not claim lateral motion has been validated on the chassis.
Configured operating caps default to 0.3 m/s and 1.0 rad/s, not vendor maximum
ratings. Non-finite values, unsupported axes and out-of-range commands are
rejected. `ControlSink` checks the schema, TTL, observation age, sequence and
source priority. Rejected/stale messages never feed the watchdog.

The control descriptor declares a conservative `half_width: 0.30` m
(`source: estimate`) for the measured 0.55 m navigation-posture width.
With 0.10 m of clearance on each side, Navi requires a 0.80 m corridor.

The domain-42 input uses the existing socket subscription bridge. Output now
uses the official Slamware C++ SDK, **not ROS `/cmd_vel`**: the Tianyi hardware
check found zero subscribers on that topic. `nav.move_to` and `chassis_raw`
use REST actions; their existence does not establish a `/cmd_vel` receiver.
Discrete REST direction actions cannot preserve arbitrary simultaneous vx/wz.

Live velocity takeover checks the chassis map-localization setting. If it is on,
the driver verifies the chassis is idle, disables localization and reads back the
setting before admitting velocity commands. A failed takeover restores the
previously enabled setting. When worker release or restoration is unconfirmed,
`info` reports `localization_rollback_pending` and `stop` retries the rollback.
After a successful takeover, a normal pause, stop or handover leaves localization
off.

A private `tianyi-loco-sdk` worker connects to `sdk_host:sdk_port` (defaults
`192.168.11.1:1445`, distinct from HTTP port 1448). It calls
`SlamwareCorePlatform::velocityControl(NotMonitored)` so visual following can
operate outside a prebuilt chassis map, then
`VelocityControlMoveAction::setVelocity(vx, 0, wz)`. This velocity action does not
stop solely because map-localization quality is low. It does not change global
speed/brake/emergency-stop parameters; command freshness, watchdog, velocity
limits, ownership checks and fatal SDK-error handling remain enforced.
`native/build_sdk.sh` pins the official ROS2 SDK 5.1.1 GCC11 package
and SHA256 for ARM64 and AMD64; it compiles only this private C++ worker, not
the vendor ROS server. Third-party license notices are installed in
`/usr/share/doc/tianyi-loco-sdk/`.

This SDK-backed path intentionally increases only the Tianyi image by the
installed native worker, its linked vendor dependencies and required notices.
The SDK archive, headers, sources and build tree are removed after compilation;
the size tradeoff is required because Tianyi exposes no usable ROS velocity
subscriber, while discrete REST actions cannot provide continuous combined
linear/angular servo control.

Bundle startup is inert. MCP/canvas `start` subscribes to the default input,
or an explicitly provided `input_topic` / first `input_topics` entry. `start`
also accepts the settings advertised by `config`, including `dry_run: false`;
they are checked and applied before the SDK connection opens. Omitted settings
retain deployment or previously configured values. Form defaults reflect those
current settings, and a successful start preserves them for a later stop/start.
An SDK connection failure is returned as an error, without silently succeeding
in dry-run. Starting an already paused/yielded session does not resume it.

**New cards default to dry-run.** Dry-run does not launch/connect the SDK worker or
create a chassis action. Turning dry-run off while running first requires a
successful read-only SDK connection. Connection alone creates no motion action.
An incompatible SDK/firmware, a disconnected SDK endpoint, or a failed SDK action
is reported as an error; no direction-action fallback is attempted.
The endpoint and actual firmware velocity/heartbeat behavior still require
hardware validation with the new image.

`info` returns the control descriptor, counts, last verdict/output, settings,
and `backend` (type, host/port, connection status, last acknowledged action ID,
error and heartbeat handover wait). `output_topic` is null: there is no ROS
velocity publisher to inspect. `published` is retained for clients, but now
counts successful backend velocity/stop calls (including a stop that was already
acknowledged idle), not network RPCs or measured physical motion.
The backend state/action ID describe the last acknowledgement, not a substitute
for odometry feedback; verify physical motion with `loco_state`.

`wz_limit` (rad/s, default = `max_wz`) clamps admitted non-zero turn commands
before the shared step clamp; explicit all-zero commands are never shaped.
This runtime setting takes effect
without stopping. `last_command_timing.turn` shows `requested_wz`, `wz_limit`
and `shaped_wz`. Angular velocity follows navi's requested turn subject to these
normal limits. Delay compensation and executed-turn integration have been
removed; legacy `yaw_latency_gain` values in saved configuration are ignored
and cannot reactivate them. The coefficient is absent from public card options.

The control descriptor may also carry per-axis response metadata such as
`response.wz = {gain, delay_s, settling_s, source}`. Those values are robot
properties for a planner to consume, not operator tuning knobs. Tianyi leaves
the block absent until the response has been measured or obtained from a
traceable vendor specification; it does not publish guessed timing values.

Tianyi admits observations up to and including 1000 ms old. At DDS publication,
1120 of 1162 nonzero commands in the November 24 afternoon recording and 769
of 800 in the evening recording were within 1000 ms. At 800 ms those counts
were 985 and 692. Age is the DDS publication timestamp minus `obs_stamp_ms`;
delivery and processing can increase the age before the driver checks it.
These recordings characterize input delay. Physical stopping distance requires
a separate measurement.

Input TTL and observation age (1000ms) are admission checks: an already-stale
command is dropped and cannot resume motion or renew the watchdog. Once
admitted, a command no longer stops motion at its producer's per-frame TTL
(commonly 200ms). Its execution deadline ends 500ms after the original
ROS/bridge callback receipt; observation age does not shorten it. (With
`obs_stamp_ms + max_obs_age_ms` as an execution deadline, a stream of old
detections expired every frame and the per-frame clamp restarted from zero,
capping output at one step.) Input age/TTL failures
only drop the stale frame: they do not immediately stop a previously valid
command or renew either deadline. The motion deadline sets velocity to zero
without cancelling the held SDK action or its firmware heartbeat. A fresh
accepted frame can then update the same action directly. If no new valid frame
arrives for 1000ms, the action is cancelled and its heartbeat stops.
IPC, local queue and SDK reply time consume the original receive budgets,
never renew them. A detection older than 1000ms is never admitted, however
many new packets reuse it. `control_interface.rate.watchdog_ms` reports 500 and
`max_obs_age_ms` reports 1000 (admission). Navi sets its velocity-feedback gap
from its own configuration, which defaults to 300ms. Deploy Python and the native
worker together; staged stopping requires the worker's advertised capability.
Python uses the original monotonic receipt time for its silence watchdog; the
native layer receives the remaining bounded execution deadline and independently
sets zero at the motion deadline and cancels at the one-second silence deadline
(with a 20ms polling interval while SDK calls are responsive), even if ROS stops
spinning. It never holds a queue of old velocity commands or reconnects/replays
a failed request. A blocked SDK reply times out (default 250ms), kills the worker
and pauses the card. While the worker owns a motion action it enables the
firmware's one-second heartbeat, including during a soft zero until the bounded
cancel deadline. This is a **seconds-resolution backup**, not a guarantee of an exact one-second stop
after a process crash or network failure. Firmware heartbeat behavior must be
checked on hardware. On an ambiguous failure, handover waits 1.5 seconds for
that firmware lease before another card is permitted to act. A faulted worker
requires explicit stop/start; it does not automatically regain control.

An already-confirmed idle backend does not send a second STOP RPC: this requires
a live worker, no fault, no armed motion, state `ready` and action ID zero. Motion,
unknown state, a dead worker and fault/firmware handover still follow the normal
stop and error paths. Fresh motion uses the same velocity action across short
soft stops; explicit stop, cancellation timeout or failure ends that action.
Forward and angular speeds are submitted together.

An input already past its TTL is dropped without changing its timestamps or
replaying it. A new staged-follow request that has already expired reports
`STALE` and does not renew or cancel the existing session; its original timers
continue to run. Legacy `SET`/`UPDATE` retain their confirmed-stop `EXPIRED`
semantics. A failed stop, transport/ownership error, or a cancellation lease
over 1000ms still follows the fatal pause/firmware-handover path.
`backend.expired_commands`, `last_expired_error`, and `last_write` distinguish
expiry from faults and expose the lease remaining before IPC and the latest
write round-trip time. These timings diagnose latency; they do not establish
the physical stopping time. Expiry and excessive-lease errors are now separate,
with remaining milliseconds reported for the native ingress check.

`backend.native` contains the latest ACK snapshot, not live chassis feedback:
`sequence`, `status` and `stats`. Native `stats.last_set` separates busy checks,
heartbeat start, action creation, ownership verification and velocity-write
times, plus the lease remaining before/after the write. Action start and
confirmed-stop counters, heartbeat refresh counts/times and a fixed stop reason
help distinguish SDK delay from action restarts. Timings include the full SDK
call and do not assume each SDK method is a network round trip. Missing or
malformed optional diagnostics do not change ACK/ERROR handling and never
extend the lease; older workers remain compatible.

The 20Hz command cap compares the starts of SDK applications, not the time
since the previous SDK acknowledgement. A regular 10Hz stream must not lose
every other command just because a vendor call took 70ms of its 100ms period.
When transport bunches arrivals closer than 50ms, the newest motion stays in
the bounded inbox until the next permitted apply slot instead of being thrown
away. Explicit zero always bypasses that pacing. Input TTL freshness,
observation-age limits and the 500ms receive watchdog remain enforced.

The ROS/MCP facade now runs the existing velocity controller in a separate
Python process (`loco_servo_process.py`), rather than in the camera bundle's
Python interpreter. The facade sends original input and receive timestamps over
a nonblocking Unix datagram channel, retaining a priority zero and the latest
motion under backpressure. Lifecycle RPC uses a separate channel; waiting for an
`info` response does not block command reception or SDK execution in the child.
The child owns the shared ControlSink, declared velocity-step limits, watchdog and SDK
backend. Its dedicated control thread consumes the latest command and performs
synchronous SDK calls. The event wakes on arrivals;
an independent maximum-20ms wait bounds watchdog, standing and deferred-apply
checks, without periodically replaying old commands. A separate priority zero slot clears
older pending motion and cannot be overwritten by a later nonzero command;
at most two messages are retained. Intermediate motion frames are coalesced,
not queued in arrival order. Original timestamps/TTLs remain unchanged, so a
frame that has expired while waiting is rejected rather than retimestamped or
replayed. Pause, stop, configuration changes and restart clear pending input;
old-generation receivers and workers cannot deliver motion to a new session.
The process starts only on card start. A session nonce, lifecycle epoch and
subscription generation reject input queued before pause/resume/config/restart.
Standing feedback must be received again after each lifecycle barrier, so a
queued old Bool cannot authorize new motion. Even an idempotent start/config
confirms STOP before clearing pending input. Stop confirms the chassis hold,
joins the controller thread and reaps both child and native helper. Parent EOF
also closes input and stops the child. Unexpected transport/child failure closes
admission and terminates the owned process group; unconfirmed termination or an
unexpired firmware backup wait blocks handover/restart. No automatic restart or
command replay occurs.

When the previous motion lease has expired, a capable native worker accepts
the next fully validated fresh motion in one `UPDATE` request. It confirms any
expired old action's stop, rechecks the new command's original deadline, then
starts/updates velocity before returning one ACK. The driver synchronizes the
shared sink's baseline to zero without an extra STOP/ACK round trip. This
reduces recovery delay; it does not keep expired motion alive or remove the
physical stop required by an expired lease. A failed stop remains fatal, and a
new deadline consumed by stopping never starts a new action. Ordinary `SET`,
zero, pause, configuration changes and explicit handover keep their normal paths.

The capability is negotiated only by a valid initial idle handshake, exposed as
`backend.capabilities.atomic_expiry_update` and `dispatch.expiry_update=native_atomic`.
Older workers remain on `stop_then_set`: after a synchronous confirmed stop,
the controller checks the inbox once more for a priority zero or newer motion
from the same source and priority. Replacement frames still pass full validation
and arbitration with unchanged timestamps. Other sources, priorities and
duplicate/regressing sequence numbers stay queued for normal processing.

`input_queue` reports bridge-delivered `received`, control-selected `processed`,
`coalesced`, lifecycle-`cleared`, `pending`, the latest receive gap and inbox
wait in milliseconds. Existing `counts.received/accepted/dropped` describe the
selected frames examined by the control sink, not intermediate coalesced
frames. `soft_holds` counts local zero-speed holds that retain the action;
`holds` counts hard-stop paths, not distinct physical stops. Native
`soft_stops` and `confirmed_stops` distinguish zero-speed holds from confirmed
action cancellation. During a short gap, `action_id` should stay the same;
after the one-second cancellation deadline, the next motion creates a new one.
`counts.refreshed_after_stop` is retained as a legacy diagnostic field. Freshness
and arbitration now run before any compatibility stop, rather than stopping to
refresh a not-yet-admitted candidate.
`dispatch.mode=process_worker`, `worker_pid`, `worker_alive` and `worker_failed`
identify the isolated controller and expose its health. `controller_mode` is
`dedicated_worker`; `backend.process_id` identifies the native helper.
`transport` reports facade pending slots and coalescing; `input_queue` reports
the child's inbox. Neither counter acknowledges an SDK write.
`last_command_timing`
reports the selected command sequence/TTL, command and observation ages,
remaining lease before/after apply, and apply round-trip duration. `receive_age_ms`
measures generation-to-driver-callback age; `local_wait_ms` measures callback-to-
submission delay, including any synchronous stop before submission. These
measurements are tied to that selected frame, even if a newer one has arrived.
`dispatch.execution_deadline_basis` and the same field in `last_command_timing`
are `receive_watchdog`; `receive_watchdog_ms` is 500. `ttl_ms`
remains the producer's input freshness limit and is not the execution lease.
Continuous
publication alone cannot guarantee continuous motion: expired observations,
receive-watchdog gaps, stale input, explicit zeros, invalid commands and SDK faults still stop or refuse
motion. These timings distinguish those cases from local queue delay.

Nominal acceleration settings default to 0.3 m/s² and 2.0 rad/s². At the
declared 10Hz cadence they become 0.03 m/s and 0.2 rad/s per accepted command in
`limits.max_delta_per_step`; pinned axes have positive tiny step values.
ControlSink is the only step limiter, and its `CLAMPED` verdict reports the
result. There is no second ramp in the SDK callback. Like R1, this is a fixed
per-command step contract, not a strict elapsed-time acceleration guarantee at
a different cadence. The first command is also step-limited from a zero
baseline. `limits.zero_immediate=true` makes a requested zero on either active
axis take effect immediately, including stopping forward motion while still
turning. Pause, stop, lease expiration and watchdog stop also bypass shaping.
Cancelling an SDK action
addresses only this worker's held action handle. Before beginning or updating
motion, the worker checks for another active action or replacement of its own
handle; it refuses to overwrite that action. Raw velocity streaming does not
add obstacle avoidance.

If a native `STALE` reply explicitly confirms that the SDK has already zeroed
velocity, the driver also rebases the shared sink to zero. A stale packet alone
does not change that baseline or renew any accepted deadline. This prevents the
next valid frame from jumping from a remembered old speed after a real stop.

Like R1's per-frame velocity execution, continuous fresh input updates the held
SDK velocity action. A nonzero requested target that passes through exactly
zero during a step-limited reversal sends a zero-velocity update,
without cancelling and recreating that action. The staged `FOLLOW` operation
carries the intermediate zero while retaining the original bounded deadlines.
Legacy workers with the `ZERO` capability can also retain an existing action
across a ramp crossing; older workers safely fall back to stopping. Neither
zero path creates an action while idle. An explicit all-zero input during a
live lease updates the held SDK action to zero without cancelling it, so a
following fresh command can update the same action. A zero received while idle
is a no-op. Lifecycle stop/pause/handover still cancels immediately; the 500ms
receive watchdog first commands zero and the one-second cancellation deadline
then cancels a silent stream. The 1000ms observation admission limit still
rejects stale commands.

Configure loco_servo exposes live settings via `action: config`:

| Setting | Default | Effect |
| --- | --- | --- |
| `dry_run` | true | Validate, shape and count commands without SDK motion; enabling it during real execution first stops/cancels the old SDK action |
| `rotate_only` | false | Suppress translation and preserve yaw rate; unsupported axes remain rejected |
| `require_standing` | false | Require fresh true feedback from a configured domain-0 Bool source; missing/stale/false feedback stops/refuses motion |
| `speed_preset` | normal | Forward-speed limit: `slow` = 0.15, `normal` = 0.30, `fast` = 0.50 m/s; yaw is unchanged |
| `min_vx` | 0 | Measured minimum stable forward speed (m/s), advertised only as `control_interface.limits.min_magnitude[0]`; 0 declares no floor |
| `linear_acceleration` | 0.3 | Nominal m/s² at expected_hz, converted to a shared per-command velocity step |
| `angular_acceleration` | 2.0 | Nominal rad/s² at expected_hz, converted to a shared per-command angular-velocity step |

Changing a speed preset or acceleration setting stops the old motion before
applying the new setting. The next fresh command starts under the new setting.
The preset changes the advertised and enforced `vx` limit; it never silently
multiplies Navi's command and never changes `wz`. Restart Navi after changing
the preset so it snapshots the new downstream limit. `info` reports
`speed_preset`, `vx_limit`, both acceleration settings and the existing
`acceleration_limits` block; a control-process restart preserves settings
within the running Driver. Persist custom settings in the card configuration
or deployment YAML for container recreation.

The 0.50 m/s fast preset is an operational ceiling, not a claim about the
vendor's maximum speed. First verify it with dry-run, then in an open area with
an operator ready to stop the chassis. Use `normal` again if tracking or braking
distance is not acceptable.

`min_vx` must be measured on the chassis before setting it, and cannot exceed
`max_vx`. The servo never raises small input velocities to this value. Existing
Navi can read this planner metadata after it is restarted; Navi code and arrival
logic are unchanged. With the default 0, this change cannot promise to resolve a
goal stalled just outside its distance threshold. Arrival completion/tolerance
requires the planner or a measured minimum-speed declaration, not an invented
floor applied blindly to all motion (including obstacle slowdowns).

Tianyi has no verified native standing FSM in the supplied API. Do not enable
`require_standing` without a verified `standing_topic`. Feedback expires after
`standing_timeout` (default one second). These source parameters and SDK endpoint
parameters live in `plugins.loco_servo` in the deployment YAML.

`pause` stops but retains the subscription; `resume` accepts newly generated
commands. Start/resume/config changes drop pre-transition commands. `stop`
returns idle and releases nodes/worker only once the stop is confirmed (or the
failed worker's firmware lease wait has elapsed); otherwise it reports an error
and remains paused. Starting after stop creates a new worker with no replay.

At the bundle dispatch boundary, a running `loco_servo` session reserves the
chassis for its incoming velocity stream (normally ActuCore `navi`). Waiting
for commands, dry-run and temporary watchdog holds retain this reservation.
`info.chassis_reserved` reports this local reservation; it does not confirm SDK
ownership. Ordinary `nav.move_to/move_by/rotate/rotate_to`, `home.go_home` and
`chassis_raw.move/rotate` requests return an occupancy error without pausing the
stream or writing zero velocity. Pause or stop `loco_servo` explicitly before
switching to those cards. Driver `nav` is a separate REST navigation card from
ActuCore `navi`, which publishes velocity for `loco_servo`.

`nav.cancel`, `home.cancel` and `chassis_raw.brake` bypass the priority rejection
and retain the existing stop handshake. An unconfirmed SDK stop still blocks
handover. Successful handover cancels the owned velocity action and disables its
heartbeat before the other card runs; the yielded stream emits no more motion,
zero or heartbeat writes. Starting/resuming after call-shaped motion still
requires explicit `nav.cancel`, `home.cancel` or `chassis_raw.brake`. Existing
card implementations, `nav_client.py` and `loco_state` are unchanged. Controllers
bypassing the bundle need separate coordination; the SDK firmware heartbeat is
global, with only one active token.

If the first velocity command finds a foreign SDK chassis action, the native
worker reports a recoverable `BUSY` hold. It does not start a heartbeat, create
an action, write velocity, cancel or preempt the foreign owner, and the card
remains running. Each later **fresh** navi frame may retry; once the chassis is
idle, that frame creates the velocity action without requiring a card restart.
No old command is replayed after the owner releases the chassis. A foreign
action held for several seconds may still make navi's independent blocked-motion
detector end its task; explicit `nav.cancel`, `home.cancel` or
`chassis_raw.brake` remains the immediate handover path. Ownership loss after
loco_servo has created its own action remains a fatal fault requiring restart.

SDK ownership failures distinguish an empty held handle, an empty current action,
and different action IDs. Error-path diagnostics include available handle IDs,
statuses and reasons. These diagnostics do not relax ownership checks or add
SDK reads to successful velocity updates. An empty current action alone does
not establish that another controller took over; inspect the recorded details.

### First deployment checks

1. Keep **空跑 = Yes**, start the canvas and issue a navi goal. `received`,
   `accepted` and `dry_run_commands` should increase; `published` stays zero.
   Navi's blocked detector can fire because dry-run intentionally causes no motion.
2. In a controlled hardware test, turning dry-run off must report
   `backend.type = slamware_sdk`, `connected = true`, and no backend error.
   Check odometry against small vx-only, wz-only and combined commands.
3. Test zero, pause, stop, input loss, worker loss, and transfer to/from nav/home
   before using unattended navigation. In an unmapped area, verify that low
   localization quality alone does not terminate visual following. Read the
   actual stop result, not just the UI button state.

Official references: [platform and heartbeat API](https://developer.slamtec.com/docs/slamware/cpp-sdk-en/4.6.2_rtm/slamware_core_platform/),
[velocity action](https://developer.slamtec.com/docs/slamware/cpp-sdk-en/2.8.2_rtm/VelocityControlMoveAction/),
[SDK downloads](https://www.slamtec.com/en/support).

## Head camera snapshot card

The `vision_capture` card subscribes to `/ob_camera_head/color/image_raw` and
provides `capture_image`, `record_video`, `start_recording`, `stop_recording`,
`list`, and `delete` actions. Each capture or recording is saved under
`/opt/phanthy-motus/data/images` and returns a channel-visible path. The
driver derives the corresponding `/work/resource/...` path from the persistent
mount (or uses `PHANTHY_CHANNEL_OUTPUT_DIR` when a deployment uses another
mount). Use that returned path with `channel_reply(files=[{"path": "..."}])`
to send media through Feishu or Telegram. Use `image_name` (without `.jpg`)
for photos and `video_name` (without `.mp4`) for videos. To delete media, pass
Use `delete` with the complete filename in `name`, including `.jpg` or `.mp4`.

## Wrist camera card (`wrist_camera`, multiple instances)

Add `wrist_camera` to the canvas once per desired view. Each instance exposes
**RGB first, Depth second**; each output can be connected independently:

| Port | Output topic | Format |
| --- | --- | --- |
| RGB | `/<namespace>/wrist_camera/<instance_id>/<side>_rgb` | `image/jpeg` |
| Depth | `/<namespace>/wrist_camera/<instance_id>/<side>_depth` | `image/depth-zlib` |

Hyphens in a canvas instance ID become underscores in ROS topic names.
Conflicting normalized instance IDs are rejected. The final topic segment is
`left_rgb`, `left_depth`, `right_rgb` or `right_depth`, so existing Core monitor
panels distinguish wrist sides without frontend changes. Changing the device
keeps the topic; changing the wrist side changes its suffix. After first binding,
changing side, or upgrading from the previous `/rgb` and `/depth` suffixes, refresh
the canvas/monitor to resolve the current instance topics and connections.
The four former `camera_wrist_{left,right}_{rgb,depth}` cards are replaced by
this tool. Existing canvases using those names must replace the old cards,
select their devices, and reconnect RGB/depth to the corresponding ports.

### Select a device and wrist side

Use the card's instance settings (the same mechanism as `ext_mic`). This
change does not relocate settings to the resource sidebar or modify Agent Core.
An unconfigured newly dropped card must be bound before it can supply data:

| Setting | Values | Meaning |
| --- | --- | --- |
| `side` | `left`, `right` | Physical wrist label; required, never inferred |
| `device_id` | selected device | Stable physical device identity; required |
| `fps` | `auto`, `15`, `30` | A supported native frame rate |
| `resolution` | `auto` or a discovered size | Native RGB resolution; depth stays 640x480 |

Confirm physical placement from a label, cable, or preview. If cameras are
installed on the opposite wrists, change the device selection or side labels.
No image rotation, flip, mirror, resizing, or depth-to-colour alignment is
performed. The card does not establish a wrist extrinsic calibration.

Select the intended camera explicitly, even when only one device is connected.
Device selection has no `auto` mode. Saved physical identities are preserved;
unresolved legacy `auto` configurations require selecting a camera again.
Configuration replays and hotplug events never switch to another camera.
RealSense identities use the SDK serial (without assuming a serial length or a
D405 model name). UVC uses `/dev/v4l/by-id` when available, otherwise its USB bus
path: cameras without unique serials should be rechecked if moved to another
USB port. Renumberable `/dev/videoN` indices are not saved as identities.

### Discovery and supported streams

Discovery runs in an isolated process and refreshes periodically (three seconds
between scans, with an eight-second scan deadline). Updated device choices are
advertised through `tools/list`; reopen the settings after Agent Core refreshes
the driver definition. `info` also reports `available_devices` and
`discovery_errors`. Querying `info` does not start or restart capture.

- RealSense: enumerate native RGB8/BGR8 and Z16 profiles using the installed
  `pyrealsense2` SDK, without a camera-model whitelist. This is not a guarantee
  that every RealSense model/firmware works with the pinned SDK.
- Standard USB/UVC: enumerate capture formats with `v4l2-ctl` and capture through
  OpenCV/V4L2. Metadata nodes and duplicate interfaces on one USB bus are
  excluded. UVC provides **RGB only**; the depth port remains in position 1 and
  reports `streams.depth.state: unavailable`. No synthetic depth is generated.
- SDK-owned RealSense/Orbbec nodes are excluded from generic UVC capture to
  avoid duplicate devices, IR/depth mistaken for colour, or stealing the head
  camera. Other vendors' RGB-D SDKs are not implemented by this change.

The container must see the camera's USB devices; the existing privileged
`/dev:/dev` mount supplies this. Cameras attached to another compute board need
capture/transport on that board and are not discovered by local enumeration.

The RGB resolution dropdown is built from the discovered native profiles, with
device names in the labels. It lists the union of usable sizes across devices;
existing Core does not dynamically filter it when the device field changes.
Reopen settings after the tool definition refreshes to see hotplug changes.
The driver validates the chosen device and frame rate when applying settings,
and retains saved offline sizes labelled as currently unavailable. Sizes that
cannot pair with native 640x480 depth at any common frame rate are excluded.

`auto` prefers 15 FPS and native 640x480 where supported, then selects a common
native frame rate and available RGB profile. Explicit RGB size selection does
not resize or change native depth: RGB may be 1280x720 while depth stays 640x480.
Unsupported requests fail with a clear error. **Native depth must be 640x480**, because the current Core
`image/depth-zlib` decoder assumes that size. Other native depth sizes are
reported as unsupported, not resized. Depth is the SDK Z16 data converted using
its actual depth scale to little-endian uint16 **millimetres**, then zlib
compressed; zero means invalid, and out-of-range values do not wrap.

### Preview, sharing, stop and reconnect

Saving a valid instance configuration starts its preview without **Start
Intelligent Control**. Instance bindings and requested preview states are saved
atomically under `/opt/phanthy-motus/data/wrist-camera.json` (the mounted data
directory), so an active preview can be restored after a driver restart.
Saving or replaying the same configuration keeps healthy capture running and
resumes a stopped preview without **Start Intelligent Control**.
Global `info()` advertises enabled instances' topics for Core's periodic
discovery and monitor registration. Allow the next driver heartbeat (up to
30 seconds) after saving a new instance for monitoring to discover its streams.
Removing a card or stopping its project sends `stop(instance_id)` and disables
its preview. Driver shutdown closes all capture resources while retaining the
saved requested state. Do not run two Tianyi driver services against one state
file or the same cameras.

Instances bound to the same physical camera share **one** capture process and
one native stream configuration, with separate topic pairs. Their `side`
labels may differ. Conflicting frame-rate/resolution requests report an error;
stop other users before changing shared capture settings. Stopping one instance
removes only its publication routes; stopping the last releases the device.

Route updates are acknowledged after any in-flight publication completes.
After a successful stop returns, that instance receives no new publications;
DDS messages already queued in transport/subscribers cannot be retracted. An
unresponsive worker is closed after a bounded route-update timeout, and the
remaining requested instances are restarted by the monitor. A native SDK crash
cannot terminate the body-controller process.

A requested instance reports `loading` until fresh frames arrive, `running`
when all supported channels are fresh, and `error` on capture failure or a
12-second first-frame timeout. `streams` reports per-channel freshness/errors;
a healthy RGB stream cannot hide a missing required depth stream. After the
startup grace, a living worker with no fresh supported stream is restarted,
including native startup/read hangs. A fresh sibling stream is preserved. A selected
camera's disappearance stops its session and reports an error; reinserting the
same device retries only instances that remain enabled. Discovery failure alone
does not tear down a healthy capture. Capture requires the loopback-only
`/opt/phanthy-motus/dds-local.xml` profile and publishes on domain 42, without
changing the vendor's domain-0 participant or head-camera services.

RGB/depth remain **unaligned**. ROS timestamps use the host clock, with raw SDK
timestamps reported separately when available; no hardware synchronization is
claimed. Actual per-stream SDK intrinsics are exposed through `camera_info`;
uncalibrated UVC optics remain unknown.

### Runtime dependencies

The image installs `v4l-utils` for UVC capability discovery and pins the prebuilt
Linux ARM64 / CPython 3.10 wheel `pyrealsense2==2.56.5.9235`; no SDK source build
or pip cache is included. All Python dependencies remain in `requirements.txt`.
The wheel is 4,338,854 bytes downloaded / 13,796,155 bytes unpacked (about
4.14 / 13.16 MiB); these are package sizes, not a measured image-size delta.
`libusb-1.0-0` remains an explicit runtime dependency because that wheel declares
`libusb-1.0.so.0` in ELF `DT_NEEDED` and the checked base image did not supply it.

## Raw arm joint card

`arm` directly commands seven joints per selected arm in this canonical order:

```text
[shoulder_pitch, shoulder_roll, shoulder_yaw,
 elbow_pitch, wrist_yaw, wrist_pitch, wrist_roll]
```

The card always exposes separate `left_positions` and `right_positions` arrays
in degrees and publishes both arrays in one 14-joint command, so the arms can
move to different poses simultaneously. There is no `side` selector. Raw arm
input is never mirrored automatically. To create a mirrored right-arm pose manually, negate
shoulder roll, shoulder yaw, wrist yaw, and wrist roll (indices 1, 2, 4, and 6)
from the left pose. Right-arm motor IDs are 21-27 and left-arm IDs are 11-17.
`move_pos` accepts speed [0.2, 1.5] rad/s. `move_ctrl` accepts seven-element
`kp` [10, 200] and `kd` [5, 50] arrays shared by both arms. Raw-control defaults
are `kp=50` and `kd=20` for every joint. The bounded tuning range includes the
tested lower-gain and original-default combinations while excluding zero
position stiffness and the previous unverified extreme upper bounds. These are
still not vendor-certified gains.

`move_pos` uses the rated-current limits from the Tianyi joint specification
table instead of one fixed current for every arm motor. In joint order, each
arm uses `[35, 23, 8, 8, 8, 5, 5]` A for shoulder pitch, shoulder roll,
shoulder yaw, elbow pitch, wrist yaw, wrist pitch, and wrist roll. The same
limits apply to left motor IDs 11-17 and right motor IDs 21-27. Raw and semantic
head position commands use 5 A for motor IDs 1-3. `move_ctrl` has no current
field and is unaffected by this mapping. Do not increase these values beyond
the specification; clear the workspace and keep the emergency stop available
when validating the higher-current shoulder joints.

`move_ctrl` sends a position step with target speed and feed-forward torque set
to zero. The vendor-side controller applies `kp` and `kd`; this driver does not
calculate the PD output or impose a trajectory speed limit. Use small target
changes, begin with low gains, keep the emergency stop available, and use
`move_pos` when bounded motion speed is required.

In practical terms, `move_ctrl` is intended for controller commissioning,
pose holding and already-validated compliant interaction where the operator
needs to tune joint stiffness and damping. Higher `kp` generally increases
position response and holding stiffness but can increase impact and overshoot;
lower `kp` is more compliant but can leave a larger load-dependent position
error. Higher `kd` generally adds damping, while insufficient `kd` can allow
overshoot or oscillation. The exact control law runs in the vendor controller,
so these effects are guidance rather than a driver-side torque calculation.
The same seven-element gain arrays are applied to corresponding joints on both
arms. Do not use `move_ctrl` as a substitute for `move_pos` for routine poses,
large position steps or semantic gestures.

Both modes reject malformed arrays and poses outside the checked-in URDF
limits. They check fresh `/arm/status`, selected motor faults, emergency stop,
and power state before publishing, then wait for newer feedback. Do not command
the raw `arm` and `arm_gesture` cards concurrently because both can publish to
`/arm/cmd_pos`.

For compatibility with dashboard array fields, `left_positions`,
`right_positions`, `kp`, and `kd` accept either native JSON arrays or strings
containing a JSON array. Both forms are decoded into seven numeric values before
the same range and URDF checks run. Direct callers using the former `positions`
field remain supported as a fallback, but its values are sent unchanged to both
arms and are no longer mirrored.

## Head gesture card

`head_gesture` turns safe, bounded head-position commands into cancellable
semantic sequences.

| Item | Value |
|---|---|
| Tool name | `head_gesture` |
| Tool type | `actuator` |
| Robot-side output | `/head/cmd_pos` |
| Message type | `bodyctrl_msgs/msg/CmdSetMotorPosition` |
| Actions | `nod`, `shake`, `scan`, `tilt`, `reset`, `stop` |

Yaw, pitch and roll are clamped to the limits already documented by the raw
`head` card. Starting a new gesture cancels the remaining frames of the previous
gesture; `stop` cancels future frames without issuing an additional pose. A nod
moves from neutral to positive pitch (down) and back to neutral; it never passes
through negative pitch (up).

Before publishing, the card checks fresh `/head/status` data, all three head
motors, motor error codes, emergency-stop state and power state. It then waits
up to two seconds for newer status and verifies that the head moved or was
already at the target. A verified call returns `feedback_verified: true`;
failures return `state: error`, a stable diagnostic `code`, details in the MCP
result, and protocol-level `isError: true`.

| Action | Dashboard defaults | Allowed range |
|---|---|---|
| `nod` | cycles 2, amplitude 12°, speed 30°/s | cycles 1–5, amplitude 5–20°, speed 5–60°/s |
| `shake` | cycles 2, amplitude 25°, speed 30°/s | cycles 1–5, amplitude 5–45°, speed 5–60°/s |
| `scan` | cycles 2, amplitude 25°, speed 30°/s, hold 1.0s/side | cycles 1–5, amplitude 5–45°, speed 5–60°/s, hold 0.2–3.0s/side |
| `tilt` | left, amplitude 12°, speed 30°/s, hold 0.8s | side left/right, amplitude 5–20°, speed 5–60°/s, hold 0.2–3.0s |
| `reset` | speed 30°/s | speed 5–60°/s |
| `stop` | no parameters | no parameters |

## Arm gesture card

`arm_gesture` provides semantic arm motions on top of the existing joint-level
`arm` card.

| Item | Value |
|---|---|
| Tool name | `arm_gesture` |
| Tool type | `actuator` |
| Robot-side output | `/arm/cmd_pos` |
| Message type | `bodyctrl_msgs/msg/CmdSetMotorPosition` |
| Actions | `salute`, `welcome`, `raise`, `shake_hands`, `high_five`, `reset`, `stop` |

The right-arm poses are mirrored from the left-arm definitions and remain
inside the checked-in URDF limits. The preset poses still require low-speed,
clear-area calibration on the target robot before production use. Do not run
the raw `arm` card and `arm_gesture` concurrently because both publish to the
same controller topic.

The semantic poses use a preparation frame before the final gesture. For
`welcome`, `salute`, and `high_five`, shoulder roll and shoulder yaw first
establish the elbow-flexion plane; elbow pitch can then raise the forearm
instead of leaving it horizontal in front of the torso. `salute` uses two
blended stages: the preparation frame bends the elbow and moves wrist yaw to
25 degrees; the second frame raises the upper arm laterally, flexes the elbow
to approximately 110 degrees, and completes wrist yaw at 50 degrees. In this
URDF chain, shoulder yaw rotates the downstream
elbow-pitch axis: positive left-arm yaw (mirrored negative on the right) makes
negative elbow pitch lift and fold the forearm inward, while the opposite yaw
direction drives the forearm downward. The preparation stage has no dwell and
hands off at 90% of its calculated transition time to avoid stop-start motion.
The action is intentionally limited to one arm at a time to avoid interference
near the head. The preparation frame bends the elbow before completing the
shoulder rotation, avoiding a fully extended sweep near the head. `welcome`
raises the hand beside and above the torso rather than in front of the chest.
It keeps shoulder yaw and all wrist axes fixed at their selected values, with
all three wrist angles remaining neutral throughout. It sweeps elbow pitch
between -110 and -90 degrees, which the checked-in URDF places mainly along the
lateral axis; changing shoulder yaw here would instead move the hand mainly
forward and backward.
`raise` lifts the upper arm close to overhead while keeping only a moderate
elbow bend, making its silhouette distinct from `welcome`.
`shake_hands` extends one arm with a smaller shoulder-pitch angle than the old
forward-reach pose and uses a small elbow sweep for the handshake.
`high_five` places the wrist approximately 0.37 m in front of the torso plane
and at approximately the shoulder-joint height in the checked-in URDF.

Wrist pitch stays neutral in every semantic frame. `salute` moves wrist yaw
progressively from 25 degrees in the preparation frame to 50 degrees in the
final frame. `welcome` keeps all wrist joints at zero for the entire sequence.
For the left-arm `high_five`, wrist roll moves from 10 degrees in the
preparation frame to 50 degrees in the final frame; the right arm uses the
mirrored negative angles.

The URDF defines joint axes and limits but contains no hand palm frame and no
arm visual/collision geometry. Palm-facing wrist values are therefore
conservative starting points, not geometrically proven orientations. Calibrate
`welcome`, `salute`, and `high_five` one arm at a time at low speed
with a clear workspace. Bilateral `salute` remains blocked because the hands
move near the head. Bilateral `high_five` is allowed because its mirrored paths
remain separated in front of the shoulders. Actions such as clapping, hugging,
and crossing arms are intentionally not provided until collision geometry or a
separate collision checker is available.

Before publishing an action, the card checks fresh `/arm/status` data, all
selected motor IDs, motor error codes, the physical/remote emergency stop and
power state. After publishing, it waits up to two seconds for a newer
`/arm/status` sample and verifies that a selected joint moved (or was already
at the requested target). The MCP result therefore distinguishes a scheduled
action from controller feedback with `feedback_verified: true`. Failures return
`state: error`, a stable `code`, the human-readable `error`, and relevant
diagnostic details.
MCP tool failures are also marked with the protocol-level `isError: true`, so
the dashboard/agent can distinguish them from successful results without
parsing the text payload first.

The SDK does not expose a dedicated "self-check completed" field in the message
types used here. A no-motion result can therefore identify an incomplete
self-check/Not Ready state as a likely cause, but cannot claim it conclusively.
Complete the documented startup self-check and confirm the whole-body status
light indicates Ready before running arm actions.

| Action | Dashboard defaults | Allowed range |
|---|---|---|
| `salute` | right arm, speed 0.5rad/s | side left/right, speed 0.2–1.5rad/s |
| `welcome` | right arm, cycles 2, speed 0.5rad/s | side left/right/both, cycles 1–5, speed 0.2–1.5rad/s |
| `raise` | right arm, speed 0.5rad/s | side left/right/both, speed 0.2–1.5rad/s |
| `shake_hands` | right arm, cycles 2, speed 0.5rad/s | side left/right/both, cycles 1–5, speed 0.2–1.5rad/s |
| `high_five` | right arm, speed 0.5rad/s | side left/right/both, speed 0.2–1.5rad/s |
| `reset` | right arm, speed 0.5rad/s | side left/right/both, speed 0.2–1.5rad/s |
| `stop` | no parameters | no parameters |

## External mic on PC1 (`ext_mic` network source)

A USB mic (e.g. a DJI Wireless Mic receiver) plugged into **PC1** is captured
there by `audio_sender.py` and streamed to the driver on PC2 as raw PCM-16k
over TCP (`tcp://192.168.41.1:9800/pcm16k`). PC1 is configured under
`plugins.ext_mic.network_sources` in `config.yaml`.

At startup, and again whenever the card's SSH settings are saved, the driver
prepares PC1 over SSH (`ext_devices.probe_remote_host`):

| Step | What it does | When it cannot |
|---|---|---|
| Devices | `arecord -l` as the SSH user; prefers a USB card | logs which of: SSH failed / no card in the kernel / no capture device |
| Permission | if the kernel has cards but the user is not in `audio`, runs `sudo usermod -aG audio <user>` with the SSH password | logs the exact command to run by hand |
| Sender | copies `audio_sender.py` when **its content** differs (md5), and restarts it | logs `deploy failed` |
| Streaming | ready only once bytes arrive on the port — silence counts, an open port does not | names the option `[not streaming]` and logs the tail of `/tmp/audio_sender.log` |

`audio_sender.py` needs `python3` and `numpy` on PC1 (Ubuntu 22.04 ships both).
It uses pyalsaaudio when a working one is installed and otherwise captures
through `arecord`, so PC1 needs no pip install and no internet. If its capture
fails, the process exits rather than keep an empty port open, and the next
health check restarts it.

## RGB-D input for generic visual odometry

The existing `camera_head`, `camera_depth` and `imu` cards share one private
calibrated source. The standalone `camera_rgbd` card is retired. The sole
`camera_head` output on `/<ns>/camera/head` now carries calibrated RGB for both
display and computation; the added `/camera/rgbd/color` output is removed.
The sole `camera_depth` output stays on
`/<ns>/camera/head/depth`: display, RGB-D odometry and Point Cloud all subscribe
to the same 640×480 little-endian uint16 millimetre depth, zlib-compressed in
`CompressedImage`; zero pixels are invalid. The old independent display depth
crop/encoder and `/camera/rgbd/depth` publisher are removed. Geometry follows
the calibrated computation path. Both images use a common valid centered 4:3
field with updated K, cropping rays outside either lens instead of adding black
padding or stretching RGB alone. The field of view may narrow. Both streams
follow `plugins.camera_depth.hz` (default 8 Hz), including the RGB display.
The native color callback also feeds the original RGB watchdog.
`vision_capture` still captures the original raw photo/video stream.

Each image card waits up to ten seconds for registration/time parameters,
both native `CameraInfo` messages and its own first calibrated publication.
After calibration, each card can publish fresh images while the other native
stream is missing. A newly attached or resumed stream joins the active
sibling's sampling phase when possible. Each output retains its original
capture header. Consumers that require a synchronized RGB-D observation pair
these headers. Color is sampled using its distortion and intrinsics onto the
registered depth optical rays. Both cards declare the common pinhole K.
Connect registered RGB and the original depth output to Perception's `rgbd_odometry`. The same depth output feeds Point Cloud with
`metric_cloud=true`; its `sensor/pointcloud2` and the odometry's `state/odom`
feed SLAM in the common camera frame. Existing display pointcloud packets are
not metric SLAM inputs. This uses the existing runtime identical-frame route,
not a new verified independent-clock/provenance protocol.

A color/depth start that reaches this deadline returns `state=error` and the
current waiting reason, so Core reports a source startup failure. Subsequent
`info` stays `unavailable` until the source checks pass. Card `info`/`get_tool`
and the private source expose a bounded
`source_status`: parameter-service discovery, request/response or registration
and global-clock validation; receipt of color/depth `CameraInfo`; rectified
geometry; and the first calibrated output. `reason` names the current wait or
validation failure. Only scalar flags and parameter values are included, with
no source image payloads or history. Full source restarts require new
`CameraInfo` messages; prior-start calibration is discarded. A pending parameter
response is reported as waiting and is not automatically cancelled or retried.
`source_status.streams` reports per-start color/depth receive counts and last
capture/arrival times. Each image stream records its selected capture timestamp
(`sampled_capture_ns`), successful publication count and last publication time.
A previously ready card reports `output_stale` after the longer of 500 ms and
two configured output periods without a successful publication.
`imu_status.publication_attempts` counts local publish calls that returned
successfully; `max_capture_gap_ns` tracks their largest capture interval. These
do not certify downstream delivery or cover an ongoing interruption before its
next publication. Inspect consumer capture/arrival times to locate delivery gaps.

The existing `imu` card keeps its display output and appends the named optional
`camera_imu` port (`sensor/imu`) on `/<ns>/camera/rgbd/imu`. It publishes
`motus.imu/1` JSON through
`std_msgs/String`, using the existing `/ob_camera_head/{gyro,accel}/sample`
streams. One native subscription per stream feeds the display and computation.
The display can show either raw vector before TF or calibration is ready.
Its worker caps sample updates at 30 Hz and emits a snapshot every 0.5 s.
Each raw vector keeps its actual source frame and capture timestamp;
separate timestamped TF rotations express both source frames in the RGB-D
camera optical frame. It reuses the RGB-D global header clock gate and pairs
motion captures within 20 ms. Missing streams, TF, calibration or fresh captures
withhold only IMU; `info.imu_status` explains availability independently of
RGB-D readiness. Disabling `plugins.imu.enabled` removes the card and its
computation subscriptions. No camera or vendor service is started for motion, and no body/head
mount or native orientation is assumed. Consumer attitude assistance remains
off until its `imu_assisted` option is enabled. A source restart or capture
interruption over 500 ms creates a new motion epoch.

Tianyi hosts running Orbbec ROS 2.5.4 need the separate camera-service
[capture-clock patch](patches/README.md) for independent gyro/accel timestamps
to honor `time_domain=global`. A Motus driver image update alone does not fix
that host service. Samples still pass the unchanged 500 ms freshness and
20 ms pairing checks. Superseded accel history is pruned, and
missing captures cannot pin subsequent valid gyro/accel pairs.

With IMU enabled, the camera input node runs on its own single-threaded
executor in the existing vendor ROS context. It remains alive across source
stop/start so stopped subscriptions discard old input; context shutdown stops
the executor. Callback failure makes the source unavailable and requires a
Driver restart. Images use their own source executor. Both image outputs sample by their
own capture timestamps at the configured `plugins.camera_depth.hz` limit
(default 8 Hz). This is a rate
limit, not an exact delivery guarantee. Compressed payloads use ROS byte arrays to
avoid Python's per-byte message setter validation without changing encoding.

The internal sidecar publishes `motus.camera_mount/1` JSON on
`camera/rgbd/body_mount`. Both RGB-D `camera_info.vendor.body_mount`
entries declare this topic automatically, so the generic consumer needs no
manual body matrix or extra input wire. Each packet queries TF from the actual
rectified optical frame into `base_link` at the original image capture
timestamp and is published before its matching image. `CAMERA_BODY_FRAME`
can select another body frame name; it does not supply a transform. The
`matrix` field is a 4×4 body-from-camera transform with translations in metres.
Head motion is supported by querying every capture rather than freezing a
startup transform. A source restart creates a new body-mount epoch.

Each card's start is idempotent; stopping it suppresses only its own outputs.
The last user stops the shared worker, while persistent ROS subscriptions
discard stopped input. Capture and per-card queue epochs prevent buffered
frames from crossing a restart. IMU restart requires fresh gyro and accel.
Depth geometry/clock failure stops shared depth rather than falling back to
display-only pixels or arrival timestamps. Optional IMU/body-TF failure is
reported separately while healthy image streams keep publishing.

Canvas migration: replace old `camera_rgbd` connections with `camera_head`'s
single original RGB port, the single original `camera_depth` port and optional
`imu`'s `camera_imu` port. Reconnect any `/camera/rgbd/color` links to
`/<ns>/camera/head`; restart consumers to refresh their calibration. Existing
original RGB/depth display links keep their topics and formats.
This redistribution has offline regression/consumer checks only; earlier
hardware IMU results do not validate this new card lifecycle or performance.

Missing TF, invalid frames/timestamps or unavailable `tf2_ros` produce an
explicit unavailable packet without a held matrix; images and IMU continue.
Before publication, the image worker gives native TF a bounded 150 ms delivery wait
for the latest capture selected for publication, outside the camera lock so the shared
executor can deliver TF. It then performs the original exact-time lookup for
each published capture and rechecks stop/client epochs. This delivery wait
does not relax synchronization accuracy or permit latest/held transforms;
the optional capture-certificate path retains its existing admission checks.
`info.body_mount_status` reports this independently of camera readiness. TF
availability is not physical calibration: `accuracy_validated` stays false,
and the local visualization URDF does not establish the installed optical
chain. Real TF availability, timing and mount accuracy remain hardware checks.
Camera odometry and pointcloud SLAM keep their camera reference; a compatible
consumer may attach a separately named body pose from matching capture evidence.

The native cloud budget is configured to 20 MB for the observed 1280×720
source. Clock and physical alignment acceptance remain real-device checks;
source declarations do not turn the unverified PR519 SLAM metadata into a
verified clock relation. Sustained tracking and map save/reopen are pending
the user's next test window, not established by offline source tests.

### Generic RGB-D short-term compensation

Perception's generic `rgbd_odometry` card supports the instance settings
`imu_assisted=true`, `short_term_compensation=true`, `depth_geometry=true`.
Connect the same RGB-D pair and optional camera IMU port. The driver reports
full factory/TF sensor-origin translations in `motus.imu/1`; inspect
`imu_status.fusion` for calibration availability. Rotation-only or unsupported
motion sources still support the existing video/attitude modes but cannot
provide translational compensation. No extra SDK owner or robot-specific
fusion algorithm is added.

Keep the camera still for at least0.5s of visual/IMU initialization. The
consumer estimates camera pose using ESKF and conditionally uses observable
depth geometry. Inertial/depth predictions are explicitly non-mapping; SLAM
pauses during coasting/recovery. The hard visual correction timeout is1s
and modeled position sigma limit0.10m; these are software/model thresholds,
not measured robot accuracy. Source clock/mount identity must remain fixed.
See the [2026-11-12 IMU validation](patches/validation-20261112.md) for
the 600-second static IMU continuity result and remaining visual continuity
and motion-accuracy limits.

### Shared-depth RGB pixel consumers

Consumers that combine RGB pixel coordinates with the shared depth must use
`/<ns>/camera/head`, the shared calibrated RGB output. This also applies to
VOP/Measure connections. If Measure overlays an RGB image, set its existing
`camera_topic` to that topic rather than relying on its `/camera/color` or
`/camera/rgb` default guesses.
No camera-to-body matrix or guessed calibration is introduced by this wiring.

### Opt-in estimated capture-time body chain

`plugins.camera_depth.estimated_body_tf: true` enables the estimated mount
certificate gate for the shared camera source. It defaults to false. Run
`python3 /work/estimated_body_tf.py` in the driver container after sourcing
ROS and `/tianyi_ws/install/setup.bash`, with the vendor DDS profile and
`PYTHONPATH=/work`. Authenticate the read-only motion-board clock probe with
`MOTION_CLOCK_PASSWORD` from the deployment environment, or an SSH key.
Never put credentials in the image or configuration tracked in Git.

`resource/body_tf_estimate.json` pins the audited XARM V1.2.27 chain and motor
mapping: first leg pitch is motor 52; second leg pitch is motor 51 minus 52.
The body origin and public head-camera extrinsic are **estimates**, not physical
measurements. Their provenance and `accuracy_validated: false` remain in the
configuration and mount diagnostics; no additional card prompt is needed.
The companion composes base-to-camera-root with the inverse native optical
transform, preserving the camera driver's existing optical TF parent.

Persistent SSH round trips refresh the motion-to-host clock mapping every
250 ms. A calibration round trip over 8 ms is rejected; the last accepted
mapping expires after 2 seconds. Each image requires joint samples bracketing
its capture, with bracket width plus clock uncertainty and drift allowance
at most 50 ms. Expired mappings, clock discontinuities, stale captures and
missing brackets produce no valid certificate. This is a bounded software
synchronization policy, not proof of hardware acquisition accuracy.

Internal exact-capture certificates travel on domain 0, outside the domain-42
socket bridge. The camera publishes the corresponding body-mount packet through
its normal bridge before each image. It never fills missing certificates using
TF interpolation or a held matrix. The existing RGB-D consumer can attach a
separate body pose; its main camera odometry and SLAM camera reference remain
unchanged. This does not certify the raw native PointCloud2 input for direct
chassis-odometry SLAM.

For an opt-in persistent deployment, install `deploy/estimated-body-tf.service`
as a user service and create `~/.config/phanthy/tianyi-motion-clock.env` with
mode 0600 containing the clock credential. Enable with
`systemctl --user enable --now estimated-body-tf.service`. The container must
contain this version and enable the configuration above. The service retries
when the driver restarts; boot startup also requires the user's service manager
to be enabled at boot. To roll back, disable the user service, set
`estimated_body_tf: false`, and restart the driver. The hardware camera must
remain in global time mode throughout.


### Capture helper packaging

The Tianyi Dockerfile copies `x-humanoid/tianyi2.0/camera_mount.py` and
`x-humanoid/tianyi2.0/capture_clock.py` into `/work/` alongside their consumers.
The camera paths use `camera_mount.py` for capture-time TF validation and
publication. RGB-D and odometry use `capture_clock.py` for host clock/boot
identity. The Tianyi image supplies NumPy and `ros-humble-tf2-ros`.

The standalone estimated-TF companion installs `common.logsafe` before loading
NumPy or ROS, just as the bundle entry point does. Importing its helpers leaves
the caller's output streams unchanged.

The shared capture-TF delivery wait is bounded at 150 ms. It does not change the
50 ms synchronization-error contract, timestamps, or exact lookup semantics.
No robot names, mounting angles or frames are embedded in this helper. Missing
transforms still produce explicit unavailable packets. The change adds Python
source only and no shared binary dependencies. Offline coverage includes delayed
TF, stop during the wait, timeout without held-transform reuse, and repeated
start/stop before a first camera frame.


### Native cloud consumer compatibility

The Point Cloud card keeps its packed `sensor/pointcloud` display port and
separately advertises native `sensor/pointcloud2` on `/NS/camera/head/points_native`.
The latter is a computation port supported by Core and Perception PR371, not a
second packed display stream. See the repository's spatial computation formats.

`/points_native/metadata` carries diagnostic source headers and payload hashes.
Both topics are BEST_EFFORT; no cross-topic order or delivery is promised.
PR371's static numeric input path accepts the cloud before, after or without
that sidecar. It does not require provenance proof or a sidecar retry protocol.
Physical pose/cloud timing and mounting remain provider responsibilities; raw
Orbbec output is not thereby certified to match chassis odometry. Explicit
dynamic mounting needs an actual numeric matrix. The RGB-D camera-reference
route uses its paired depth-derived cloud and camera pose.

Current PR371 accepts source/read/receipt integer timestamps and descriptive
metadata as covered by the [numeric input tests](https://github.com/4paradigm/phanthymotus/blob/8d38150c2d3be9e7074b5aa9b8b67f806daaf888/perception/tests/test_pointcloud_slam_numeric_input.py).
Older capture-identity and freshness requirements described in historical
validation notes are not current consumer admission requirements.

### Companion stop and source timing

The estimated-TF clock reader accumulates bounded pipe chunks while polling
its stop event; a partial SSH response cannot block `readline()` during close.
The worker's existing cleanup terminates and waits for its child. Tests use a
real local child returning a partial line and verify both worker and child exit.
ROS initialization installs its default signal handlers, and the existing
`finally` block closes the clock worker before destroying the ROS node.

`Restart=always` does not restart a unit explicitly stopped with `systemctl stop`
or `disable --now`; see [systemd.service](https://www.freedesktop.org/software/systemd/man/latest/systemd.service.html#Restart=).
The source-time chassis mapper checks age against read completion, so a delayed
read increases age and cannot refresh an old source increment. RGB-D's positive
capture-interval condition also skips regressed/repeated depth capture times;
the tests cover both behaviors without adding new admission restrictions.

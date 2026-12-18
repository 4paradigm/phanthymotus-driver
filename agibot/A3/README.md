# A3 Ultra sensor notes

The HDU publishes one selected input on `/audiohal/audio/capture`.
Start `mic` for the built-in array (`/agibot_a3/mic/audio`) or `ext_mic` for the
USB receiver (`/agibot_a3/ext_mic/audio`). Start selects the source automatically.
`ext_mic` detects the receiver the way G1's `ext_mic` detects its USB device:
after switching it waits up to `mic_detect_timeout_s` (1.5 s) for a capture
frame with the receiver's layout, because the HDU reads back `mic_source=1` even
with nothing plugged in. Without one the start fails with `未检测到外置麦克风`
and the previous source is restored; `info` reports `detected`.
Stop the active card before starting the other one. A conflicting start returns
`不能同时启用内外置麦`. Remove the old `interaction` card from saved canvases.
Stopping a card stops its output and leaves the HDU selection unchanged for recording.
The driver still disables built-in voice at startup by default (`disable_builtin_voice`).
Only the selected card receives frames. On this firmware the USB capture
has one microphone and one reference channel, while the array has eight
microphones and two references. Both outputs exclude the reference audio.

The two wrist D405 camera topics are advertised by the robot's
`hal_depth_camera_node`, but on the inspected A3 Ultra they have no image
samples (four-second best-effort probes returned none). The driver therefore
does not expose wrist camera cards or subscribe to those topics. This is a
robot HAL/firmware issue, not a frontend topic-name issue; restore the entries
in `config.yaml` and `driver.yaml` only after the vendor node produces samples.

The joints card combines arm, hand, neck, waist, and leg feedback. Pelvis IMU
orientation is published as `imu_quat` for root tilt; a lying pose cannot be
represented by joint angles alone.

The remaining camera preview streams are rate-limited before JPEG encoding.
This bounds queue growth and keeps the latest frame available to the dashboard.

## Leg odometry: `odom`

`odom` republishes the robot's `/legged_odometry_node/legged_odometry`
(nav_msgs/Odometry) as `motus.odom/1` on `state/odom`, for ActuCore's `navi`
card (stuck detection and self-motion compensation). `rate_hz` (default 10) is
the publish interval; values outside (0, 50] fall back to the default. Each
sample carries the window's mean twist and the
newest pose, so every reading is averaged rather than sampled.

- Only `vx`/`vy`/`wz` are declared. The node also fills `vz`/`wx`/`wy`; they are
  published as `null` until they have been measured against a known trajectory
  on the robot.
- The node publishes its twist in the **odometry frame**, not in
  `child_frame_id`. Measured on the robot (2026-12-18): over one straight walk
  the integral of the twist equalled the change in pose to 5 mm, `(-1.22,
  -2.47)` m for both. The card rotates each reading's twist by that reading's
  own yaw into the body frame, so `frame: body` describes what it publishes;
  the node's own values are in `vendor.twist_odom`, with the yaw used in
  `vendor.yaw`. **Still to confirm on the robot**: that this body frame has x
  forward and y left, with a strafe and a turn in place.
- `pose` is dead reckoning from wherever the node started (`pose_drift`:
  `unbounded`), in the node's own frame (`vendor.frame_id`). It is not a map
  pose; `controlled_spatial` is the card for that.
- `stamp_ms` follows `common.odom.resolve_stamp_ms`. The robot's own stamp is
  quoted when it is a plausible wall clock within 2 s of the host's, so a
  reading delayed in transport keeps its true age; otherwise the host receive
  time is published. `vendor.stamp_source`, `vendor.stamp_reason` and
  `vendor.stamp_skew_ms` say which one arrived. Because the source is decided
  per reading, the interface declares no `timing`; navi then ages samples by
  its own receipt time and says so in `degraded`.

The subscription is shared with `loco`, which reads the same topic to confirm
relative turns; it exists when either card is enabled.

`info()` reports `samples` (published since the driver started) and
`last_sample_ago_ms`. A robot standing still still publishes leg odometry, so
`samples` staying at 0 means the topic is not arriving.

## Cameras: `ext_camera`

`ext_camera` is one multi-instance sensor card for all ten streams in
`cameras.py` `STREAMS`. Each canvas card selects one stream in its settings
(gear button, `stream`) and outputs that stream's topic. Two running cards
cannot use the same stream. The selection and whether each card is running are
saved in `/opt/phanthy-motus/data/a3-ext-camera.json`; on driver restart the
cards that were running resume without a new `start` from the canvas. A
resumed card gives its stream up if another card starts the same stream.

A card's raw camera subscription (relay and driver) is created on `start` and
destroyed on `stop`, so stopped cards use no bandwidth. Both processes change
subscriptions only on the thread that spins their executor, between
`spin_once` steps, and tolerate a callback of a just-destroyed subscription.
Destroying one from another thread crashed the relay and permanently stopped
the driver's media executor on the A3 (`InvalidHandle: cannot use
Destroyable because destruction was requested`).

Notes on health, counters, and preview settings:

- In relay mode (`A3_JAZZY_RELAY=1`), `frames_received` in `info()` counts
  frames received from the host `jazzy_relay` (after relay rate-limiting and
  JPEG/depth encoding), not raw HAL frames; `frames_published` counts frames
  successfully published to the core domain.
- `jazzy_relay.py` periodically writes a heartbeat file (`status.json` beside
  `active_streams`, overridable via `A3_RELAY_STATUS_FILE`); `info()` reports
  `relay_alive` and surfaces an error if the heartbeat times out. `jazzy_relay.sh`
  runs the relay under a watchdog with exponential backoff.
- Relay preview parameters (relay mode, `A3_JAZZY_RELAY=1`) are set **only**
  by environment variables on the driver container, which the host relay
  inherits: `A3_RELAY_MAX_DIMENSION` (default `384`, `0` disables resizing),
  `A3_RELAY_JPEG_QUALITY` (default `30`), and `A3_RELAY_MAX_FPS` (default
  `6.0`). Set them in `deploy/service.yml` and recreate the container.
  The relay does not read `config.yaml`, so editing
  `plugins.ext_camera.preview.max_dimension` / `jpeg_quality` / `max_fps`
  does **not** change relay output. In relay mode, `info()` reports the values
  from the relay heartbeat (`status.json` `preview`), that is, what the relay
  actually uses.
- `plugins.ext_camera.preview` in `config.yaml` only affects the driver
  process: `local_jpeg_quality` (default `50`, overridable by
  `A3_LOCAL_JPEG_QUALITY`) is the JPEG quality of the local encoder when the
  relay is off. The other three keys are only the fallback values `info()`
  reports when no relay heartbeat is available.
- Depth unit is reported as `mm` (`depth_scale_m: 0.001`, assuming uint16
  millimetres from HAL; verify on the physical robot).

`info()` returns a `motus.camera/1` `camera_info` declaration for the stream:

- RGB `width`/`height` are the size observed on the published topic (null
  until a frame arrives). With the relay, RGB is resized to a 384 px long side.
- Depth is always published at 640x480, the `image/depth-zlib` contract. Both
  the relay and the local encoder stretch the whole frame to that size with
  nearest-neighbour sampling, so the horizontal FOV is unchanged.
- `vendor.source_size` is the native HAL frame size. The relay writes it to
  `/opt/phanthy-motus/data/a3-relay/source_sizes.json`, beside its control file.
- Fisheye streams declare `distortion_model: fisheye` with no FOV
  (`source: unknown`). No A3 fisheye lens has been measured.
- D457/D415 streams use the Intel datasheet FOV (`source: vendor-spec`) only
  when the native frame has the datasheet aspect ratio.
- `K`/`D` are null: the HAL publishes no CameraInfo topic.

Open items to check on the robot: native resolutions (see `source_sizes.json`)
and FOV measurement with `phanthymotus/actucore/tools/measure_fov.py`.

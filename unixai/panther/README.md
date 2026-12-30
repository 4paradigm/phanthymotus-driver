# UniX AI Panther Driver

ROS 2 Humble driver for the UniX AI Panther mobile manipulator.

The robot-facing process uses CycloneDDS on domain 0. A separate spawned
process publishes normalized sensor-card data to Agent Core on FastDDS domain
42 using `/opt/phanthy-motus/dds-local.xml`; raw robot command topics never
cross that bridge.

The robot-side CycloneDDS context loads the host Panther profile from
`/home/unix_ai/config/cyclonedds.xml`. Panther confines its domain-0 graph to
`127.0.0.1`; host networking and the shared profile are therefore both
required for discovery.

## Implemented cards

- Sensors: `joints`/`model`, compact `robot_state`, `battery`, `imu`, `odom`,
  `laser_scan` point cloud, lazy `camera_color`, and lazy `camera_depth`.
- Actuators: `base_drive`, `base_servo`, `loco_relative_move`, `arm_control`, `gripper`, `lifting`, `head`, and `head_gesture`.
- Teleoperation: `teleop_control` for PICO dual-arm control and trajectory teaching.
- Audio: `mic` publishes `audio/pcm-16k` from the host PulseAudio source;
  `speaker` plays a canvas-connected `audio/pcm-16k` stream through its sink.
- Media: `vision_capture` takes JPEG photos, records MP4 clips with optional microphone audio, and lists or deletes saved files.

The audio cards run in separate domain-42 processes and use the host PulseAudio
server; they never open ALSA devices directly. `PANTHER_PULSE_SERVER=auto`
(the default) probes the usual runtime socket and the vendor's randomly named
`/tmp/pulse-*/native` sockets on every start. Compose exposes host `/tmp` at
`/run/panther-host-tmp` read-only, so a reboot does not bake an obsolete socket
name into the deployment. The cookie is mounted read-only; override
`PANTHER_PULSE_COOKIE_PATH` if it differs from
`/home/unix_ai/.config/pulse/cookie`.

Verified physical routes on the development robot are the AISpeech USB
`Mic Arry 8` source and C-Media USB Audio Device sink. `platform-sound` is the
onboard sound card, not these devices. Override `PANTHER_PULSE_SOURCE` and
`PANTHER_PULSE_SINK` after checking `pactl list short sources/sinks` on another
robot. Pulse clients run as host UID 1001/GID 1002; override
`PANTHER_PULSE_UID/GID` if the audio user differs. PCM is signed 16-bit
little-endian, mono, 16000 Hz; microphone packets contain 2048 bytes (64 ms).
`speaker.start(input_topic=...)` subscribes to `audio_msgs/AudioChunk` on the
connected domain-42 topic. Playback validates format/sample alignment, handles
partial pipe writes, and reports buffer overflow rather than silently dropping
speech. Use `mic -> ASR` and `TTS -> speaker` on the canvas. For simultaneous
listening and speaking, insert the perception echo-cancellation card before ASR.

`speaker` also accepts `get_volume` and `set_volume(volume)`:

```json
{"action": "get_volume"}
{"action": "set_volume", "volume": 50}
```

Volume is an integer from 0 to 100 and controls only this card's playback
stream: 0 is silent, 50 halves PCM amplitude (about -6 dB), and the default
100 preserves the original PCM level. Responses include `volume` and
`volume_scope: "stream"`; this is not a reading of the host master volume.
The independent host/speaker volume still affects physical loudness.
Settings can be queried or changed while idle without opening an audio device,
and changes during playback apply to subsequent dequeued blocks. Audio already
buffered in PulseAudio may still play at the previous level. Volume survives
card stop/start and worker restarts, but resets when the driver restarts
(optional `audio.speaker_volume` config sets its initial value). It does not
change microphone samples, the input topic, or the host's shared sink volume.

## Computation inputs compatible with PR519

The existing camera, IMU and odometry cards also supply the numeric contracts
used by [Tianyi PR519](https://github.com/4paradigm/phanthymotus-driver/pull/519).
Agent Core is unchanged. Topic paths below use `/<namespace>/panther` as `P`.

| Card / output | Format and message | Geometry / units / timing |
|---|---|---|
| `camera_color`, `P/camera/rgb` | `image/jpeg`, `sensor_msgs/CompressedImage` | Rectified 640x480 JPEG; original source frame and capture header |
| `camera_depth`, `P/camera/depth` | `image/depth-zlib`, `sensor_msgs/CompressedImage` | 640x480 LE uint16 axial millimetres, zero invalid, zlib without a header prefix |
| `imu`, original `P/imu` | `data/json`, `std_msgs/String` | Existing body IMU display remains available |
| `imu.camera_imu`, `P/camera/rgbd/imu` | `sensor/imu`, `std_msgs/String`, `motus.imu/1` JSON | Raw camera gyro xyz in rad/s and acceleration xyz in m/s², source nanosecond times, optical-frame rotations and sensor origins from TF |
| `odom`, `P/state/odom` | `state/odom`, `std_msgs/String`, `motus.odom/1` JSON | Body `[vx,vy,null,null,null,wz]`, m/s and rad/s; source pose, quaternion, covariance and its own measurement time. Connect this port to ActuCore `navi` for motion feedback. |

The two Gemini cards each retain one image output. They use live
`/camera/{color,depth}/camera_info` to derive a common rectified pinhole ray
window. Color distortion is removed; depth is sampled by nearest neighbour.
The `camera_info` in tool declarations and action responses contains
`motus.camera/1`, actual output K/D, size, optical frame, camera identity,
registration and clock provenance. No generic Gemini calibration is hardcoded.
Missing or contradictory calibration pauses image forwarding and is reported.
The effective field can be slightly cropped to keep all rays within both images.

The Pixe XYZ stereo module has two separate cards, `camera_left` and
`camera_right`. Each publishes one 1280×960 JPEG stream at up to 10 Hz on
`P/camera/left` or `P/camera/right`. The two images from one source frame carry
the same timestamp. The corresponding `camera_info` declaration includes native
intrinsics and distortion derived from `M1/D1` or `M2/D2` in the host's vendor
`stereo.yaml`. On the vendor I420 path, the per-eye camera matrix is preserved and the
published distortion coefficients are zero. The YUYV path retains the original
lens distortion. If the calibration file is missing or invalid, the cards keep streaming and report unknown optics.

The cards share a domain-0 ROS image subscription to the 2560×960 I420 or YUYV
feed on `/ros_srt`. On the first card start, a background check reuses an
existing publisher or enables `cam_share_yuv` in the active compatible vendor
template. If needed, the vendor monitor starts or restarts only the head video
stream. This can briefly interrupt the vendor head video. Set
`plugins.stereo_camera.manage_vendor_source` to false when the source is
managed externally. Stopping the last card removes the subscription and
leaves the vendor stream available to its other consumers. The ROS callback
stores only the latest frame. A shared worker encodes the two eyes, and each
output uses its own publish bridge.

`plugins.camera.registered_depth` must describe a vendor-registered common
optical frame (true on the development robot). For uint16 input,
`source_depth_unit_mm` defaults to 1.0, matching this robot's vendor output;
adjust it only for a source that uses a different verified scale. Float32 ROS
depth is metres. Invalid, negative, nonfinite or unrepresentable depths become
zero. Output stays millimetres regardless of source encoding or scale.

Starting the existing `imu` card additionally arms the optional camera IMU
from `/camera/gyro_accel/sample`, sharing the existing Orbbec owner. It does
not substitute body IMU readings for camera motion. Source-frame raw vectors
are not pre-rotated: the consumer applies `camera_from_gyro` / `camera_from_accel`
once. Translations express the source's declared combined IMU origin in camera
coordinates. Absent source motion or TF is reported in `imu_status`; body IMU
display and valid RGB-D remain usable. The camera watchdog does not restart
RGB-D because this optional IMU is missing.

Camera declarations advertise the optional `state/extrinsic` sidecar
`P/camera/body_mount` under `vendor.body_mount`. It carries
`motus.camera_mount/1`, a capture-time `body_from_camera` 4x4 transform in metres,
or an explicit unavailable status without a retained matrix. Lookups use the
actual image timestamp, never latest TF. The development robot's camera and
`base_link` TF trees are disconnected. `estimated_body_mount` now explicitly
connects them numerically inside this driver: capture-time `base_link <-
link_rgbd`, a configured installation offset, then vendor `camera_link <-
optical`. The default offset assumes CAD `link_rgbd` and vendor `camera_link`
origins coincide. This is an **installation estimate**, not measured calibration:
packets report `source: configured_cad_estimate` and `accuracy_validated: false`.
Head joints still participate through the live capture-time TF chain. No
competing static transform is broadcast into the host graph. A real native
body-camera TF always takes precedence; disable `estimated_body_mount.enabled`
to require it. Set `translation_m` / `rpy_rad` only from known mounting data.
Missing either capture-time chain reports unavailable rather than reusing an
old transform. The original vendor URDF is unchanged.

`odom_interface.slam_pose` advertises `motus_slam/1` on the existing port and
`pose_drift: unbounded`. `/odom` supplies the original pose frame, `base_link`
child frame and measurement timestamp; `pose.stamp_ms` and
`vendor.motus_slam.stamp_ns` retain its own time independently of the 100 ms
window-averaged control twist. Invalid pose/time clears the computation pose;
source-time regression or frame changes create a new segment identity.
The control stream declares 10 Hz, robot time and a 200 ms driver-side
publication budget for the latest measurement. If the source clock cannot be
compared to wall time, `stamp_ms` uses callback receipt time and the sample's
`vendor.stamp_source` marks that fallback.

Image, IMU and odometry headers are preserved without receipt-time substitution
for computation poses or IMU. `clock_id: ros_domain_0` identifies the source
ROS timeline; mapping is explicitly unverified. This adapter does not claim
hardware synchronization, measured body installation calibration, or moving
SLAM accuracy. The source's numeric data remains available with that provenance.

## Continuous visual navigation: base_servo

Wire ActuCore `navi`'s `control/velocity` output to `base_servo`. Its
`control_interface` declares `motus.control/1`, six body-frame SI values in
`[vx, vy, vz, wx, wy, wz]` order. Default input is `/actucore/navi/cmd`;
`start(input_topic)` selects another canvas connection. Only vx/vy/wz are
actuated; nonzero vz/wx/wy are rejected. Output uses the existing matched
Panther `/cmd_vel` route (or its configured fallback) on robot domain 0.
Angular values here are **rad/s**, unlike the call-shaped `base_drive` form.

The card's bundle `start()` is inert. Explicit canvas/MCP `start` reserves the
chassis and attaches an isolated FastDDS domain-42 receiver. `pause` zeros the
output and releases ownership after three matched zero writes; `resume`
requires fresh readiness, ownership and newly generated commands. `stop`
also tears down the receiver. `config(dry_run, rotate_only)` requires a
confirmed pause/stop; dry-run runs command validation without robot output.

The default ceilings inherit `base_drive`: 0.50 m/s per linear axis and 45°/s
(0.785 rad/s) in yaw. The servo config can lower either ceiling. Acceleration
step bounds use configured acceleration / the
20 Hz maximum input rate; a 10 Hz source therefore ramps more conservatively.
The sink is rebased to zero for the first command and after each watchdog hold.
Explicit zero axes stop immediately. Navi uses the configured chassis half-width
of 0.33 m. The vendor CAD main `base_link` mesh spans about 0.454 m laterally;
0.33 m includes margin for the chassis. The separate turning radius of 0.37 m
comes from vendor Nav2. The footprint describes the chassis with its arms stowed.

Commands require finite generation and observation timestamps, source/sequence,
matching mode/width, and TTL in `(0, 500]` ms. Expired, old-session, regressed,
unsupported-axis and future-dated commands are rejected. A single latest-value
inbox bounds backlog and input application is capped at 20 Hz. The output
lease expires at the earliest command TTL, observation expiry or 300 ms of
silence. An independent thread emits zeros, including after receiver exit;
stop status remains unconfirmed if its output has no matched subscriber.
Confirmed here means zero commands reached a matched ROS reader, not measured
physical standstill. The vendor's own `cmd_vel_timeout` must be in `(0, 0.5]` s
before real stream start; it provides the controller-side process-death backstop.
No timeout parameter is changed by the card.

`base_drive`, `loco_relative_move`, `controlled_spatial` Nav2 goals and `base_servo` share an explicit
chassis gate. Stream start/resume refuses an existing call motion, relative move, pending
stop or Nav2 goal. A new explicit `base_drive` motion, `loco_relative_move` or Nav2 goal pauses the
stream first and refuses handover if zero output is unconfirmed. Once paused,
old queued commands cannot resume the stream. A Nav2 cancellation retains
ownership until its terminal result. This arbitration covers this driver's
cards; external vendor/remote-control publishers remain separate authorities.

## Closed-loop relative displacement: loco_relative_move

`loco_relative_move` executes bounded omnidirectional relative translation
(`x`, `y` in the starting body frame, combined planar distance `<= 5 m`) and
relative heading alignment (`yaw_deg` in `[-180, 180]` deg) with speed tiers
`slow`, `normal`, and `fast` capped at Panther's existing `base_drive` ceilings
(`0.50 m/s` linear, `45 deg/s` angular).

It reuses Panther's domain-0 `/odom` stream with unwrapped yaw, freshness checks,
`_odom_segment` continuity, and pose-jump guards, running a 20 Hz proportional
deceleration loop on `/cmd_vel` with settle verification, stall/timeout
watchdogs, confirmed zero-velocity stop, interrupt hooks, and ACP completion
callbacks. **Scope boundary & residual risks:** pure odometry local closed-loop
control only; it does not perform LiDAR obstacle avoidance and does not enforce
a sustained-overspeed latch on measured `/odom` twist (if an external vendor or
remote-control authority drives the base simultaneously on `/cmd_vel`, the card
relies on its jump/stall/timeout guards and operator stop rather than an
overspeed abort).

## Controlled mapping and navigation

`controlled_spatial` is a new independent card; existing body, camera and lidar
cards retain their behavior. It uses the already-running vendor ROS services:
`/unix_slam/reset`, `set_localization_mode`, `save_map`, `load_map`,
`get_map_list`, `delete_map`, and Nav2 `/navigate_to_pose`. It does not launch
another navigation stack or change controller parameters.

- `start_mapping(map_name)`: require fresh `/scan` input, reject existing
  names, reset SLAM and enable mapping. Drive manually using the remote control.
- `tag_place(name, description)`, `list_tags`, `untag_place(name)`: store
  map-specific semantic tags with fresh map-frame position and yaw (radians).
- `stop_mapping`: save the native pose graph and map, archive native files and
  a display occupancy grid, then switch to localization. Failed operations
  retain an error rather than report a successful save.
- `list_maps`, `load_map(map_name)`, `unload_map()`, `delete_map(map_name)`: unload the active chassis map before deleting it, while preserving map-scoped
  tags, wait for a fresh pose after loading, and reject deletion of the active
  map or a map not managed by this card.
- `navigate_to_tag(tag_name)`, `navigate_to_pose(x, y, yaw)`: require a loaded
  map, fresh localization and live scans. Tag names match exactly. Nav2 terminal
  results determine completion; timeout requests cancellation and retains
  ownership until Nav2 confirms termination.
- `stop_nav`: cancel the owned navigation goal, including a goal still being
  accepted. Interrupt hooks share the existing `base` resource.
- `stop`: release the card's ROS node and scan relay once Nav2 has confirmed
  that any owned goal has ended. If cancellation is still pending, retry after
  it finishes. During mapping, use `stop_mapping` to save the active session
  before stopping the card. `start` recreates the node. Reload the map to
  verify localization before navigating again.
- `info` / `get_pose`: expose mapping, localization, scan freshness and
  navigation status. No stale pose is used for tagging or navigation.

Navigation completion verifies Agent Core over HTTPS. For the default loopback
endpoint, the driver trusts the self-signed certificate at
`/opt/phanthy-motus/data/certs/cert.pem` through the existing data mount. An
explicit `AGENT_CORE_CA_CERT` overrides this default and requires the certificate
hostname to match `AGENT_CORE_URL`, as does system CA verification for other hosts.

`spatial_map` provides a `sensor/mapping` stream with the same binary and
metadata contract as Tianyi/G1. Use `start`, `list_maps`, `select_map(map_name)`
and `stop` to display occupied cells, robot pose and semantic tags. Saved grids
are immutable display sources; a live grid cannot alter a saved-map view.

Persistence uses the same host mount as Tianyi/G1:
`/opt/phanthy-motus/data:/opt/phanthy-motus/data`. Native artifacts and occupancy
snapshots are archived under `/opt/phanthy-motus/data/maps/<map_name>/`, and
semantic tags are in `/opt/phanthy-motus/data/controlled_spatial.db`.
The vendor node independently writes `/home/unix_ai/map_dir`; Compose mounts
that path at the same location to archive/restore its files. Keep both trees
when backing up a robot. Runtime active-map state is deliberately not restored
as localized after a restart: explicitly load the intended map again.

### Single-lidar Panther

The development robot has one observed live lidar topic, `/lidar_front/scan`.
The vendor defaults start a dual-lidar merger that waits for an absent rear
input (`rear_missing`), so `/scan` and consequently SLAM have no data.
`controlled_spatial.single_lidar_topic` explicitly selects the live sensor and
relays its `LaserScan` to the vendor `/scan` input. `self_filter_box_m` uses the
TF at scan time to identify chassis returns in `base_link`. Those rays become
invalid (`NaN`). The sensor frame, timestamps and beam geometry are preserved
for the vendor SLAM node. `info` shows the number of filtered returns.
If the vendor merger starts publishing real merged scans, the relay yields.
Set this setting to `""` on a verified dual-lidar model with working native
fusion. A second USB serial interface is not evidence of a second physical
lidar; no rear-device alias or udev rule is installed by this driver.

Build a new map after enabling the filter because old saved maps can contain
chassis returns. Stay still when calling `start_mapping` until it reports
`mapping_start_pose` (also shown by `info`). The driver saves this starting
`base_link` pose with the map. Return to that physical position and heading
before calling `load_map(map_name)`, which seeds SLAM automatically.
An older map without a saved start pose can still be loaded for viewing.
Build and save a new map to use verified navigation.
The driver requires fresh TF within 0.25 m and 20 degrees of the seed for one
second before enabling navigation and tagging on a loaded map. `get_pose`
reports `localization_verified`. The driver also checks
`/bt_navigator/get_state` before sending a goal.

`model` and `joints` use the same bundled articulated display model throughout
the session. The live `/robot_description` can encode the lift and fingers as
fixed joints, so it is kept separate from Canvas rendering. The display model
uses the measured yaw/pitch order, the bundled elbow axes, and maps gripper
feedback as `1 - position` before expanding the finger linkage.
These are display-only corrections. `joints` combines `/joint_states` with fresh
lift and gripper feedback, and `joints info` reports `body_joint` in metres.
The display model replaces the wheel and lidar branches with a cuboid base
outline (approximately 406 × 510 × 200 mm), keeping the front edge and halving
the rear overhang relative to the fixed guide column. The column is aligned
with the head at the observed 0.62 m raised position. The neck pivots and
RGB-D tip are centered in the preview, with mirrored eye mounts. The
`body_joint` prismatic branch carries the torso, head and arms. Use the Canvas
renderer from [phanthymotus#413](https://github.com/4paradigm/phanthymotus/pull/413)
to draw the base primitives and move the upper body along the column from
live feedback. Older renderers still report lift height but do not animate it.
The response includes the display model's SHA-256 digest. Live
`/robot_description` may narrow, but never widen, the bundled vendor motion
limits. Arm execution uses the intersection of both limit sets. `joints`,
`imu`, `odom`, `robot_state`, `battery`, and `laser_scan` are rate limited before crossing
the per-card domain-42 bridge.

Each Agent Core bridge lane creates one ROS publisher for an allowlisted
`topic_out` and no subscription, parameter service, or rosout endpoint. A DDS
participant does not receive application samples without a DataReader, so
robot command topics have no ingress path in these bridge processes. The
FastDDS profile additionally confines the domain-42 traffic to loopback.
Ordinary sensor `start` returns `waiting_for_data` until the first fresh sample
instead of failing the card lifecycle.

`robot_state` contains compact readiness, controller, diagnostic, and hardware
summaries. Battery measurements use the separate `battery` card; gripper and
lifting feedback are available from their actuator cards. `laser_scan`
projects valid returns to XYZ with Z set to zero. `laser_scan.topics` lists the
scan sources in preference order: `/scan` first, then the front lidar when the
merger publishes nothing. Both currently report `frame_id: link_front_radar`.
`laser_scan.mounts` maps a scan `frame_id` to the fixed joint `base_link` -> that
frame in the robot's live `/robot_description` (`link_front_radar` ->
`joint_front_radar`). Scans in a listed frame are moved into `base_link` and the
ROS `PointCloud2` carries `base_link` with the original scan timestamp. The choice
depends only on each message's own `frame_id`, so concurrent scan callbacks cannot
mix frames. Until the live model arrives, or if it lacks that joint, scans keep
their own frame; `info` reports `cloud_frame` and the reason in `mount_error`.
The vendor URDF bundled with the driver is not used for this: it names the link
`link_front_lidar` and places it about 2-3 cm from the live pose. The card publishes `sensor/pointcloud` at up to 5 Hz on
`/<namespace>/panther/laser_scan/pointcloud`, keeping the binary stream separate
from the legacy JSON topic. ROS consumers on
the body domain can subscribe to `/<namespace>/panther/laser_scan/points`
as `sensor_msgs/msg/PointCloud2`, with the source frame and scan timestamp.

The first camera card started on the canvas reuses an already-active host
`panther_orbbec.service` without taking ownership. Otherwise it creates a
uniquely named host transient unit through `nsenter + systemd-run`, using the
vendor workspace and launch command documented for Panther. Only that unique
unit may be stopped or watchdog-restarted by this driver; a loaded but inactive
host unit is left untouched. RGB and depth share the source process. Malformed
frame diagnostics are bounded and sampled at the first failure and every 100th
failure rather than logged once per frame.

To take a photo, start `camera_color` (or use an already-running RGB publisher),
then execute `vision_capture → capture_photo`. The card waits up to 3 seconds
for a new frame and returns `file_path` and the ROS frame timestamp. The JPEG is
saved under `/opt/phanthy-motus/data/vision_capture/panther/photos/` on the robot's
existing persistent data mount. `record_video` takes `duration_s` (1–30 s,
default 5 s) and saves an H.264 MP4 in the sibling `videos/` directory.

Recordings are silent by default. Pass `include_audio: true` to add microphone
audio; this works even if the `mic` card has not been started on the canvas.
`info` and `start` report `audio_available` (the mic plugin is enabled), so the
caller can pick `include_audio` without guessing. An enabled `mic` supplies the
configured PulseAudio source; each recording owns its own `parec` stream and
never starts or stops the canvas mic. Disabling the mic plugin in configuration
also disables audio capture for recordings.

The initial reply reports `audio_requested`. The completion's `include_audio`
reports whether the file contains an AAC track (mono, 16 kHz). `audio_status`
is `disabled` when audio was not requested, `unavailable` if no usable samples arrive,
`interrupted` for a partial track padded with silence, or `recorded`. A silent
room can still produce a valid track. Audio is trimmed or padded relative to
first JPEG receipt; `video_timing: nominal_10fps` is not hardware synchronization.

`stop` cancels an in-flight recording and discards its temporary
files. Both capture actions share the RGB source and leave its preview running.
The `record_video` reply already carries the `filename` and `file_path` the
video will be saved as, because a completed ACP result reaches the model
without its fields.
`list` returns up to 100 of the newest saved media files. Pass an exact
`filename` from that result as `name` to `delete` to remove just that file.
New captures are refused with `STORAGE_FULL` once saved media reach
`max_total_mb` (2048 MB by default) or the data mount has less than
`min_free_mb` (1024 MB) free; delete files to make room.

## Container dependencies

Runtime Python and ROS dependencies are installed only through apt; there is no
second pip requirements layer. This avoids duplicate NumPy/OpenCV binaries and
keeps their ABI aligned with ROS Humble. The non-obvious packages are retained
for these concrete runtime paths:

| Package | Runtime reason | Image impact policy |
|---|---|---|
| `ros-humble-nav-msgs` | `nav_msgs/msg/Odometry` on `/odom` | Required for measured body velocity and pose |
| `ros-humble-nav2-msgs` | `NavigateToPose` action for `controlled_spatial` | Panther navigation runtime dependency |
| `ros-humble-lifecycle-msgs` | Check that the host Nav2 navigator is active | Explicit dependency already present in the tested driver image |
| `ros-humble-std-srvs` | Vendor SLAM `Trigger` / `SetBool` services | Panther mapping/localization runtime dependency |
| `ros-humble-tf2-ros` | Capture-time camera/IMU transforms and map-frame localization | Panther TF runtime dependency |
| `ros-humble-rcl-interfaces` | Read `cmd_vel_timeout` before arming `base_servo` | Panther controller-timeout verification dependency |
| `ros-humble-rmw-cyclonedds-cpp` | Robot-facing domain 0 process | Required |
| `ros-humble-rmw-fastrtps-cpp` | Agent Core domain 42 bridge process | Required |
| `python3-numpy`, `python3-opencv` | RGB/depth conversion | Apt-only; no duplicate pip wheels |
| `ffmpeg` | H.264 and AAC encoding for `vision_capture` | Runtime only |
| `util-linux` | `nsenter` into the host namespaces for the lazy camera source | Required |
| `systemd` | `systemctl`/`systemd-run` clients for the owned host transient unit | Required; the driver does not run systemd in the container |

For a base-image update, measure package-layer changes with `docker history`
instead of recording a size that becomes stale with the moving base image.
These ROS packages can increase image size when absent from the base; no
zero-growth claim is made. The follow-up review fix adds no packages or mounts.

Physical capabilities are registered only when their plugin has
`enabled: true`. Motion cards are declared as `type: actuator`, so Agent Core
applies its platform-level execution confirmation; Panther does not expose or
inject a second `confirm_motion` parameter. After confirmation, commands are
still rejected unless live robot/controller state and configured limits pass
their card-specific checks.
Arm and head commands
also require a live `/robot_description`; missing limits cause a hard rejection
rather than a guessed fallback. Base and arm movements are
asynchronous, return `action_id`, report completion, and can be stopped. Arm
controller state is restored to its pre-command snapshot. Base movement is
finite-duration. A stop remains pending until its publisher has a matched DDS
subscriber, then publishes zero velocity for the configured stop interval;
subscriber loss is never reported as a confirmed stop. Head `home` uses its
configured low-speed profile.

The mounted robot-side CycloneDDS profile is followed by a bundled override
that sets tracing verbosity to `none` and its output to `/dev/null`, preventing
a host profile from enabling high-volume per-message container logs.

Panther explicitly advertises `localhost` by default through
`PANTHER_MCP_ADVERTISE_HOST`, matching its host-network Agent Core deployment.
Set that variable to a host address reachable by Agent Core when the two run on
different machines. This Panther-specific setting does not change the shared
registration default used by other drivers.

Motion-card angles are exposed in degrees. The ROS messages and live URDF still
use radians, so conversion happens only at the robot boundary. The head mapping
follows physical-robot testing rather than the vendor URDF axis labels:
`yaw_deg` controls the first head channel (`joint_head0`) and `pitch_deg`
controls the second (`joint_head1`). Both `head` and `head_gesture` serialize
stopping the previous head worker, waiting for it to exit, and starting the
replacement under `_head_arb_lock` after input/limit validation; if a prior head
worker has not finished stopping within the join timeout, the new command is
rejected with `previous head motion is still stopping; call stop and retry`
rather than launching a second concurrent trajectory publisher.

`head_gesture` builds semantic 2-DOF head gestures (`nod`, `shake`, `scan`, and
`reset`, with `reset` enforced low-speed only) on top of the same verified head
controller and shared `head` resource gate as `head`. It is enabled by default
(`plugins.head_gesture.enabled: true` in `config.yaml`) following hardware
verification on Beijing 3F UniX AI Panther Pro (`10.100.129.74`, recorded in
`VALIDATION.md`, 2026-12-21). Both `head` and `head_gesture` intersect
configured head bounds, the bundled vendor URDF (`resource/panther.urdf`), and
live `/robot_description` limits before motion begins; segments use cosine
easing scaled so peak velocity stays at or below the selected speed tier
(`low=0.3x`, `medium=0.6x`, `high=1.0x` of configured `high_speed_deg_s`, i.e.
`6 / 12 / 20 deg/s` on shipped config, with `reset` always running at `low`),
and `/joint_states` freshness plus
controller active state are re-checked during execution (controller cache
freshness allows `3.5 s` — >2 cycles of the `1.0 s` poll timer — and fails
closed on stale/missing/inactive state). Schema amplitude bounds and defaults
are derived via `device.schema_joint_limits_deg()` inside the verified Panther
envelope (`joint_head0` `[-0.349, 1.482] rad` / `[-20.0, 84.9] deg`, live
`[-19.94, 85.94] deg`): `nod` `[5, 20]°` (default `12°`), `shake` and `scan`
`[5, 15]°` (default `15°`), and `scan_hold_s` `[0.2, 1.0] s` (default `0.8 s`).
Every field description and the `speed` title show the active defaults directly
on the card, and `cancel` exposes a visible stop action in the canvas dropdown.
Only `head_gesture` rejects an out-of-limit starting pose (`head home` remains
the recovery path). `x-completion.timeout` is derived from the configured
worst-case duration (with the shipped config and bundled URDF, `72.0 s` for
`cycles: 3` at `low` speed) plus a conservative 15 s delivery buffer (`87 s`
total; only the 5 s HTTP response barrier is on the critical path;
`_notify_completion` retries run in a detached thread), and ACP completion
waits behind `CompletionGate` until the MCP HTTP response carrying the
driver-minted `action_id` is written. Calling `cancel` / `stop` (or starting a
new `head` / `head_gesture` motion) cancels any in-flight gesture cleanly; a
runtime freshness or controller abort ends the gesture with `status="error"`
and leaves `head_forward_position_controller` holding its last commanded
setpoint rather than returning home. The `head` card's schema bounds likewise
reflect `config ∩ bundled URDF` (rounded inward to `0.1°`, so `yaw_deg`
advertises `[-19.9, 84.9]°` instead of `[-90, 90]°`).
Offline unit tests cover bundled URDF validation, limit intersection, planning,
arbitration, runtime aborts, response ordering, hold timing, and cancellation.

`arm_control move` exposes one eight-axis pose. `side=left` and `side=right`
apply it directly to one arm; `side=both` mirrors it across the sagittal plane
using the vendor URDF joint axes. `move_separate` exposes the full independent
left-eight plus right-eight target. Legacy vector arguments remain accepted by
the runtime but are not shown in the ordinary canvas form. Each form field
states the corresponding vendor-URDF range; shared fields show separate
left/`both` and right ranges where they differ. Every completed target is
checked against the vendor/live limit intersection before an action is queued.
`move`, `move_separate`, and `home` accept targets within those limits without
a separate per-command angle cap. When `duration_s` is omitted, the driver
estimates duration from the largest joint displacement at the configured
`speed_deg_s` (20°/s by default), within the configured duration bounds.
Every move is also held to `max_speed_deg_s` (30°/s by default) on its fastest
joint: a shorter `duration_s` is lengthened, and the result carries
`requested_duration_s`. A move that would need more than `max_duration_s` at
that speed is rejected; split it.
The canvas uses short English semantic fields (`shoulder_rot`, `shoulder_abd`,
`shoulder_raise`, `elbow_rot`, `elbow_flex`, and `wrist_1` through `wrist_3`).
Independent-arm fields add an `l_` or `r_` prefix. Their compact descriptions
put the degree range first so narrow cards show the safety limit. The old
`j0_deg`/`la0_deg`/`ra0_deg`-style keys remain accepted as hidden API aliases.

## Kinematic collision gate

Before publishing a lift command (`set_position` or `home`), the `lifting`
card checks clearance along the lift path from the measured height to the
target height, in steps of at most 5 cm, using measured arm and gripper
feedback. Gripper linkage
poses use the bundled URDF's mimic joints; missing or stale gripper feedback
rejects the command. Out-of-range samples such as the observed `-32.767`
are discarded without refreshing the last valid sample or contributing to
gripper settling. The collision primitives are
convex boxes, and the `lifting` card translates the moving assembly vertically
with the arms held fixed. A violation at any sampled height, including the
initial height, rejects the command.
### Motion interlocks

Both lift actions are mutually exclusive with `arm_control` and `gripper`
commands. During live PICO teleoperation, the operator coordinates the arms
and grippers with the lift. Each commanded
gripper blocks lift reservation until fresh post-command feedback is stable
for 0.5 s at the target or after observed motion (including contact with an
object). Missing feedback and `stop` do not clear this reservation. A new
gripper command restarts the affected side's window. Arms and grippers can
still work together when no lift is active.

The lift reserves the interlock before checking clearance. A request within
1 mm of the measured height is a no-op. After publication, a 0.5 s window
of fresh readings spanning at most 1.5 mm releases the reservation regardless
of target error. A gap over 0.5 s restarts the window. Settling uses position
alone; slow drift within this span also qualifies.

**Delayed start:** If no motion is observed, the window starts after the
3 s startup interval measured by the operator. A queued or stalled command
can therefore release the interlock after about 3.5 s at its initial height.
If the controller starts later, arm and gripper commands may already be
running. The interlock only holds the checked pose until release.

### Recovery

Restore the affected controller and its joint-state stream. For a gripper,
reissue the intended command when the controller is operational to start a new
feedback window. If a lift command was dropped and remains pending, isolate
motion, confirm the controller has stopped and cleared its pending commands,
then restart the Panther driver and check `info` for fresh feedback before
resuming operation. Card `stop` does not cancel a physical position command.
The collision check applies to lift paths; `arm_control` trajectories are
outside its scope.

### Model and validation
Runtime kinematics and collision geometry are loaded from the single bundled
`resource/panther.urdf`. Its embedded link-local `<collision>` boxes are
conservative envelopes generated from Panther Pro STL meshes in the robot's
ROS 2 Humble `mh3_description` package (version `0.0.1`, installed under
`/opt/ros/humble/share/mh3_description/meshes`). The file contains 48 boxes on
the links consumed by the collision and ground checks, with the base split into
100 mm horizontal slices; the other 15 links keep the vendor's original mesh
collision elements, which the gate does not read. Joints, limits and mimic
definitions exist only once in this file. The fixed base STL includes the rear
lift column; the chest and both arms follow the bundled `body_joint` kinematic
branch. Missing or non-box collision geometry on a checked link rejects motion
rather than falling back to inertial estimates. See `resource/SOURCE.md` for
provenance and the exact modification of the vendor URDF.
With
`clearance_m: 0.005`, a lift command is refused when a checked pair falls below
the margin or an arm, wrist, or gripper box extends below `floor_z_m`
(the configured `0.0 m` reference in `base_link`, validated on the real robot;
override it with a calibrated floor height when available).
The gate checks arm-vs-arm, wrist/hand-vs-body, cross-arm gripper pairs, and
arms and grippers against the fixed base and rear column. The reported box
clearance is a conservative lower bound from the separating axes. The
designed shoulder/chest and same-arm gripper interfaces are excluded. Setting
`plugins.collision.enabled: false` prevents new lift motion. Both
`set_position` and `home` use the same fail-closed reservation, fresh-feedback
checks, lift-path collision check and settling interlock.

`gripper.start` and `gripper.info` require active controllers. Callers that
previously caught an exception for missing or stale feedback should now read
`state` and `feedback_unavailable_sides`. A pending command takes precedence
and returns `moving`; otherwise unavailable feedback returns `waiting_for_data`.
Only fresh feedback on both sides with no pending command returns `ready`.

The card and driver match the Panther Pro controller limits of 0.10–0.65 m.
A full-range move checks 12 heights including both endpoints. The 5 cm
sampling interval is distinct from the 5 mm pair clearance. A narrow overlap
between samples can go undetected.

See [Lift and collision observations](VALIDATION.md#lift-and-collision-observations)
for the Beijing 3F Panther Pro machine ID, dated Canvas events, ROS readings,
model replay and operator observations behind the thresholds below.
Threshold basis:

- `clearance_m: 0.005` and `floor_z_m: 0.0`: configured guard/reference values
  used during hardware validation (the floor reference is not a calibrated
  measurement).
- Lift settle span `1.5 mm`: chosen above the measured `1 mm` encoder
  quantization observed at rest on the robot; with the 0.5 s window this
  bounds the mean drift at about 3 mm/s.
- Gripper position epsilon `0.002` and gripper velocity epsilon `0.005`
  (normalized travel): implementation guard thresholds exercised during
  hardware validation, not measured physical constants.

Verification example (joint angles in radians, lift in metres):

```python
from pathlib import Path
from collision import PantherCollision
checker = PantherCollision(Path('resource/panther.urdf').read_text(encoding='utf-8'))
joints = dict.fromkeys(checker.ARM_JOINT_NAMES + checker.GRIPPER_JOINT_NAMES, 0.0)
lifting_m, target_m = 0.60, 0.65
checker.check_state(joints, lifting_m)                    # None or list of violations
checker.check_lifting_target(joints, lifting_m, target_m)  # raises on a path violation
```

Run the example in `/work` inside the image. From the repository root, use
`from unixai.panther.collision import PantherCollision` and the path
`unixai/panther/resource/panther.urdf`.

## PICO teleoperation and trajectory teaching

Connect `teleop_device` to `teleop_control` in Canvas. Connect the paired PICO
app before starting the project. Shadow is the default. After checking shadow,
stop the project and select `live` in the `teleop_control` gear before recording
or replay. The Canvas form exposes the same trajectory actions as G1.

1. In a live project, lower both sets of arms, release both grips, then hold
   left `X` and right `A` for one second to calibrate.
2. Select `record_start`, then squeeze both grips to demonstrate the motion.
   Each gripper keeps its current state on engagement or resume. Move the
   corresponding trigger by at least 0.03 of its normalized range after
   engagement to send the first command. Untouched sides send no command.
   Releasing either grip adds a pause. Use `record_stop` to save the trajectory.
3. Release both grips and hold left `Y` and right `B` for one second to hand
   back control. `recordings` lists saved files. Use `inspect` for the timeline
   and `start_difference` to compare the current pose with the first target.
4. Select `play` and verify the filename. Check that the arms and grippers
   have a clear path, including the approach to the starting pose. Only after
   operator approval for this run, set `confirm` to `true` and execute.
   Each `play` call requires the literal boolean `true`. Missing or invalid
   confirmation returns `replay_confirmation_required` before loading the clip.
   The robot approaches the first target at up to 0.1 rad/s per joint, then
   follows the recorded targets and pauses. A speed limit can lengthen a segment.
   Query `action_status` with the returned ID, or stop the project to cancel.

Clips persist in `/opt/phanthy-motus/data/panther/recordings` within the existing
data mount. They contain the sent targets for all 16 arm joints, available
measured positions, and enabled gripper commands. Playback uses the live and
bundled joint limit intersection and rejects an active PICO session. Completion
reports that the command sequence finished and the Driver released its arm and
gripper reservations. Physical tracking accuracy is assessed on the robot.

### Panther teaching workbench

The same Driver registers `panther_teaching` alongside `teleop_control`. Connect
PICO to the latter and the teaching card to the decision core. Both cards
share a single controller. No additional port or service is needed.

1. Open the teaching card's `ui` action. Check devices and use the existing
   live teleop calibration. Opening the workbench never activates an arm.
2. Create a draft, record a demonstration and finish it. Finish clears the
   mapping and releases the lease. Calibrate again before recording another
   clip. Alternatively load an existing complete recording.
3. Inspect the start difference and preview the trial. Verify the approach
   path, grippers and workspace before confirming. Shadow cannot execute.
4. After the matching action reports completion, check the physical outcome.
   Confirm the effect and supply a name and conditions. Core installs the
   returned Skill. The driver stores the asset under the sibling `skills/`
   directory. Keep the original recording and asset together.
5. For each invocation, preview the asset, obtain operator confirmation and
   run using the one-use preview ID within 60 seconds. Check the matching
   completion event or `info.last_run`. Stop routes to the original controller.

The canvas and teaching workbench use Chinese labels. Use **导出动作包**
with a saved skill's `asset_id` to write a `.motus-skill` file on the device.
Use **导入动作包** to upload a package for a matching Panther Pro. Import
does not move the robot. Open **录制技能** to inspect the imported draft,
confirm a local trial and verify the result before enabling the skill. An
identical locally verified asset can be reused. G1 trajectories are incompatible.

Playback remains fixed-trajectory with manual confirmation for each run.

### Replay guards

Stop teleoperation before changing position scale or mode. Finish recording
before changing gripper enablement. Both teaching and teleoperation cards
are registered by the same `teleop_control.enabled` setting.

The following defaults are engineering estimates, not measured Panther
hardware limits. Validate tracking and stopping on the target hardware.

- 45 deg/s caps joint commands. The 20 ms smoothing constant corresponds
  to one nominal 50 Hz cycle. The initial approach uses at most 0.1 rad/s
  with a 120 s timeout to separate slow positioning from normal playback.
- The 200 ms watchdog bounds gaps between checks. The 50 ms integration
  cap limits a late command to 2.25 degrees at the default speed.
- If any joint trails its last command by more than 0.05 rad, pause
  command advancement. This allowance is slightly above one maximum step
  at the default speed. Require 0.01 rad at the start and end to check
  settling. A continuous violation for 0.5 s (25 nominal cycles) aborts
  replay with `replay_tracking_timeout` and releases control. This checks
  position tracking and does not detect contact or measure joint torque.
  The timeout abort and release have only been verified offline with simulated
  feedback. They have not been exercised on physical Panther hardware.

### Teleop timing

In shadow and live mode the IK position tolerance is 0.4 mm. Each tick blends
the solution toward the new goal from the last accepted joint target (20 ms
time constant), then enforces speed and joint limits. A reversing joint takes
a reduced first step toward its new target without coasting. A late tick gets no
extra catch-up travel. Grip release, tracking loss and stale input bypass
smoothing. Recording captures the emitted targets. Playback linearly subdivides
consecutive active targets up to 300 ms apart at the configured cadence
(capped at 200 Hz). It preserves recorded endpoints and gripper events, never
interpolates through a hold or initial wait, and stretches speed-limited moves
rather than catching up. Old recordings retain any original tracking error.

Use `info.timing` during or after a run. Each p95 and maximum uses up to
512 recent samples. Rates describe those windows, not instantaneous activity.
Session counters reset at the next successful input session start.

- `source_gap` and `receive_gap` measure spacing of the same admitted frames on
  the headset clock and the host receiver clock, respectively. They do not
  measure one-way Wi-Fi latency. Skipped sequences include normal coalescing.
- `input_gap` and `input_age` measure admission spacing and time from host
  receipt to admission. `control_gap` measures time between control ticks.
- `ik_cost` covers both arms. `output_gap` measures consecutive active target
  updates (simulated in shadow), including repeats, excluding pauses.
- `control_overrun_count` counts cycles that exhausted their time budget.
  `pause_counts` counts transitions out of active tracking into hold by reason.
- Compare `reused_input_ticks` (same sequence) with `unchanged_target_ticks`
  (all 16 targets unchanged) over `active_ticks`. These counts can overlap.
  Stationary hands also produce identical targets.

## Deliberately deferred

- Continuous 50 Hz dual-arm servo: watchdog/hold behavior needs a hardware test.
- Emergency-stop card: no trustworthy ROS emergency-stop state or command was
  identified. Driver `stop` actions are not represented as hardware e-stop.

## Checks

```bash
python3 scripts/check_service_yml.py unixai/panther
python3 tests/test_panther_driver.py -v
python3 -m pytest unixai/panther/test_panther_vision_capture.py unixai/panther/tests/test_collision.py
```

Deployment uses the image's `/deploy/service.yml` fragment. The repository
`deploy/run-pr-image.sh` helper extracts that fragment, substitutes the tested
image reference, and starts it as an isolated Compose project.


Joint skeleton preview publishes up to 30Hz, bounded by the actual `/joint_states` arrival rate. Each message is a measured pose; no interpolation or predicted lift positions are generated. The matching Core skeleton relay uses latest-only buffering for a slow viewer.

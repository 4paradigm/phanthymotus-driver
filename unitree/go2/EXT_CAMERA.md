# External camera: RGB, depth and infrared

`ext_camera` is a multi-instance sensor (`multiInstance: true`). Each card has its own configuration containing
`channel: rgb | depth | infrared` (default `rgb`). There are no executable
camera-control actions. `config`, `start`, `stop` and `info` are internal
lifecycle operations, with plain-dict responses.

`camera_front` remains the Go2's built-in front video service. This card uses
external USB cameras. Normal USB webcams support `rgb`; depth and infrared
require a compatible RealSense with a resolvable physical USB path.

## Configure and switch

1. Add one or more `ext_camera` cards. Configure each card's camera device and `channel` independently.
2. For RGB, choose an advertised resolution, pixel format and frame rate.
   RGB settings are preserved when switching to another channel; depth/IR
   use their fixed profiles and ignore these RGB-only fields.
3. Save. A running instance releases its old channel and starts the selected
   one. An idle instance stays idle until started. Invalid configuration is
   rejected before releasing a working channel.
4. **Refresh the page/reopen data details after changing channel.** The current
   Agent Core does not automatically refresh an existing card's cached output
   port and renderer after saving instance configuration. Use the topic and
   format returned by `info`; an already-open old-channel viewer is not changed
   by the driver. If the canvas still uses an old cached port, reopen the card's
   details to read its current output before opening the stream.

Each card publishes its selected modality on its own topic. Configuration and
start calls require its canvas `instance_id`; info and stop accept the same ID:

| channel | topic | format | payload |
| --- | --- | --- | --- |
| `rgb` | `/{namespace}/ext_camera/{instance_id}/rgb` | `image/jpeg` | Color JPEG |
| `depth` | `/{namespace}/ext_camera/{instance_id}/depth` | `image/depth-zlib` | zlib of 640x480 little-endian uint16 millimetres |
| `infrared` | `/{namespace}/ext_camera/{instance_id}/infrared` | `image/jpeg` | 640x480 left infrared Y8 encoded as grayscale JPEG |

Hyphens in instance IDs become underscores in ROS topic paths. Channel-specific
paths prevent a depth payload from being delivered to an old RGB subscription.
Existing downstream connections must be reviewed/reconnected for the newly
selected modality and format; they are not automatically rewired by the driver.

For example, create three cards with channels RGB, depth and infrared, then
start them together through Enable Intelligent Control. Their settings and
output topics remain separate. Depth/IR instances share one stereo device
owner; stopping one leaves the others active. The last stereo instance releases
the device. A physical RGB video node has one owner, so choose distinct cameras
for independent RGB sources rather than opening the same node twice.

The existing Core can start the instances and display their streams. Its
startup modal may nevertheless leave two same-name rows at "waiting": events
are keyed by capability name instead of instance ID. The companion
[Core startup fix](https://github.com/4paradigm/phanthymotus/pull/175) adds
instance identity to progress events and matches each row by that identity.
It is not a prerequisite for concurrent camera acquisition. Check each instance's
info and actual frames rather than interpreting the old modal as capture state.

## What each modality is useful for

| channel | Useful question | Typical use |
| --- | --- | --- |
| RGB | What is visible, including color/text? | Remote inspection, input for OCR/object recognition |
| Depth | What is the depth at this image location? | Inspect nearby geometry, read pixel depth, inspect missing depth regions |
| Infrared | What intensity and texture does the stereo imager receive? | Diagnose depth quality; observe texture/target visibility under suitable illumination |

The most direct infrared use is alongside depth. When depth has holes or
unstable regions, inspect infrared for saturated highlights, poor texture,
occlusion or a poorly visible projector pattern. This helps investigate the
image input; the card does not implement an automatic diagnosis algorithm.

In weak visible light, available near-infrared illumination/projector light can
provide useful texture. The card does not add or control a light source. D400
stereo imagers also use visible light, so a bright room may resemble an ordinary
grayscale scene. The driver reads the native SDK `infrared` stream, index 1,
format `Y8`, rather than converting RGB into grayscale.

**D435i is not a thermal camera.** Brightness is reflected light intensity,
not temperature. Adding a palette would not turn it into a temperature
measurement. The left-only JPEG is for monitoring/algorithm input evaluation;
lossless capture, precision calibration or stereo matching requires additional
raw streams and calibration metadata. Recognition, navigation and complete
obstacle avoidance are downstream capabilities, not implemented by this sensor.

## Data and hardware constraints

- Depth uses the device's queried `get_depth_scale()` to convert to millimetres.
  Zero means invalid/unrepresentable. The payload is plain zlib of the pixel
  buffer, without a ROS compressedDepth transport header, matching the existing
  renderer. The view is not registered to RGB.
- Both modalities use `sensor_msgs/msg/CompressedImage` and best-effort QoS.
  Depth message format is `16UC1; compressedDepth zlib`; RGB/IR use `jpeg`.
- Stereo profiles are 640x480, 6fps on USB 2/unknown transport and 15fps on USB 3.
  `info` reports the actual selected profile, freshness and source stream/index.
  The fixed depth dimensions match the platform's headerless depth renderer.
- USB 2 uses conservative VGA/6 stereo profiles; USB 3 uses VGA/15.
  D435i RGB/depth/infrared switching has been verified on USB 3.2.
- Linux USB serial and RealSense SDK serial are not necessarily equal. Device
  selection binds SDK `physical_port` to the selected V4L2 node's USB ancestor:
  Linux V4L2 supplies an absolute depth-node sysfs path; Linux RSUSB supplies
  `bus-port.chain-device_address`, matched against that ancestor's `busnum`,
  `devpath` and `devnum`. Path boundaries and the full RSUSB identifier must
  match, so similar ports and stale USB addresses do not select another device.
  It does not choose an arbitrary first SDK camera or hard-code `/dev/video4`.
  A missing or unreadable sysfs identity skips only that RealSense node, so
  unplugging it does not abort discovery of unrelated webcams. Each stereo
  worker uses a stable USB-path hash in its ROS node name to distinguish devices.
- `start` returns lifecycle `state: running` after activation, with `readiness`
  and `fresh` preserved separately. `info` can report `starting` until frames
  arrive; only new frames count as fresh. Known capture errors are never hidden.
  Missing devices/profiles, process exit and stale data are reported by `info`.
  Start retries after a fault, and shutdown is bounded if the SDK is stuck.
  The worker allows 10 seconds after `sensor.start` for both first frames;
  after both streams have arrived, its stream-stall deadline is 3 seconds.

## Camera parameters (`camera_info`)

`info` returns one `motus.camera/1` declaration for the instance's current
output (`common/camera_info.py`, built by `camera_specs.py`), whether or not
it is streaming. Consumers such as `measure` and `navi` join it by `topic`.

- RealSense factory intrinsics are read once per camera on `config`/`start`,
  in a short-lived process that only queries stream profiles
  (`get_intrinsics()`); no stream is opened. `K`, `D` and the SDK distortion
  model are declared with `source: derived-from-K`.
- Depth and left infrared are the same 640x480 pixel grid and share the id
  `unitree/go2/realsense_stereo`. RealSense color uses
  `unitree/go2/realsense_color` with the intrinsics of the configured RGB
  resolution. Because the ids differ, `navi` and `measure` refuse color
  detections paired with this unregistered depth; detect on infrared instead.
- Depth/infrared declare the message `frame_id`. As on
  `deep_robotics/s10_pro`, depth says what it is registered to with
  `vendor.registered_view: "infrared_left"` and `depth_aligned_to_rgb: false`,
  not with `registration_to_color` (whose `unknown` `navi` reads as BLIND);
  the differing color id is what refuses a color+depth pairing.
  Every pipeline is `["unitree/go2/ext_camera"]`: the driver is the only stage.
- Concurrent `config`/`start` calls share a probe per USB path and camera
  serial. While the probe is in progress, other callers see `K: null` and
  `camera_info_error` reporting the pending probe. Query `info` again for
  the result. The driver checks the sysfs serial again after probing and on
  `info`. A replacement camera on the same port gets no previous calibration.
  Until probed, `camera_info_error` asks the operator to run `config` or `start`.
  If the serial is unreadable, intrinsics stay unknown until the device can
  be identified and probed on a subsequent `config`/`start`.
- By default, depth and left IR keep the ROS node's current time in
  `header.stamp` (`ros_now`). An absent or invalid mount leaves SDK clock
  options untouched. Only a valid measured mount requests `global_time_enabled`
  when supported. Only SDK `GLOBAL_TIME` qualifies as mapped camera time for
  both streams (`source_capture_mapped`). `SYSTEM_TIME` alone does not establish
  capture time. Both streams still publish frames with an unset (zero) stamp
  when mapping fails. `info().last_timestamp` reports each stream's domain and
  source (`unavailable` for an unmapped frame), or null before its first frame.
- A plain USB camera, an RGB size without SDK intrinsics, or a failed probe is
  declared with `K: null`, `source: unknown`; a probe failure is also reported
  as `camera_info_error`. Once the child starts, the probe waits up to 5 s
  for the result and normal exit combined, plus at most 0.5 s after a kill.
  For 5 s after failure, calls for the same USB path and serial reuse the error
  without blocking on another probe. The next `config` or `start` after that
  interval retries.
  Capture can still start without calibration. The probe timeout and retry
  interval are both estimates.

## Experimental camera mount (`body_mount`)

Keep this disabled for navigation pending tilted-body verification.
`realsense_mount` describes one camera. The driver counts the RealSense cameras
it sees at startup and on every `config`/`start`. Once a second RealSense
(including a replacement camera) has been seen, no mount is declared for any
camera until the driver restarts. Running depth/infrared capture restarts without
it, the reason is in `info().realsense_mount.error`, and a consumer such as `navi`
must be rebound.

`navi` drops floor pixels by height only when it knows where the camera is
relative to the ground. Without that it stays in 2D camera mode, and on a
walking Go2 the floor ahead reads as an obstacle ("前方被挡住了 … 前向制动").
Following `deep_robotics/s10_pro/front_depth.py`, the depth output can declare
a dynamic, ground-projected `motus.camera_mount/1`:

- Set `plugins.ext_camera.realsense_mount` in `config.yaml` to the **measured**
  lens position relative to the trunk centre (`base_link`): `forward_m`,
  `left_m`, `up_m`, `pitch_down_deg`, and `measured_on`. Roll and yaw of the
  mount are taken as zero. Extra keys (including roll and yaw) invalidate
  the mount. Left at `null` (the default), nothing is declared
  and `navi` says so in `degraded`; a malformed value is reported under
  `info().realsense_mount.error` and treated the same way.
- With a mount, the capture process subscribes `rt/sportmodestate` and, for
  every depth frame, publishes on `<depth topic>/body_mount` (std_msgs/String
  JSON, before the frame, same `stamp_ns` as its header) the transform
  levelled by IMU roll/pitch and lifted by `body_height`. More than 100 ms
  between DDS receipt and frame capture in either direction, a `body_height`
  outside 0.10–0.60 m, or a missing feed yields `status: "unavailable"` with a
  reason. Counts are in `info().body_mount`. The 100 ms pairing limit and the
  0.10–0.60 m height range are estimates, not measurements. At 6 fps over USB 2,
  just one frame of buffering (~167 ms) can exceed the 100 ms limit even while
  state messages keep arriving.
- **Once a mount is declared, navi requires a matching usable sample.**
  It can wait or stop instead of switching to 2D. Repeated USB 2 queue
  delays or unmapped timestamps can keep it waiting. A measured mount requires
  USB 3 (15 fps); on USB 2 mounted frames may be unavailable. If DDS
  initialization fails, every sample is unavailable until the capture process restarts.
  Check `info().body_mount.error` and `last_reason`. To use 2D navigation,
  set `realsense_mount` to `null`, restart the driver and rebind navi.
- With a measured mount, depth and left infrared both declare
  `timestamp_semantics: source_capture_mapped` and a `clock_reference`.
  Both streams leave the stamp unset (zero) when capture time cannot be mapped.
  A zero depth stamp marks the matching mount sample `unavailable`.
  For a zero image stamp, `vop` omits `image_stamp` and still runs detection.
- Enabling `realsense_mount` for navigation requires checking on the robot first
  that the floor projects to about 0 m with the body level and tilted in both
  pitch and roll. On 2026-12-21, pitch was verified on one Go2. On 2026-12-25,
  roll was checked on one stand-locked Go2 with two feet of one side raised. At
  IMU roll +5.1, +10.0 and -8.5 degrees, the floor projected through
  `body_mount` stayed level within 0.8 degrees left to right, and would tilt by
  9.6 to 19.2 degrees with the sign flipped. `accuracy_validated` stays
  `false`.

## Build and verification

The Dockerfile copies `realsense.py` and installs the official pinned
`pyrealsense2==2.56.5.9235` wheel in the existing dependency layer. Linux ARM64 /
CPython 3.10 availability and execution were verified. The SDK is needed for
calibrated depth scale and shared stereo acquisition. No Agent Core changes
are included in this driver PR.

```bash
python3 -m unittest discover -s tests
```

All 58 tests pass. They cover real V4L2 capability formatting, unsupported formats, channel
configuration/topic changes, USB device binding, RGB compatibility, per-instance configuration and lifecycle, stale/wrong-channel frames, depth units and overflow.
Worker-loop regressions also cover delayed first frames, missing streams,
post-start stalls and distinct node names for distinct physical USB paths.
Enumeration regressions cover sysfs resolution/ancestor failures while keeping
an unrelated webcam available. Updated enumeration was checked read-only on the
Go2; delayed USB startup and two-camera node naming were verified with SDK/ROS
test doubles, not a new two-camera hardware acceptance run.
SDK binding tests include a captured Go2/D435i V4L2 `physical_port` and the
RSUSB format from the pinned SDK source. The matcher was checked read-only
against the real SDK value and a compact ID derived from the same live sysfs
ancestor. Running a full RSUSB capture pipeline was not part of this check.
Hardware verification covers RGB→depth→infrared→RGB on the same instance,
actual decoded image payloads in earlier device runs. The current startup fix
has local coverage for three saved instance configurations starting separately,
standard lifecycle responses without claiming frame readiness, and independent
stop. Companion Core tests replay the actual startup function and verify three
progress rows and unique bus registrations, including failure and asynchronous
loading outcomes. A separate monitor registration-format race was investigated;
it is not part of the Core startup PR. On 2026-09-08, the driver was tested on a D435i over USB 3 with Core
release.260905.9005d5b unchanged. After the operator started the project, all
three instances were running and the browser displayed all three images.
Concurrent monitoring WebSocket sampling for 30 seconds received:

| channel | dimensions | frames | measured fps | longest inter-frame gap |
| --- | --- | --- | --- | --- |
| RGB | 1280x720 | 450 | 14.99 | 0.090 s |
| Depth | 640x480 | 451 | 15.00 | 0.078 s |
| Infrared | 640x480 | 451 | 15.02 | 0.118 s |

Every sampled payload was unique; depth decompressed to the expected buffer
size with nonzero measurements. Only the driver image was changed for this
acceptance run. USB disconnect/reconnect during setup changed video-node
numbering and caused stale configured paths to fail; reselect the currently
enumerated device after such a change.

Sources: [driver contract](../../README_dev.md),
[V4L2 physical path](https://github.com/realsenseai/librealsense/blob/v2.56.5/src/linux/backend-v4l2.cpp#L804-L806),
[RSUSB UVC path](https://github.com/realsenseai/librealsense/blob/v2.56.5/src/uvc/uvc-device.cpp#L44-L58),
[libusb port identifier](https://github.com/realsenseai/librealsense/blob/v2.56.5/src/libusb/enumerator-libusb.cpp#L15-L32),
[SDK depth units](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0),
[SDK stream/format definitions](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_sensor.h),
[D400/D430 FAQ](https://www.realsenseai.com/developers/faqs/), and
[optical filter discussion](https://dev.realsenseai.com/docs/optical-filters-for-intel-realsense-depth-cameras-d400/).

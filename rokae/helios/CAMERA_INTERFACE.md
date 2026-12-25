# Helios RGB camera interface

## Camera inputs

Both `camera_rgb` and `vision_capture` use the five native V4L2 colour channels. The Camera selector is in the RGB sensor's instance settings and the media actuator's action form. Left and right refer to the robot's perspective. The table lists the default target output rate.

| Channel ID | Position | Kernel device identity | Native capture | JPEG output |
|---|---|---|---|---|
| `chest_rgb` | chest | `vi-output, G300 color 9-006f` | YUY2, 1280×800, 30 fps | 640×400, 15 fps |
| `head_rgb` | head | `vi-output, G300 color 9-0067` | YUY2, 1280×800, 30 fps | 640×400, 15 fps |
| `head_front_fisheye` | head, front, fisheye | `vi-output, shw3h 10-0020` | UYVY, 1920×1536, 60 fps | 640×512, 15 fps |
| `head_rear_left_fisheye` | head, rear left, fisheye | `vi-output, shw3h 10-0021` | UYVY, 1920×1536, 60 fps | 640×512, 15 fps |
| `head_rear_right_fisheye` | head, rear right, fisheye | `vi-output, shw3h 10-0022` | UYVY, 1920×1536, 60 fps | 640×512, 15 fps |

G300 MJPEG capture did not produce a frame in the probe, while raw YUY2 capture did. Native input rates are negotiated camera formats, not claims about measured delivery rate. Positions were confirmed on site by the operator on 2026-11-22. Intrinsics, distortion, FOV and extrinsics are unknown. Receive timestamps are driver timestamps, not manufacturer hardware sample times or synchronized timestamps across cameras.

The driver selects the device by kernel name and device number via sysfs. The chassis S10 depth cameras are outside this selector. Calibrated intrinsics and extrinsics are unavailable. The preview reports unknown optics and driver receive timestamps.

## On-robot verification evidence

Five upper-body colour channels were independently captured and then read concurrently on the robot using this capture module. Every channel produced multiple JPEGs, increasing Driver receive timestamps and a decoded three-channel colour image. Workers were stopped and all child processes reaped. This sensor-only check did not register a development Driver, modify the canvas, change the running containers, or constitute bot-image acceptance.

Measured on the robot with bot image `release.261125.145d4d8` on 2026-11-25, one card reached 15.5–15.8 fps on the G300 cameras. The SHW3H fisheyes, at 1920×1536 and 60 fps input, reached about 9 fps with single-threaded scaling. Using four scaling and conversion threads reached 15.5 fps. With all five cameras open at once the Orin was CPU-bound, since each stream also has a kernel `vi-output` capture thread near one core, so not every stream holds 15 fps.

## Media capture actuator

Start or stop `vision_capture` with the canvas card's `instance_id`. Starting a card prepares it without opening a camera. The actions `capture_image`, `record_video`, `start_recording` and `stop_recording` require an explicit `camera` from the table above. The physical camera identifies the recording. A tool-level `info` query supports Core discovery, and `info(camera=...)` reports recording status and the last completed result. The `list` and `delete` actions address the shared media directory. A recording started with an instance ID is cancelled when that instance stops. Camera-scoped recordings without an ID are released when the last started instance stops.

A completed photo or recording returns `filename`, `camera`, the driver-side `path`, the Core-side `channel_reply_path` and `mime` (`image/jpeg` or `video/mp4`). Timed recordings first return an action ID and deliver the final file result through ACP. Use the loopback HTTPS endpoint `AGENT_CORE_URL` (set by `HELIOS_AGENT_CORE_URL` in the deployment). The shared archive callback validates the mounted Core certificate via `AGENT_CORE_CA_CERT` and retries transient failures twice. A missing certificate prevents callback delivery. Manual recordings return their result through `stop_recording` without ACP. See the [capture actions and attachment mapping](README.md#拍照与录像).

## RGB preview and shared device permissions

- Standard GStreamer V4L2 capture runs only while at least one card requests a channel. It uses no manufacturer SDK, camera-reset/trigger script, GPU or robot-motion API.
- One producer per source; separate publishers and stable topics per card. Reconfiguring a running card preserves its topic. A failed camera switch preserves the previous selection and producer.
- A bounded first-frame wait (2.5 s; measured first frame ~0.76 s for G300 and ~0.26 s for SHW3H on the robot) rejects unavailable/busy cameras, so `start` returns within the ~3 s MCP budget. Subsequent failure reconnects with a delay; `info` reports state, age and frame count. The standard camera renderer retains its last image on interruption; consult card status rather than treating a retained picture as a new frame.
- Output is colour JPEG, `sensor_msgs/CompressedImage`, BEST_EFFORT / KEEP_LAST(1), `image/jpeg`. The same Core renderer used by G1 displays it with an FPS counter.
- Frame rate is limited by the configured target and available CPU when multiple cameras run.
- One-buffer leaky input queue; frame dropping precedes scaling/conversion; 2 MiB maximum encoded frame, bounded stderr and bounded process termination. The preview uses the existing ROS transport.
- Compose binds `/dev` and `/run/udev` read-only. The cgroup permits the five colour V4L2 nodes (81:26/38/44/46/48), the Tegra VI capture channels (`c 504:* rw`, the kernel selects a free channel at stream start), and six Gemini nodes shared by the [depth card](DEPTH_INTERFACE.md) and the [IMU card](README.md#相机-imu) (head 81:41/42/43, chest 81:29/30/31). Tegra VI derives these minors from the device-tree channel, so they survive /dev/videoN renumbering. The directory bind allows the driver to start before camera nodes appear. RGB capture requires the sysfs name and device number to match. Never widen this to the whole 81 major or to privileged mode. No privileged mode, GPU or new capabilities are requested.

## Acceptance still required

The local contract and lifecycle tests, plus the earlier sensor-only robot capture, do not replace bot-image testing. For this revision, deploy the exact Driver image from the PR and verify camera selection, switching, multi-card stop, photo capture and MP4 recording on the original canvas. Repeat the joint and battery checks. The current image has no new on-robot recording evidence. User screenshots and Master or teacher acceptance remain required before merge.

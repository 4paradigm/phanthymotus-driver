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

## loco_servo 独立联调

在未部署 VOP 和 Navi 时，可以使用 `simulate_navi.py` 发出与 Navi 一致的
`std_msgs/msg/String` JSON。默认只打印一帧，便于检查实际字段：

```bash
python3 agibot/A3/simulate_navi.py
```

在 A3 Driver 能运行的环境中，将 `loco_servo` 的输入设为 `/actucore/navi/cmd`。
从同一 ROS 2 domain 和 DDS 配置下启动发布器：

```bash
python3 agibot/A3/simulate_navi.py --publish
```

脚本按 10 Hz 依次发前进、转向和零速。另一次测试可加 `--silence`，
在前进阶段后停发，检查指令到期后预览归零。每次重跑前重新启动卡片订阅，
因为脚本和 Navi 都从序号 1 开始。若需回显实测卡的完整接口描述，用
`--descriptor` 提供从该卡 `info` 返回的 `control_interface` 对象 JSON。

本分支默认注册预览卡，`info` 可查看 `preview_velocity` 和最新校验结果。
预览的速度变化上限沿用现有行走驱动的加速度配置，按 10 Hz 换算成每条命令的变化量。
500 ms 仅用于预览的观察有效期与超时检查，实际驱动底盘前需要在 A3 上实测消息延迟和停车表现，再确定对应阈值。
本地测试另用模拟 AimDK 发布器验证行走后端和零速输出。

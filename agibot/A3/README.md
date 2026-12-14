# A3 Ultra

## PICO 双臂遥操

卡片沿用 [#699 的 T3D0 跟踪实现](https://github.com/4paradigm/phanthymotus-driver/pull/699)，动作顺序、参数、齿轮页和连线与 G1 相同。这里只控制左右臂共 14 个关节。

1. 头显只能访问 HDU 时，按 [HDU 到 ADU 转发说明](../../scripts/a3-pico-forward/README.md) 配置入口。PICO 通过 HDU 的 15743 端口连接 ADU 上的设备驱动。
2. 在画布中把 `teleop_device` 连到 `teleop_control`。设备卡齿轮页提供配对入口，控制卡齿轮页显示“无需配置”。现场准备条件见 [部署说明](PICO_PREVIEW.md#现场运行与检查流程)。驱动不启停系统服务，实机模式沿用 #699 的 `motion_player` 检查。
3. 启动项目，松开两侧握把，长按 X+A 一秒标定。松键后同时握住两侧开始跟随。松开任一侧暂停，双松再双握继续。长按 Y+B 一秒结束本轮。
4. 录制一段连续动作时先选 `record_start`，完成后选 `record_stop` 并记下文件名。开始跟随后松握会结束采样，需保存后再录下一段。停止项目也会尝试保存。每段最多 30 秒或 3001 帧，至少需要两帧。文件保存在数据卷 `/opt/phanthy-motus/data/agibot-a3/recordings`，只含下发的关节参考，不能用作实测位置。
5. 选 `recordings` 列出文件，填入 `filename` 后用 `inspect` 预览。保持项目运行，松开双握把，选择 `start_difference` 查看实测关节与首帧的差值。每个关节相差不超过 0.05 rad 才允许启动回放。沿用模型与关节顺序校验，旧模型录制文件不能直接回放。
6. **`play` 会实际移动双臂。** 确认运动空间无人、无障碍后填入文件名执行。回放按轨迹时间戳限速运行，不接受手柄跟踪输入。要中断请使用 `stop` 或停止项目。完成后重新用 X+A 标定，再接通跟随。

| 动作 | 画布参数 | 用途 |
|---|---|---|
| `info`、`config` | 无 | 查看状态、绑定、录制和最近一次回放结果 |
| `start` | `input_topic`，由连线提供 | 启动遥操会话，或在求解进程退出后重建该进程 |
| `stop` | 无 | 停止跟随或回放，结束会话 |
| `record_start`、`record_stop` | 无 | 开始采样、保存本段双臂参考 |
| `recordings` | 无 | 列出文件名 |
| `inspect`、`start_difference` | `filename` | 预览轨迹、检查起点，均不发令 |
| `play` | `filename` | 执行回放并返回 `action_id` |
| `action_status` | `action_id` | 查询最近一次回放的进行、完成、取消或失败状态 |

## Sensor notes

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

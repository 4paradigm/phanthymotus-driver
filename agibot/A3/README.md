# A3 Ultra

## PICO 双臂遥操与示教（两张卡片）

A3 和 G1 一样在画布提供**两张独立卡片**。两张卡共用 [#699 的 T3D0 双臂跟踪实现](https://github.com/4paradigm/phanthymotus-driver/pull/699)，只控制左右臂各 7 个关节，不控制手指。

| 卡片 | 作用 | 画布操作 |
|---|---|---|
| `teleop_control`（Control） | 接收手柄输入，控制跟随与轨迹回放 | 连接 `teleop_device`，实机启动前手动关闭 `motion_player` |
| `a3_teaching`（Teaching） | 打开 A3 的「录制技能」工作台，布局和操作步骤沿用 G1 | 添加独立卡片，无需再接一条 PICO 线 |

`teleop_device` 是 PICO 输入源。只跟踪手臂时，项目启动并显示 `ready` 后无需再次点击 Control 的「执行」。

### 画布操作

1. 沿用现有 PICO 驱动和头显应用。头显只能访问 HDU 时，按 [HDU 开机自启说明](../../scripts/a3-pico-forward/README.md#hdu-开机自启) 配置 15743 端口转发到 ADU。在画布中把 `teleop_device` 连到 `teleop_control`。设备卡齿轮页提供配对入口，控制卡齿轮页显示「无需配置」。
2. **启动实机项目前**，确认机器人无人占用。在 Control 的动作列表中选择第一项「motion_player 开关」，点「执行」打开运维页。页面读取实时状态，可点「刷新」重新查询。若显示「已开启」，点「关闭 motion_player」，等页面显示「已关闭」再启动项目。若已关闭，直接启动项目。日常操作无需手动 SSH，首次部署需[配置 ADU 到 MDU 的密钥认证](PICO_PREVIEW.md#motion_player-手动开关)。驱动不操作 `humanoid_policy`。
3. 等待 Control 就绪。松开两侧握把，长按 X+A 一秒标定。松键后同时握住两侧开始跟随。松开任一侧暂停，双松再双握继续。长按 Y+B 一秒结束本轮。
4. 松开握把后打开 `a3_teaching` 的「录制技能」，首页显示双臂与腰部反馈、机型与标定、控制状态、VR 通道四项待检查。依次点「检查设备」「进入录制」「开始录制」，双握示范。
5. 松开任一握把暂停。双手都松开后，可直接双握续录，也可长按 X+A 一秒更新基准，松键再双握。两种方式都继续同一段，直到点「结束录制」。暂停期间不计时，续录处按关节速度限制补齐过渡。
6. 点「结束录制」后轨迹先自动保存，再输入录制文件名称，也可以保留默认文件名。试运行页显示 14 个关节的轨迹和「当前 − 起点」差值。确认移至起点、续录衔接和回放的完整路径畅通后再试运行。双臂会先低速移动到起点，再回放。试运行成功后确认效果并保存技能。导入的动作包也需在本机试运行。
7. 回放结束后，项目仍在运行时，松开双握把，长按 X+A 一秒重新标定，松键再双握即可继续跟随。**回放结束和停止项目都不会改变 `motion_player` 状态。** 要把机器人交给其他人使用，先停止整个项目，确认双臂已停稳，再回到 Control 的「motion_player 开关」运维页，点「开启 motion_player」并确认页面显示「已开启」。

项目重启后，如果上次录制已经自动保存，点「结束录制」查看原轨迹，再按需选择「重新录制」。如果上次没有录到有效轨迹，重新建立映射后直接点「开始录制」，空草稿会在录制成功启动时绑定本次遥操。重启本身不会自动录制。

### 调整回放倍速

回放支持 **0.5～2 倍**，默认 **1 倍**。每次回放单独设置，原始录制文件保持不变。

- **Teaching 试运行**　打开「录制技能」，在「试运行检查」里填写「回放倍速」，再点「开始试运行」。回放中修改数值后点「应用倍速」，页面会显示当前和目标倍速。结束后输入框恢复 1 倍。
- **Teaching 已保存技能**　选择「运行技能」，填写 `speed_scale`。预览和确认执行须使用相同的请求值，改速后请重新预览。
- **Control 直接回放**　选择 `play`，填写文件名和「回放倍速」，核对路径后选择「确认执行」。回放中可选择「实时调速」或「查询当前倍速」。
- **可选调速卡**　如果需要在另一张卡上调速，可添加 `motion_speed_control`，无需连接 PICO。选择 `preset` 可用 0.5、0.75、1、1.05、1.1、1.25、1.5、2 倍八个预设，也可以用 `set_speed` 指定数值。该卡只调节当前回放，无法启动动作。

运行中调速会平滑过渡。驱动根据本段各关节的最高速度限制加速，`inspect` 返回 `max_speed_scale`。逐拍限速和折返点也会影响实际耗时。手柄跟踪、录制、低速移到起点和最后停稳的节奏保持不变。

### 管理录制文件

- 录制文件名和技能名分别设置。名称可用中文、字母、数字、空格、下划线和短横线，最长 48 个字符。文件保留唯一编号，同名录制不会相互覆盖。在试运行页可以重新命名。
- 可在试运行页删除当前未保存为技能的录制，或展开「使用已有录制」，选中文件再点删除。核对文件和时长后确认删除。删除文件不可撤销，已保存技能和待验证导入动作引用的文件禁止改名或删除。

### 直接使用 Control 的录制和回放动作

1. 先选 `record_start`，完成后选 `record_stop` 并记下文件名。松握与 X+A 续录方式同上。停止项目也会尝试保存。每段最多 10 分钟有效轨迹、120000 帧、64 MiB，至少需要两帧。松握和重新标定的等待时间不计入时长，连接两段动作的过渡计入时长。导入导出时沿用 G1 的压缩包上限 16 MiB。文件保存在数据卷 `/opt/phanthy-motus/data/agibot-a3/recordings`。轨迹包括实发关节参考和续录时必要的插值帧，不能用作实测位置。录制状态中 `sent_frames` 和 `transition_frames` 分别是两类帧数。
2. 选 `recordings` 列出文件，填入 `filename` 后用 `inspect` 预览。保持项目运行，松开双握把，选择 `start_difference` 查看实测关节与首帧的差值。`ready` 仅表示是否已在起点附近，超过 0.05 rad 也能低速移至起点。沿用模型与关节顺序校验，旧模型录制文件不能直接回放。
3. **`play` 会实际移动双臂。** 填入文件名，确认运动空间无人、无障碍后，将选择框从默认的「未确认」改为「确认执行」，再点「执行」。脚本须传入布尔值 `execute=true`，只传文件名不会启动回放。Teaching 工作台仍通过「开始试运行」确认，无需再操作 Control。
4. 双臂先从实测关节位置以每关节最高 0.1 rad/s 移到录制起点，再按轨迹时间戳限速回放。关节插值不做避障。回放期间不接受手柄跟踪输入。要中断请使用 `stop` 或停止项目。正常回放结束后可再次检查起点并回放，也可用 X+A 重新标定后继续跟随，无需重新执行 `start`。

| 动作 | 画布参数 | 用途 |
|---|---|---|
| motion_player 开关 | 无 | 实机模式下打开运维页，查看状态或手动启停服务 |
| `info`、`config` | 无 | 查看状态、绑定、录制和最近一次回放结果 |
| `start` | `input_topic`，由连线提供 | 启动遥操会话，或在求解进程退出后重建该进程 |
| `stop` | 无 | 停止跟随或回放，结束会话 |
| `record_start`、`record_stop` | 无 | 开始采样、保存本段双臂参考 |
| `recordings` | 无 | 列出文件名 |
| `inspect`、`start_difference` | `filename` | 预览轨迹、检查起点，均不发令 |
| `play` | `filename`、`speed_scale`（可选）、`execute`（确认执行） | 仅在 `execute=true` 时启动回放并返回 `action_id` 和倍速 |
| `set_speed` | `speed_scale` | 平滑调整正在运行的回放，范围 0.5～2 |
| `speed_info` | 无 | 查询当前回放的请求值、目标值、当前值和可用范围 |
| `action_status` | `action_id` | 查询最近一次回放的进行、完成、取消或失败状态 |

## Sensor notes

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

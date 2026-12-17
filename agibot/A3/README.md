# A3 Ultra

## PICO 双臂遥操与示教（两张卡片）

A3 的**两张独立卡片**共用 T3D0 双臂跟踪，只控制左右臂各 7 个关节，不控制手指。

| 卡片 | 作用 | 画布操作 |
|---|---|---|
| `teleop_control`（Control） | 手柄跟随、录制、按设定倍速回放 | 连接 `teleop_device`。直接回放需填写文件名并确认执行 |
| `a3_teaching`（Teaching） | 录制技能、试运行、按设定倍速回放 | 添加独立卡片，无需再接一条 PICO 线 |

**新部署默认使用只读预览。** 两张卡片都可见，Control 可检查输入、反馈和逆运动学。预览模式不切换 MDU 服务、不发送双臂指令，不能实机录制或回放。注册卡片和启动容器也不会接管双臂。

已授权实机在部署时[显式配置 `live`](#部署权限与现场验收)。开启「智能控制」时，已连线的 Control 在标定和双握前向管理器请求停止 `motion_player`，收到成功回执并确认端口关闭后才继续。关闭「智能控制」并收到双臂交权回执后，驱动会自动开启该服务，**即使它在本次遥操前已关闭**。

> **实机记录**　2026 年 12 月 17 日，`a3-016` 使用 `release.261217.df19587` 跟随录制时触发限速停发。该次停止回执、此前各版回放结果及分阶段限速复测要求见[实机测试记录](PICO_PREVIEW.md#双卡实机测试记录)。
>
> 输入中断时，双臂可能在目标剩余有效期内继续向最后一个目标移动。[停稳回执](PICO_PREVIEW.md#双臂断流和停稳回执)只能确认停发和观测到的低速。

### 部署权限与现场验收

本驱动沿用 [部署配置](deploy/service.yml) 的特权容器、宿主 PID 和宿主网络。交接时通过 `nsenter -t 1 -r` 使用 ADU 的根目录，切换为宿主 `agi` 用户，再调用宿主 SSH 连接 MDU。容器能使用该用户的 SSH 身份，部署者须按可访问宿主的权限审查镜像及运行环境。镜像不打包私钥，交接逻辑不创建密钥或修改授权。

部署前核实 MDU 主机密钥及服务端的专用密钥授权。使用 `authorized_keys` 的 `restrict` 和 `command=` 强制命令，仅放行 [交接模块](teleop_motion_player.py) 中 `motion_player` 的两条固定启停请求，拒绝其他命令、交互式终端和转发。客户端严格检查主机密钥，禁用代理转发。客户端的命令列表不能代替 MDU 端授权限制。

SSH 交接、56444 端口探测与 56322 的 `GetAction` 统一读取 `config.yaml` 的 `rpc.mdu`。部署时须确认该 IPv4 地址属于目标 MDU，缺失或无效时实机遥操拒绝启动。启用了严格主机密钥检查，ADU 宿主机 `agi` 用户的 `~/.ssh/known_hosts` 或系统 `/etc/ssh/ssh_known_hosts` 必须预先信任正确的 MDU 主机密钥。换网时同时核对 DDS 发现配置及 MDU 端授权。由运维用同一专用身份请求白名单外的只读命令，核对服务端日志中密钥认证成功且强制命令明确拒绝了请求。网络超时或认证失败不能证明限制生效。

仅在完成上述授权核验的实机上，在该机 Compose 的 `agibot-a3` 服务环境中设置 `A3_TELEOP_MODE=live`。使用随镜像提供的 [部署模板](deploy/service.yml) 时也可将该设置写入该部署专用的 Compose `.env`。旧版独立部署若只依赖镜像内的默认值，升级前须显式配置，否则新容器进入预览模式。

启动时驱动优先读取 `A3_TELEOP_MODE`，未设置时读取 `plugins.teleop_control.default_mode`。只有精确的 `live` 开启实机模式，空值、未知值或缺失配置均使用 `preview`。主进程把解析结果通过同名变量传给协调进程，原内部变量 `A3_TELEOP_DEFAULT_MODE` 不再生效。画布不能覆盖部署模式。重建容器后先查看 Control 的 `info.mode` 和 `output_active`，无需发出动作。切回只读模式时显式设置 `A3_TELEOP_MODE=preview`。

**数值依赖隔离**　[镜像构建与验证](PICO_PREVIEW.md#双卡镜像的依赖核对)固定 ROS 基础镜像摘要。主驱动使用系统 Python 和 NumPy 1.21.5。遥操协调进程、ROS 桥接和 IK 子进程使用 `/opt/a3-teleop/bin/python3`，其中包含 NumPy 2.2.6 和 Pinocchio 3.4.0。镜像内交互命令默认使用遥操环境，核对主驱动请显式调用 `/usr/bin/python3`。宿主 Jazzy 中继沿用独立环境。

新建容器若缺少 `joint_msgs`，首次启动需要用宿主提供的接口定义编译，可能延迟服务就绪。同一容器重启会校验并复用 `/tmp` 中的缓存。缓存随容器重建而失效，避免把旧镜像生成的可执行库带入新环境。

与旧版共存时，请注意以下行为。

- A3 在启动相机中继、创建 DDS 发布者和注册卡片前检查驱动端口。若 15719 正被另一实例占用，本次启动会退出，避免干扰正在运行的实例。
- `motion_play` 复位时在锁外等待 RPC，最多等待 5 秒。首次复位成功时向 ACP 报告原动作已取消。超时或被拒绝时向 ACP 报告一次 `error` 和 `reset_confirmed=false`，驱动仍保留占用，禁止按预计时长报告完成，遥操交接报 `motion_play_busy`。原请求未结束时重复复位会报 `motion_reset_in_progress`。核对现场状态并等原请求结束后，重试 `reset` 或 `stop`。确认复位后才允许交接，重试不会再次结算原动作。
- `arm_control.send` 与遥操共用输出锁，其他写入方持锁时返回 `arm_output_busy`。新指令会替换上一条重复发送任务，`arm_control.stop` 会取消该任务。未确认写入线程退出时，画布会收到 `arm_write_thread_stop_unconfirmed`。此锁只约束使用同一锁文件的 Motus 写入方，无法阻止厂商独立发令。

可控时钟[回归测试](tests/test_teleop_timing.py)覆盖求解、结果等待和已安装目标到期。[离线模拟数据](PICO_PREVIEW.md#离线模拟数据)对照了松握、输入中断、不同回放倍速和服务交接期间的消息收发。测试代码和样本均不进入生产镜像。

### 画布操作

1. 沿用现有 PICO 驱动和头显应用。头显只能访问 HDU 时，按 [HDU 开机自启说明](../../scripts/a3-pico-forward/README.md#hdu-开机自启) 配置 15743 端口转发到 ADU。在画布中把 `teleop_device` 连到 `teleop_control`。设备卡齿轮页提供配对入口，控制卡齿轮页显示「无需配置」。
2. 确认机器人无人占用，开启「智能控制」，等待 Control 显示 `ready`。只有本次实机会话首次有效的 `start` 才会自动关闭服务。启动容器、注册卡片和预览模式均不会切换服务。只做跟随时无需再点 Control 的「执行」。
3. 松开两侧握把，长按 X+A 一秒标定。松键后同时握住两侧开始跟随。松开任一侧暂停，双松再双握继续。长按 Y+B 一秒结束本轮。
4. 松开握把后打开 `a3_teaching` 的「录制技能」，首页显示双臂与腰部反馈、机型与标定、控制状态、VR 通道四项待检查。依次点「检查设备」「进入录制」「开始录制」，双握示范。
5. 松开任一握把暂停。双手都松开后，可直接双握续录，也可长按 X+A 一秒更新基准，松键再双握。两种方式都继续同一段，直到点「结束录制」。暂停期间不计时，续录处按关节速度限制补齐过渡。
6. 点「结束录制」后轨迹先自动保存，再输入录制文件名称，也可以保留默认文件名。试运行页显示 14 个关节的轨迹和「当前 − 起点」差值。确认移至起点、续录衔接和回放的完整路径畅通后再试运行。双臂会先低速移动到起点，再回放。试运行成功后确认效果并保存技能。导入的动作包也需在本机试运行。
7. 结束录制或回放后，`motion_player` 保持关闭。项目仍在运行时，回放后可松开双握把，长按 X+A 一秒重新标定，松键再双握继续跟随。使用结束后关闭「智能控制」，确认双臂停稳且服务已开启再交给其他人。

启动时即使 56444 已拒绝连接，仍需管理器确认停服。管理器拒绝请求或回执丢失时，驱动报 `motion_player_stop_app_failed`，不会接管双臂。若启动前已拒绝连接且本次启动失败，驱动不会因此开启服务。若运行中发现端口恢复监听，驱动报 `motion_player_handoff_revoked`。确认现场控制权和停臂状态后，先停止项目，再重新启动以取得新回执。重复 `start` 不能重建已失效的交接。

若无法确认双臂已停稳，驱动不会重开服务。主进程保留尚未交还的双臂输出锁，协调进程退出也不会放行其他使用同一把锁的写入方。请先在现场核实停稳和控制权，勿删除锁文件或重启驱动绕过保护。若已确认停稳但服务重开失败，可再次执行 Control 的 `stop` 重试。详见[交接检查和失败处理](PICO_PREVIEW.md#motion_player-自动启停)。

项目重启后，如果上次录制已经自动保存，点「结束录制」查看原轨迹，再按需选择「重新录制」。如果上次没有录到有效轨迹，重新建立映射后直接点「开始录制」，空草稿会在录制成功启动时绑定本次遥操。重启本身不会自动录制。

### 调整回放倍速

**Control 和 Teaching** 都可在回放前设置本次倍速，范围 **0.5～2 倍**，默认 **1 倍**。两张卡片共用关节角度校验和限速逻辑。回放开始后倍速固定，原始录制文件保持不变。

- **Control 直接回放**　选择 `play`，在 `speed_scale` 中填写倍速，例如 `0.75`。留空时按 1 倍请求。检查 `inspect` 返回的 `max_speed_scale`，确认本次文件名和倍速后再执行。
- **试运行**　打开「录制技能」，在第三步的「等待试运行」区填写「回放倍速」，再点「开始试运行」。
- **已保存技能**　选择「运行技能」，填写 `speed_scale`。预览和确认执行须使用相同的请求值，修改后请重新预览。

驱动按整段轨迹中最快的关节限制加速幅度，双臂指令仍按 100 Hz 调度。峰值为 0.5 rad/s 的录制选择 2 倍时，按录制时间计算的峰值为 1.0 rad/s。峰值为 1.6 rad/s 时最多使用 1.25 倍。新导入的动作包若有任一关节相邻帧的角度变化率大于 2.0 rad/s，导入会报 `imported_trajectory_speed_limit` 并停止写入。现有录制仍可读取，回放时统一限速。

| 阶段 | 单关节指令速度上限 |
|---|---|
| 加速回放（实际采用的倍率超过 1 倍，最高 2 倍） | 2.0 rad/s |
| 原速或慢速回放、手柄实时跟随与录制 | 0.5 rad/s |
| 回放前移至录制起点（所有倍速） | 0.1 rad/s |

调度器按实际倍率选择上限，随每一帧传到 ROS 桥接进程。桥接进程按相邻位置差和发布前时钟复核。若在指令到期前无法满足限速，停止发令并报告写入失败。表中数值约束位置指令，实测关节速度还受负载和运控响应影响。关节空间回放不做碰撞检查。参见[实测记录与限速回归](PICO_PREVIEW.md#双卡实机测试记录)。

移至起点和结束时的停稳等待不随倍速缩短。逐拍限速、轨迹折返和调度间隔也会影响耗时，选择 2 倍不保证总时长精确减半。

### 管理录制文件

- 录制文件名和技能名分别设置。名称可用中文、字母、数字、空格、下划线和短横线，最长 48 个字符。在试运行页可以重新命名。
- 试运行页和保存页显示完整的 `.json` 录制文件名。单击选中后可复制到 Control 的 `filename`。
- 保存技能后，点「上一步」可回看轨迹，点「返回保存页」可回到保存结果。点「录制下一个技能」会保留已保存的技能和录制，返回设备检查。重新标定后再手动开始下一段录制。
- 录制重名时，选择「更改名字」可保留两段录制。选择「覆盖原文件」会将新轨迹写入原文件路径，无法撤销。旧录制已被技能或待验证动作引用，或已有多个同名文件时，只能更改名字或取消。
- 可在试运行页删除当前未保存为技能的录制，或展开「使用已有录制」，选中文件再点删除。核对文件和时长后确认删除。删除文件不可撤销，已保存技能和待验证导入动作引用的文件禁止改名或删除。

### 直接使用 Control 的录制和回放动作

1. 先选 `record_start`，完成后选 `record_stop` 并记下文件名。松握与 X+A 续录方式同上。停止项目也会尝试保存。每段最多 10 分钟有效轨迹、120000 帧、64 MiB，至少需要两帧。松握和重新标定的等待时间不计入时长，连接两段动作的过渡计入时长。导入导出时沿用 G1 的压缩包上限 16 MiB。文件保存在数据卷 `/opt/phanthy-motus/data/agibot-a3/recordings`。轨迹包括实发关节参考和续录时必要的插值帧，不能用作实测位置。录制状态中 `sent_frames` 和 `transition_frames` 分别是两类帧数。
2. 选 `recordings` 列出文件，填入 `filename` 后用 `inspect` 预览。保持项目运行，松开双握把，选择 `start_difference` 查看实测关节与首帧的差值。`ready` 仅表示是否已在起点附近，超过 0.05 rad 也能低速移至起点。沿用模型与关节顺序校验，旧模型录制文件不能直接回放。
3. 选择 `play`，填写 `filename`，按需设置 `speed_scale`。每次都要核对文件名、倍速以及移至起点和回放的完整路径，确认无人、无障碍后再将 `execute` 设为 `true`。若画布显示文本框，请输入小写 `true`，点「执行」后清空。通过接口调用时，只有得到用户对本次回放的明确确认后，才能传入布尔值 `execute=true`。未确认会返回 `user_confirmation_required`。
4. 双臂先从实测关节位置以每关节最高 0.1 rad/s 移到录制起点，再按轨迹时间戳限速回放。关节插值不做避障。回放期间不接受手柄跟踪输入。要中断请使用 `stop` 或停止项目。正常回放结束后可再次检查起点并回放，也可用 X+A 重新标定后继续跟随，无需重新执行 `start`。

| 动作 | 画布参数 | 用途 |
|---|---|---|
| `info`、`config` | 无 | 查看状态、绑定、录制和最近一次回放结果 |
| `start` | `input_topic`，由连线提供 | 首次启动实机会话时自动关闭 `motion_player`，求解进程退出后可重建该进程 |
| `stop` | 无 | 结束会话，确认实机停臂后自动开启 `motion_player` |
| `record_start`、`record_stop` | 无 | 开始采样、保存本段双臂参考 |
| `recordings` | 无 | 列出文件名 |
| `inspect`、`start_difference` | `filename` | 预览轨迹、检查起点，均不发令 |
| `play` | `filename`、`speed_scale`（可选）、`execute` | 确认后启动回放，返回 `action_id`、请求倍速及实际倍速 |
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

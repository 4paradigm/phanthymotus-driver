# A3 Ultra sensor notes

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

## PICO 双臂遥操

### 连接与设置

1. 在同一台 Motus 上位机上运行 PICO 和 A3 Driver。在画布添加 `teleop_device`
   和 `teleop_control`，从设备卡的命令输出连到控制卡的命令输入。
2. 在设备卡齿轮页查看 App 下载与配对入口，连接头显。控制卡齿轮页与
   [G1](../../unitree/g1/motion/README.md#使用) 一样，仅显示「使用说明（固定，无需配置）」，
   保留「无需配置」即可。
3. 确认下方现场条件后启动项目。画布自动传入 `/teleop/command`。控制卡的「查看数据流」
   与头显共用 `/teleop/state`，收到首个有效输入后显示确认、松键和双握接通提示。
   无需为实时遥操执行 `record_start` 或 `play`。

`info` 和 `config` 都只读。通过 `input_status` 区分未连线、等待输入与正常收帧。
`waiting_input` 表示还没收到有效帧，`input_clock_mismatch` 表示主机时钟标识不一致。
原始诊断继续发布到 `info.diagnostic_topic`，默认 `/agibot_a3/teleop_control/state`。
该话题和 `info` 的 `estop_feedback` 显示急停反馈状态与接收年龄。反馈缺失或达到
500 毫秒时，卡片拒绝下发双臂指令。

`a3_teaching` 是独立示教卡，复用同一个 `teleop_control` 实例，可在示教工作台管理录制和复现。

如果 Motus 和 PICO 服务在 ADU，而头显网络只能访问 HDU，需要通过现场已配置的 HDU `15743`
转发访问 ADU 的 PICO 配对服务。将 `PICO_PUBLIC_HOST` 设为头显实际可访问的入口，使用其
`https://<入口地址>:15743/onboarding` 打开配对页。Motus 画布使用 `15678`，PICO Driver 的
`15742` 是上位机内部接口。

AimDK 要求在稳定的 `MOTION` 状态下独占双臂命令话题。测试前由现场人员按智元手册处理
`motion_player` 并确认已释放该通道，因为停用它会影响原厂动作播放。
卡片会核对 DDS 发布者、运控状态和反馈，现场配置仍由操作人员管理。
[AimDK v3.2 关节示例](https://open.agibot.com/docs/en/aimdk/a3-ultra/v3_2/dev_guide/06-second_develop_quick_start)
· [AimDK v3.2 运动控制](https://open.agibot.com/docs/en/aimdk/a3-ultra/v3_2/dev_guide/07-01-motion_control)
· [AimDK v3.3 运动控制](https://open.agibot.com/docs/aimdk/a3-ultra/v3_3/dev_guide/07-01-motion_control)

### 共享机器人的服务交接

在共享机器人上，先确认测试时段、无人使用原厂动作且只运行一个 A3 驱动。启动画布遥操
或执行回放会暂时停用 ADU 上的整个 `humanoid_policy` 应用，期间依赖它的功能不可用。
随镜像的 `config.yaml` 已开启 `plugins.teleop_control.manage_humanoid_policy`。
现场需要人工管理时可将该选项设为 `false`。控制卡齿轮页无需设置。

| 操作 | 对 `humanoid_policy` 的影响 |
| --- | --- |
| 启动驱动、打开卡片、查看状态或预览轨迹 | 不切换服务 |
| 画布从连线启动遥操，或执行 `play` | 仅暂停原先就在运行的服务，确认进程退出。若从待确认的遥操直接转回放，沿用本次交接 |
| 松握、Y+B、短时断流、`record_stop` | 保留当前会话，不反复启停服务 |
| 停止项目、`stop`、示教完成录制，或回放完成、取消、失败 | 结束双臂发令后恢复本轮暂停的服务。原先已停止的服务保持原状 |
| 启动失败或启动过程中收到停止请求 | 取消该次启动并归还服务。校验失败的文件不会触发交接 |

交接使用 ADU 本机应用管理接口，确认应答和进程状态。驱动使用部署清单的宿主 PID
命名空间和 host 网络。只控制 `humanoid_policy`，不自动停止 `motion_player` 或其他发布者。
[智元运动控制文档](https://open.agibot.com/docs/aimdk/a3-ultra/v3_3/dev_guide/07-01-motion_control)
给出了 `motion_player` 的应用管理示例。这里针对 `humanoid_policy` 的交接基于现场通道冲突。

**给其他人使用前请停止画布项目**，核对 `info.humanoid_policy.restore_pending` 和
`error`。会话中 `restore_pending=true` 表示本轮负有恢复责任。停止后若仍为真或报告
恢复失败，保持遥操停止，检查 ADU 应用管理服务并重试 `stop`，无需重新执行轨迹。
回放结果中的 `restore_error` 也会报告归还失败。停用自动交接时该状态对象为 `null`。
正常退出时驱动会等待归还。进程被强杀、主机掉电或画布未送达停止请求时，不能保证恢复。
此时先确认遥操已经停止，在 ADU 上核实原服务状态，由现场人员恢复。

启动驱动时会在初始化 DDS 前检查 MCP 端口（默认 `15719`），避免多个实例共用相机中继。
若 `motion.robot_interlock` 为 `arm_command_channel_not_exclusive`，先松开双握把，
查看 `motion.interlock_hint` 和 `motion.arm_command_publishers`。列表包含驱动自身，
同名节点可能来自多个实例。未知发布者或未发现本机发布者也会阻止接通。
即使同时出现 `input_timeout`，仍须单独检查双臂通道和 PICO 输入。通道恢复后，
先松开 X、A 和两个握把，等 `release_controls_after_interlock` 变为
`waiting_baseline_confirmation`，再重新确认。卡片不会自动恢复之前的跟踪或回放。

### 实时操作

启动画布后，操作者和机器人双臂自然下垂。松开两只 Grip，长按左 X 与右 A 一秒确认。松开按键后再同时
握紧 Grip。首次下发采用当时实测的 14 个关节角度，后续用 A3 URDF 求解左右腕目标。
按键交互参照 [G1 双臂遥操流程](../../unitree/g1/motion/README.md#使用)。模型在躯干坐标系解腕部位姿，
头显朝向用于建立手柄前向基准。试跑时腕部平移按 0.5 倍映射，每次接通
最多平移 12 cm（手柄 24 cm）、旋转 0.35 rad（约 20°）。每个关节目标相对接通时
实测角度的偏移上限为 0.4 rad，关节指令限速 0.45 rad/s。

手臂实际只移动了很小的距离时，也可能碰到以下目标限制。

- `teleop_workspace_exceeded` 检查手柄相对本次双握起点的平移和转角。即使手柄位置
  没变，转动手腕也可能触发。
- `joint_excursion_exceeded` 表示腕部目标的逆解超出某个关节的偏移范围。
  控制器会在原求解次数内尝试有界解，位置误差不超过 4 mm、姿态误差不超过
  0.025 rad 才采用。关节偏移按目标角度计算，可能在手臂跟上前达到上限。

上述两种受限情况不会取消基准、结束录制或交还 `humanoid_policy`。已接通时，双臂
保持上一条成功下发的指令，丢弃原位移目标。保持双握，把手柄的位置和方向收回范围内，
有新的有效解后按原限速继续。每一帧保持指令仍受输入时效、关节反馈和互锁检查约束。
查看 `motion.limit` 了解当前受限侧、输入帧序号、目标值与上限。关节受限时还会显示
关节名。恢复后该字段清空，`motion.last_limit` 保留本次会话最近一次受限的详情。

松开任意一侧 Grip、输入或反馈失效、急停、常规逆解不收敛或命令错过时限时，
停止发送控制帧。普通松手后双手松开再握紧即可，以当时实测姿态重新起步。
发令有短时抖动时，保持双握即可等待新目标继续。输入断流、跟踪丢失、互锁异常或重连后
需要重新用 X+A 确认。松开双握把后按左 Y 与右 B 结束本轮并取消确认。A3 检测到组合键即停发，设备仍可继续输入。
画布状态里的 `motion.active` 显示是否正在发帧，`motion.reason` 与
`motion.robot_interlock` 可用于定位等待、失效和命令通道冲突。

### teleop_control 的 Action

选择下拉项后只显示该项需要的参数，点击「执行」才会调用。下表按 G1 卡片的声明顺序排列。
画布可能由智能控制管理 `info`、`config`、`start`、`stop`，可见项取决于画布版本。

| Action | 参数 | 用途 |
| --- | --- | --- |
| `info` | 无 | 查看实时状态、输入时序、上次录制和回放结果 |
| `config` | 无 | 查看与 `info` 相同的状态和固定设置，不修改会话 |
| `start` | `input_topic` | 从连线接收输入，仍需确认基准、松键和双握 |
| `stop` | 无 | 停止遥操或回放，释放双臂控制，尝试保存未落盘的录制 |
| `record_start` | 无 | 开始录制成功下发的双臂目标，本身不接通双臂 |
| `record_stop` | 无 | 保存当前录制，至少需要两帧，**不停止实时遥操** |
| `recordings` | 无 | 列出已保存的文件名 |
| `inspect` | `filename` | 只读校验文件，返回关节顺序、时长和最多 181 个预览点 |
| `start_difference` | `filename` | 只读比较起点，`joint_delta_rad` 是实测角减去首帧目标角，单位 rad |
| `play` | `filename` | **实际驱动双臂回放**，返回 `action_id`，不需要头显或握把确认 |
| `action_status` | `action_id` | 查看最近一次回放的阶段、状态及结果 |

录到首帧后松开任一握把会结束当前段，仍需执行 `record_stop` 或 `stop` 保存。

### 分辨输入、求解和发令超时

- `input_timeout` 表示上次有效输入距今超过 300 毫秒，与 G1 共用输入时效。
  从 ADU 上的 PICO 驱动收包时算起。`input.age_ms` 是上一帧的年龄，
  `gap_ms` 是连续两帧在 PICO 驱动的接收时间差，`delivery_ms` 是从 PICO 驱动接收到
  控制卡接纳的耗时。恢复后可在 `input.last_timeout` 查看上一次间断前后的序号和耗时。
  若显示 `release_controls_after_input_loss`，先松开 X、A 和双握把。等到
  `waiting_baseline_confirmation` 再重新确认，旧的跟随或录制不会自动恢复。
- 头显与 ADU 的时钟起点不同。`input.sample_gap_ms` 记录相邻两帧在头显上的采样间隔，
  `delay_change_ms` 记录 ADU 收包间隔减去采样间隔的差值。正值表示这两帧间的传输
  或接收处理耗时增加，无法据此测得绝对单向延迟。`peak_delay_increase_ms` 和
  `skipped_sequences` 分别记录本次连接及跟踪空间内的最大增量和累计跳号数。
  PICO 驱动会合并待发帧，跳号也可能发生在设备端。
- `input.source_hz` 按序号增量和头显时间差估算源帧率。`input.accepted_hz` 用实际接纳的
  帧间隔数和 ADU 收包时间差计算。两者最多统计最近 32 个间隔，换会话或断流后重新统计。
  如果两项都接近 10 Hz 且序号连续，先检查[头显端采样耗时](../../pico/4ultra/ext_vr/openxr_capture_native/README.md#排查头显采样频率)。
- 实时目标与 G1 一样，从 ADU 上的 PICO 驱动收包时起算，满 300 毫秒失效。
  求解完成和重复发令都不延长有效期。逆运动学在独立进程求解，发令线程不等待它。
  `motion.target.max_age_ms` 和 `max_wait_ms` 均为 300。握紧后超过 300 毫秒仍无首个解，
  或正在使用的解到期仍没有新解，即使卡片还在收包也会停发并报告 `solved_input_expired`。
- 两帧输入之间，每个发令周期从上次成功下发的关节角继续向同一有效目标靠近，避免
  低频输入时每帧只动一步。沿用 [G1 的实时平滑方式](../../unitree/g1/arm_stream.py)，
  指数平滑时间常数为 120 毫秒，计算时的时间步长最多取 50 毫秒。A3 每关节仍限速
  0.45 rad/s，单次最多移动 0.0045 rad，短周期按实际间隔缩小步长。
- 50 毫秒还用于识别收包抖动。收包间隔超过 50 毫秒时，如果头显序号连续、采样间隔在
  50 至 300 毫秒之间且与前两个间隔之一相差不超过 10 毫秒，仍可正常跟随。
  例如每 97 毫秒采样、稳定耗时 60 毫秒交付到控制卡，可持续使用有效目标。
  对比近期最多四个未积压样本中最快的传输耗时，若传输耗时增量和相对上一帧的本机交付
  耗时增量合计超过 50 毫秒，或传输耗时增量与本机交付耗时合计超过 300 毫秒，
  跳过该帧的接通和位移。松手、结束和跟踪丢失仍立即处理。
- 遇到不连续的慢采样或积压时，`waiting_fresh_target` 表示尚未开始发令，
  `holding_last_command` 表示暂时保持上次下发的姿态。保持双握且输入、目标及本体状态
  仍有效时，后续正常帧可继续跟随，无需松手重握。
- [AimDK v3.3 第 7.1.5 节](https://open.agibot.com/docs/aimdk/a3-ultra/v3_3/dev_guide/07-01-motion_control)
  推荐 100 Hz 发令，提示相邻指令间隔不要超过 30 毫秒。实时跟随仍每 10 毫秒调度一次。
  遇到 30 至 300 毫秒的单次发令间隔，若输入、有效解、关节反馈和互锁均正常，
  先发上一姿态，尚在求解的旧目标也不能推进位移。保持双握时，只有这次保持之后 ADU 新收到的有效输入
  才能继续推进。每次仍只走一个周期的限速步长，不追赶卡顿期间的位移。
  这是本地调度抖动的处理方式，不能据此推断本体允许 300 毫秒的发令间隔。查看
  `motion.last_deadline_miss` 中的 `command_gap_ms`、`output_start_lag_ms` 和
  `last_dds_publish_ms`，分别核对指令间隔、线程启动延迟和实际发布耗时。
- 实时发令间隔超过 300 毫秒会停止下发。输入、有效解、关节反馈、急停和运控状态
  各自检查，任何一项先失效都会停发。DDS 里单条消息的寿命仍为 30 毫秒，避免积压。
  `play` 按已录制的时间轴执行，实际发令间隔达到 30 毫秒仍会中止复现。

### 排查反复断开或无法确认

先看 `info` 的 `reason`、`motion` 和 `input`，区分下面几种情况。

| 现象 | 核对项 |
| --- | --- |
| 启动报端口占用或持续 `waiting_input` | 核对是否重复启动 A3 驱动、PICO 设备卡是否有新帧、两张卡的话题和主机时钟标识是否一致。启动前排队的帧不能用于确认。 |
| `arm_command_channel_not_exclusive` | 查看 `motion.arm_command_publishers`，检查重复驱动或其他运控服务。卡片仅按上面的交接流程管理 `humanoid_policy`，其他发布者需现场核实。 |
| `emergency_stop_active` 或 `estop_feedback_stale` | 核对本体急停状态和反馈流。恢复后松开 X、A 和双握把再确认。异常期间的按键时间不计入确认。 |
| `command_deadline_missed` | 若 `last_dds_publish_ms` 很短，结合 `output_start_lag_ms`、`output_waiting_lock_ms` 和 `output_feedback_pending_ms` 区分调度、锁等待和反馈读取。 |
| `ik_worker_failed` | 本轮目标作废，后台尝试重建求解进程，不重试旧目标。若仍报 `ik_worker_unavailable`，检查进程日志并停止当前会话。 |
| `status_publish_failed` | 状态发布失败会停止控制。检查 ROS 发布异常，执行 `stop` 清理会话并保存剩余录制。 |

离线检查覆盖输入时序、互锁、双臂求解、运动限幅、停止下发和录制复现。
现场仍需实测头显采样率、ADU 负载下的发令间隔、左右方向、机械间隙和松手后的本体反应。

### 录制与复现双臂轨迹

1. 启动项目并用 X+A 确认基准。执行 `record_start` 后双握示范。卡片按下发顺序
   记录两侧 14 个关节目标，从首帧计时，每段最多 30 秒。30 至 300 毫秒的间隔仅在前后
   14 个目标角度完全相同时允许保存和读取。复现时按 100 Hz 保持该姿态直到下一帧。
2. 执行 `record_stop`，确认 `complete=true` 后执行 `stop` 结束遥操。保存失败可重试
   `record_stop`。如果新启动的项目仅在等基准确认，可直接选择已有文件回放。
3. 从 `recordings` 复制文件名。用 `inspect` 查看 `preview`，每点包含时间 `t`（秒）
   和 `target_q`（rad）。A3 未记录逐帧实测角，`feedback_q` 为 `null`。
   用 `start_difference` 查看 `current_q` 和 `target_q`。`ready` 仅表示各关节起点
   偏差都不超过 0.05 rad。两项查看操作均不发令，也无需提供预检 ID。
4. 确认运动范围内无人、无障碍后，在 `play` 填入同一 `filename` 并执行。
   通过起点等检查后，卡片以不超过 0.1 rad/s 的速度接入首帧，按录制时间轴下发，
   调度延迟时不快进补发。录制和复现的单关节偏移上限都是 0.4 rad，复现也会核对
   相对于当前实测起点的偏移。旧客户端显式传入 `execute=false` 时不会启动回放。
5. 将返回的 `action_id` 填入 `action_status`，查看 `moving_to_start`、`replaying`
   和 `settling` 阶段，以及最终状态 `completed`、`cancelled` 或 `error`。用 `stop`
   可中断回放。仅保留最近一次动作，旧 ID 返回 `unknown_action_id`。

轨迹默认保存在 `/opt/phanthy-motus/data/agibot-a3/recordings`。文件包含 URDF
摘要和关节顺序，只能由匹配的 A3 模型复现。轨迹范围仅包含双臂关节，夹爪、头部、腰部
和底盘没有录制数据。实时遥操与复现共用急停、反馈时效、关节限位和控制权检查。
状态流中的 `motion.recording` 和 `motion.replay` 用于查看采样与复现进度。
`play` 返回 `action_id`，Agent Core 会等待复现结束、主动取消或故障中止的完成通知。
`info.last_action` 可查询最近一次复现的状态和结果。

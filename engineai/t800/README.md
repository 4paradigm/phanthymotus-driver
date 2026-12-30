# EngineAI T800 Development Edition Driver

T800 的完整 Phanthy Motus MCP driver。机器人侧使用 ROS2 Humble、CycloneDDS、
Domain 69；Agent Core 数据流使用 Domain 42。驱动兼容两种部署方式：

1. 众擎自带 ROS2/Native SDK runtime 已运行，driver 只连接公开 ROS2 接口。
2. driver 通过 `native_sdk` 工具管理 Native SDK 子进程或 `robotics.service`。

协议基线：

- `engineai_ros2_workspace` community commit `ebd638e31709a038d3208517693d33174dbacb46`
- `engineai_robotics_native_sdk` commit `83204a459e0e786f855235a8507197496a79acc7`

## 工具

| 工具 | 类型 | 能力 |
|---|---|---|
| `joints` | sensor | 25 个关节的位置、速度、力矩及骨架数据流 |
| `imu` | sensor | 四元数、RPY、角速度、线加速度 |
| `battery` | sensor | 电源使能、电量、电压、电流、错误码 |
| `motor_health` | sensor | 电机/MOS 温度、电压、电流、掉线、使能及错误码 |
| `motor_state` | sensor | Native SDK 原始电机位置、速度和力矩 |
| `motor_command` | sensor | Native SDK 原始电机控制命令 |
| `joint_command_feedback` | sensor | Native SDK 最近关节控制命令反馈 |
| `gamepad` | sensor | 遥控器连接、按键和摇杆状态 |
| `motion_state` | sensor | 当前 Native SDK motion state 和允许转换 |
| `motion_events` | actuator | 按需查询当前动作、运动/停止状态、两位小数速度及语义姿态；仅提供 `status`，不持续发布数据流，固件 idle/passive 会解析为 stand/sit/lie 或 unknown |
| `driver_health` | actuator | 每次执行返回一次机器人、麦克风与 Odin2 点云/双目/深度数据流的最新健康 JSON，不持续发布 |
| `robot_snapshot` | sensor | 运动、关节、IMU、电源和电机健康聚合快照 |
| `fault_summary` | sensor | 电机掉线/禁用/错误/过温及电源错误摘要 |
| `stability` | sensor | 基于 IMU 的倾斜和跌倒风险估计 |
| `joint_groups` | sensor | 腿、躯干、双臂、头部和全身关节名称/索引映射 |
| `capabilities` | sensor | Driver 能力发现、原生状态和已知限制 |
| `ros_graph` | sensor | 实时发现固件节点、topic、service 和尚未映射的新接口 |
| `model` | resource | 官方 `serial_t800.urdf` |
| `loco` | actuator | 100 Hz 速度控制；定时/持续、相对位移、转角和圆弧开环动作 |
| `odometer` | sensor | Odin2 位置、航向、速度、累计/单次里程，以及运动轨迹和朝向鸟瞰画面 |
| `safe_motion_mode` | actuator | 仅提供 stand/sit/lie 三种安全姿态；非站立姿态互切时自动经过 stand，返回完整语义转换路径 |
| `gait` | actuator | 基于 Native SDK motion state 的步态选择；自动适配 `rl_basic`/`walk` 版本差异 |
| `dance` | actuator | 舞蹈列表、播放、停止和状态；官方基线为 `dance.mnn` + `dance.npz` |
| `waist` | actuator | J12 实测腰角、绝对偏航、回正、停止及 ACP 到位反馈，默认只读 |
| `joint_plan` | actuator | 索引/名称关节轨迹、头部/单臂姿态、当前位置保持、取消、复位和预置动作 |
| `motion_recorder` | actuator | 按指定采样率录制关节轨迹，手动/定时停止均自动落盘，并支持管理与回放 |
| `teleop_control` | actuator | 接收 PICO 双手输入，预览双臂姿态或在满足条件时控制 J13–J22 |
| `head` | actuator | 头部语义控制：点头、摇头、预设视线与 rotate_to 绝对角度 |
| `head_servo` | actuator | `motus.control/1` 头部连续角速度伺服：接收 `navi` 头部端口（`head_cmd`）的 `twist` 速度流驱动 J23/J24 跟踪目标（需 `lower_body_balance`，默认 `dry_run=true`；明确的运动指令会先暂停它） |
| `joint_plan_state` | sensor | 规划 request id、状态和进度 |
| `gesture` | actuator | 官方完整挥手/握手多步序列及任意自定义关节动作队列 |
| `joint_override` | actuator | 指定关节 100 Hz 覆盖控制 |
| `joint_bridge` | actuator | 全 25 关节最高 500 Hz 底层控制 |
| `led` | actuator | 众擎协议定义的 11 种灯效 |
| `tts` | actuator | 众擎 TTS 消息；topic 可配置 |
| `mic` | sensor | 内置麦克风 PCM-16 16kHz 采集，缓冲 1024 字节发布（满足 perception ASR 协议） |
| `ext_mic` | sensor | 按实例选择 T800 上的 USB 麦克风，经 PulseAudio 输出 16 kHz 单声道音频，可连接 ASR |
| `speaker` | actuator | 订阅画布连接的 `audio/pcm-16k` 流，经官方 ALSA `aplay` 接口播放到机器人喇叭；音量经官方 `pactl` 接口控制 |
| `pointcloud` | sensor | Odin2 原始/SLAM 点云转发（`sensor/pointcloud` 二进制渲染流） |
| `camera` | sensor | Odin2 双目 JPEG 图像转发（左/右目 `image/jpeg` 流） |
| `depth` | sensor | Odin2 官方标定深度图转 640×480 毫米 16UC1、zlib 压缩（`image/depth-zlib`） |
| `motor_power` | actuator | 电机 enable/disable 服务 |
| `native_node_control` | actuator | Native SDK 已注册 LogicNode 的动态 start/stop |
| `virtual_gamepad` | actuator | Native SDK LCM 虚拟手柄：12 按键、6 模拟量和 7 种官方组合键 |
| `safety` | actuator | 零速度、覆盖释放、关节阻尼及 passive/idle/stand 组合动作 |
| `native_sdk` | actuator | Native SDK status/start/stop/restart |

所有动作差异通过 `x-action-params` 声明。`loco` 始终要求机器人处于
`rl_basic`、旧固件的 `walk` 或 `lower_body_balance`，运行中一旦离开这些
状态会立即归零停流。
`force=true` 仅保留给 joint override 和 joint bridge 的专家级接口。

`loco.move_displacement`、`turn_angle` 和 `arc` 由速度乘时间换算。T800
基础运动协议没有供控制闭环使用的定位反馈，因此它们仍是开环动作并返回
`open_loop: true`。若 Odin2 固件提供配置中的 odometry topic，
`motion_command_trace` 会把它用于状态显示，但不会据此闭环控制动作。

`odometer` 同时发布 `data/json` 状态面板和 `sensor/mapping` 鸟瞰画面。画面以
当前单次行程起点为原点，显示运动轨迹、当前位置和朝向箭头；`reset_trip` 会
清零单次里程并清空画面轨迹，但不会修改 Odin2 原始坐标或累计总里程。
有限时长动作的用户有效 `duration` 最多 10 秒；Driver 会先额外发送 1 秒
预备命令，再完整执行用户填写的时长，因此固件起步准备不再消耗有效行动
时间。预备+行动总时长超过 3 秒的有限动作返回唯一 `action_id`，并在自然
结束、异常或取消时发送 ACP completion；短动作保持同步语义，不建立无意义
pending。
`stop_move` 是 `on_interrupt_motion` hook，可绕过 barrier 立即归零。
`duration=-1` 仍持续发送到手动停止且不建立无限期 ACP pending。
默认护栏为 `vx=±2.0m/s`、`vy=±1.0m/s`、`vyaw=±2.0rad/s`。所有速度、
角速度、复合动作速度和 duration 都必须是有限值并落在配置安全
范围内；越界输入返回 `INVALID_ARGUMENT` / `SAFETY_LIMIT` 并立即归零旧速度流，
不会静默截断后继续执行。零速 release 发布失败时，原 action 以 `error` 完成，
`status.release_failed=true` 并保持设备运动门禁；再次调用 `stop_move` 发布成功后
才解除。
卡片 UI 对未填写的 move 可选字段可能发送 `null`；Driver 将其等同于省略，
使用 `vy=0`、`vyaw=0`、`duration=1s` 默认值，布尔值和字符串仍严格拒绝。

`gesture.play` 与旧的 `joint_plan.preset` 不同：前者执行官方示例里的完整多步
动作（挥手包含准备、举手、5 次摆动和复位；握手包含伸手、收手和复位），
后者保留为兼容接口，只发送单个目标姿势。`gesture.sequence` 可提交任意多步
关节动作队列。`stop_gesture` 注册为 `on_interrupt_motion` hook，因此即使
`play` / `sequence` 正在等待 ACP completion，Agent Core 也会绕过 actuator
barrier 立即下发停止请求，并由 Driver 以 `cancelled` 完成原 action id。
Bundle 将 Speaker、Locomotion、Gesture、Motion Recorder 与 Head 注册到同一个
设备级 interrupt group；任一 speak/motion interrupt action 都会同时请求停止这些
输出，避免 Agent Core 清除
全局 pending 时遗漏同一 T800 MCP 内的兄弟动作。若旧线程仍在完成最终释放，
Bundle 会暂时拒绝新的运动输出 action；stop/status/safety 路径保持可用，待
Speaker startup、Locomotion、Gesture、Recorder 与 Head 均静止后自动解除。
Gesture/Head 的 planner cancel 无论发布
成功还是重试，都会保留 request-id 门禁直到 planner 反馈 `IDLE`；发布失败
可再次调用 `stop_gesture` 重试。interrupt/stop 路径不会因
`reset_after=true` 启动一个未纳入 ACP 的新复位动作。

**腰部偏航（waist）**

用于原地转向侧面观众，完成讲解后显式回正。依赖 `state` 和 `joint_plan`。
T800DeviceBundle 启动时用 `dependencies_ready(active_plugins)` 检查两者是否已启动。
若有依赖启动失败，跳过腰卡并在健康检查中记录原因。

腰卡通过 JointPlanPlugin 的卡间接口控制 J12。先用 `waist_blocker()` 查询，
以 `acquire_waist()` 取得独占权。每次占用只允许 `plan_waist(target_rad, duration_s)`
发布一个弧度目标，`cancel_waist(request_id)` 仅接受本次发布的请求号。
运控会忽略重复请求号。腰卡先核对原规划号和独占权，再用下一个递增编号发布
`REQUEST_CANCEL`。原动作的 `request_id` 和 `action_id` 用于关联 ACP，
`cancel_request_id` 记录取消报文编号。观察到更新规划时拒绝发送取消。
通过 `waist_progress()` 核对规划状态，发布失败或确认停稳后调用 `release_head("waist")`
交还共享规划器。这些接口仅供 Driver 内部调用。

规划反馈没有运控重启标识。请求号回退时，腰卡在 `blocked` 中提示
`planner id regressed`。若最高编号的请求以 `EXITING` 或 `STATUS_DISABLED`
结束，优先显示该请求号和异常状态，等待规划器重新报告空闲。
只有最高编号已确认空闲或收到上述异常终态，才允许用较低编号重新确认准入。
要求同一编号连续反馈有效 IDLE 至少 0.3 秒，相邻间隔和末帧年龄均
不超过 0.2 秒。若较低编号中出现 EXECUTING，更早编号的 IDLE 无法恢复准入。
恢复后仍需通过全部运动检查，下一笔使用递增的新编号。回退帧不能完成在途动作
或解除停止未确认时的互斥。若原规划没有终态证据，须现场核实停稳和控制权。

默认 `plugins.waist.motion_enabled: false`，可查角度。运动启用前先在现场只读核实
站立中位是否对应 J12 的 0 rad，核对正方向、限位、控制权和中止手段，记录机型、镜像与观测值。
确认后由现场操作者在 Driver 配置中启用运动并重启，画布参数无法开启此开关。
重启后需启动会话，动作仍需逐次确认。合并前须补充真机测试记录。

| action | 输入与结果 |
|---|---|
| `start` | 启动画布时可调用。仅在配置允许时置 `armed=true`，本身不发运动指令 |
| `status` / `info` | 空闲时有有效实测则为 ready，插件关闭或实测缺失、过期返回 unavailable。无有效实测时 `angle_deg=null`。运动限制见 `blocked`，另见 `age_s`、`armed`、`motion` 和 `last_result` |
| `set_angle` | `angle_deg` 以直立零位为基准，正向沿 J12 正轴。目标 ±30° 以内，需布尔值 `confirm=true` |
| `center` | 需 `confirm=true`，仅将 J12 转到 0°。传入 `angle_deg` 会拒绝请求。超出常规范围时按下述条件限制回正 |
| `stop` | 解除使能并请求取消本卡规划，无自动回正。stopping 表示仍在等待停稳，发布失败可重试 |

常规动作允许 1° 到位误差。实测绝对角度超过 31° 且不超过 60° 时，
仅允许显式 `center`，`set_angle` 即使目标为零也会拒绝。仍须满足全部启动条件。
回正过程中若反向偏离已确认进展超过 1°、越过零位超过 1° 或离开 60° 范围，
会请求取消。超过 60° 时保留读角，须由现场人员核实姿态和控制权再处理。

两个动作均可给 `duration_s`（0.5–10 秒，默认 1.5）。按当前角度到目标的全程将
平均速度限制在 10°/s 以内，实际规划时长随受理结果返回。峰值取决于原生规划器。
启动要求 `lower_body_balance`、腿部各关节速度绝对值 ≤0.2 rad/s、腰部静止，
执行中检查姿态（倾角 ≤8°）、电源、电机和反馈时效。先结束遥操、步行、回放和其他规划，
腰卡通过初检并取得规划器后才暂停头部跟随，发布前复查控制权、停止请求及反馈。
若复查被拒、并发中止或发布失败，已暂停的跟随保持暂停。若本次调用暂停了跟随后
返回错误，`paused_streams` 会列出本次暂停的流。用 `head_servo.info`
查看状态，确认现场允许后显式 `resume`，实机输出仍需 `confirm=true`。
现场还须排除独立于本 Driver 的控制源。
目标误差超过 1° 时，实测距离每缩短初始行程的 1%（最多 0.1°）重置进展计时。
连续 1.5 秒无此进展则请求取消并报错。停止、中断或执行故障后需重新 `start`。

`StatePlugin` 按接收顺序更新 `joints`、`robot_snapshot` 和 `hold_current` 所用位置。
腰卡通过 `joint_sample()` 读取来源时间递增的样本，`age_s` 从该帧首次到达时计算。
持续零戳时使用本地接收时间。首次收到正戳后，重复、回退或归零会使腰卡
`status` 和 `info` 显示 `stamp_stalled=true`，拒绝新动作。此类帧无法推进停稳计时。
执行中有效样本超过 0.2 秒未更新会请求取消，未确认停稳时仍保持互斥。
来源时间超过上次有效值后自动恢复采样。若时钟重置，需现场确认停稳和控制权，
核查来源时钟。仅凭连续收到较小的时间戳无法排除旧数据重放。

受理返回 `action_id` 和 `request_id`。仅此回复携带公共运行时的动作标记。
HTTP 和 SSE 写入成功调用 `response_sent(action_id)`，失败调用 `response_failed(action_id)`。
为限制调用方可能未知的运动，MCP 回复写入失败或从规划开始 2 秒仍未确认写入时，
请求取消本卡规划。写入成功只说明本地发送完成。收到同号 IDLE 及执行或充分进度证据后，
需连续 0.3 秒获得新鲜腰角（年龄 ≤0.2 秒、误差 ≤1°、速度绝对值 ≤0.03 rad/s）
才通过 ACP 报 completed。停稳期间实测角度极差超过约 0.52° 或相邻有效帧间隔超过
0.2 秒会重新计时。持续低于 5 Hz
时无法确认停稳，请检查有效帧频率、抖动和时间戳。规划时长结束后再过 3 秒仍
无法确认到位会请求取消。停止超时前收到同号 IDLE 并停稳，也可能是原动作自然结束。
取消后若规划进度无效、达到完成阈值或实测已在目标容差内，回报
`error`（`cancellation unconfirmed`），保留先前故障。`settled=true` 只表示已确认停稳。
仅凭取消已发布或返回 `stopping` 不能判定动作已中断，`stop` 不可用作急停。
EXITING 和 STATUS_DISABLED 按异常处理。原请求在执行前被拒绝，仍需实测停稳
才能交还规划器。若已观察到执行，或被拒的是取消请求或其他规划，异常本身
不能证明原动作已停止。停止 3 秒仍未确认时上报一次 error，继续阻止冲突动作。
取消后可按原规划号或取消号核对 IDLE。若取消号出现 EXECUTING，按其他规划抢占处理。
执行前取消若只收到零进度 IDLE，需取消发布成功后连续收到两帧同号零进度 IDLE，
其中至少一帧在超时后，再确认实测停稳才能解除占用。已发布的取消不会因重复 `stop` 重发。
反馈丢失时按现场预案中止并核实实际状态。ACP 等待上限 30 秒。
动作结果和回调发送情况见 `last_result`。回执中的 `error` 保留最初故障，
`cancel_error` 记录上报时最近一次取消发送的错误。停止期间可查 `status`，
重试 `stop` 成功发出取消后，实时 `cancel_error` 清空，仍需等待停稳。

`status` 和 `info` 的 `planner_owner` 显示共享规划器当前持有者，空闲时为 null。
`stopping` 期间，`stop_timed_out` 表示是否已上报停止超时，`waiting_for` 显示最近
一次检查中尚未满足的条件。先看 `planner`（规划终态），再看 `joint_feedback`（有效腰角）、
`stillness`（连续停稳）和 `mcp_reply`（受理回复）。`feedback_error` 表示读取异常，
会重新累计停稳时间。可结合 `joints`、`joint_plan_state` 核查。

取消和异常终态各动作只写一条 `[waist]` 日志，含动作号、请求号、角度、停稳情况及原因。
若 `settled=False`，仍由腰卡持有规划器。恢复有效反馈并确认规划终态和停稳后自动交还，
不会重发动作或重复回调。此时 `last_result` 保留原上报结果，当前占用以 `planner_owner` 为准。

Driver 退出时，腰卡从首次请求停止起保留 3 秒确认窗口。插件清理只等待剩余窗口，
再给本地 Core 回执预留 1 秒，合计最多等待观察线程 4 秒，给其他插件和 ROS 留出退出时间。
常规 ACP HTTP 超时仍为 5 秒。若退出等待耗尽，日志记录动作号及回执未确认，
进程可能在收到 HTTP 响应前结束。已发送的终态不会重发。停止未确认时保持互斥，
同一进程内重启插件只恢复观察。进程重新启动前须在现场核实实际停稳及控制权。

本卡只发单次规划。以下是初始工程取值和软件预算，T800 的实机数据待补。

| 参数 | 取值依据和现场核验项 |
|---|---|
| 目标 ±30°，回正行程 ≤60° | 展厅侧转暂取对称小范围，低于 `control.py` 中 J12 较窄一侧的 1.2392 rad。回正行程上限取两端目标间距。现场须单独核实站立下的可用范围、方向和足位。 |
| 平均 10°/s，时长 0.5–10 秒 | 给 30° 侧转至少 3 秒，60° 至少 6 秒。输入时长沿用 G1 腰卡范围，原生规划器的峰速待测。 |
| 反馈 0.2 秒，倾角 8°，腿速 `START_LEG_SPEED_RAD_S` 为 0.2 rad/s | 按平均速度上限，0.2 秒对应约 2° 行程。倾角参考 G1 启动保护，执行中也检查。腿速按 0.2 秒内约 0.04 rad 的变化量初筛明显运动。核实帧间隔、姿态及站立抖动。 |
| 到位 1°，停稳 0.3 秒，速度 0.03 rad/s | 参考 [G1](../../unitree/g1/waist.py) 和 [Q1](../../primebot/q1/waist.py) 的观察时长。暂取 1° 误差，停稳窗口内允许的角度变化约为其一半（0.03 × 0.3 rad）。现场核实残差、保持和静态噪声。 |
| 1.5 秒无进展，步长取行程 1% 与 0.1° 的较小值 | 离线 10 秒五次平滑曲线在前 1.5 秒走过约 2.66%，1% 允许慢启动。步长上限取到位误差的十分之一。需实测原生起步、慢转和停滞。 |
| 回包 2 秒，到位宽限与停止确认各 3 秒 | 本地写入预算单独限制未确认动作。到位和停止分别预留 10 个停稳窗口。最长规划 10 秒加两段宽限及 ACP HTTP 的 5 秒超时共 21 秒，低于 30 秒等待预算。现场记录取消到停稳及交还延迟。 |

`head_servo` 接收 `motus.control/1` `twist`（`control/head_velocity`，6-DOF）头部角速度流。
`start` 默认订阅 `/actucore/navi/head_cmd`，即 ActuCore `navi` 的 port 2（头部端口，
不是底盘的 `/actucore/navi/cmd`）。该端口和 `control/head_velocity` 格式由
`phanthymotus` PR #476 引入；#476 合并之前，画布上没有能连接这张卡的输出端。
描述符将 `vx/vy/vz/wx` 固定为 `[0, 0]`，仅开放 `wy`（俯仰，下正上负，默认
`±0.6 rad/s`）与 `wz`（偏航，左正右负，默认 `±1.0 rad/s`）。卡片在 bundle
启动时保持惰性，仅在 MCP `start` 后订阅 Domain 42 速度话题，并经
`common.control.ControlSink` 严格校验（强制 `obs_stamp_ms` 且年龄 < 600 ms、
`ttl_ms` ≤ 500 ms；命令或观测时间戳超前主机超过 50 ms 时拒绝，
剩余租约必须 > 0）后积分转换为 Domain 69 的
`/motion/joint_override_command`（`J23_HEAD_PITCH`、`J24_HEAD_YAW`）。状态切换
（`watchdog_hold`、`resumed_from_watchdog`、`paused`、`resumed_from_pause`）
会同步上报至 `MotionEventsPlugin` 活动流，不额外暴露卡片 `topic_out` 也不逐帧刷屏。默认开启
`dry_run=true` 供首次上机空跑验流；启用、启动或恢复真机输出（`dry_run=false`）
必须显式传入 `confirm=true`，且要求机器人处于 `lower_body_balance` 且
`/motion/motion_state`、`/hardware/joint_state`、`/hardware/power_info` 与
`fault_summary` 均新鲜健康（任一路缺失/过期均 fail-closed 阻断且不推进速度斜坡）。

与其它卡的关系和 R1 `loco_servo` 一致：**明确指令优先于正在运行的速度流。**
除 `speaker` 外，任何运动输出卡（`head`、`dance`、`gesture`、`joint_plan`、`loco` 等）
的非停止类 action 执行前，bundle 会先暂停 `head_servo` 并发送 `weight=0.0` 释放
头部覆盖，再执行该指令；`head_servo` 不会拒绝明确指令，需要时用 `resume` 恢复跟随。
若释放包发送失败，`head_servo` 的 `motion_active()` 为真，bundle 的通用运动门禁会
拒绝这条明确指令，直到释放重试成功（fail-closed，不让两路同时写头部关节）。
反方向上，`start`/`resume` 时若 `head`、`dance`、`gesture`、`motion_recorder`、
`joint_override`、`joint_bridge` 正在运动，或 `joint_plan` 的头部有占用者，
`head_servo` 会拒绝启动或恢复。在 `pause`/`stop`/`halt`/安全阻断或切回 `dry_run`
时自动释放头部覆盖。

视觉输入的 `expected_hz`（默认 15 Hz）与关节执行的 `control_rate_hz`（默认
100 Hz，配置范围 `[50, 200]`）独立。输入帧的新鲜度、仲裁、步进钳位
（`limits.max_delta_per_step = angular_acceleration / expected_hz`）与硬限位
统一由共享 `ControlSink` 按公开描述符执行并维护基线/rebase；执行循环仅在有效
租约内按真实周期将已准入速度积分转换为连续关节目标，并裁剪软限位/位置前瞻、
每周期复核状态与头部仲裁。限位后的速度与有效位置增量保持一致，不再朝限位外施加速度参考。
调度落后时最多积分两个执行周期，不补跑积压周期，也不通过重复发送来延长输入租约。
运行中收紧速度、角度或前瞻限制会撤销旧租约并真实保持，需新输入重新准入。
新角度范围若排除了当前实际角度或已有目标则拒绝配置；执行期间实际角度已在软限位外
时释放覆盖并报错，不能用一次位置跳变将头部拉回边界。

显式零速度、命令 TTL/观测寿命到期以及 watchdog 会实际发送零速度保持，保持目标
在进入保持时锚定到当前角度；继续运行时仅重复健康的静止保持，不沿用过期速度。
这些停止可能不经过常规加速度斜坡。暂停/停止/安全异常则释放覆盖，释放后的姿态由
固件控制，不能将其等同于保持。`info.desired_command` 表示已准入的期望，
`last_command` 与 `last_published` 仅在成功调用硬件发布接口后更新，后者包含
位置、速度与覆盖权重；发布成功不代表电机已到位，实际角度仍以 `actual_deg` 为准。
`info` 同时显示执行频率、线程状态和剩余租约。原版 `navi.rotate_to` 发送
固定 `source` 的速度流。若单独重启 navi 后序号回到 1，低于或等于已接收序号的命令会被丢弃。
此时停止并重新启动头部跟随链即可开启新的控制会话。水杯的识别与选择由上游负责。
`joint_override` / `joint_bridge` 的活动流继续采用保守互斥；本卡不保证与这两类
活动流并行，即使其当前载荷只指定手臂关节。

`virtual_gamepad` 使用 Native SDK 官方通道
`virtual_gamepad/gamepad_keys`，默认连接 `udpm://239.255.76.67:7667?ttl=1`。
除了原始按键/摇杆外，提供 idle、passive、stand、walk、dance、get_up、
lie_down 组合键。LCM 输入会覆盖实体手柄输入，发送完成后 Driver 自动发布
全零包释放控制权。

`gait` 不会写入自定义 `gait.json`。官方 T800 Native SDK 的行走
策略配置位于 `assets/config/t800/.../*.yaml`，且不提供 `step_height`、
`stride_length` 等通用运行时调参契约。因此卡片只通过官方
`/motion/set_motion_state` 接口切换“拟人步态”/“下肢平衡”，并以
`/motion/motion_state` 返回的可转换状态为准。`rl_terrain` 不属于当前 T800
状态机，因此不会作为可选项暴露；terrain 接口示例不能视为 T800 固件能力。
对外 API 使用稳定 key `basic`/`balanced`；JSON Schema 通过 `oneOf.title`
把它们在卡片下拉框中显示为“拟人步态”/“下肢平衡”，因此 UI 友好性不会
改变 MCP 调用契约。旧中文值仍作为未公开兼容别名接受。
卡片不再暴露 `force`/`wait`：内部固定使用 `force=false`、`wait=true`，避免
用户绕过固件可用转换或在状态尚未确认时继续下一个动作。真实切换通过 ACP
完成。Driver 实际以非阻塞 motion-state request 加反馈轮询实现该等待，使
`gait.stop` 能作为 interrupt hook 取消 pending transition；取消时会以后发
request 恢复切换前状态，并保持本地 settling 门禁直到反馈确认已经恢复；
确认必须来自 restore request 发布后的新一代 motion-state feedback，不能复用
请求前仍停留在 origin 的旧快照。恢复请求失败或超时会完成 ACP error 但不会
fail-open，可通过再次 stop 重试；正常 select 自身超时也走同一恢复路径。
`gait` 同样加入设备级 motion interrupt group，且并发 `select` 只允许一个
原子 claim，避免竞争状态切换。

`motion_recorder.record_start` 是幂等的：录制中重复调用只返回当前会话，
不会意外停止。`record_stop` 同样可重复调用；设置 `duration > 0`
时超时会走与手动停止相同的落盘路径。状态中的 `last_recording`
可用于确认最近一次保存文件、停止原因和帧数。`record_start` 的同一个 ACP
action 会覆盖自动 reset 和整个录制周期，只有定时停止或 `record_stop` 完成
落盘后才发 `completed`；`record_stop` 注册为 interrupt hook，因此不会被
仍在 pending 的录制 action barrier 阻塞。设备级安全 interrupt 会先原子停止
采样，再异步落盘和完成 ACP，避免大录制文件写盘延迟后续 Head/Gesture 停止；
落盘采用同目录临时文件加原子替换，完成前拒绝新的 recorder start/play，且
shutdown phase-2 会完整等待所有 save worker，避免同名文件竞争或半写文件。
主机持久化录制在 list/play 前会校验 JSON 根结构、metadata、帧数量上限、
文件字节数、录制总时长、回放采样数、最小帧间隔、严格递增且有限的时间戳，
以及完整有限且符合 URDF 限位的 25 关节 position 数组；插值后派生速度也必须
落在 URDF velocity 限位内。旧录制可省略 velocity，若提供则同样校验；
无效文件返回 `INVALID_ARGUMENT`，不会污染当前录制 buffer 或抛出内部异常。

卡片 action 精简为 `record_start`、`record_stop`、`play`、`stop_playback`、
`list`、`delete`、`status`；录制停止即自动保存，play 直接读取命名文件，
因此不再暴露重复的 `save`/`load`，也不再暴露手动 `reset`。
每次 `record_start` 与 `play` 都先自动进入 `lower_body_balance`，发送官方
`REQUEST_RESET` 并等待同一 request id 回到 `IDLE`；该准备阶段和后续动作
复用父 action 的 ACP 生命周期。回放不再把每个 20Hz 录制帧
提交为独立 joint plan，而是先用 0.5 秒五次曲线从当前位置平滑接入，再以
三次 Hermite 插值重采样为 100Hz `JointOverrideCommand` 连续轨迹；停止、
异常和完成路径都会发布 `weight=0` 释放覆盖。录制或回放完成后的
`needs_reset=true` 会在下一次 record_start/play 的自动准备阶段被处理。
`stop_playback` 注册为 `on_interrupt_motion` hook；它不会被 `play` 的 ACP
barrier 阻塞，停止时会立即设置取消事件并发布 joint override release，后台
回放线程退出时再以 `cancelled` 完成对应的 action id。在 `reset` pending 时
调用该 interrupt action 也会向 joint planner 发送 cancel，并保持 settling
直到 planner 反馈 `IDLE`。cancel 后的同步确认最多等待 2 秒，避免 prepare
worker 永久挂起；超时会先发一次 ACP error，同时本地门禁继续 fail-closed，
晚到的同 request-id `IDLE` 还必须具备已执行或完成进度证据，才可自动解除
门禁且不会重复完成 ACP；已观察到的 EXECUTING/终态证据会跨 lease 释放保留，
因此 partial-progress cancel 也能恢复，而 `progress=0` 的初始 IDLE 不会被
误判。cancel 超时
或 joint override release 发布失败均可通过 status 查看并重试 stop，避免
Agent Core 清除全局 pending 后实体动作仍继续运行。同一次设备级 interrupt 也会
取消仍在执行的 Gait、Gesture 与 Head。
MCP registration 与 ACP completion 共用同一套严格验证 transport。容器内
必须显式设置 `AGENT_CORE_URL`；HTTPS 还必须设置 `AGENT_CORE_CA_CERT`，并且
URL hostname 必须出现在 Agent Core 服务端证书的 SAN 中。默认部署约定为
`https://phanthy-motus:15678`、hostname `phanthy-motus` 映射到
`127.0.0.1`、CA `/opt/phanthy-motus/data/certs/cert.pem`。可在部署前通过
`T800_AGENT_CORE_URL`、`T800_AGENT_CORE_CA_CERT`、
`T800_AGENT_CORE_HOSTNAME`、`T800_AGENT_CORE_ADDRESS` 覆盖，四者必须彼此
一致；不再使用 `CERT_NONE`。配置缺失、CA/hostname 验证失败、registration
或 completion POST 失败都会在 `/health` 和卡片 `status.acp` 中显示为
error/degraded，成功重试后恢复 ready。

`pointcloud`、`camera`、`depth` 桥接 T800-Odin2 激光雷达相机（飞书文档
7.2 节）在 Orin 主板上发布的 `odin_ros_driver` topic。点云按
`[uint32 point_step][uint32 total_points][PointCloud2 bytes]` 二进制格式
重发布到 `sensor/pointcloud` 流；双目压缩图原样转发。深度订阅官方
`pcd2depth_ros2_node` 发布的 `/manifold/ODIN2/device0/depth`（`32FC1`、米），
转换为固定 640×480 的毫米 `16UC1`；点云到相机坐标系的标定投影、膨胀、
Sobel 边缘抑制和最近邻上采样均由众擎节点完成。使用 `depth` 前需按众擎
文档 7.2 节启动该深度图节点。
点云默认转发 `cloud/slam`。Odin2 的 `cloud/raw` 虽然数据稳定，但处于
传感器坐标系，设备安装俯角会直接体现在画面中；仅做 z 取反不能消除该倾斜。
`cloud/slam` 是重力对齐的 odom 标准坐标系，适合作为监控页默认源；仍可用
`pointcloud` 工具的 `select_source` action 在 `raw`/`slam` 之间切换。Odin2 topic 带逐设备前缀 `/{topic_prefix}/{model}/device{N}/`，
默认按 `config.yaml:topics.vision_*` 的 `/manifold/ODIN2/device0` 订阅，
上机前请用 `ros_graph` 工具核对实际前缀。

Odin2 主驱动和标定深度节点由 `deploy/engineai-odin2.service` 与
`deploy/engineai-odin2-depth.service` 管理，两个单元都必须安装并设为
`enabled`；depth 节点依赖 `/home/ubuntu/odin-depth-ws/install/setup.bash`
和当前设备标定文件。系统升级后若这两个单元或 depth 工作区被清理，应先按
部署文档恢复它们，再启动 T800 driver。
仓库提供幂等恢复脚本：`sudo bash deploy/install_odin2_services.sh`；脚本会
重建官方 depth 节点、读取当前 Odin2 标定，并安装/启用两个 systemd 单元。

**外接 USB 麦克风（`ext_mic`）**

1. 将 USB 麦克风或无线接收器插在 T800 上，确认宿主机 `pactl list sources` 有对应的 USB 输入源。
   例如 DJI 接收器可显示为 `Wireless Mic Rx`。驱动沿用现有 PulseAudio 挂载和工具，不修改系统默认音源。
2. 在画布添加 `ext_mic`，从该卡的配置中选择设备，连接 `ext_mic → asr`。每个实例只用一个输入，
   多个实例应选择不同设备。测试外接收音时只给该 ASR 接这一条音频线，避免重复收音。
3. 如需自动解除静音，打开这张卡的齿轮，启用「启动时自动解除静音」并保存。
   `auto_unmute` 是实例级布尔值，默认关闭。保存配置不会录音或修改静音状态。
   启用后，仅当所选输入原本静音时，卡片才在启动采集时解除系统静音。
   同时使用这个输入的其他程序也能收到声音。运行中手动静音后，卡片不会反复解除。
4. 启动后在卡片信息中查看 `device_index`、`auto_unmute`、`chunks_published` 和 `age_sec`。驱动收到首帧才报告运行。
   若后插入设备，可刷新工具列表后重开配置。设备断开后检查 `last_error`，重新接好并确认选项后再启动。
   采集中也可以保存设备和开关。若设置有变化，`config`、`info` 和 `status` 返回 `pending_restart: true`。
   当前收音仍使用原设备和原开关，信息中显示的是正在使用的值。停止该实例后再启动，最后保存的设置才生效。
   若要立即结束收音，请停止实例。仅关闭自动解除静音开关不会让正在收音的设备立即静音。
5. 停止、采集异常或驱动正常退出时，卡片会恢复本次解除的静音。原本未静音的输入保持不变。
   如设备被拔出或编号变化，卡片不会对新设备写入。遇到恢复失败或驱动被强制结束，请手动核对系统静音。

`tools/list` 与 `info` 共用 3 秒的 USB 设备列表缓存，包含空列表和扫描错误。
单次列表扫描超时为 0.6 秒。画布的设备选项还依赖 Agent Core 收到驱动注册更新。
热插拔后若选项未更新，可等下一轮注册（正常间隔约 30 秒）后重开配置。
`info` 还会返回 `available_devices` 和该实例的输出话题。
每次 `start` 都重新核对机载设备。未选择设备时只在恰好有一个 USB 输入源时自动选择。
设备列表排除 T800 机内的讯飞 `AIUI-USB-MC` 麦克风阵列及输出监听源。
设备选择字段 `device_index` 保存 PulseAudio 源名。已选择的设备不在列表中时启动报错。
方案迁移到另一台机器人时可能保留原机的源名。首次启动前请重新选择目标机上的麦克风并核对自动解除静音开关。
输出话题为 `/<namespace>/ext_mic/<instance_id>/audio`，实例 ID 中的连字符替换为下划线。
`parec` 请求 16 kHz、单声道、S16_LE，重采样及声道混合由宿主音频服务负责。
每条 `audio_msgs/msg/AudioChunk` 含 1024 字节（32 ms），格式为 `audio/pcm-16k`。

`speaker` 按众擎飞书《ROS2 接口开发文档》第8章实现：播放走官方 ALSA
接口 `aplay`（`-t raw -f S16_LE -r 16000 -c 1`，从 stdin 流式播放），
系统音量走官方 `pactl` 接口（`get-sink-volume`/`set-sink-volume
@DEFAULT_SINK@`，0-100）。画布把音频文件解码与用户 mic 采集统一转为
`audio/pcm-16k` 块流发布到 `topic_in`（与 G1 speaker 契约一致，含
utterance 结束的 8 字节 EOF magic），driver 只负责流式播放。镜像已含
`alsa-utils`；容器经 `-v /dev:/dev` 挂载声卡节点。

开机音与 `unitree/g1` 使用同一份 256,000 字节、16kHz 单声道 PCM 资源，
音频时长严格为 8 秒（SHA256
`e634d402feeead175e7a669a77fa8d6aa5770e162fbd3c867503d4897dc2f166`），
通过 `COPY resource/` 随 driver 镜像打包，不依赖 GitHub/COS 等外部下载。
该文件低于仓库 500KB 的 COS 阈值，`.pcm` 也不在全局规则明确禁止提交的
归档/二进制扩展名列表中；T800 路径复用 G1 已存在的同一 Git blob，不新增
音频对象历史。`speaker.start` 会先按 G1 顺序完整播放 8 秒，再创建 live PCM
订阅，live 音频不再截断开机音；start 的准备过程通过 ACP completion 串行化。
Docker 构建仍按固定 SHA256 校验内容完整性。
`alsa-utils` 提供 `aplay`，`libasound2-plugins` 提供 `/etc/asound.conf`
所需的 PulseAudio PCM backend；构建日志确认二者不在固定的 ros-base 中，
因此对应包体增长是该官方播放路径的必要运行时成本。ARM64 APT 构建事务报告
两个直接包的 `Installed-Size` 分别为 2,420 KiB 与 282 KiB（合计 2,702 KiB，
镜像层还会包含固定基础镜像缺失的共享库依赖）；安装已用
`--no-install-recommends` 且清理 `/var/lib/apt/lists`，没有额外推荐包或缓存可删。

实时性：镜像内置 `/etc/asound.conf` 把 ALSA 默认设备路由到宿主
PulseAudio——这是官方「aplay 播放 + pactl 音量」模型成立的前提
（dmix 直通硬件时 pactl 音量不作用于播放输出，且 dmix 默认 ~341ms
缓冲会造成明显延迟）。`aplay` 带 `--buffer-time=100000 --period-time=20000`
压低读前缓冲；部署侧设置 `PULSE_LATENCY_MSEC=40` 控制 PulseAudio
tsched 延迟上限（见 `deploy/service.yml`）。

## PICO 双臂遥操

T800 主进程通过 CycloneDDS 连接本体。PICO 输入与反馈由单独的 FastDDS 子进程在
Domain 42 处理，仅读取挂载的 `/opt/phanthy-motus/dds-local.xml` 回环配置。
配置缺失或不符合回环要求时，该卡保持 `unavailable` 状态（不影响同 bundle 其余卡片的 `/health`），仅在调用 `start` 或切换 `mode="live"` 时 fail-closed 返回 `teleop_bridge_unavailable`。
固定的 ARM64 基础镜像已提供 `ros-humble-rmw-fastrtps-cpp`，构建时检查两种 RMW 均可用。

`teleop_control` 在双臂求解和下发前共用输入帧的 300 ms 有效期。过期目标会丢弃。
关节反馈超过 200 ms 时立即释放覆盖控制。若反馈在距原采样不足 300 ms 时恢复、
电机和运动状态正常，保留校准。等待反馈恢复后，松开任一侧 Grip，再双握接回。
持续断流、关节数据损坏或电机故障会清除基准，排除异常后需要重新校准。

`status` 中的 `session_state` 和 `reason` 表示当前状态。以下统计在新会话开始时重置。

- `last_ik_timing` 分别记录提交时输入帧年龄、排队、求解和结果读取等待时间，单位为毫秒。
- `received_count`、`rejected_count`、`override_sent_count` 从驱动启动起累计。统计单次测试请取前后差值。
- `ik_timeout_count` 按过期请求计数。`ik_timeout_ms` 是最近一次检测到过期时的输入帧年龄。
  `last_ik_timeout` 记录该帧序号、检测阶段和可用的计时数据。
- `joint_gap_count` 统计进入短暂关节反馈中断处理的次数。

## 运行

机器人必须通过主机内置以太网口访问；官方默认 ROS Domain 为 69。

```bash
# 在仓库根目录构建；build.sh 会把 driver.yaml 声明的 ../../common
# 一并放入临时 Docker context。把 <TAG> 替换为构建输出中的 release tag。
REGISTRY= REGISTRY_USER= REGISTRY_PASSWORD= IMAGE_NAMESPACE= \
  MIRROR=tuna bash build.sh engineai/t800
T800_IMAGE=local/phanthy-motus/drivers/engineai/t800:<TAG>
docker run --rm --network host --privileged \
  --add-host "${T800_AGENT_CORE_HOSTNAME:-phanthy-motus}:${T800_AGENT_CORE_ADDRESS:-127.0.0.1}" \
  -v /dev:/dev \
  -v /opt/phanthy-motus/data:/opt/phanthy-motus/data \
  -v ${T800_NATIVE_SDK_DIR:-/opt/engineai/native_sdk}:/opt/engineai/native_sdk \
  -v ${T800_PULSE_RUNTIME_DIR:-/run/user/1000/pulse}:/run/user/1000/pulse \
  -v ${T800_PULSE_CONFIG_DIR:-/home/ubuntu/.config/pulse}:/root/.config/pulse:ro \
  -e NETWORK_INTERFACE=${T800_NETWORK_INTERFACE:-eth1} \
  -e AGENT_CORE_URL=${T800_AGENT_CORE_URL:-https://phanthy-motus:15678} \
  -e AGENT_CORE_CA_CERT=${T800_AGENT_CORE_CA_CERT:-/opt/phanthy-motus/data/certs/cert.pem} \
  -e PULSE_SERVER=unix:/run/user/1000/pulse/native \
  "${T800_IMAGE}"
```

健康检查：`GET http://localhost:15708/health`；MCP 入口：
`POST http://localhost:15708/mcp`。

## Native SDK 模式

`config.yaml` 中的 `plugins.native_sdk.mode` 支持：

- `external`：默认，只报告外部 runtime 状态，不管理进程。
- `process`：在 `workdir` 中运行配置的 `command`。
- `systemd`：通过 host PID namespace 管理 `robotics.service`。

设置 `autostart: true` 可在 driver 启动时启动 Native SDK；设置
`stop_on_exit: true` 可在 driver 退出时停止由该配置管理的 runtime。

## 实机校准项

飞书私有文档和实际固件可能调整 topic 或状态名。首次上机前需要核对：

- `ros2 topic list -t` 与 `config.yaml:topics`；
- Odin2 实际 topic 前缀（`/{topic_prefix}/{model}/device{N}/`，默认按
  `/manifold/ODIN2/device0` 配置）；
- `/hardware/joint_state` 数组顺序是否仍为 J00..J24；
- TTS 的实际 topic；
- `motion_state.available_transition_motions` 返回的固件状态名；
- `/motion/node_control` 是否由当前 Native SDK 配置启用；
- 开发版的速度、刚度、阻尼和力矩允许范围。

低层控制要求机器人处于对应 Native SDK 状态。测试 joint bridge、覆盖控制、
起身或躺下时，应先悬挂机器人并由现场人员持有急停遥控器。

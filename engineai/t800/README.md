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
| `speaker` | actuator | 订阅画布连接的 `audio/pcm-16k` 流，经原生 PulseAudio `pacat` 接口播放到机器人喇叭；音量经官方 `pactl` 接口控制 |
| `pointcloud` | sensor | Odin2 原始/SLAM 点云转发（`sensor/pointcloud` 二进制渲染流） |
| `camera` | sensor | Odin2 双目 JPEG 图像转发（左/右目 `image/jpeg` 流） |
| `depth` | sensor | Odin2 官方标定深度图转 640×480 毫米 16UC1、zlib 压缩（`image/depth-zlib`） |
| `motor_power` | actuator | 电机 enable/disable 服务 |
| `native_node_control` | actuator | Native SDK 已注册 LogicNode 的动态 start/stop |
| `virtual_gamepad` | actuator | Native SDK LCM 虚拟手柄：12 按键、6 模拟量和 7 种官方组合键 |
| `safety` | actuator | 零速度、覆盖释放、关节阻尼及 passive/idle/stand 组合动作 |
| `controlled_spatial` | actuator | 手动遥控建图（Odin2 里程计点云累积 → `.pcd`）、语义标记、全局重定位（`relocalize`）与里程计闭环导航（`navigate_to_tag`/`navigate_to_pose`/`stop_nav`，无避障） |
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

`speaker` 按众擎飞书《ROS2 接口开发文档》第8章音频契约实现：系统音量走官方
`pactl` 接口（`get-sink-volume`/`set-sink-volume @DEFAULT_SINK@`，0-100）；
流式播放直接走原生 PulseAudio 客户端 `pacat`（`--playback --raw --format=s16le
--rate=16000 --channels=1 --latency-msec=40 --process-time-msec=20
--client-name=t800_speaker`，与 `mic`/`ext_mic` 的 `parec` 同属
`pulseaudio-utils`）。画布把音频文件解码与用户 mic 采集统一转为
`audio/pcm-16k` 块流发布到 `topic_in`（与 G1 speaker 契约一致，含
utterance 结束的 8 字节 EOF magic），driver 负责 2 字节帧对齐、带超时保护
的非阻塞写入与异常自愈重启。镜像仍保留 `alsa-utils` 与 `libasound2-plugins`
及 `/etc/asound.conf` 以兼容宿主机/调试侧 ALSA 命令。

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
因此对应包体增长是该兼容路径的必要运行时成本。ARM64 APT 构建事务报告
两个直接包的 `Installed-Size` 分别为 2,420 KiB 与 282 KiB（合计 2,702 KiB，
镜像层还会包含固定基础镜像缺失的共享库依赖）；安装已用
`--no-install-recommends` 且清理 `/var/lib/apt/lists`，没有额外推荐包或缓存可删。

实时性与稳定性：真机实测 Ubuntu 22.04 上的 `libasound2-plugins 1.2.6` 在
`aplay → type pulse` 桥接层（`pulse_poll_revents ↔ snd_pcm_write_areas`）
会在播报打断后陷入 100% CPU 死循环并阻塞管道写入；切换为直连宿主
PulseAudio 的原生 `pacat` 后彻底绕过该桥接层，同时保持 ~40 ms 低延迟与
`pactl` 音量原生生效（部署侧 `PULSE_LATENCY_MSEC=40` 见 `deploy/service.yml`）。

### 导航不使用 Nav2

T800 driver 的导航是自身的里程计闭环航点跟踪，没有启动或接入 Nav2 planner、
global costmap 和 `NavigateToPose`，因此**没有全局规划，也没有避障**。需要这两项时，
Nav2 的部署、坐标变换和唯一速度控制器要作为单独的集成来做并单独验收。

### controlled_spatial 建图、全局重定位与导航

驱动镜像在编译 ROS 接口前安装重定位依赖。若在镜像外运行重定位或相关测试，
请在 `engineai/t800` 目录执行 `python3 -m pip install -r requirements.txt`。
其中 `scipy==1.14.1` 用于全局匹配的 FFT、水平面距离变换和 cKDTree。
纯 NumPy 近邻搜索会在展厅地图的百万级点云上退化为点数乘积复杂度，因此不作为运行时回退。
固定基础镜像未提供可导入的 SciPy。读取 PCD 和地图预览只用 NumPy，
配准时才导入 SciPy。CPython 3.10 的 ARM64 wheel 约 34 MiB，解压文件约 110 MiB。
本地在同一 linux/arm64 基础镜像（摘要前缀 `82d45949e7c3`）上分别复制
`f96f5700` 和本分支的 requirements.txt 并执行相同的 `pip3 install --no-cache-dir`。
Docker 报告的镜像大小从 1,199,932,992 增至 1,377,587,380 字节，依赖层对照增量约
169.4 MiB。该测量不含后续 ROS 编译和源码复制，未测整镜像传输体积。

用 `start_mapping` 开始人工遥控建图，`tag_place` 记录地点，`stop_mapping` 保存
XYZ 点云和标记。建图和重定位共用 Odin2 的 `cloud/slam` 和 `odometry`。
点云的 `header.frame_id` 与里程计父坐标系一致时直接使用，与子坐标系一致时按
机体位姿转换一次。未知坐标系不参与匹配。旧版建图若对已在 odom 系的点云重复
应用了位姿，保存的墙面可能重影或变形。重定位只读原文件，不能修复这类几何失真。

#### 配合 loco 建图与打点

1. 用新地图名调用 `start_mapping`。检查 `mapping_status` 的 `current_pose` 有效并且
   `frame_count` 增加，停稳后用 `tag_place(name="A")` 打点。开始采集需要两帧连续有效的
   里程计，其中至少一帧在开始建图后到达。点云时间戳须递增，且与里程计相差不超过 150 ms。
   同时启用 `controlled_spatial_map` 时，预览会从本次已接收并变换好的点云中抽样显示。
2. `loco.move_displacement` 按速度和时间开环执行。等待动作完成、确认机器人停稳，
   并等到归零后收到新的里程计，再用 `tag_place(name="B")` 打点。归零指令本身不能证明
   机身已停稳。用 `list_tags` 核对 A、B 坐标与现场距离，指令目标距离不会写入地图。
3. `buffer_full=true` 表示点数已到上限，后续点云不会写入。确认采集范围后调用
   `stop_mapping` 保存本次地图与标记。覆盖同名地图时旧标记也会被替换。
   `cancel_mapping` 丢弃本次点云和标记，保留先前保存的地图与标记。

保存或取消期间，新建图、地图切换、标记操作、重定位及导航等冲突请求会立即返回
忙错误，待前一次操作完成后再发起。停止请求和运动状态检查无需等待 PCD 写盘。

建图时若检测到异常速度、位姿突跳、里程计时间倒退、断流后恢复或坐标系改变，
`mapping_status` 返回 `state="mapping_error"` 和具体的 `mapping_error`。此时会冻结采集，
拒绝打点和保存。排查 Odin2 数据源并确认里程计恢复稳定后，调用 `cancel_mapping` 再重新建图。
建图状态不会自动控制或停止 `loco`。已有错误标记不会自动修正。

离线回归可在仓库根目录运行 `python -m pytest engineai/t800/tests/test_mapping_loco.py`。
测试使用模拟 ROS 发布器、合成里程计和点云，验证实际的 `loco` 速度流、归零和打点时序。

#### 重新使用已保存的地图

1. 调用 `load_map(map_name="hall")` 切换到已保存的地图。返回 `localized: false`。
   仅在 `controlled_spatial_map` 选择预览地图不会切换导航地图。
2. 保持机器人静止，调用 `relocalize`，无需初始位姿。受理后立即返回
   `{"status":"relocalizing","action_id":"t800_reloc_…","map":"hall"}`。
   无可用地图、里程计过期或底盘忙等准入失败直接返回 `error`，无需等待回调。
   定位不发送速度，不自动启动导航。可用 `stop_nav` 取消。
3. 下游按同一 `action_id` 等待 ACP 完成。仅当回调 `status="completed"` 且
   `result.status="relocalized"` 时使用 `result` 中的 `map`、`frame="map"`、`pose`、
   `score` 和 `overlap`。平面位置 x、y 单位为米，yaw 为弧度。z、俯仰和横滚沿用
   里程计，不定位楼层。`get_pose`、`tag_place`、`list_tags`、地图预览和两种导航
   持续使用同一个平面变换。无活动地图时 `get_pose` 的 `frame` 为 `odom`。
4. 用 `mapping_status` 检查当前地图和 `localized`。先核对位姿与已知标记的方位，
   再单独调用 `navigate_to_tag(tag_name="dock")` 或 `navigate_to_pose(x, y, yaw)`。
   机器人被搬动、地图切换、驱动重启或里程计原点改变后需要重新定位。

匹配使用两帧不同时间戳的实时点云。地图和两帧扫描都具备足够的竖直结构时，
在 0.08 m 的平面网格中选取覆盖至少 18 个不同高度层（每层 0.10 m）的列，
每层仅计一次，减少地面、顶面和密集重复回波带来的误匹配。任一输入不足
50 列或几何分布过于接近直线时，三者统一使用原有的水平面过滤和二维特征。
在搜索前确定特征类型，匹配有歧义时直接拒绝。无需提供入口坐标或标记。

在 0.20 m 栅格以 5° 步长全图搜索 360°，
再以二维 ICP 精化候选，用第二帧复核。两帧中较低的 0.15 m 内点比例为 `overlap`，
较低的平均 `max(0, 1 - 最近邻距离 / 0.20 m)` 为 `score`，两者均为 0–1 的几何指标。
初始阈值为 0.70 和 0.55。若另一候选相差超过 0.30 m 或 0.15 rad 且分差小于
0.06，则拒绝歧义结果。这些值需真机标定。当前支持 T800 保存的 ASCII / binary
XYZ PCD，最多 500 万点，单轴平面跨度不超过 150 m。

采集等待上限 3 s，点云和里程计时间戳差不超过 150 ms，整次定位按 20 s 预算
检查超时。移动超过 5 cm 或转动超过 0.05 rad、数据中断、地图损坏或匹配不可靠时
通过 ACP 返回 `error`，主动取消返回 `cancelled`。两者均不沿用旧变换。
定位未完成时禁止按地图导航及写入标记。定位成功后靠
里程计跟踪，不持续做点云校正。里程计断流、坐标系变化或检测到突跳会使变换失效，
正在执行的导航会退出并请求归零。无特征或重复的走廊可换到结构更独特的位置重试。

#### 任务调度与权限

`controlled_spatial` 和 `loco` 都占用 `base`，`speaker` 和 `tts` 都声明 `mouth`，
让 Core 在底盘动作执行期间仍能独立调度播报。两张卡必须一起声明：只声明一张时，
未声明的那张按「与一切冲突」处理，仍会被长导航阻塞。重定位和两种导航共用
`x-completion` 超时（两个预算中较长者加 15 s，默认 195 s）。
`get_pose`、`list_tags`、`mapping_status`、`list_maps` 保留 actuator 权限，
在 Core 等待底盘动作完成时这些查询也可能排队。请使用 ACP 结果驱动下游，
避免依赖执行中的轮询。没有新增 viewer 权限。

建图与定位临时订阅销毁由对应 ROS 域的执行线程调度，避免与 `spin_once` 争用句柄。
状态、视觉、空间和扬声器订阅使用独立回调组，降低单路阻塞对其他数据流的影响。
导航不调用 `gait.select`。进入导航前应确认固件处于允许行走的模式。

#### 里程计闭环导航

ActuCore 的 `navi` 输出 `motus.control/1`，其卡死检测依赖可选输入 `motus.odom/1`。
当前 T800 缺少相应的
里程计发布端与基于 `ControlSink` 的底盘接收端。此版本在驱动内使用本次会话的
地图变换，复用唯一的 `loco` 速度出口、步态检查和看门狗。后续接通这两个接口、
验证坐标系和中断行为后，才能把航点跟踪迁移到 ActuCore，避免双路控制。

导航（`navigate_to_tag` / `navigate_to_pose`）复用 unitree/g1 的工具契约
与 ACP 到达回调模式：动作立即返回 `action_id` 并异步执行，到达后经 ACP
completion 回调 `completed`；`stop_nav` 取消（也是 `on_interrupt_motion`
hook，`loco.stop_move` 等运动中断会同时取消导航）。T800 厂商栈没有
Nav2（panther/unixai 走 vendor `NavigateToPose` action），因此后端为
Odin2 里程计闭环航点跟踪：导航线程按位姿误差（先原地转向对准目标，
再 P 控制前进）经 `loco` 速度流下发身体系速度指令，复用 loco 的 walk
状态校验、watchdog 和零速释放；`loco` 卡未启用时导航动作明确报错。

**无避障**：里程计闭环只跟踪位姿，不会绕开障碍物，路径必须空旷；
失速（`nav_stall_timeout_s`，默认 5.0s 内位移与朝向进度均 ≤ 0.05m/0.05rad）或总超时
（`navigation_timeout_s`，默认 180s）以 `error` 结束并归零速度流。
到达判定：类默认平面距离 ≤ `nav_arrival_radius_m`（`config.yaml` 经 T800 `rl_basic` 7 站实机标定设为 `0.40m`，类默认 `0.30m`）
且航向误差 ≤ `nav_yaw_tolerance_rad`（默认 `0.15rad`），连续两次不同 ROS 里程计时间戳观测满足且
最终零速释放未报错才判定完成。导航与手动 `loco` 指令严格互斥（导航期间调用手动 `loco` 会提示先调用 `stop_nav`），卡片声明 `x-resource: "base"`。
速度流采用连续原地更新（`RepeatingCommand.retarget`）：闭环以 `nav_loop_interval_s`（默认 0.05s / 20Hz）刷新速度矢量并续期看门狗租约，不叠加手动行走的准备时长，且步间不会插入零速度停顿；单次租约取 `nav_step_duration_s`（默认 0.5s，须大于 `nav_loop_interval_s`）、观测剩余有效期与任务剩余时间中的最小值，若控制线程挂起或失联则由看门狗到期自动归零。
`stop_nav` 直接请求归零，释放失败通过错误回执报告，软件回执不能证明物理停车。
里程计必须有递增的有效时间戳（Odin2 重启导致时间戳回退时需重启驱动以重置单调水位）；单次里程计断流超过 `nav_pose_fresh_s`（默认 1.0s）会直接以 `error` 终止本次导航并归零速度流（fail-closed，不保留目标自动续跑）。重新启动驱动后须重新执行 `relocalize`。
平移与转向速度运行时始终按 `loco.speed_limits()`（即 `control.max_vx` / `control.max_vyaw`）夹紧。
`speed` 是调用方设置的速度上限，最小可选上限为 0.2 m/s。
`navigate_to_pose` 的前进速度下限由 `nav_min_speed_m_s` 控制，默认 0.15 m/s。
仅 `navigate_to_tag` 在默认配置下将前进请求降到 0.30 m/s 后保持，
直至进入到达半径。此时停止平移，按打标保存的 yaw 原地对准，转速请求下限为 0.35 rad/s。
前进请求下限取 `nav_min_speed_m_s`、0.20 m/s 和
`min(0.30, 0.5 * nav_arrival_radius_m / nav_step_duration_s)` 中的最大值。
调用方与底盘限速优先。若 `speed=0.20`，前进请求仍不超过 0.20 m/s。
失速时不会额外加速或跳过位置检查。这些初值尚待真机行走标定。

任务结束后，Driver 按动作 ID 输出最近至多 24 条末段记录。进入两倍到达半径后，
控制阶段切换时记录一次，其余时间每 0.5 秒记录一次。可通过 `phase` 区分朝向路径
（`face_path`）、接近点位（`approach`）、对准打标朝向（`align_tag`）和保持零速
（`hold`）。`vx` 和 `vyaw` 是请求速度，实际进展需比较里程计距离与角度误差。

标签导航进入 1.5 倍到达半径后，若沿当前方向前进能穿过内半径
（到达半径的 50%）且满足前进转角限制，则保持直行，减少临近目标时的转向修正。
一旦进入 `min(nav_arrival_radius_m, 0.30m)`（由前行 `approach` 推进至此且尚未停稳时，先进入 `brake_for_turn` 阶段下发零速并等待里程计速度降至 `<= 0.06 m/s` 或最多 `0.8s`）再记录 `turn_origin` 并开始对准标签朝向，避免刹车余滑直接吃满转向漂移预算。转向期间只允许原地转向或保持零速。
转身时即使距标签超过 0.40 m，仍按打标朝向转动，避免反复掉头追点。
后续持续监测相对 `turn_origin` 的平面净位移（日志 `turn_shift_m`）。任意方向净位移超过 `nav_tag_turn_max_shift_m`（默认 `0.45m`）时终止并请求归零。
这是尚待真机标定的原地转身偏移保护，不检测障碍物。朝向达标而距离仍越界时先保持零速。

**标签转身后的有限平移**：插件默认关闭，随附 T800 配置启用 `nav_tag_recenter: true`。
仅在转身起点处于内圈、当前朝向达标、越界不超过 0.18 m，且新鲜里程计显示平移速度
不超过 0.06 m/s 持续 0.5 s 时，允许一次 `recenter_tag`。沿地图目标方向换算为机身
`vx` 和 `vy`，不再转头。**可能侧移或后退，须确认四周净空，未经真机标定**。
合速度上限为 0.22 m/s，并受请求和底盘限速约束。最长 0.8 s，测得净移动达到 0.18 m、
距离明显变大、朝向越界或进入到达半径即停止修正。实际制动余滑可能超过指令范围。
不重置转向原点或进展超时，不自动二次修正。修正后需两帧停稳且位置、朝向达标。
设置为 false 时仅保持零速等待。普通坐标导航不使用该逻辑。

对准期间若朝向误差在失速时限内未进一步减小超过
`nav_stall_yaw_epsilon_rad`（默认 5 秒、0.05 rad），且仍未达标，报错退出。
停车确认期间单帧越界先保持零速。越界帧会重置到达计数，仍须连续两帧同时满足
原距离和朝向要求（默认 0.30 m、0.15 rad），且最终归零成功。

默认控制增益与安全阈值依据（**以下均为初始值，尚未在 T800 真机标定**）：
- 沿用 `unitree/g1` 契约初值：`navigation_timeout_s=180`、`nav_arrival_radius_m=0.30`、`nav_yaw_tolerance_rad=0.15`。
- 沿用本驱动 `ros.source_timeout_sec` 基准：`nav_pose_fresh_s=1.0`（假设真机 Odin2 里程计发布频率显著高于 1Hz，须在真机实测确认）。
- 保守估计初值（待真机标定）：`speed` 范围 `0.2–0.8 m/s`（默认 `0.5`，低于默认 `max_vx=2.0` 的 40%）、`nav_min_speed_m_s=0.15`、`nav_max_turn_rad_s=0.6`、P 增益 `_NAV_K_LINEAR=0.5` / `_NAV_K_YAW=1.0`、原地转向阈值 `0.5 rad`、失速超时 `nav_stall_timeout_s=5.0` 与进度阈值 `0.05 m/rad`（无避障场景下避免长时间顶撞）、刷新周期 `0.05s` 与看门狗租约 `0.5s`（上限 `3.0s`）。
- 设计约束：连续 `2` 帧不同里程计时间戳观测达标（防单帧抖动/重放误报到达）。

**合并前真机记录（待测）**。记录机器、镜像、地图、时间、动作 ID、日志及视频。
核对 Odin2 频率、静止漂移、重定位与已知点偏差。仅在受控空场、现场安全员可接管时
验证坐标与标记两种到达误差、连续步态、途中 `stop_nav` 和 `loco.stop_move` 的
取消回调及实际停车。记录非 walk 拒绝、断流、失速与看门狗保护结果。
离线测试、零速度指令和 ACP 回执均不能替代物理停车证据。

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

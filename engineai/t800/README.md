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
| `head` | actuator | 头部语义控制：点头、摇头、预设视线与 rotate_to 绝对角度 |
| `joint_plan_state` | sensor | 规划 request id、状态和进度 |
| `gesture` | actuator | 官方完整挥手/握手多步序列及任意自定义关节动作队列 |
| `joint_override` | actuator | 指定关节 100 Hz 覆盖控制 |
| `joint_bridge` | actuator | 全 25 关节最高 500 Hz 底层控制 |
| `led` | actuator | 众擎协议定义的 11 种灯效 |
| `tts` | actuator | 众擎 TTS 消息；topic 可配置 |
| `mic` | sensor | 内置麦克风 PCM-16 16kHz 采集，缓冲 1024 字节发布（满足 perception ASR 协议） |
| `speaker` | actuator | 订阅画布连接的 `audio/pcm-16k` 流，经官方 ALSA `aplay` 接口播放到机器人喇叭；音量经官方 `pactl` 接口控制 |
| `camera_pointcloud` | sensor | Odin2 XYZRGB 融合或厂家透传，带独立真彩色网页 |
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
`cloud/slam` 是重力对齐的 odom 标准坐标系，适合作为监控页默认源。

**camera_pointcloud 状态**　两种模式都通过 `state` 表示生命周期。成功启动后为 `running`，停止后为 `idle`。通过 `data_state` 判断是否出帧，首帧前为 `waiting`，数据正常为 `running`，超时为 `stale`，停止后为 `idle`。

**新版默认模式 fusion** 直接订阅 `topics.vision_cloud_raw` 与 `topics.vision_camera_raw`，按时间戳选取最近图像（默认容差 40 ms），使用与图像尺寸匹配的 FishPoly 标定和 Tcl_0 外参生成 XYZRGB。每隔 3 个像素采样，保留 raw 的时间戳和坐标系。原生输出是融合结果，不能与厂家 depth_cloud 逐字节比较。画布仍只显示 XYZ 高度色。status 增加 mode、image_topic、sync_delta_ms 和 fusion_error。支持 RGB8、BGR8、RGBA8、BGRA8。

融合模式在首对数据到达时启动容器内的独立 Python 子进程，不需要额外服务。父进程保留 ROS 订阅、时间配对和发布，子进程复用标定与投影表。一次仅处理一对输入，忙时仅保留最新待处理帧。停止时中断通信并回收子进程。子进程意外退出后，后续帧会在约一秒退避后触发重建。

`status.performance` 中各频率取最近 5 秒，耗时为最近一次成功样本。`fusion_ms` 包含输入解析 `input_ms`、子进程计算 `compute_ms` 和其余往返开销 `ipc_ms`（含调度、拷贝及首次启动）。`publish_ms` 单独统计两路发布调用，`drops.pending_replaced` 统计本轮被替换的待处理帧数。

部署时请先确认宿主机 `/home/ubuntu/odin-depth-ws/calib.yaml` 存在，或通过 `T800_ODIN_CALIB_FILE` 指向本机标定文件。容器只读挂载至 `/etc/odin2/calib.yaml`。标定异常时检查 fusion_error，不会自动混用两种来源。

**厂家透传模式 passthrough** 保留以下原有行为。设置 `T800_CAMERA_POINTCLOUD_MODE=passthrough` 或将 `plugins.camera_pointcloud.mode` 设为 `passthrough` 后重新部署。旧配置未指定模式时沿用透传。

`camera_pointcloud` 订阅 `topics.vision_depth_cloud`。`status` 会返回数据状态（`waiting`、`running`、`stale` 或 `idle`）和 `native_topic`。下游 ROS 2 节点可在 Core 域订阅 `/<namespace>/vision/camera_pointcloud/points`（`sensor_msgs/msg/PointCloud2`，Best Effort），直接读取原生 XYZRGB、时间戳和 `frame_id`。画布预览使用现有 `sensor/pointcloud` 格式，颜色由画布按高度映射。每帧有效 XYZ 点不超过 40,000 个时全部保留，超过时按有效点的原始顺序均匀选取 40,000 个点，包含首尾点。采样仅用于预览，原生 XYZRGB 输出不降采样。

**独立真彩色监控网页（两种模式通用）**

1. 在画布选择 `camera_pointcloud`，执行 `start` 或在运行中执行 `status`。
2. 把返回的完整 `viewer_url`（含 `#` 后的临时访问令牌）复制到同一可信局域网内的 Safari 打开。浏览器需支持 WebGL 2。无需安装脚本，画布不会自动弹窗。
3. 拖动旋转、滚动缩放、Shift 加拖动平移。可切换真实 RGB 和高度着色、调节点大小、暂停或重置视角。默认显示最多 18,000 点，选择“全量”可查看所有有效点。
4. 关闭网页不影响卡片。执行 `stop` 关闭监听并清空缓存，重新启动后请取新链接。

随镜像发布的配置在插件启动时开启网页（包括 Driver 启动时的自动启动）。`plugins.camera_pointcloud.web.bind` 默认为 `auto`，按默认路由选择本机 IPv4，无路由时回退到环回地址。多网卡时可指定机器人局域网 IP。确保客户端能访问 TCP `18088`，端口冲突时查看 `viewer_error` 并调整 `web.port`。设置 `web.enabled: false` 可关闭网页，旧配置没有 `web` 时也默认关闭。HTTP 不加密，能读取卡片状态的人可以获得令牌，请限制网络和日志访问，勿暴露到公网。

网页复用最近一次两路发布成功的原生帧，不新增 ROS 订阅或重复融合。只在浏览器请求时编码，将坐标按每帧各轴范围量化为 16 位，保留 RGB 字节。页面显示的源频率为卡片输出频率。网页抽样与量化不改变原生消息或画布预览。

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
  -v "${T800_ODIN_CALIB_FILE:-/home/ubuntu/odin-depth-ws/calib.yaml}:/etc/odin2/calib.yaml:ro" \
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

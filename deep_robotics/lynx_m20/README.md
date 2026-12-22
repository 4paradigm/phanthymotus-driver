# 云深处山猫 M20 驱动

[直接查看山猫相对移动卡的上机步骤](#山猫-m20-pro-相对移动-relativeloco)

本驱动依据供应商《山猫 M20 开发指南》（适用系统版本 V1.1.8）实现。

## 固定版本构建依赖

镜像构建不会在容器内访问 GitHub，也不会执行 `git clone`。仓库已包含固定版本的官方 `deep-robotics-msg` ZIP，无需手动下载：

- 提交版本：`a0d1a29eec5c4db5a9107595bb51e3be8122b86c`
- 文件名：`deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip`
- 放置位置：`deep_robotics/lynx_m20/deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip`
- 上游来源：`https://github.com/DeepRoboticsLab/deep-robotics-msg/archive/a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip`
- SHA256：`1d268a76e80af8ea5aa3dc28de0c236de87bce55a5d397fdad1e23515f02a537`

示例：

```bash
shasum -a 256 deep_robotics/lynx_m20/deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip
bash build.sh --mirror tuna deep_robotics/lynx_m20
```

Dockerfile 会在解压和编译前再次校验 SHA256。归档内保留上游 `LICENSE`，更新依赖时必须同时更新提交版本、文件名和 SHA256。

Standard 和 Pro 的雷达卡都以 `sensor/pointcloud` 发布，每帧最多 10,000 个点。聚合状态仅记录点数、帧信息和数据新鲜度。解码使用 `python3-numpy` 批量读取带步长的 XYZ，Pro 还会检查采集时间以拒绝合流帧。这样可以避免在两路 ROS 回调内逐点执行 Python 解码。Ubuntu 22.04 ARM64 的 NumPy 包约 4 MB，安装后约 22 MB。这是软件包本身的大小，镜像实际增量取决于基础镜像和已有依赖。[Ubuntu 软件包](https://packages.ubuntu.com/jammy-updates/python/python3-numpy)

## 双雷达和状态监控

M20 Pro 需要在 **GOS** 的雷达驱动配置 `/opt/robot/share/node_driver/config/config.yaml` 中启用 `send_separately: true`。确认 `rsdriver.service` 已加载该配置，前雷达 `lidar` 订阅 `/LIDAR/POINTS`，后雷达 `lidar_rear` 订阅 `/LIDAR/POINTS2`。合流时无法可靠区分两颗雷达，驱动不会把一路数据复制到两张卡上。

`state` 每秒推送一次。连续 3 秒没有有效新帧时雷达标记为 `stale`，源时钟回退后需观察到新时间戳继续递增才恢复。`/MOTION_INFO` 仅用于聚合状态和运动反馈，聚合摘要省略零载荷。非有限浮点值统一显示为 `null`。

若 `stream_status` 报告 `publish_error`，可查询 `state.publish_errors` 定位失败的话题。单路发布成功后自动清除该路错误。Core 发布进程异常退出时驱动停止并由 Compose 的 `restart: always` 重启。

## 已实现接口

Compose 部署的 Standard 和 Pro 都按到 `basic_server.host` 的 IPv4 路由选取机器人侧 DDS 源地址。多网卡部署也可在 `ros.robot_dds_address` 指定宿主机上已配置的机器人侧 IPv4 地址。Agent Core 使用单独挂载的回环配置。

Agent Core 收到注册后会立即探测 MCP，所以共享运行时先绑定 HTTP 端口再注册。退出时由同一处停止插件，回收 M20 的 DDS 发布进程，再关闭 ROS 上下文并等待执行器线程退出。

- `basic_server` 原生协议：TCP `10.21.31.103:30001` 可靠指令与 1 Hz 心跳，UDP `10.21.31.103:30000` 高频运动指令；包含官方 16 字节帧头、JSON ASDU、响应关联与状态上报缓存。
- ROS 2 / Fast DDS：`/MOTION_STATE`、`/GAIT`、`/NAV_CMD`、`/MOTION_INFO`、`/IMU`、前后雷达、硬急停、选配充电和 GNSS。
- 运动：起立、趴下、软急停、4 种官方步态、归一化轴控制、导航速度与停止。`axis`/`velocity` 支持 `duration`：留空默认 1 秒，大于 0 时持续刷新并到期自动归零，明确设为 0 时持续到独立 `stop`；底层 0.5 秒失联看门狗保持生效。ROS 2 起立会按文档等待反馈后执行 `state=1 → state=17`。
- 运动事件：新增只读 `motion_events` Sensor，发布动作请求/接受、真实运动状态与步态变化、运动开始/更新/停止、定时结束和命令失败；请求接受与真实反馈确认分开记录。
- 选配自主充电：开始、退出和异常强制复位。
- 照明灯：独立 `lights` Actuator 卡片（Standard / Pro 均注册），直接提供 `front` 和 `rear` 两个 `off`/`on` 开关参数（无额外 `action` 选择栏），下发原生 `basic_server` 命令 `1101/2`；详见下文 [前后照明灯](#lights)。
- 设备与状态：常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池和温度（灯光控制已从 `device` 迁出至独立 `lights` 卡片，`device` 不再提供或接受灯光动作）。
- `imu` 将 `/IMU` 的姿态、角速度和线加速度等字段以 `data/json` 发布到 `/<ns>/lynx_m20/imu`。
- **Standard 和 Pro** 的 `joints` 在 `/<ns>/lynx_m20/state/joints` 输出 `sensor/skeleton`，画布通过 `model` 加载骨架。原始关节 JSON 请从聚合状态 `state.joints` 读取。
- 关节优先按名称匹配。仅当 `data_id` 完整覆盖 0–15 或 1–16 时按编号补全。仅对 16 个名称均为四空格、编号均为 0 的 SDK 占位帧按数组顺序映射。无法确认的角度输出 `null`。`stream_status.joints` 的 `age_s` 是原始关节数据接收时长，转换失败标记 `invalid`，发布失败标记 `publish_error`。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## 山猫 M20 Pro 相对移动 `relativeloco`

输入相对起始机身的距离和最终朝向。**默认「ROS 2 移动」直接发布速度，没有自动绕障。** 「run（原厂导航）」使用原厂规划。两种移动均为真机操作，点执行就会请求移动，没有二次确认，失败不会自动切换通道。

### 现场复测

1. 确认是 Lynx M20 Pro、运行新版驱动、地图正确、已定位。在平地站稳，确认路径及周围安全、硬急停可用、独占底盘。ROS 2 直控须处于导航模式和平地导航步态。刷新工具列表，拖一张 `relativeloco` 到空白画布，点「开启智能控制」。手动使用不用接线或改实例配置。
2. **先选「检查 ROS 2（不动作）」点执行。** 不用填数字。检查会在读取 ROS 图前后核对底盘占用、停止联锁和静止反馈。通过只说明当时满足检查条件，不保证底盘会响应。实际执行还会独立复查。遇到错误不要反复点移动。缺少此选项时先核对实际镜像和工具列表。
3. 检查通过并再次确认现场安全后，选「ROS 2 移动（无绕障）」。例如 `X_M=-0.1`、`Y_M=0`、`YAW_DEG=0` 表示目标在起始机身后方 10 厘米。确认各输入框没有残留值，只点一次「执行」。
4. `queued` 只表示已受理，结果框不会自动刷新。选「查状态（不动作）」点执行，用 `action_id` 核对本次结果，或重新点 ⓘ 看摘要。不要用移动按钮查结果。请现场核对实际位置、朝向和停稳情况。

**需要中止时选 `stop` 并执行。** ROS 2 请求零速，原厂导航在能确认任务归属时请求取消。软件停止不能代替硬急停。遇险使用现场硬急停。显示「停稳未确认」时禁止重发，现场确认导航已结束且已停稳后，再选 `stop` 执行以复核并解除本卡联锁。

| 画布参数 | 单位和方向 | 留空 |
| --- | --- | --- |
| `X_M` | 米，前正后负 | 0 |
| `Y_M` | 米，左正右负 | 0 |
| `YAW_DEG` | 度，相对起始朝向左正右负 | 保持起始朝向 |

水平位移合计最多 3 米，转角 −180° 至 180°，全零拒绝。卡片默认注册，旧挂载缺项也会注册。显式关闭 `relativeloco.enabled` 后重启驱动隐藏。运行须正确配置 Pro 并启用 `basic_server`。本卡不自动起立、切模式、建图或重置定位。

**ROS 2 移动的最小可核验请求已调整。** 有平移时，前后或左右至少一轴的位移绝对值须达到 0.02 米。有转向时，转角绝对值须达到 0.02 弧度（约 1.146°，画布填度）。混合动作中任一部分太小都会在受理前拒绝整条请求。这个下限给控制器留出核对速度和减速的时间，不代表真机精度。不要为了通过检查增大现场目标。原厂 `run` 的输入范围不变。

旧挂载没有 `basic_server.enabled` 时沿用开启默认值，手写时仅 YAML 布尔值 `true` 启用。带引号的字符串不启用。

### 容器内的速度反馈

驱动随镜像提供消息定义、订阅和校验。启动时按 `topics.motion_info` 订阅 `drdds/msg/MotionInfo`，默认话题是 `/MOTION_INFO`。卡片直接从同一帧的 `data` 读取 `vel_x`、`vel_y`（前后、左右，米/秒）和 `vel_yaw`（偏航，弧度/秒）。无需另起节点或手工发布速度。拒绝使用指令值、慢速缓存或补零代替缺失的实测值。

ROS 2 预检要求单一运动反馈发布端、连续更新的静止样本和地图位姿。每轴速度绝对值上限仍为 0.01，运动反馈须新于 250 毫秒。原厂 `run` 的运动反馈时限仍为 1 秒。消息包含有效源时间时同时检查源时间与本地接收时间，源时间为零的固件使用接收时间。已有源时间的任务不能在控制或停稳确认时静默改用接收时间。

预检成功时查看 `motion_feedback` 中的话题、三轴速度、时间来源、样本年龄（毫秒）、运动状态和步态。速度异常时看 `error` 和随附的 `motion_feedback.issues`。例如 `vel_yaw=-0.051 rad/s` 表示实测角速度超过静止上限。缺失或无效的轴记为 `null`。预检失败不会启动移动，复核请使用检查或查状态。

移动后，每个阶段必须收到至少两次与指令同向、超过静止范围的新速度反馈。不能靠里程计变化单独证明动作成功。首次或持续响应超过 0.75 秒未确认、反馈反向、转向后位置再次漂移超限，均停止控制。结束时核对零速帧之后采集的两组新速度和位姿。任务中观察到急停后保留停止联锁，后续空闲帧不能自动解锁。由现场确认安全后再显式复核。该复核不解除机器人的急停。

### 电量检查

`check_ros2`、`ros2` 和 `run` 共用容器现有的电池订阅，默认话题 `/BATTERY_DATA`，无需在画布启动电池卡或配置其他服务。ROS 2 检查成功时，`battery_feedback` 包含话题、较低一槽的电量百分比和接收年龄（毫秒）。关闭 `battery.enabled` 时保留相对移动卡，因无法核实电量而拒绝移动。查状态、仅查定位、停止和停稳复核不依赖电量。

本卡采用项目低电提醒的默认值作为保守限制。要求两槽有效，且较低一槽电量**高于 20%**。这一限制仅用于本项目，厂商运动下限和单槽运行条件仍待核实。空槽或不完整数据不能确认供电。数据必须来自单一发布端，接收年龄须小于 `battery.stale_after_s` 且小于 3 秒。若 BMS 提供源时间，后续每条新消息的源时间必须递增。

执行前及执行中都会检查电量。运行中条件失效时，ROS 2 结束控制并尝试发送三帧零速。原厂导航只在确认本卡拥有正在执行的目标时请求取消。无法确认停止时保留联锁，等待现场处理。

### 不能移动时

| 显示内容 | 处理方法 |
| --- | --- |
| 速度缺失、无效或过期 | 核对报错里的实际话题、轴和时间。检查镜像内的消息版本、订阅及时间同步。保留原始结果，禁止手工填零。 |
| 底盘尚未静止或来源冲突 | 查看超限轴、测量值、单位与阈值，或核对重复发布端。不要靠放宽阈值、覆盖反馈或反复执行移动来排错。 |
| 电量不足或无法核实 | 由现场核实电池和供电状态，核对两个槽位及真实 BMS 订阅。不要用手工消息代替电池反馈。 |
| 急停或停稳未确认 | 暂停设备操作并由现场处理。即使状态后来显示空闲，也不能据此判断允许重新移动。 |
| `Location=1` | 原厂报告定位丢失。先确保停稳、导航已结束。核对当前场地地图和定位服务，按实际位置和朝向在原厂工具中重新定位。等定位收敛后再选对应的只读检查。不要把相对偏移或全零坐标当作地图初始位姿。 |
| `/ODOM` 异常 | 检查地图定位服务、时钟同步和消息更新。应是 `map` 系下连续更新的位姿。 |
| 未匹配订阅端或发布端数量不为 1 | 核对驱动和机器人 ROS 2 域、网卡、`/NAV_CMD` 订阅和其他发布端。勿与 `planner`、`charge_manager` 或其他控制端抢占。 |
| 已发布速度，未检测到运动反馈 | 先查同一 `action_id` 的 `velocity_frames`（已发布的非零帧数）、`translation_observed` 和 `rotation_observed`（是否观察到对应速度），再查剩余距离、角差和停稳状态。核对接收端、实际步态和固件速度范围，勿直接提速重试。 |
| 模式或步态不符 | 核对 `1002/6` 中 `ControlUsageMode=1`、`/MOTION_INFO` 中运动状态 17、平地导航步态 `0x3002`。起立显示 `published` 只表示指令已发布。 |
| 硬急停反馈异常 | 点 ⓘ 核对来源。`/HES_STATUS` 或原厂 `1002/6` 的 `HES` 至少一路新鲜且明确解除，不能有冲突或异常。单独的有效模式更新不刷新急停采样时间，内外层有错误的状态包均不能解除急停。 |
| 仅收到受理确认、缺字段、超时 | 保留提示、接口号和原厂错误码，核对固件和服务。`0xA341` 表示已有其他任务。 |
| 导航中或终点复核失败 | 核对速度或目标是否已发。写入不明时按仍可能在运动处理，先现场确认任务和停稳状态。 |

### 两条控制路径

- **ROS 2 移动**（`ros2`）从 `/ODOM` 读取起点和连续位姿，按当前机身朝向先平移再调终向。目标发布频率 20 Hz，`/NAV_CMD` 线速度合计不超过 0.10 米/秒，偏航角速度不超过 0.20 弧度/秒。只用原厂接口只读核对导航任务 `1007/1`、定位和障碍状态 `2002/1` 及心跳。无需 `1007/2` 位姿回包。不会自行绕开障碍。收到停止、发现异常或到达后，若已尝试发布速度，会尝试连发 3 帧零速。到达须连续两次复核新位姿和静止运动反馈。非零位移的容差不超过 1.5 厘米，非零转角不超过 2°，各自也不超过请求量的三分之一。纯转向允许位置漂移不超过 2.5 厘米。
- **原厂导航**（`run`）可先用「检查定位（不动作）」查地图位姿。每次运行读 `1007/2`，跳过同编号的纯成功确认。位姿完整但缺 `Location` 时另查 `2002/1`，只接受新鲜的整数 0。已有失位或异常不会被覆盖。只发一个低速避障任务点，地图编号 0。路径由原厂规划，负数不保证直线倒走。须收到匹配的完成回执并连续核对两次终点，容差上限为 10 厘米和 5°，非零量各自不超过请求量的一半。未确认任务归属时不发全局取消，机器人可能仍在运动。

### 接入 Agent

只有获准由 Agent 控制时，才将 `decision_core` 的「连接执行器」接到本卡。`check_ros2` 检查直控条件，`check` 查原厂导航定位，`status` 只查看最近受理的任务。画布 `stop` 对应业务动作 `cancel`，与项目生命周期的 `stop` 分开。移动参数为 `x_m`、`y_m`、`yaw_deg`。

从 `info.last` 或异步回调读取 `stage`（阶段）、`command_sent`（ROS 2 速度）或 `goal_sent`（原厂目标）。`false` 未发，`true` 已写出，`null` 写入不明。任务超时 90 秒。`completed` 且 `arrival_verified=true` 表示反馈符合容差，仍需现场验收。

[原厂 ROS 2 话题](https://developer.deeprobotics.cn/docs/m20/guide/communication/ros2-dds/) · [原厂急停接口](https://developer.deeprobotics.cn/docs/m20/interfaces/device/estop/) · [定位接口](https://developer.deeprobotics.cn/docs/m20/interfaces/navigation/localization/) · [导航任务接口](https://developer.deeprobotics.cn/docs/m20/interfaces/navigation/task/)

## 型号边界

Compose 读取宿主机的 `/opt/phanthy-motus/.env`（安装脚本创建，与其它 Driver 共用，任何 Compose 版本均可）。在 Pro 主机的该文件中追加 `M20_MODEL_VARIANT_DEFAULT=pro`，以后即可原样使用 Bot 的部署命令。显式设置的 `M20_MODEL_VARIANT` 优先于主机默认值，两者均未设置时使用驱动配置中的 `standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 标准部署与共享运行时

- 使用公司 Dashboard / PR 镜像部署流程；镜像内的 `/deploy/service.yml` 是正式部署契约。使用 host 网络、只读 fleet DDS profile、固定 Driver ID 与有界日志。
- 本体 ROS Domain 0 只启用 GOS 本机雷达使用的回环地址和经校验的机器人网卡地址（`10.21.31.0/24` 或 `10.21.33.0/24`）。父进程在创建 DDS 参与者前加载机器人配置，`ros.core_domain_id` 为 `null`。独立发布进程使用只读挂载的 `dds-local.xml` 接入 Core Domain 42。缺少该文件或机器人路由时启动失败。
- 现场 M20 Pro 可通过持久环境变量 `M20_MODEL_VARIANT=pro` 或上文的宿主机配置选择型号。切换镜像后核对生效的型号，不要直接修改运行容器。
- 各 Card 在组装阶段通过共享 `nodes.core.create_publisher` 注册 Topic，Bridge 启动前完成注册。连续数据采用有界最新值队列，运动事件保留已入队顺序，队满拒绝新事件并记录丢弃；不是可靠持久化事件总线。后续音频输入/控制订阅需独立验证其队列和生命周期，不能直接假定与输出等价。
- 保留原厂协议与控制路径。选配气体/云台授权及 Secret 由对应适配层声明，不纳入通用 Runtime。
- Card 生命周期与业务动作分离：`info`/`start`/`stop` 分别按公司契约返回 `ready`、`ready`（流式可为 `running`）、`idle`；不得把通用启停映射为充电、导航或休眠命令。实际充电使用 `start_charging`/`stop_charging`（原 `start`/`stop` 名称保留给生命周期），实际运动停止使用 `stopmotion`，运动 Card 的生命周期停止仍执行安全停止。共享状态/运动事件发布器由 bundle 管理，Canvas 停止不会关闭其他 Card 的共享资源；该响应不证明硬件已停止发布。独立采样、录音或控制资源必须按各自 Card 契约验证停止及释放。
- 新增或迁移 Card 必须通过生命周期/业务命令分离、共享资源所有权、显式业务动作与错误参数回归测试。注册和生命周期通过不代表真实硬件功能验收通过。
- 回滚：使用公司部署入口恢复之前核验的镜像与持久配置；同一设备只运行一个完整 Driver。公共契约检查：`python scripts/check_service_yml.py deep_robotics/lynx_m20`，回归：`python -m unittest discover -s tests -p 'test_lynx_m20*.py'`。

## 验证状态

在 M20 Pro 上使用提交 `78cb6635` 的驱动，通过 Agent Core 监控 WebSocket 只读采样 10 秒，前后雷达各收到 101 帧，每帧 10,000 个有效点，状态收到 11 帧。统计可能包含连接时的缓存帧。该结果仅覆盖当时的传感器数据流，后续退出和故障恢复修改需单独验证。

已在静止的 M20 Pro 实机上只读订阅 `/JOINTS_DATA` 和 `/IMU`。采集到的关节数据已在开发机回放，验证每帧能转换为完整的 16 关节骨架数据。另用官方 [SDK 编码公式](https://github.com/DeepRoboticsLab/sdk_deploy/blob/aebe93a7db39ecfec01af40ba269b8456b733d94/src/M20_sdk_deploy/interface/robot/simulation/mujoco_simulation_ros2.py) 和 [URDF](https://github.com/DeepRoboticsLab/deep_robotics_model/blob/d87167d022441480821c5b952781b51ff7521b4c/M20/urdf/M20.urdf) 离线核对了关节顺序、轴方向和零点偏移。

当前合并版本尚待真机回归，骨架与实机动态同步、Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

<a id="battery"></a>

## 电池状态 `battery`

只读卡从机器人域的 `/BATTERY_DATA` 读取 `drdds/msg/BatteryData`，在 Core 域向 `/{namespace}/state/battery` 发布 JSON。用 `query` 查最新采样、每个电池槽的完整快照和时间戳，用 `info` 查来源和数据流状态。Canvas 的 `start` 和 `stop` 控制发布。配置 `battery.enabled: false` 可隐藏本卡。

- 厂商槽位 0、1 分别对应画布字段前缀 `bat1_`、`bat2_`。每个槽位提供状态、电量百分比（SOC）、电压（V）、电流（A）、剩余和标称容量（Ah）、循环次数。空槽的 SOC 返回 `null`。
- 数据流跟随电池管理系统（BMS）的采样频率，约每秒一次。厂商提供源时间戳时才记录该值。接收时刻用本机时钟，数据新鲜度用单调时钟。连续 3 秒没有新帧会标记为 `stale` 并清空测量值，收到新帧后恢复。
- 同时报告新鲜度、数据质量、两槽电量差和电压差、最低电量。有异常时才列出字段问题。总电量和温度单位尚未确定。未解码生产日期、均衡、MOS、电芯及 NTC 数量、序列号和温度等字段。
- 监控和话题约定沿用 PR #799。仍使用 `battery_0_*`、`battery_1_*` 的程序需分别改用 `bat1_*`、`bat2_*`，输出话题和单位不变。

<a id="lights"></a>

## 前后照明灯 `lights`

标准版和 Pro 都提供独立照明灯卡。分别为前灯 `front` 和后灯 `rear` 选择 `off`（关，默认）或 `on`（开），再执行。两项都要选，无需另选动作。原厂 `basic_server` 的 `1101/2` 命令总是同时写入两盏灯，使用 `{"Front": 0|1, "Back": 0|1}`。

M20 Pro 的 `1002/5` 查询返回 `ErrorCode: 57347`，尚无法可靠读回实际灯态。卡片保留原厂回复，始终报告 `physical_state_confirmed: false`，请现场查看两盏灯。

| 返回值 | 含义 |
| --- | --- |
| `acknowledged` | 原厂明确返回 `ErrorCode=0` |
| `rejected` | 原厂拒绝 |
| `unconfirmed` | 超时、传输异常或缺少结果 |
| `invalid_reply` | 回复格式无效 |
| `disabled` | `basic_server.enabled` 为 `false` |

生命周期调用 `start`、`info`、`stop` 返回 `ready` 或 `idle`，不会发送灯光命令。

**旧画布升级**　`device` 卡已移除 `lights`、`front` 和 `rear`。若旧画布或方案出现 `Unsupported device action: lights`，请将原步骤换成独立的 `lights` 卡，并把布尔开关改为 `off` 或 `on`。真机验收步骤见 [照明灯验收说明](acceptance/basic-lights.md)。

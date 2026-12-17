# 云深处山猫 M20 Driver

本 Driver 依据供应商《山猫 M20 开发指南》（适用系统版本 V1.1.8）实现。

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

`state` 每秒推送一次。连续 3 秒没有有效新帧时雷达标记为 `stale`，源时钟回退后需观察到新时间戳继续递增才恢复。独立 `motion_info` 保留厂商的 `payload` 字段，聚合摘要仅省略零载荷。非有限浮点值统一显示为 `null`。

若 `stream_status` 报告 `publish_error`，可查询 `state.publish_errors` 定位失败的话题。单路发布成功后自动清除该路错误。Core 发布进程异常退出时驱动停止并由 Compose 的 `restart: always` 重启。

## 已实现接口

Compose 部署的 Standard 和 Pro 都按到 `basic_server.host` 的 IPv4 路由选取机器人侧 DDS 源地址。多网卡部署也可在 `ros.robot_dds_address` 指定宿主机上已配置的机器人侧 IPv4 地址。Agent Core 使用单独挂载的回环配置。

Agent Core 收到注册后会立即探测 MCP，所以共享运行时先绑定 HTTP 端口再注册。退出时由同一处停止插件，回收 M20 的 DDS 发布进程，再关闭 ROS 上下文并等待执行器线程退出。

- `basic_server` 原生协议：TCP `10.21.31.103:30001` 可靠指令与 1 Hz 心跳，UDP `10.21.31.103:30000` 高频运动指令；包含官方 16 字节帧头、JSON ASDU、响应关联与状态上报缓存。
- ROS 2 / Fast DDS：`/MOTION_STATE`、`/GAIT`、`/NAV_CMD`、`/MOTION_INFO`、`/IMU`、前后雷达、硬急停、选配充电和 GNSS。
- 运动：起立、趴下、软急停、4 种官方步态、归一化轴控制、导航速度与停止。`axis`/`velocity` 支持 `duration`：留空默认 1 秒，大于 0 时持续刷新并到期自动归零，明确设为 0 时持续到独立 `stop`；底层 0.5 秒失联看门狗保持生效。ROS 2 起立会按文档等待反馈后执行 `state=1 → state=17`。
- 运动事件：新增只读 `motion_events` Sensor，发布动作请求/接受、真实运动状态与步态变化、运动开始/更新/停止、定时结束和命令失败；请求接受与真实反馈确认分开记录。
- 选配自主充电：开始、退出和异常强制复位。
- 设备与状态：前后灯、常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池、温度和错误列表。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## 状态和运动事件的 JSON 契约

以下话题以 `/<ns>/lynx_m20/` 为前缀。`key` 取 `hard_estop`、`charge_status` 或 `gps`。这三张卡和 `motion_events` 的注册信息、`info`、`start` 和查询均按相同顺序返回两个 `data/json` 输出。画布的“查看数据流”默认打开端口 0 的 `monitor/<卡名>`，每秒可查看状态、数据来源或运动反馈和最近事件。端口 1 的 `<卡名>` 仅发送原始 DDS 样本或有序运动事件，可能长时间没有新帧。

**升级前请核对旧画布连线。** Agent Core 启动时按端口索引解析当前话题。由原始数据在端口 0 的版本升级时，刷新卡片后、重新启动项目前，将读取顶层 `value`、`state`、`data` 或逐条处理 `event` 的连线改接端口 1，将原先从端口 1 读取监控快照的连线改接端口 0，核对话题后保存。监控帧可重复携带同一条 `last_event`，不能按帧数统计事件。直接按话题名订阅的程序无需改动。

两种型号的急停实时订阅均保持 `RELIABLE + VOLATILE`，队列深度为 10。若只有一个发布端、支持 `TRANSIENT_LOCAL` 且还没有实时样本，定时器使用独立的深度 1 订阅读取最新保留值。保留值只用于 `last_known`，年龄未知时 `sample_age_sec` 为 `null`，不会覆盖有效原生报告，也不会进入实时端口或触发变化通知。

- `<key>` 每次 DDS 回调保留原始结构。三种样本分别形如 `{"value":0}`、`{"state":2,"error_code":35}`、`{"data":{"fixquality":0}}`。
- `monitor/<key>` 每秒发送一次，急停、充电状态或故障码变化时另行推送。TCP 线程只缓存报告，ROS 执行器每 20 ms 按序取走急停和充电报告，缓冲区保留最近 20 条。输出端的急停和充电各用深度 10 的 FIFO，队满时丢弃新帧并记录日志。GPS 只保留最新帧。示例为 `{"data_status":"received","source":"/HES_STATUS","publisher_count":1,"sample_age_sec":0.2,"sample":{"value":0}}`。
- `motion_events` 仅发布运动事件，首次状态和步态样本建立基线。示例为 `{"event":"gait_changed","seq":1,"timestamp":1760000000.5,"previous":2,"current":0,"confirmed":true}`。
- `monitor/motion_events` 每秒发送当前运动反馈和本次驱动启动以来的最近事件。示例为 `{"data_status":"received","source":"/MOTION_INFO","publisher_count":1,"sample_age_sec":0.02,"sample":{"data":{"vel_x":0.0,"motion_state":{"state":0}}},"last_event":null}`。

`publisher_count` 只计 DDS 发布端。急停和充电逐帧核对发布端标识，GPS 和运动反馈在首帧和每秒监控时复核，运动事件产生前再核对一次。确认失联或标识变化后，驱动丢弃来源无法确认的在途样本和旧队列，等待新样本。这个窗口内首次发出的非保留值可能被丢弃。运动状态和步态在重连后重新建立基线。主动查询只比较标识，不改缓存。若同一发布端短暂离线且中间件没有报告变化，驱动无法辨认这次中断。
ROS 图查询失败时，卡片仍返回双端口定义。观测结果为 `data_status=graph_error`，发布端数量、来源、样本和样本年龄均为 `null`。运动卡查询的观测结果位于 `feedback`。单次查询失败不作为断线依据，恢复后重新校验发布端标识和样本年龄。监控仅在故障状态变化和成功恢复时记录日志。
监控与 `state.stream_status` 共用同一次采样和 3 秒过期线。两处的 `data_status`、`source` 和样本年龄一致，聚合卡保留原有的 `state=fresh`、`waiting` 等显示字段。优先使用年龄小于 3 秒且发布端仍匹配的 DDS 样本。回退要求原生样本也小于 3 秒，且接收时间晚于最近一次 DDS 样本（如有）。同一次 TCP 读取中收齐的所有帧共用读取完成时间。`basic_server:1002:6` 的急停、充电独立计时，充电故障码为 `null`。GPS 来自 `basic_server:1002:5`，缺报或空对象不刷新缓存，非空报告整帧替换。`fix_status` 为 `reported`、`no_fix` 或 `unknown`，后两者的监控经纬度均为 `null`。

`received` 表示近期收到实时样本或有效原生报告。没有有效回退或保留值时，未发现发布端为 `no_publisher`，等待首帧或重连后的新帧为 `waiting_for_sample`，两者的来源、年龄和样本均为 `null`。实时样本达到 3 秒后急停值标为 `last_known`，其他数据标为 `stale`。监控帧的样本为空时，聚合卡同步省略该样本，避免回显旧 DDS 值。主动查询单卡保留可用的历史值和原始零值，非有限数字统一转为 `null`。
事件按 `event` 分类，`seq` 在一次驱动运行中从 1 递增，`timestamp` 为 Unix 秒。`last_event` 在首个事件前为 `null`，之后保留最近事件的名称、序号、时间及可用的原因或动作。动作依次取自 `action`、`current.action`、`previous.action`。连续运动数据订阅 `motion_info`。查询 `motion_events` 时反馈位于 `feedback.sample.data`，最近事件位于 `feedback.last_event`。

## 型号边界

Compose 读取宿主机的 `/opt/phanthy-motus/.env`（安装脚本创建，与其它 Driver 共用，任何 Compose 版本均可）。在 Pro 主机的该文件中追加 `M20_MODEL_VARIANT_DEFAULT=pro`，以后即可原样使用 Bot 的部署命令。显式设置的 `M20_MODEL_VARIANT` 优先于主机默认值，两者均未设置时使用驱动配置中的 `standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 标准部署与共享运行时

- 使用公司 Dashboard / PR 镜像部署流程；镜像内的 `/deploy/service.yml` 是正式部署契约。使用 host 网络、只读 fleet DDS profile、固定 Driver ID 与有界日志。
- 本体 ROS Domain 0 只启用 GOS 本机雷达使用的回环地址和经校验的机器人网卡地址（`10.21.31.0/24` 或 `10.21.33.0/24`）。父进程在创建 DDS 参与者前加载机器人配置，`ros.core_domain_id` 为 `null`。独立发布进程使用只读挂载的 `dds-local.xml` 接入 Core Domain 42。缺少该文件或机器人路由时启动失败。
- 现场 M20 Pro 可通过持久环境变量 `M20_MODEL_VARIANT=pro` 或上文的宿主机配置选择型号。切换镜像后核对生效的型号，不要直接修改运行容器。
- 各 Card 在组装阶段通过共享 `nodes.core.create_publisher` 注册 Topic，Bridge 启动前完成注册。连续数据采用有界最新值队列，运动事件保留已入队顺序，队满拒绝新事件并记录丢弃；不是可靠持久化事件总线。后续音频输入/控制订阅需独立验证其队列和生命周期，不能直接假定与输出等价。
- 保留原有 Card、Topic 格式、原厂协议与控制路径。选配气体/云台授权及 Secret 由对应适配层声明，不纳入通用 Runtime。
- Card 生命周期与业务动作分离：`info`/`start`/`stop` 分别按公司契约返回 `ready`、`ready`（流式可为 `running`）、`idle`；不得把通用启停映射为充电、导航或休眠命令。实际充电使用 `start_charging`/`stop_charging`（原 `start`/`stop` 名称保留给生命周期），实际运动停止使用 `stopmotion`，运动 Card 的生命周期停止仍执行安全停止。共享状态/运动事件发布器由 bundle 管理，Canvas 停止不会关闭其他 Card 的共享资源；该响应不证明硬件已停止发布。独立采样、录音或控制资源必须按各自 Card 契约验证停止及释放。
- 新增或迁移 Card 必须通过生命周期/业务命令分离、共享资源所有权、显式业务动作与错误参数回归测试。注册和生命周期通过不代表真实硬件功能验收通过。
- 回滚：使用公司部署入口恢复之前核验的镜像与持久配置；同一设备只运行一个完整 Driver。公共契约检查：`python scripts/check_service_yml.py deep_robotics/lynx_m20`，回归：`python -m unittest discover -s tests -p 'test_lynx_m20*.py'`。

## 验证状态

Pro 旧版 `2ac106e8` 已验证 `/HES_STATUS` 的 `RELIABLE + TRANSIENT_LOCAL` 和晚加入订阅，尚未确认急停发布周期。`d9d02eb0` 只读采样 14 秒，三条状态监控流各收到 15 帧（含连接时首帧），充电和 GPS 均无 DDS 发布端，原生 GPS 未定位。事件话题回放了一条早于容器启动的记录。

2026-12-17 在 M20 Pro 上只读观察 `a34940b` 镜像的 `state` 流，约 25 秒收到 26 个时间戳不同的 `1002:6` 报告，观测间隔为 0.940 至 1.061 秒。沿用聚合卡的 3 秒过期线可容纳一次漏报及本次观测到的抖动。此值用于显示接收时效，未测得急停开关的物理响应时间或 DDS 固定发布周期。

同日使用分离实时和历史读取后的订阅及监控函数在 Pro 单独只读订阅 `/HES_STATUS`，未启用原生回退，输出仅在内存中采集。发现 1 个 `RELIABLE + TRANSIENT_LOCAL` 发布端。约 7 秒内实时端口没有新帧，监控与聚合判定均从 `waiting_for_sample` 转为 `last_known`，保留值为 `{"value":0}`，样本年龄为 `null`。

ROS 2 Humble / Fast DDS 多线程回环测试覆盖四帧历史回放与新原生报告冲突、实时连续变化、旧队列尚未处理时更换发布端。已加载 ROS 环境时可运行 `ROS_LOCALHOST_ONLY=1 python3 -m unittest discover -s tests -p 'test_lynx_m20_driver.py' -k M20DDSQueueTests`。Standard 实机、两款设备的真实发布端重启以及完整新版镜像的画布验收仍待现场验证。
在 Agent Core `d7dab14` 的 Chrome 回放中，监控帧从 `sample.value` 变为 `sample: null` 后，“最新”面板仍可能保留旧单元格。请先看 `data_status`，断线时可在“日志”中核对当前帧，不能据残留值判断急停状态。

在 M20 Pro 上使用提交 `78cb6635` 的驱动，通过 Agent Core 监控 WebSocket 只读采样 10 秒，前后雷达各收到 101 帧，每帧 10,000 个有效点，状态收到 11 帧。统计可能包含连接时的缓存帧。该结果仅覆盖当时的传感器数据流，后续退出和故障恢复修改需单独验证。

当前合并版本尚待真机回归，Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

## Battery

The read-only `battery` sensor uses `/BATTERY_DATA` (`drdds/msg/BatteryData`)
in the robot domain and publishes JSON on `/{namespace}/state/battery` in the
Core domain. Use `query` for the latest sample and `info` for source and stream
status. Canvas `start` and `stop` control publication. Set
`battery.enabled: false` to omit the card.

The card reports SOC and confirmed units per slot (V, A, Ah). Empty slots
report null SOC. The source timestamp is populated when the vendor sets it.
Receipt time and freshness use the local wall and monotonic clocks,
respectively. After three seconds without a frame, the card reports stale
and clears measurements until a new frame arrives. The stream follows
the BMS cadence (about 1 Hz). Aggregate SOC and temperature unit are unknown.
The monitor and topic contract are based on PR #799.

Canvas telemetry uses flat `bat1_` and `bat2_` prefixes for vendor slots 0
and 1. Each exposes state, SOC (%), voltage (V), current (A), remaining and
nominal capacity (Ah), and cycle count. The stream also includes freshness,
data quality, SOC/voltage differences and minimum SOC. Field issues appear
only when present. `query` adds the nested per-slot snapshot, receipt and
source timestamps; `info` reports the stream status. Other BMS fields
(production date, balancing, MOS, cell/NTC counts, serial number,
temperatures) are not decoded.
Consumers of the former `battery_0_*`/`battery_1_*` stream keys must switch
to `bat1_*`/`bat2_*` respectively. The output topic and units are unchanged.

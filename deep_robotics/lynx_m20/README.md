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
- 运动控制由 [motion](#motion) 动作卡提供，支持原生协议与 ROS 2。
- 运动事件：新增只读 `motion_events` Sensor，发布动作请求/接受、真实运动状态与步态变化、运动开始/更新/停止、定时结束和命令失败；请求接受与真实反馈确认分开记录。
- 选配自主充电：开始、退出和异常强制复位。
- 照明灯：独立 `lights` Actuator 卡片（Standard / Pro 均注册），直接提供 `front` 和 `rear` 两个 `off`/`on` 开关参数（无额外 `action` 选择栏），下发原生 `basic_server` 命令 `1101/2`；详见下文 [Lights](#lights)。
- 设备与状态：常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池、温度和错误列表（灯光控制已从 `device` 迁出至独立 `lights` 卡片，`device` 不再提供或接受灯光动作）。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## Motion

`motion` 默认使用 `native`。姿态、步态和每帧非零速度都要求最近 1 秒内收到有效运动状态。这个工程默认值覆盖 [`BasicStatus` 的 2 个上报周期](https://developer.deeprobotics.cn/docs/m20/interfaces/device/estop/)或 [`/MOTION_INFO` 的 20 个周期](https://developer.deeprobotics.cn/docs/m20/guide/communication/ros2-dds/)，独立于仪表盘的 3 秒显示门限，待实机验证。姿态或步态请求后须等待新反馈。停止和软急停不受此限。

- [M20 运动控制协议 Cmd=22](https://developer.deeprobotics.cn/docs/m20/interfaces/control/state/)仅允许从 0、3 或 4 起立。状态 2 时不能用 `stand` 解除软急停。ROS 2 发送 1 后最多等 10 秒，收到本次请求后的状态 1 且原生反馈无冲突时才补发 17。任一通道已报 17 时不再发送。被拒绝的 `lie` 不会取消起立。
- `lie` 和 `gait` 要求无活动的非零速度流。最近 0.25 秒内的最后 3 帧 `/MOTION_INFO` 须跨越至少 50 ms，均为状态 17，步态一致且速度稳定。姿态、步态请求或停止非零速度流后须重新采样。抖动超限时本次请求被拒绝，稳定后可重新操作，不会自动补发。
- 通常要求平面合速度 ≤ 0.01 m/s、偏航角速度绝对值 ≤ 0.01 rad/s。仅在 M20 Pro 常规模式（0）且两个通道均报告状态 17、敏捷平地步态（12290）时，另接受 3 帧速度向量都在实测静止中心 `(0.031, -0.004) m/s` 的 0.003 m/s 半径内，偏航限制不变。两种静止条件不能混用。实测值见下方验收记录。
- `gait` 可选 `basic`、`standard_stairs`、`agile_flat`、`agile_stairs`。再次切换或趴下前，须有请求后的 `gait_state.gait` 或 `BasicStatus.Gait` 与目标一致，两者冲突时继续等待。明确拒绝会解除等待。10 秒后仍未确认时，下一次请求返回超时，需核实后重试。趴下时上报的 `Gait=0` 仅作为反馈保留。
- `axis` 仅用原生通道，适用于常规或辅助模式，输入为归一化轴值。`velocity` 适用于导航模式，`x/y` 为 m/s，`yaw` 为 rad/s。两者的非零指令要求状态 17。卡片沿用各分量 [-1, 1] 的输入范围，有模式上报时会检查匹配关系，不自动切换模式。
- `duration` 单位为秒，留空默认 1，正数最多 60，到期发送零速度。显式设为 0 时持续刷新，使用 `stopmotion` 停止。反馈过期、状态不再允许或刷新超时也会结束发送。
- `stopmotion`、生命周期 `stop`、`soft_estop` 和关闭驱动会取消排队中的姿态和步态请求及 ROS 2 起立后续指令。停止和软急停无需反馈。已写入 TCP 的请求无法撤回，原生软急停仍需等待共享连接可用。
- 原生状态按字段计时，错误回执不能刷新运动许可。TCP 超时会断开连接，已知控制模式限制和急停状态保留至同一来源明确更新，均不能替代新鲜运动状态。
- 定时到期或看门狗触发时，`motion_stopped.reason` 记录停止原因。三次归零中有发送失败时同时记录 `stop_error`，此时只能确认驱动已停止刷新。

原生 TCP 返回保留厂商报文，按 [basic_server 回执](https://developer.deeprobotics.cn/docs/m20/guide/communication/basic-server/)区分 `acknowledged`、`rejected`、`unconfirmed`、`invalid_reply` 和 `disabled`。只有明确的零错误码表示请求已被接受。ROS 2 的 `published`、速度流的 `streaming` 和本地停止的 `stopped` 只描述驱动操作。请通过后续 `motion_info` 的状态、步态及速度字段核实实机结果。

### M20 Pro 运动验收记录

2026-12-18，M20 Pro，镜像 `release.261218.a96986f`，固件版本未核实。现场确认机身静止，切换步态时有短暂抖动。15:05:27–15:05:38 只读采集 110 个不同时间戳的 `/MOTION_INFO` 样本。ROS 2 和 `BasicStatus` 均报告状态 17、步态 12290，控制模式 0，HES 为 0。反馈年龄 3–60 ms，平面速度 0.03003–0.03274 m/s，偏航角速度绝对值最大 0.00787 rad/s。原生 `MotionStatus` 的前向速度中位数为 0.03125 m/s。

静止中心来自上述样本的 `vel_x`、`vel_y` 中位数（0.03106、−0.00377 m/s）取整到毫米每秒。按两轴极值估计，最大偏差约 0.0021 m/s，暂用 0.003 m/s。该值仅在这台设备的上述状态下采样，速度反馈无法单独排除落入相同范围的真实缓慢移动。本次修改已做离线回放，尚未在实机执行动作验收。

现场验收待办。每项记录设备标识与型号、固件、镜像版本、通道与实发参数、带时间戳的 `/MOTION_INFO` 和 `BasicStatus` 前后反馈、实际动作结果及日志或视频位置。原生通道须保存 `Type=2` 的 `Cmd=22`（起立、趴下、软急停）和 `Cmd=23`（步态）原始回执。

1. 对照原生和 ROS 2 起立状态序列，核实固件能否自动进入 17，以及补发 17 的必要性。
2. 记录静止、减速和外部控制时的速度分布，校准静止容差，核实趴下与连续切换步态的拒绝条件。
3. 核对排队、起立过渡、速度换通道及退出期间的停止时序，检查急停、心跳中断、DDS 断开和恢复后的运动许可。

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

## Lights

The standalone `lights` actuator card is registered on both Lynx M20 Standard
and Pro variants. Because native `basic_server` command `1101/2` always writes
both lamps together (`{"Front": 0|1, "Back": 0|1}`) and M20 Pro firmware
provides no verified lamp readback (`1002/5` returns `ErrorCode: 57347`), the
card exposes two required switch dropdowns directly without an extra `action`
field:

- `front`: `"off"` or `"on"` (default `"off"`)
- `rear`: `"off"` or `"on"` (default `"off"`)

Responses preserve the native reply, classify `acknowledged` (only on explicit
zero `ErrorCode`), `rejected`, `unconfirmed` (timeout, transport error, or
missing result), `invalid_reply`, or `disabled` (when `basic_server.enabled` is
`false`), and always report `physical_state_confirmed: false`. Card lifecycle
calls (`start`, `info`, `stop`) return `ready`/`idle` without transmitting lamp
commands.

**Breaking change:** the `device` card no longer exposes or dispatches `lights`,
`front`, or `rear`, and the switch values changed from booleans to `"off"`/`"on"`.
A canvas or Solution that switched lamps through `device` fails with
`Unsupported device action: lights` after upgrading; replace that step with the
standalone `lights` card. See
`acceptance/basic-lights.md` for hardware acceptance checks.

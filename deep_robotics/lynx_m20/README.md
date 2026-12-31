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
- 照明灯：独立 `lights` Actuator 卡片（Standard / Pro 均注册），直接提供 `front` 和 `rear` 两个 `off`/`on` 开关参数（无额外 `action` 选择栏），下发原生 `basic_server` 命令 `1101/2`；详见下文 [Lights](#lights)。
- 休眠：独立 `hibernation` Actuator 卡片（Standard / Pro 均注册），支持进入休眠和唤醒。进入休眠前自动检查条件。详见下文 [休眠](#休眠)。
- 设备状态：16 关节反馈、双电池和温度。
- `imu` 将 `/IMU` 的姿态、角速度和线加速度等字段以 `data/json` 发布到 `/<ns>/lynx_m20/imu`。
- **Standard 和 Pro** 的 `joints` 在 `/<ns>/lynx_m20/state/joints` 输出 `sensor/skeleton`，画布通过 `model` 加载骨架。原始关节 JSON 请从聚合状态 `state.joints` 读取。
- 关节优先按名称匹配。仅当 `data_id` 完整覆盖 0–15 或 1–16 时按编号补全。仅对 16 个名称均为四空格、编号均为 0 的 SDK 占位帧按数组顺序映射。无法确认的角度输出 `null`。`stream_status.joints` 的 `age_s` 是原始关节数据接收时长，转换失败标记 `invalid`，发布失败标记 `publish_error`。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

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

除休眠卡流程外，骨架与实机动态同步、Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需分别真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

## gas_sensor

M20 Pro 六气体只读卡。通过 GOS 原厂 gas-modbus 的 UDP 中继读取 CO、H₂S、CO₂、NOX（ppm）、O₂（%VOL）和 EX（%LEL）。中继地址由 `gas_sensor.host` 和 `gas_sensor.udp_port` 配置，默认 `127.0.0.1:8686`。卡片不直接访问串口，不写 Modbus 寄存器，不解释报警或校准状态。

- **输出**　通过 `/<ns>/lynx_m20/gas_sensor` 发布扁平 `data/json`。使用中继给出的工程量 `value`，不按 `magnification` 再次换算。六项显示统一保留两位小数并附单位（例如 `0.00 ppm` 和 `20.91 %VOL`），只影响显示，不表示测量精度。过期、无效或停止时显示 `—`，且 `fresh=false`。MCP 的 `info` 和默认工具调用另含 `topic_out`。卡片由生命周期管理，不提供模型业务动作。

- **注册**　与 `odometry`、`navigation` 一样仅在 Pro 上可用。市场清单对应默认 Standard 型号，Pro 工具以运行时 `tools/list` 为准。Pro 默认注册，缺省或空配置段兼容默认值。设置 `gas_sensor.enabled: false` 或环境变量 `M20_GAS_SENSOR_ENABLED=false` 可隐藏。非法配置段、模块加载、构造或发布器创建失败会记录日志并跳过本卡。共享 Bridge 启动失败仍由 Driver 处理。已保存的画布若引用缺失的工具，须先恢复该工具或调整画布。

- **授权**　原厂中继只保留最后一个接收端。确认现场独占后，才可在宿主 `/opt/phanthy-motus/.env` 设置 `M20_GAS_RELAY_EXCLUSIVE=true`。两个环境变量都由 `env_file` 提供，镜像切换后仍生效。变量缺失时使用 YAML 默认值；显式设置时去除首尾空白，忽略大小写，仅 `true` 生效。MCP 不能授权。未获独占授权时 `start` 不创建 socket，返回 `ready`，且与 `info` 和状态帧一样，通过 `error` 说明原因。只有采集启动后才返回 `running`，实际读数可用性看 `fresh`。

- **恢复与停止**　重复启动不重复登记。首次登记遇到拒绝或连接重置，或中继重启后静默时，沿用同一 socket 每 15 秒重登记。3 秒过期阈值基于现场亚秒级读数保守选取，15 秒为限频重试间隔，两者均非厂商保证。短时发布失败会撤销读数并保留接收端，等待新样本或重试失效帧。致命通信错误会保留原因并释放接收端，需要重新启动卡片。停止后发布 `idle` 并释放本地接收线程和 socket，保留共享 Bridge，不保证原厂端注销。停止未确认时应重试 `stop`，期间拒绝重启。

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

For a canvas or Solution that previously switched lamps through `device`, use
the standalone `lights` card with `"off"`/`"on"` switch values. See
`acceptance/basic-lights.md` for hardware acceptance checks.

## 休眠

通过 `config.yaml` 的 `basic_server` 连接机器人控制服务，在画布中添加 `hibernation` 执行卡。手动操作无需连线，默认选中 `Enter hibernation`。

| 画布操作 | MCP action | 使用方法 |
| --- | --- | --- |
| Enter hibernation | `hibernate` | 机器人必须已经停止、趴下并处于常规或辅助模式。驱动实时复检全部休眠条件，通过后以 `1101/6` 发送 `Sleep: true`。卡片不会替用户执行趴下或模式切换。失败时返回 JSON 中的 `reason`、`sleep_blockers` 和 `message`。 |
| Wake robot | `wake` | 直接以 `1101/6` 发送 `Sleep: false`，失败时返回 JSON 原因。 |

选择操作后点击执行。驱动使用 `1101/7` 自动回读，重试窗口为 2 秒。回读与目标一致时返回 `state: success`。失败时通过 JSON 的 `reason` 和 `message` 说明原因。

进程启动后的第一条底盘命令会先读取 `1101/7`，确认设备已唤醒才放行。休眠期间或休眠结果不明确时，驱动限制新的底盘运动、导航目标和充电进出桩。重试底盘命令时会重新读取 `1101/7`，观察到 `Sleep: 0` 后解除互锁。停止运动、软急停和取消导航仍可用，拒绝命令时会发布 `motion_command_blocked` 事件。灯光使用独立资源，实际效果以设备反馈为准。充电异常复位 `reset` 可在休眠互锁期间执行，仍需等待正在执行的底盘命令结束。重新执行 `wake` 并回读确认唤醒后，驱动解除互锁。后续手动休眠会读取新的模式反馈。

原 `device` 卡的 `sleep` 和 `wake` 分别迁移为 `hibernation` 的 `hibernate` 和 `wake`。模式切换、自动休眠和独立休眠查询已移除。旧画布需要通过机器人端切换 `ControlUsageMode`。协议字段见[云深处 M20 模式接口](https://developer.deeprobotics.cn/docs/m20/interfaces/device/mode/)。

`0.05 m/s` 是用于判断线速度静止的保守工程阈值，`0.05 rad/s` 是用于判断角速度静止的保守工程阈值。`2 秒` 是同步回读的固定重试窗口，两者都不是供应商硬件测量值。M20 Pro 的导航状态 `0` 表示空闲、`4` 表示完成，`0x2300` 表示单点任务完成，`0x2302` 表示任务取消。来源是云深处 M20 导航任务接口。

M20 Pro 真机测试由作者报告已通过休眠卡流程。后续共享运动互锁的代码变更仍应在 M20 Pro 上复测运动、导航与休眠之间的切换。仓库中的离线回归和协议回读测试也已通过。

### M20 Pro 多点巡检 patrol_task

仅在 M20_MODEL_VARIANT=pro 下注册。保持 basic_server 可用，人工确认地图、定位、导航模式、站立状态和急停，独占控制端。先在隔离空场验证低速单点，确认停机手段后再测试多点。以下调用会实发移动指令。

#### 遥控标点（无需填写坐标）

1. 在当前地图上用遥控器走到 A，调整朝向，停稳并等待定位推送更新。在 patrol_task 选择「记录当前位置」（mark_here），点执行。对 B、C 等点重复操作。常规模式和导航模式均能标点，记录时不发运动指令。
2. 「查看状态与标点」（status）中的 marks 按顺序显示名称、x、y、yaw。误标可选「撤销最后一点」（undo_mark）或「清空标点」（clear_marks）。最多 26 点，相邻点间距至少 0.15 m。标点仅保留在当前驱动进程，切换地图、重设定位后请清空重录。协议未提供可核实的地图标识，卡片无法自动核对地图。
3. 切到导航模式，保持站立、静止、定位正常和独占控制。选「按标点巡检」（run_marked），选择单程（one_way）或往返（round_trip），核对地图和路径后选 confirmed，点击执行会立即移动。按低速、自主导航、开启避障运行。任务运行、暂停或取消未确认时不能编辑标点。
4. 单程依次到 A、B、C，往返到 A、B、C、B、A，每点保留记录时的朝向。若当前距离 A 小于 0.15 m 则跳过首次 A。若从最后标记的 B 启动两点往返，会先到 A，再到 B，最后回 A。route_names 对应实际下发顺序，index 从 0 开始。往返只约束航点顺序，不保证沿相同轨迹返回。

#### 手动输入航点

PM 画布默认选中 status。选 run_patrol，在 waypoints_json 粘贴航点数组（只填下例中方括号及其内容），核对地图坐标和路径后点击执行。画布保留 start 作为系统动作，不显示在下拉框中。暂停、继续和取消分别选 pause、resume、cancel 后执行。

直接调用 MCP 时仍可用 start 和原生 waypoints 数组，例如：

```json
{"action":"start","waypoints":[{"x":1,"y":0,"yaw":0,"point_type":0,"gait":"agile_flat","speed":1,"manner":0,"obs_mode":0,"nav_mode":1,"timeout":60},{"x":2,"y":0,"yaw":1.57,"speed":1}]}
```

x/y 单位米，yaw 弧度。默认任务点 1、平地 agile_flat、正常速度 0、前进 0、避障开启 0、自主导航 1、每次下发默认超时 120 秒，允许范围为 (0, 600] 秒。JSON 和 MCP 数组最多输入 26 点，标点往返可展开至 51 点。可选 agile_stairs、低速 1 / 高速 2、倒退 1、关闭避障 1、直线导航 0。当前版本仅接受过渡点 0 和任务点 1，拒绝充电点 3。

status 和 /<namespace>/lynx_m20/patrol_task/state 返回零基 index、state、原始 status/error_code、results、reason。无航点 start 返回 ready，stop 在确认停止后返回 idle，停止未确认时仍返回失败详情。pause 取消并核实停止，resume 从当前点重新计时下发，cancel 终止。巡检正在控制底盘时，导航卡取消也会终止巡检并返回巡检状态。暂停后导航卡取消只针对独立导航，保留巡检进度。要放弃暂停任务，请在巡检卡终止。

标点及按标点启动沿用平移合速度 0.08 m/s、偏航角速度 0.1 rad/s 的工程容差，未经硬件标定。休眠使用独立阈值。

巡检声明 base、map 资源。run_marked、run_patrol、带航点的 start 及 resume 成功下发后返回独立 action_id。通过 ACP 回报 completed、cancelled（含暂停）或 error。暂停保留路线，继续时创建新 ID。调度超时 15900 秒覆盖 26 × 600 秒及通信余量，单点超时仍独立生效。实时进度可读上述状态话题。中断绑定 on_interrupt_patrol_pause、on_interrupt_patrol_cancel、on_interrupt_all（终止）、on_interrupt_m20_navigation（导航取消）和 on_interrupt_m20_estop（软急停）。

暂停或取消请求在等待巡检锁前登记。若正在查询状态，查询返回后优先处理中断，跳过下一目标的下发。原生请求共享 TCP 通道，登记请求不代表设备已停止。取消应答缺少 ErrorCode 时保留互锁。stop_unconfirmed=true 时禁止重启，需现场确认安全并重试 cancel。

读取 1002/6、1002/7 推送，独立调用 1003/1、1007/1、1004/1，不调用其他卡。先观察执行态再接受完成，短距离可能错过执行态而超时。250 ms 为轮询间隔，网络阻塞会延长响应。异常时尝试取消，不能替代硬急停。进程内互斥不覆盖外部控制端。实机待核验 BasicStatus、定位、任务应答时序、暂停重发与制动。

#### Patrol real-machine protocol compatibility

M20 Pro firmware returned ErrorCode 57347 for a direct 1002/6 status query.
The patrol controller therefore uses fresh, timestamped 1002/6 BasicStatus and
1002/7 NavStatus/LocationStatus pushes for admission, localization and stop
confirmation. An unsupported query response does not refresh the genuine push
cache; disconnect invalidates it. Navigation remains blocked on stale reports,
invalid localization, E-stop, charging, non-navigation mode, or prior nonzero
navigation error. Patrol accepts task or transition points, not charging points.


2026-12-27 机上测试发现，1003/1 可在机器人执行移动后仍未同步应答。巡检每点仅发送一次，独立轮询 1007/1，观察执行态后才接受完成。上一点完成后若 1002/7 仍报告行进，则复查 1007/1，确认可用才交接。临时加载源码在低速直线、避障开启下连续完成两个 0.32 m 目标。未覆盖正式镜像、画布调用、暂停恢复和硬急停。

巡检的每次新航点写入也通过上游休眠/底盘互锁，巡检进行中拒绝休眠与其他底盘运动；支持现场唤醒及原巡检取消、急停流程。与新休眠卡及气体卡的组合仍需同版本实机验收。


### 巡检镜像与验收

M20 镜像使用显式文件列表。Dockerfile 的 COPY 包含 Pro 注册所需的 patrol_task.py，沿用原有基础镜像和依赖。见[巡检真机验收记录](acceptance/patrol.md)。

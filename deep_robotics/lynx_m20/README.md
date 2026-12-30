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
- 选配自主充电：已启用的 Pro 支持开始、退出和异常强制复位；Standard 暂仅保留退出。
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

进程启动后的第一条底盘命令会先读取 `1101/7`，确认设备已唤醒才放行。休眠期间或休眠结果不明确时，驱动限制新的底盘运动、导航目标和充电进出桩。重试底盘命令时会重新读取 `1101/7`，观察到 `Sleep: 0` 后解除互锁。停止运动、软急停和取消导航仍可用，拒绝命令时会发布 `motion_command_blocked` 事件。灯光使用独立资源，实际效果以设备反馈为准。已启用的 Pro 充电异常复位 `reset` 可在休眠互锁期间经现场确认及控制器检查执行，仍需等待正在执行的底盘命令结束；Standard 暂不提供复位。重新执行 `wake` 并回读确认唤醒后，驱动解除互锁。后续手动休眠会读取新的模式反馈。

原 `device` 卡的 `sleep` 和 `wake` 分别迁移为 `hibernation` 的 `hibernate` 和 `wake`。模式切换、自动休眠和独立休眠查询已移除。旧画布需要通过机器人端切换 `ControlUsageMode`。协议字段见[云深处 M20 模式接口](https://developer.deeprobotics.cn/docs/m20/interfaces/device/mode/)。

`0.05 m/s` 是用于判断线速度静止的保守工程阈值，`0.05 rad/s` 是用于判断角速度静止的保守工程阈值。`2 秒` 是同步回读的固定重试窗口，两者都不是供应商硬件测量值。M20 Pro 的导航状态 `0` 表示空闲、`4` 表示完成，`0x2300` 表示单点任务完成，`0x2302` 表示任务取消。来源是云深处 M20 导航任务接口。

M20 Pro 真机测试由作者报告已通过休眠卡流程。后续共享运动互锁的代码变更仍应在 M20 Pro 上复测运动、导航与休眠之间的切换。仓库中的离线回归和协议回读测试也已通过。

## M20 Pro 桩前自动充电

设置 `M20_MODEL_VARIANT=pro`。内置配置默认 `enabled: false`、`current_sign: 0`。启用 basic_server 后，卡片显示动作列表，但未启用时只允许查询和配置。打开画布和应用配置均不触发运动。

1. 选择 `status` 核对当前 `enabled` 与 `current_sign`。选择 `configure` 打开卡内参数表单。
2. 逐台核实充电电流，正向选 `1`，负向选 `-1`，未标定的 `0` 不能启用。确认现场监护、独占控制、底盘空闲及急停可用后勾选 `enabled` 和 `confirm` 并执行。用 `status` 回读。配置由本驱动实例共享，重启后恢复部署文件配置。
3. 停用时取消勾选 `enabled`，勾选 `confirm` 并执行。底盘忙或本地急停锁存时禁止更改。停用不会停止运动或退桩。

部署前须逐台核实 BMS 充电电流极性。正向电流仅在团队一台 M20 Pro 上测得，负向充电的设备须设置 `current_sign: -1`。`current_sign: 0` 会阻止进桩。若无法确认极性、现场监督或独占控制，请在部署前设置 `auto_charge.enabled: false`。动作仍须通过底盘检查，确认参数无法独立验证操作员身份。

Pro 的 `charging.start_charging`（TCP 和 ROS 2）与 `auto_charge.dock` 共用确认和底盘检查，均须显式传 `confirm_at_dock=true`。该卡与电池卡共用一个 BMS 订阅，隐藏电池卡仍可确认充电。订阅失败时，自动充电卡会提示故障，禁止进桩，退桩和恢复操作仍需通过反馈检查。

关闭 `auto_charge.enabled` 或 `basic_server.enabled` 时，Pro 的 `auto_charge` 仍在 `base` 分组，停用时不发布状态。仅在 basic_server 关闭时隐藏配置及运动动作。`info/start` 返回 `state=ready` 和 `ready=false`，表示卡片可用、动作未启用。此时旧卡 `charging` 仅提供退桩，直接调用进桩或复位也会被拒绝。运动卡仍独立发送原厂软急停，直充控制器不设置本地软急停锁存。Standard 不注册直充卡，旧卡仅提供退桩。

**默认配置下的互锁。** Pro 启用 `basic_server` 后，即使未启用直充、未标定电流或未接入 BMS，驱动也会检查 `1002/6`。收到 `Charge=1/2/3` 后，进桩、充电、退桩期间均限制底盘运动。最后一次非空闲反馈过期或断线时继续互锁。未启用直充时，确认后方净空后可通过 `charging.stop_charging` 申请退桩，TCP 和 ROS 2 均检查底盘与导航反馈。关闭 `basic_server` 后没有这项推送保护，旧卡退桩可用性取决于所选通道。

**反馈中断。** 受保护的退桩和复位要求最近 3 秒内同时收到 `1002/6` 和 `1002/7`。任一推送缺失或过期时，错误会指出对应编号，驱动不下发指令。请检查 `basic_server` 连接，等待两路推送恢复，现场核实底盘状态。启用直充后，旧卡 `charging.reset` 同样要求 `confirm=true`。

- `dock` 必须显式传入 `confirm_at_dock=true` 请求进桩。请先确认机器人已在反光柱桩前站立、通道清空、现场独占控制且急停可用。机器人须已唤醒，处于手动或导航模式，导航空闲或已完成，且无其他运动。启动卡片不会触发进桩，驱动不规划路线、不自动重试。
- 进桩启动等待阈值为 60 秒（驱动工程值，非厂商时限）。从发送指令开始计时，若一直未观察到进桩，且 60 秒后收到的新鲜基础状态仍为 `Charge=0`，则进入 `unknown` 并保持底盘互锁。超时不会停止机器人或自动重发指令。现场确认机器人空闲后，使用 `reset` 并传 `confirm=true`，等待复位后的新空闲反馈。若反馈始终无法确认空闲，`reset_request` 保持互锁，不自动重发或解除；现场先核实控制器与底盘真实状态，再决定维护恢复方式。若随后已开始进桩或充电，禁止复位，需退桩时先确认后方净空再使用 `cancel`。已观察到进桩的流程不受此启动时限约束。
- 急停恢复有两种用法。仅传 `{"action":"rearm","confirm":true}` 保持原行为，只清除本驱动的软急停标记，不移动。遥控器急停可能没有本地标记。两种用法都不能解除硬件急停。
- 同时起立会产生实际运动。现场人员先解除急停，确认姿态正常、周围净空、独占控制且急停可用，再调用 `{"action":"rearm","confirm":true,"stand":true}`。仅允许清醒、未充电、导航空闲或已完成、无其他运动的 Pro 在手动或导航模式下从状态 0、3、4 请求原生起立。状态 2 时拒绝，状态 17 时不重复发送。参见[厂商运动状态接口](https://developer.deeprobotics.cn/docs/m20/interfaces/control/state/)。
- `stand_requested=true` 只表示已请求起立。轮询 `status`，从 `standing_up` 收到本次请求后的新反馈 `MotionState=17` 才回到 `idle`。10 秒未确认、通信异常或再次急停时保持互锁，现场检查，不自动重试。起立不自动进桩，进桩仍须独立确认。桩上恢复请勿选起立。
- 起立的 10 秒是驱动等待反馈的工程上限，不是厂商保证的制动时间。2026-12-29 实测一次约 3.77 秒，低于此上限；该单次记录不能证明所有姿态和设备均可在 10 秒内完成。
- 进桩、充电、退桩或复位期间若仅因 1002/6 或 1002/7 推送过期进入 `unknown`，保持底盘互锁，恢复新鲜反馈后重新检查原阶段，不重发命令。未确认的写入、起立异常或安全故障不走该自动恢复路径。
- 回执不明且现场确认已空闲时，调用 `reset` 并传 `confirm=true`。确认导航空闲或已完成、Charge=0 且反馈晚于上次请求后才发送原厂复位。收到复位后的新空闲反馈才释放互锁。重启定时器不解除互锁。
- `cancel` 与原 `charging.stop_charging` 共用退桩检查。进桩中或充电中（`Charge=1/2`）可以从任一入口退桩，包括遥控器发起的充电。旧卡保留原生 TCP 和 ROS 2 两种传输。收到回执或发布成功仅表示指令已提交，退桩中（`Charge=3`）不会重复下发。启用时旧卡此分支返回阶段状态，实际发送时保留 TCP 回执或 ROS 2 发布结果。
- 充电互锁拦截底盘请求时，驱动在 `/<namespace>/lynx_m20/motion_events` 发布 `motion_command_blocked` 事件并标记 `reason=charging`，工具回执同样返回 `reason=charging`，与底盘命令锁占用的 `reason=chassis_busy` 区分。新的空闲反馈确认退桩前，底盘互锁会拒绝新的运动、导航目标、定位初始化、进桩和休眠。停止运动、软急停、取消导航和只读查询仍可用。指令结果不明确（`unknown`）时请现场检查机器人，勿盲目重试。

如果外部进桩发生在速度流启动之后，驱动在下一次续发前发现充电互锁时，会沿原通道发送三帧零速、清除当前速度流，并发布 `motion_stopped`（`reason=charging`）。解锁后不会自动恢复旧指令。该事件仅表示驱动停止续发，实际运动状态仍需现场核实。

两张卡在注册时接收同一个驱动层 `ChargingController`，共用反馈、互锁和最终写入检查。`auto_charge` 管理状态发布和定时器，旧卡 `charging` 保留原有回执格式。两张卡互不调用工具。

**时间窗口依据**　[历史验收记录](acceptance/auto-charge.md)和[同版复测](https://github.com/4paradigm/phanthymotus-driver/pull/1058#issuecomment-8189048872)中，`224768d4` 从进桩请求到确认充电约 36.55 和 39.08 秒。这是完整流程耗时。驱动为首次进桩反馈预留 60 秒，较这两次完整流程仍多约 21 至 23 秒，减少慢启动时误触发人工复位。已开始进桩后不再应用该时限。两次起立阶段日志约 3.60 和 3.77 秒，10 秒确认窗口约为较慢一次的 2.65 倍，为姿态变化和反馈延迟留出余量。两项都是基于少量历史观测选择的工程阈值，未经全机型验证。

控制器状态的时效阈值固定为 3 秒，按约 1 Hz 推送、容许约三个周期设置。电流证据使用共享 BMS 快照和 `battery.stale_after_s`（默认 3 秒）。调高电池阈值不会放宽底盘指令检查。实测 BMS 接收间隔可达 6.53 秒，期间可能显示 `evidence_lost`。电流极性配置反向时，持续充电也可能停留在 `verifying`。

按[厂商导航任务接口](https://developer.deeprobotics.cn/docs/m20/interfaces/navigation/task/)，回充卡接受新鲜的导航空闲（0）和导航完成（4）反馈。尚未收到新导航指令之后的反馈时，仍禁止进桩。底盘命令占锁时，`status` 返回 `busy=true`、`phase=unknown`、空的 `reports` 和 `currents_a`，`battery_age_s` 为 null，请稍后重查。解除急停后，若此前下发的动作结果未确认，`rearm` 保留互锁并提示现场检查。

软急停锁存与起立、回充命令的最后检查及发送共用互斥锁。先锁存的软急停会阻止写入。若写入已经开始，软急停须等待写入结束，不能撤回已发出的指令。等待 TCP 回执期间不占用软急停锁，但同一 TCP 连接仍需串行处理。软件急停不能替代硬件急停。

2 Hz 状态话题不再附带原始控制器报文。需要逐帧诊断时，通过 `status` 查询 `reports` 中的最新报文及其时效。

画布的 `stop` 只返回生命周期状态，不会停止底盘运动，定时器和底盘互锁继续运行。退出充电请使用 `cancel`。卡片仅支持桩前直充，不再返回无分支用途的 `mode` 字段；旧画布如读取该字段，应改用卡片名称或 `phase`。`attempt` 仅标识本轮是否发起过进桩（0 或 1），不统计重试。

进桩回执只表示请求被受理。当前接口未提供异步完成回调，调用方不可在回执后立即启动下一条底盘动作。驱动通过标准输出记录阶段切换，每轮首次确认充电时打印一次，避免电流证据反复丢失和恢复时刷屏。调用方须轮询 `status` 或订阅状态话题，直到看到 `phase=charging` 才能确认充电。遥控器进桩后如最后的非空闲反馈过期或断线，卡片报告 `unknown` 和时效错误，保留底盘互锁，等待新反馈。参见[实机验证记录表](acceptance/auto-charge.md)。

每 0.5 秒发布 `/<namespace>/lynx_m20/auto_charge/state`，也可通过 `status` 读取。仅当 `Charge=2` 且新鲜的电池净电流方向正确时上报 `charging`。充电证据失效会显示 `evidence_lost`，进桩后未确认充电就回到空闲会显示 `ended` 和错误信息。

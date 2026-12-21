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
- 照明灯：独立 `lights` Actuator 卡片（Standard / Pro 均注册），直接提供 `front` 和 `rear` 两个 `off`/`on` 开关参数（无额外 `action` 选择栏），下发原生 `basic_server` 命令 `1101/2`；详见下文 [Lights](#lights)。
- 设备与状态：常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池、温度和错误列表（使用模式与休眠管理使用 `loco` 卡，灯光控制使用 `lights` 卡）。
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

Existing canvases or Solutions that call `device` for lamp control should
use the standalone `lights` card with `"off"`/`"on"` switches. See
`acceptance/basic-lights.md` for hardware acceptance checks.

## 使用模式与休眠管理（`loco`）

山猫 M20 标准版和 Pro 均可在画布上单独使用这张执行卡（声明 `x-is-dangerous: true`
与底盘共享资源 `x-resource: "base"`）。该卡专注**使用模式切换、休眠条件检查与休眠管理**，
不接管 `motion` 底盘速度/步态控制，也不改动 `motion_info` / `motion_events` 遥测卡。
升级后，请将画布和 Solution 中原有的 `device` 模式切换与休眠操作改用 `loco`。MCP 调用也使用
`loco`，切换模式、休眠、唤醒及设置自动休眠均须传布尔值 `confirm=true`。首次打开时默认选择**检查休眠条件（只读）**。执行后只查看本地记录，
不向机器人发指令。结果开头的 `state` 和 `message` 给出判断和下一步。灯光控制请使用独立的 `lights` 卡。

| 画布操作 | MCP action | 填写和验证 |
| --- | --- | --- |
| 检查休眠条件（只读） | `check` | 无需填参。查看最近上报的 `actual_mode`、`mode_switch_ready`、`sleep_ready` 和全部 `sleep_blockers`。MCP `info` 返回相同信息。 |
| 切换使用模式 | `mode` | 从 `mode` 下拉框选择常规（`normal`）、导航（`navigation`）或辅助（`assist`）。底盘静止后选择“确认执行所选操作”。收到成功应答后自动等待最多 3 秒，对照 `actual_mode` 核实切换结果。 |
| 查询休眠状态 | `sleep_status` | 保留“仅查询”并执行。通过 `1101/7` 读取休眠、自动休眠开关和时长。 |
| 进入休眠 | `sleep` | 先检查休眠条件，确认机器人静止、已趴下并退出导航。可选 `wait_confirm_s`（0–15 秒）自动轮询确认。 |
| 唤醒机器人 | `wake` | 确认周围安全后执行，可设置 `wait_confirm_s` 或随后手动查询休眠状态。 |
| 设置自动休眠 | `auto_sleep` | 选择开启或关闭。开启时填写 5 至 30 的整数分钟数，留空为 5。关闭时忽略时长。可选 `wait_confirm_s` 自动轮询确认。 |

### 操作示例

将自动休眠设为 15 分钟时，选择“设置自动休眠” → “开启自动休眠”，在
`minutes` 填 `15`。核对参数和现场条件，选择“确认执行所选操作”，再点执行
（默认 `wait_confirm_s=0` 立即返回；若填入 `3` 或 `5` 秒，将在单次调用内自动轮询 `1101/7` 直到确认或超时）。
手动核对时选择“查询休眠状态” → “仅查询”，检查 `state=confirmed`、
`auto_sleep=true` 和 `auto_sleep_minutes=15`。切换动作后请重新核对确认选项，
画布可能保留上次选择。

### 回执和保护条件

- 休眠、唤醒和自动休眠设置共用 `1101/6`，只有布尔值 `confirm=true` 才发送。
  进入休眠还要求已启用 `basic_server`、无活跃速度流、`/MOTION_INFO` 新鲜实测速度静止（`|vel| <= 0.05`）、
  无待确认操作、本卡无导航或模式不明记录，且最近 3 秒内（`0 <= age_s <= 3.0`）收到 `/MOTION_INFO` 的趴下反馈（`state=4`）。
- 切换模式与进入休眠均要求底盘无活跃速度流、无待确认休眠操作，且最近 3 秒内收到的三轴速度均为有效数值，绝对值均不超过 0.05。切换模式无需趴下。
- Pro 的 `check` 仅检查本地条件。执行模式切换或休眠前还会查询导航状态（`1007/1`），只有确认空闲或已结束才继续，并再次检查运动反馈。导航中、暂停、未知或超时均拦截。
- 休眠类写入待核实或已确认处于休眠时，拒绝新运动和导航目标。唤醒后查询 `sleep_status` 确认已醒。底盘忙时新运动请求直接返回 `chassis_busy`，不排队。停止、软急停、查询和取消导航不受此限制。
- 模式切换使用 `1101/5`。`last_mode` 记录上次成功应答的请求。驱动复用心跳链路，从应答后的 `1002/6` 基础状态上报读取 `ControlUsageMode`。只有实际值与目标一致才返回 `state=confirmed` 和 `physical_state_confirmed=true`。
- 从休眠回读到已唤醒时，按[设备协议](https://developer.deeprobotics.cn/docs/m20/interfaces/device/mode/)等待新的常规模式上报。`last_mode` 保留上次切换记录。收到新上报前，`actual_mode` 为 `null`，手动休眠保持受限。
- 等待超时保留 `acknowledged` 和 `physical_state_confirmed=false`。点击「检查休眠条件」即可查看最新 `actual_mode`，无需重复下发。上报缺失、无效或超过 3 秒时显示 `null`。模式切换未核实时阻止休眠。若写入本身超时或应答无效，先核对设备状态，待通信恢复后再确认常规或辅助模式。
- 休眠相关写入返回 `acknowledged`、`unconfirmed` 或 `invalid_reply` 时，
  `pending_action` 会阻止重复写入与模式切换。`rejected` 和 `disabled` 不产生待确认操作。
  查询结果与目标一致（或在 `wait_confirm_s` 内轮询匹配）时自动解除限制；若 `wait_confirm_s` 超时未核实，仍保留 `pending_action` 并附带 `confirmation_timed_out=true` 与 `last_status`。
- 只有在现场已核实上次指令未生效且回读字段齐全时，才选择“核实后解除待确认限制”
  （`clear_pending=true`）。`pending_cleared` 仅解除本地限制，不撤销设备指令。
  查询失败、休眠状态返回码异常或缺少目标字段时仍保留限制。

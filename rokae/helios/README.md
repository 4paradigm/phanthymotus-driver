# ROKAE Helios-2.1 状态卡片

通过现有 iNex 和底盘 WebSocket 读取 20 轴关节及双电池状态，并按需读取上半身 RGB 相机。传感器卡可独立开始、停止。配置 iNex 控制地址后可运行双轴头部动作。

| 工具 | 类型 | 输出 |
|---|---|---|
| `joints` | sensor | 关节骨架和逐轴状态，默认 10 Hz |
| `battery` | sensor | 两块电池状态，默认 1 Hz |
| `camera_rgb` | sensor，支持多实例 | 选择一路彩色相机，标准 JPEG / FPS 视图，默认 15 fps |
| `model` | resource | 运行时读取本机 iNex 的 URDF，骨架渲染器自动调用 |
| `head_gesture` | actuator | 点头、摇头、左右观察、回正和取消，结果在画布卡片内查看 |

## 数据与单位

`joints` 只发布一条流 `/rokae_helios/state/joints`（`sensor/skeleton`）：每轴 `q`（rad）、`dq`（rad/s）、`motor_torque_nm`、`gravity_torque_nm`（Nm），按名称匹配 URDF；另含连接状态 `state` / `available`、`message`、数据年龄、接收时间和 `torque_status`。

| iNex `joint/state` 分组 | URDF 关节 | 轴数 |
|---|---|---|
| `pos.left_arm` | `left_joint_1..7` | 7 |
| `pos.right_arm` | `right_joint_1..7` | 7 |
| `pos.waist` | `body_joint_1..4` | 4 |
| `pos.head` | `head_joint_1..2` | 2 |

位置保持厂家原始弧度值，不改零位、符号或限位。独立 `joint/scope` 流提供电机反馈力矩和模型重力矩，单位 Nm；头部未报告重力矩时为 null。两路流分别判断过期，不宣称同步采样。电机反馈不是关节力矩传感器读数，尚未通过实际加载校验，详见 [TORQUE_INTERFACE.md](TORQUE_INTERFACE.md)。

`battery` 发布 `/rokae_helios/state/battery`（`data/json`），从底盘 `UiDatagram.robot_base.data_pool.multi_battery_info` 解码。输出采用与 G1 电池卡相同的扁平写法：所有值都是顶层字段，每块电池以 `battery_1_` / `battery_2_` 为前缀。官方 Core 的日志视图每个字段一行，监控页"最新"模式每个字段一格。示例（数值仅作格式说明）：

```json
{"battery_1_soc": 98, "battery_1_voltage": 53.26, "battery_1_current": 0,
 "battery_1_cell_vol_min": 3.515, "battery_1_cell_vol_max": 3.589,
 "battery_1_temperature_min": 25, "battery_1_temperature_max": 25, "battery_1_cycle": 10,
 "battery_1_remaining_capacity": 17346, "battery_1_full_charge_capacity": 17700, "battery_1_state": "online",
 "battery_2_soc": 98, "...": "battery_2_* 同上",
 "state": "online", "message": "两块电池状态正常", "age_ms": 250, "timestamp_ms": 1795165967411}
```

| 字段 | 单位 / 含义 |
|---|---|
| `battery_1_*` / `battery_2_*` | 前缀为厂家编号 1 / 2，尚未核对物理左右位置 |
| `battery_N_soc` | %；0 是有效数值 |
| `battery_N_voltage` | 总电压 V，由原始 mV 换算 |
| `battery_N_current` | 原始电流 mA，保留符号；不据此推断充放电 |
| `battery_N_cell_vol_min` / `_max` | 单体电压范围，V |
| `battery_N_temperature_min` / `_max` | 当前帧 BMS 最低 / 最高传感器温度，°C |
| `battery_N_cycle` | 循环次数 |
| `battery_N_remaining_capacity` / `battery_N_full_charge_capacity` | 剩余 / 当前满充容量，mAh，不是设计容量 |
| `battery_N_state` | `online`、`not_reported`、`invalid_soc`，或整体停止/过期状态 |
| `state` / `message` | 整体状态：`online`（两块有效）、`partial`（仅一块）、`idle`、`stale`、`reconnecting` 等 |
| `age_ms` | 距离最近一次有效电池报文的毫秒数 |

缺失值保留 null，不补零。不推断 SOH、设计容量或充电状态。单体电压尺度依据实机原始值和总压一致性，仍需厂家明确单位确认。BMS 版本字符串仍会解析校验，但不再发布。协议、来源及限制见 [BATTERY_INTERFACE.md](BATTERY_INTERFACE.md)。

关节默认 1 秒、电池默认 3 秒无有效报文即过期。断线、无效、过期或停止时清空相应数据；无关报文不刷新有效期。关节流的 `received_at_ms` 是 Driver 接收时间；`timestamp_ms` 是发布时刻。没有厂家采样时间，无法仅凭接收计数排除控制器内部数据冻结。

## 画布与 Core 前端

在卡片共享配置中保存状态地址，再将 `joints` 和 `battery` 加入画布并启动。`model` 无需单独运行；首次请求时读取同一 iNex 地址的 `/api/robot_3d_model` 及其同源 `urdf_url`，核对 20 轴名称后在进程内缓存。没有把厂家模型打入镜像。模型服务暂不可用时明确返回错误，不影响关节和电池订阅启动。监控页从 `joints` 自动生成骨架。

官方 Core 无需修改即可使用：监控页按真实 Driver ID 读取 URDF 显示骨架，电池在日志视图每字段一行、"最新"模式每字段一格。已知差异：

- 官方骨架把 URDF 中全部连杆画成线段，包括头部 4 个相机、胸部深度相机和 4 个轮子的固定安装坐标；关节姿态本身取自实时数据。
- 厂家模型中 `head_link_2` 的坐标原点偏离头部中线 33 mm，使对称安装的头部相机连线看起来不对称。`model` 下发前把该原点沿 `head_joint_2` 的转轴（y）平移回中线，并对其子连杆和自身 visual/collision/inertial 做同量补偿：转轴、各相机的实际位置和运动学均不变。头部显示为正面上下两个相机（眼部深度相机、下巴 RGB）在中线、背面两个相机左右对称。模型不满足"绕 y 轴、无旋转偏置"条件时原样下发。
- 配置页"查看数据流"面板在官方 Core 中不读取 Driver 模型，显示的是通用默认人形，应以监控页为准。

`4paradigm/phanthymotus` 中另有可选的 Helios 显示适配分支（MCP ID 传递、URDF RPY 顺序修复、取景和人形外观），需单独评审，不是本 Driver 运行的前提。通用骨架可能保留失联前姿态，应结合骨架消息中的 `available` / `state` 判断在线状态。

## 配置

默认读取上身 `ws://192.168.0.161:8888/ws` 及底盘 `ws://192.168.0.100/ws/AGVInfo`。可通过共享配置 `state_url` / `battery_state_url`，或环境变量 `HELIOS_STATE_URL` / `HELIOS_BATTERY_STATE_URL` 覆盖。地址字段声明为敏感配置，避免打包 Solution 时公开私有地址。

`config.yaml` 控制发布、过期、连接和重连时间。MCP 仅监听 `127.0.0.1:15747`，ROS domain 42，复用 `common/vendor_runtime.py` 注册到 Core。关节和电池的 WebSocket 连接只订阅状态。

### 头部动作

驱动通过机载 iNex 运行时执行动作。头部卡使用机器人宿主机预装的 iNexus Client SDK 1.0.3 ARM64（Python 3.10），在首次执行动作时加载并检查版本。SDK 缺失、版本不同或无法加载时，头部动作返回明确错误，其他卡片仍可使用。

在 Motus 左侧打开 `head_gesture` 的配置，选择「启用 iNex 头部控制」并保存。卡片通过本机 iNex WebSocket 申请操作权和读取安全反馈，默认地址为 `ws://127.0.0.1:8888/ws`，也可用 `HELIOS_HEAD_CONTROL_URL` 或 `config.yaml` 的 `head_control_url` 指定本机入口。SDK 负责读取限位、只给头部上电、下发位置目标和停止头部。选择「关闭」会禁止新动作并请求取消当前动作。

执行时，卡片先检查控制权、急停、关节位置模式、规划器状态和目标限位。需要上电时，只使能头部并等待反馈确认，再开始动作。等待每段运动到位期间，驱动使用控制器返回的令牌发送单点运动心跳。若 iNex 网页持有控制权，当前持有者须先释放。动作结束时驱动释放控制权，头部保持上电以供后续操作。

| 参数 | 范围 | 默认值 |
|---|---|---|
| `nod_amplitude` | 大于 0.5°，最高 40°，俯仰正向 | 12° |
| `shake_amplitude`、`scan_amplitude` | 大于 0.5°，每侧最高 90° | 25° |
| `speed` | 0.25–25°/s | 25°/s |
| `cycles` | 1–5 次，整数 | 2 |
| `scan_hold` | 每侧到位后停留 0.2–3 秒 | 1 秒 |

偏航与俯仰的标称范围分别为 −90° 至 90°、−30° 至 40°，取自 Helios 2.1 原厂 URDF。驱动在执行前通过 `robot/get_soft_limits` 读取本机当前软限位，与模型范围取交集，所有动作目标都必须在交集内。0.5° 是卡片的到位容差。速度上限取自 iNex 位置控制配置的 `head_joint_max_vel_deg_s`，对应 1%–100% 的速度比例。幅度、速度、次数和停留时间组合后预计超出单次执行时限时，卡片会拒绝该次动作。

执行 `nod`、`shake`、`scan` 或 `reset` 前，请确认头部周围安全，允许头部上电和运动，然后在画布的 `CONFIRM_MOTION` 字段输入 `true`。通过 MCP 调用时传入布尔值 `confirm_motion: true`。`cancel` 可直接执行。

`reset` 回到中位，`cancel` 取消正在执行的动作。动作受理后返回 `state: running`、`action_id`、按偏航和俯仰顺序排列的 `targets_deg` 以及 `speed_deg_s`。Core 按动作 ID 接收最终状态 `completed`、`error` 或 `cancelled`，执行失败时附带 `error` 原因。完整执行后头部回到中位。

## RGB 相机

`camera_rgb` 复用 G1 使用的 `image/jpeg` 通用渲染器，无需新 Core 补丁。在每张卡的实例配置中选择 `Camera`；可添加多张卡同时查看不同相机。五路上半身相机已通过短时并发采集测试，按现场确认的安装位置命名：胸部 RGB、头部 RGB（G300，640×400）与头前鱼眼、头后左鱼眼、头后右鱼眼（SHW3H，640×512），保持原始宽高比。

相机不随 Driver 启动自动打开，第一张引用该通道的卡启动时创建采集进程，最后一张停止时释放。相同通道的多张卡共享一个采集进程，停止一张不影响其他卡。每张卡使用独立且稳定的 ROS topic，切换相机后订阅地址不变。首帧校验通过才返回运行成功；设备被占用、无彩色帧或启动超时明确报错。

底盘前后两台 S10 相机不在选择器中：底盘配置当前 `read_rgb=0`，没有已验证的 RGB 数据源。此 Driver 不启用底盘 RGB、不重载避障感知、不把深度/红外画面当作 RGB。详细来源、采集约束及未完成事项见 [CAMERA_INTERFACE.md](CAMERA_INTERFACE.md)。

部署片段以只读方式绑定 `/dev`，但容器 cgroup 只放行五个彩色节点（字符设备 81:26、81:38、81:44、81:46、81:48）和 Tegra VI 采集通道（`capture-vi-channel`），深度、红外、元数据及其他视频节点一律拒绝打开。不再逐个映射 `/dev/video*`：开机时相机节点比 Docker 晚几秒出现，逐节点映射会让整个容器（含 joints/battery）启动失败。Tegra VI 的次设备号由设备树通道决定，重启后 videoN 编号变化也不变；代码启动时同时核对 sysfs 设备名称和设备号，两者都匹配才打开。若硬件或设备树改变导致设备号变化，更新部署规则与 `SOURCES` 再用 bot 镜像验证，不能放开为整个 81 主设备号或使用 privileged。`camera_publish_fps` 控制输出帧率，默认 15（允许 1～15，与 G1/Go2 采图帧率一致）；先丢帧再缩放编码，避免堆积历史帧。

## 本地验证

仓库根目录安装本 Driver 的 requirements 及 pytest 后执行：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=. python -m pytest -q tests/test_helios_joints.py tests/test_helios_battery.py tests/test_helios_torque.py tests/test_helios_model.py tests/test_helios_camera.py tests/test_helios_head_gesture.py
python scripts/check_service_yml.py rokae/helios
```

测试覆盖映射和单位、缺失和非有限值、独立过期、断线重连、停止再启动、握手取消、MCP 模型响应，以及电池连接不发送应用层控制消息。固定样本仅用于回归，不作为生产数据源。

## 构建与部署

使用仓库标准构建命令 `bash build.sh rokae/helios`，构建阶段无需 SDK 归档。Dockerfile 使用仓库通用的 `ros-base` 基础镜像，使用系统 Python 3 安装 aiohttp、PyYAML 和 Protobuf。镜像运行 Driver，构建时验证插件可以导入。

在机器人上按厂商交付方式安装 iNexus Client SDK 1.0.3 ARM64，并保留原始目录结构（含 `VERSION`、`lib/aarch64/` 和 `python/`）。部署默认从 `/opt/phanthy-motus/vendor/inex-sdk` 只读挂载到容器的 `/opt/helios/inex-sdk`。若 SDK 安装在其他目录，可在宿主机 Compose 项目 `.env` 中设置 `HELIOS_INEX_SDK_DIR` 并重新部署。SDK 与驱动镜像分别更新，其他卡片无需安装该 SDK。

`deploy/service.yml` 是标准 host 网络服务片段。Core 和 Driver 必须共享 loopback，并使用 domain 42 及同一 DDS loopback 配置。头部控制还需访问宿主机 loopback 上的 iNex 服务。容器以读写方式绑定宿主机 `/tmp`，供 SDK 客户端和 iNex 运行时创建通信套接字。容器使用独立的 IPC 命名空间，仅绑定 iNex 所需的两个宿主机共享内存文件 `/dev/shm/iceoryx_mgmt` 和 `/dev/shm/root`。启动容器前，Helios 自带的 iNex 运行时须已启动并创建这两个文件。容器根文件系统保持只读，设备访问沿用相机的 cgroup 规则。

已有 bridge 网络的 Core 可以使用 [deploy/compose.core-network.yml](deploy/compose.core-network.yml) 让 Driver 加入 Core 的网络命名空间。将该文件放在生成的 Compose 文件之后合并，并将 `HELIOS_CORE_CONTAINER` 设为运行中的 Core 容器名。重建 Core 后也要重建 Driver。此覆盖适用于无需访问宿主机 iNex 头部服务的部署。

模型来源见 [resource/SOURCE.md](resource/SOURCE.md)。

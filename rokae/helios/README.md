# ROKAE Helios-2.1 状态卡片

通过 iNex 和底盘 WebSocket 读取 20 轴关节及双电池状态，通过 VMR SDK 和底盘 WebSocket 读取里程计位姿与速度。Driver 还支持上半身 RGB 相机、头胸双路 IMU 和 VMR SDK 左前、右后两路三维点云。

| 工具 | 类型 | 输出 |
|---|---|---|
| `joints` | sensor | 关节骨架和逐轴状态，默认 10 Hz |
| `battery` | sensor | 两块电池状态，默认 1 Hz |
| `camera_rgb` | sensor，支持多实例 | 选择一路彩色相机，标准 JPEG / FPS 视图，默认 15 fps |
| `loco_state` | sensor | 原厂里程计位置和朝向、机体系速度，默认 10 Hz |
| `imu` | sensor | 头部和胸部相机的加速度、角速度及估算四元数，合并为约 10 Hz 的 JSON |
| `lidar_cloud` | sensor | 双路三维点云预览及两路原生 `PointCloud2` |
| `model` | resource | 运行时读取本机 iNex 的 URDF，骨架渲染器自动调用 |

## 数据与单位

### 里程计

- `/{namespace}/loco/state`（`data/json`）显示原厂 `position=[x,y,null]`、
  `rpy=[null,null,yaw]`、`velocity=[vx,vy,null]` 和 `yaw_speed`。位置采用米，
  yaw 采用弧度。`position` 和 `rpy` 来自 VMR SDK 的 `odometry.odom_state`。
- `/{namespace}/state/odom`（`state/odom`）提供 `motus.odom/1`。`pose` 采用同一原厂位姿，
  参考系为 `/{namespace}` 命名空间下的 `odom → chassis_planar`。标准报文用平面模型
  的 `z=0` 和 yaw 四元数表达。`twist=[vx,vy,null,null,null,wz]` 仍来自底盘 WebSocket。
- 卡片持续采样。画布停卡或启动时保留原厂坐标，Driver 退出时关闭两路订阅。
  断线、过期或 SDK 缺失时相应数据为空，两路反馈独立判断状态和接收时间。

### 关节与电池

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

## 三维激光雷达

`lidar_cloud` 的 Core 预览从底盘网页 WebSocket `/ws/AGVInfo` 读取左前（位置 ID `-4`）和右后（`-8`）的三维 `pcloud`。同一来源、同一厂家毫秒时间戳的分片在下一帧开始时完成组帧。可通过 `HELIOS_LIDAR_WEB_URL` 覆盖底盘网页连接地址。两路供下游订阅的原生点云来自 VMR SDK。以下路径使用默认命名空间 `rokae_helios`。

Driver 默认随卡片启动自动开启底盘三维点云输出。收到有效点云时跳过设置；底盘 WebSocket 已连接但没有点云时，Driver 向同一底盘的 `/tool/rob/setStates` 提交 `{"show_pcloud":"1"}`，失败后退避重试。底盘确认成功后即结束此次启动设置。可在卡片 `status.web_stream.startup_output` 查看结果。要完全由操作员控制推流，可设置 `HELIOS_LIDAR_AUTO_ENABLE=0`。厂家网页底栏的浮窗显示由浏览器单独控制。

| 话题 | 类型 / 用途 |
|---|---|
| `/rokae_helios/lidar/preview` | Core `sensor/pointcloud` 预览，每点 12 字节（XYZ，三个 float32），合计最多 6000 点 |
| `/rokae_helios/lidar/left_front/points` | 左前 `sensor_msgs/msg/PointCloud2` |
| `/rokae_helios/lidar/right_rear/points` | 右后 `sensor_msgs/msg/PointCloud2` |

卡片的 `topic_out` 只登记拼接预览，供 Core 监控显示。`info` 的 `native_topics` 列出两路原生输出的 `topic` 和 `message_type`，供下游直接订阅 ROS 2 话题。

Driver 启动后即可订阅原生点云。在 Core 停止此卡片会关闭网页连接、结束 SDK 采集并释放三个 ROS 发布器，返回 `idle`。再次启动会恢复网页订阅，返回 `running`。`status.web_stream` 报告网页连接状态和收到的点云包数，`status.sources` 显示每路网页完整帧的点数及接收年龄。

左右两路使用相同的预览坐标约定。底盘网页点 `(x, y, z)`（米）在预览消息中编码为 `(X_data, Y_data, Z_data) = (-x, -y, z)`。Core 默认按 `(Y_data, -Z_data, -X_data)` 渲染，所以同一点在场景中位于 `(-y, -z, x)`。例如网页点 `(1, 2, -3)` 编码为 `(-1, -2, -3)`，显示在 `(-2, 3, 1)`。两路原生 `PointCloud2` 直接使用 VMR 厂家坐标。

左前和右后话题各自在有订阅者时才构造并发布原生 `PointCloud2`。消息保留每帧有效 XYZ，单位为米，沿用厂家底盘坐标与采样时间戳，使用传感器数据 QoS（Best Effort，队列深度 1）。Core 可单独订阅拼接预览。预览叠加采样时间相差不超过 250 ms 的两帧，时间差更大时显示较新的一路。网页采集维持长连接；1.48 秒重新订阅仅用于有原生话题订阅者时的 SDK 采集。

在同型号 Helios 上运行 PR Bot 的 **Try it** 命令即可。镜像内置雷达所需的 VMR 客户端库和配套的 ARM64 CPython 3.12。雷达子进程使用 `/opt/sdk-python/bin/python3.12` 从 `/opt/vmr-sdk/lib` 加载客户端库，ROS 2 Driver 继续使用系统 Python。机身无需预装 SDK 或创建挂载目录。底盘 SDK 地址和端口由 `config.yaml` 中的 `lidar_sdk_host`、`lidar_sdk_port` 配置。 [VMR SDK Release](https://github.com/Ls12325/phanthymotus-driver/releases/tag/helios-vmr-lidar-8f63c18a6bc9)

验收时打开 Core 中的 `lidar_cloud` 预览，检查卡片 `status` 返回 `sdk_installed: true` 且 `preview_sources` 同时出现 `left_front` 和 `right_rear`。再以 Best Effort QoS 订阅上表两条原生话题，确认各自的点数大于零、采样时间戳持续递增。

## 画布与 Core 前端

在卡片共享配置中保存状态地址，再将需要的 `joints`、`battery`、`camera_rgb`、`imu`、`loco_state` 或 `lidar_cloud` 加入画布并启动。`model` 无需单独运行；首次请求时读取同一 iNex 地址的 `/api/robot_3d_model` 及其同源 `urdf_url`，核对 20 轴名称后在进程内缓存。没有把厂家模型打入镜像。模型服务暂不可用时明确返回错误，不影响传感器订阅启动。监控页从 `joints` 自动生成骨架。

官方 Core 无需修改即可使用：监控页按真实 Driver ID 读取 URDF 显示骨架，电池在日志视图每字段一行、"最新"模式每字段一格。已知差异：

- 官方骨架把 URDF 中全部连杆画成线段，包括头部 4 个相机、胸部深度相机和 4 个轮子的固定安装坐标；关节姿态本身取自实时数据。
- 厂家模型中 `head_link_2` 的坐标原点偏离头部中线 33 mm，使对称安装的头部相机连线看起来不对称。`model` 下发前把该原点沿 `head_joint_2` 的转轴（y）平移回中线，并对其子连杆和自身 visual/collision/inertial 做同量补偿：转轴、各相机的实际位置和运动学均不变。头部显示为正面上下两个相机（眼部深度相机、下巴 RGB）在中线、背面两个相机左右对称。模型不满足"绕 y 轴、无旋转偏置"条件时原样下发。
- 配置页"查看数据流"面板在官方 Core 中不读取 Driver 模型，显示的是通用默认人形，应以监控页为准。

`4paradigm/phanthymotus` 中另有可选的 Helios 显示适配分支（MCP ID 传递、URDF RPY 顺序修复、取景和人形外观），需单独评审，不是本 Driver 运行的前提。通用骨架可能保留失联前姿态，应结合骨架消息中的 `available` / `state` 判断在线状态。

## 配置

默认读取上身 `ws://192.168.0.161:8888/ws` 及底盘 `ws://192.168.0.100/ws/AGVInfo`。可通过共享配置 `state_url` / `battery_state_url`，或环境变量 `HELIOS_STATE_URL` / `HELIOS_BATTERY_STATE_URL` 覆盖；`battery` 与 `loco_state` 共用同一条底盘订阅。地址字段声明为敏感配置，避免打包 Solution 时公开私有地址。

`config.yaml` 控制发布、过期、连接和重连时间。MCP 仅监听 `127.0.0.1:15747`，ROS domain 42，复用 `common/vendor_runtime.py` 注册到 Core。WebSocket 使用只读订阅。里程计位姿由镜像内的 VMR 客户端（`/opt/vmr-sdk`）在独立的 Python 3.12（`/opt/sdk-python`）子进程中读取，ROS 进程仍用基础镜像的 Python；两者均从 COS 下载并校验 SHA-256，机身无需准备 SDK 目录。SDK 地址默认 `192.168.0.100:9003`，由 `odometry_sdk_host` / `odometry_sdk_port` 覆盖。

## RGB 相机

`camera_rgb` 复用 G1 使用的 `image/jpeg` 通用渲染器，无需新 Core 补丁。在每张卡的实例配置中选择 `Camera`；可添加多张卡同时查看不同相机。五路上半身相机已通过短时并发采集测试，按现场确认的安装位置命名：胸部 RGB、头部 RGB（G300，640×400）与头前鱼眼、头后左鱼眼、头后右鱼眼（SHW3H，640×512），保持原始宽高比。

相机不随 Driver 启动自动打开，第一张引用该通道的卡启动时创建采集进程，最后一张停止时释放。相同通道的多张卡共享一个采集进程，停止一张不影响其他卡。每张卡使用独立且稳定的 ROS topic，切换相机后订阅地址不变。首帧校验通过才返回运行成功；设备被占用、无彩色帧或启动超时明确报错。

底盘前后两台 S10 相机不在选择器中：底盘配置当前 `read_rgb=0`，没有已验证的 RGB 数据源。此 Driver 不启用底盘 RGB、不重载避障感知、不把深度/红外画面当作 RGB。详细来源、采集约束及未完成事项见 [CAMERA_INTERFACE.md](CAMERA_INTERFACE.md)。

部署片段以只读方式绑定 `/dev`，容器 cgroup 放行五个彩色节点（字符设备 81:26、81:38、81:44、81:46、81:48）、Tegra VI 采集通道（`capture-vi-channel`）及 IMU 所需的六个节点（见下节）。开机时相机节点可能比 Docker 晚出现，通过目录挂载让关节及电池在此期间也能启动。不能放开为整个 81 主设备号或使用 privileged。Tegra VI 的次设备号由设备树通道决定，RGB 采集前同时核对 sysfs 设备名称和设备号。若硬件或设备树改变导致 RGB 设备号变化，更新部署规则与 `SOURCES` 后复测。`camera_publish_fps` 控制输出帧率，默认 15（允许 1～15），先丢帧再缩放编码，避免堆积历史帧。

## 相机 IMU

Drag `imu` from `ROKAE Helios-2.1 Driver` onto the canvas, start the project and open "View data stream". The card reads the head and chest Gemini 335Lg IMUs at 50 Hz each and publishes about 10 Hz `data/json` on `/rokae_helios/state/imu/head` and `/rokae_helios/state/imu/chest`, with the same fields as the other robots' `state/imu`:

| Field | Meaning |
| --- | --- |
| `quaternion` | Estimated orientation `[w, x, y, z]`; null until initialised |
| `gyroscope` | Angular velocity `[x, y, z]`, rad/s, camera frame |
| `accelerometer` | Acceleration `[x, y, z]`, m/s², camera frame |
| `rpy` | Roll, pitch, yaw from `quaternion`, rad |
| `frame_id`, `device_stamp_us`, `state`, `error` | Camera frame, device time and stream status |

The two cameras sample and time independently. Gravity corrects roll and pitch. Yaw starts at zero and can drift. While the card is running, a stale camera keeps publishing `state: stale` with null measurements. Stopping the card ends publication on both topics. The `info` action then reports both cameras as `idle` with null measurements.

Set each camera's GMSL2 link (`uid`) and coordinate frame (`frame_id`) in `config.yaml` under `imu_cameras`. The default links are `gmsl2-0` for the head and `gmsl2-2` for the chest. Custom configurations must define both fields for both cameras.

The card starts the accelerometer and gyroscope streams. The Orbbec SDK also opens each camera's RGB, depth, metadata and subdevice nodes, so the cgroup allows 81:41/42/43 (head) and 81:29/30/31 (chest) in addition to the RGB nodes. The image includes Orbbec SDK 2.9.3.

## 本地验证

仓库根目录安装本 Driver 的 requirements 及 pytest 后执行：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=. python -m pytest -q tests/test_helios_*.py tests/test_odom_format.py
python scripts/check_service_yml.py rokae/helios
```

测试覆盖映射和单位、缺失和非有限值、独立过期、断线重连、停止再启动、握手取消、MCP 模型响应，以及电池连接不发送应用层控制消息。固定样本仅用于回归，不作为生产数据源。

## 构建与部署

使用仓库标准构建入口 `./build.sh rokae/helios`。Dockerfile 使用仓库通用的 `ros-base` 驱动基础镜像，使用系统 Python3 安装 aiohttp、PyYAML 和 Protobuf；不再携带 Core 应用及其虚拟环境。依赖安装使用 `--no-cache-dir`，源文件放在依赖层之后以便复用缓存。镜像只运行 Driver。

`deploy/service.yml` 为 bot 提取的标准 host 网络服务片段。Core 和 Driver 必须共享 loopback，并使用 domain 42 及同一 DDS loopback 配置；只改变 HTTP 地址不能解决 DDS 隔离。

部署片段通过 `/run/udev:/run/udev:ro` 将机器人宿主机的 udev 数据库只读挂载到容器内，供镜像内的 Orbbec SDK 枚举相机时读取设备属性。

当前调试机器人上的 Core 使用 bridge 网络。为支持该布局，提供 [deploy/compose.core-network.yml](deploy/compose.core-network.yml)，在 bot 生成的 Compose 文件之后合并，设置 `HELIOS_CORE_CONTAINER` 为实际 Core 容器名；该覆盖只调整 Driver 的网络命名空间。重建 Core 后必须重建 Driver 以跟随新容器。正式部署前应评审完整合并配置，并停止旧 Driver，避免双实例注册。

正式流程为个人 Fork 功能分支 → PR → `/request_bot_review` → bot 镜像和部署指令 → 真机画布验证 → Master / 老师验收 → 合并。已有手工调试部署不能替代 bot 镜像验证。此分支尚未完成正式构建、部署或验收，检查范围见 [VALIDATION.md](VALIDATION.md)。

模型来源见 [resource/SOURCE.md](resource/SOURCE.md)。源码仓库不包含 STL、原厂 SDK 二进制、机器人访问令牌或机器专用的开机服务。

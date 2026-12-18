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
- 照明灯：独立 `lights` Actuator 卡片（Standard / Pro 均注册），直接提供 `front` 和 `rear` 两个 `off`/`on` 开关参数（无额外 `action` 选择栏），下发原生 `basic_server` 命令 `1101/2`；详见下文 [前后照明灯](#lights)。
- 设备与状态：常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池、温度和错误列表（灯光控制已从 `device` 迁出至独立 `lights` 卡片，`device` 不再提供或接受灯光动作）。
- 三张原生状态卡读取心跳触发的 `1002/4`、`1002/5`、`1002/6` 上报。直接查询返回缓存的原协议报文，画布只发布 `Items`。有效样本满 3 秒过期，错误或全空上报记入 `state.basic_server.report_errors`。等待回复超时不清空缓存，也不延长有效期。TCP 断开时清空缓存，重连后等待新上报。
- 双路相机在启动卡片时拉取 H.265 RTSP `video1`/`video2`，等比缩小并按需补边，输出 480×360 JPEG。`info` 在启动前即可返回 `motus.camera/1` 声明，视场角未标定，`half_fov_rad` 为 `null`，`source` 为 `unknown`。查询中的 `source_url` 和 `source_format` 描述输入源，`topic_out` 只发布 `image/jpeg`。编码上限为 30 FPS，低帧率输入不补帧。断流后自动重连。重复启动不延长首帧等待时间，停止时工作线程尚未退出会返回 `stream_state=stopping`。
- M20 Pro 额外开放里程计、定位初始化、单点导航、取消和状态查询。日常速度监控只添加 `odometry`。它将 `/MOTION_INFO` 的前向、侧向和偏航速度逐帧发布至 `/<ns>/lynx_m20/state/odom`（`motus.odom/1`），状态见 `state.stream_status.odom`。`rate_hz=0` 表示未指定固定频率。
- 需要原始位姿时单独添加 Pro 的 `odometry_raw`。它声明从本体 `/ODOM` 转发到 Core 域 42 的 `/<ns>/lynx_m20/odometry`（`data/odometry`），状态见 `state.stream_status.odometry`。两张卡各有一个输出，原始话题无数据不影响速度流。
- 标准速度流仅采用通过时钟偏差检查且不晚于接收时刻的机器人时间，否则使用回调入口的接收时间。每条样本的 `vendor.stamp_source` 标明来源。定位上报错误时，`vendor.localization.report_state` 标明异常，定位码和置信度置空，速度照常发布。

### 已有调用方迁移

- **Standard 和 Pro** 的 `native_motion_status`、`native_device_status`、`native_basic_status` 由主动 TCP 查询改为读取心跳缓存。调用方需处理 `waiting`、`stale` 和错误状态。
- **Standard 和 Pro** 的前后相机输出由 RTSP 地址改为 `image/jpeg`。旧画布需将原有连线改绑到 `camera_front` 或 `camera_rear` 的 JPEG 话题。直接拉流时，默认查询和 `action=read` 均用 `source_url`、`source_format` 取代原来的 `url`、`format`。
- **仅 Pro** 的旧画布如需保留 `data/odometry` 连线，请将来源改绑到 `odometry_raw`。只需速度且支持 `state/odom` 的消费者使用 `odometry`。

## 山猫 M20 Pro 相对移动 `relativeloco`

用一张卡指定目标相对当前位置的距离和最终朝向。**选 `run` 点执行就会请求真机移动，没有二次确认。**

1. **准备。** 确认已建图且定位正常，在平地站稳、路线无障碍、硬急停可用，并由本驱动独占底盘。将 `relativeloco` 拖入空白画布，手动操作不用接线或改配置。点「开启智能控制」。点卡片右上角 ⓘ 可以检查反馈和最近任务。
2. **移动。** 选 `run`，只填需要的方向，检查其他框没有上次残留值，再点一次「执行」。例如只填 `X_M=0.1`，目标在机身正前方 10 厘米，保持原朝向。受理后不要重复点击，点 ⓘ 核对任务结果，再现场确认位置、朝向和停稳情况。
3. **停止。** 选 `stop` 并点「执行」，请求取消本卡任务。核对原厂任务和实际停稳情况。断线或提示停稳未确认时禁止重发，现场确认已停止后再次执行 `stop` 复核。软件取消不能代替物理急停。

| 画布参数 | 单位和方向 | 留空 |
| --- | --- | --- |
| `X_M` | 米，前正后负 | 0 |
| `Y_M` | 米，左正右负 | 0 |
| `YAW_DEG` | 度，相对起始朝向左正右负 | 终点保持起始朝向 |

平面位移合计最多 3 米，转角范围为 −180° 至 180°，三个值全为 0 时拒绝执行。每次执行取新的地图起点，换算为一个携带最终朝向的低速避障任务点。路径和转向时机由原厂规划，负位移不保证倒走。原地转向及终点精度待现场验证。

### 不能移动时

- 查看 ⓘ。硬急停从 `/HES_STATUS` 或原厂 `1002/6` 的 `HES` 读取，至少一路新鲜且没有冲突才可执行。均缺失或过期时，核对 `hard_estop` 和 `native_basic_status` 两张状态卡。未收到反馈不能当成急停已解除。
- 机器人须已站稳，`/MOTION_INFO` 有新反馈且处于状态 17。起立命令显示 `published` 仅表示已发布。请核对实际姿态、状态码和速度，本卡不自动起立或复位。
- 卡片默认注册，旧挂载缺少新字段也会注册。显式禁用 `relativeloco.enabled` 并重启驱动后隐藏。仅部署正确识别为 Pro 且启用 `basic_server` 才可运行。地图编号为 0，不自动建图或初始化定位。

### 接入 Agent 和核对结果

有明确移动授权时才将 `decision_core` 的“连接执行器”端口连到本卡。调用 `run` 传入本次的 `x_m`、`y_m`、`yaw_deg`。画布的 `stop` 对应业务动作 `cancel`，与项目生命周期的 `stop` 分开。启动和查看详情都不发运动指令。

`queued` 只表示受理。按 `action_id` 核对 `info.last` 或异步回调。匹配完成回执并连续核验位置、朝向和静止反馈后才返回 `completed` 与 `arrival_verified=true`。位置和朝向误差上限为 0.10 米和 5°，非零位移及转角的误差还各自限制为请求量的一半。任务超时为 90 秒。原厂取消作用于全局，断线或目标归属不明时保留联锁并提示核实。

[原厂急停接口](https://developer.deeprobotics.cn/docs/m20/interfaces/device/estop/) · [定位接口](https://developer.deeprobotics.cn/docs/m20/interfaces/navigation/localization/) · [导航任务接口](https://developer.deeprobotics.cn/docs/m20/interfaces/navigation/task/)

## 型号边界

Compose 读取宿主机的 `/opt/phanthy-motus/.env`（安装脚本创建，与其它 Driver 共用，任何 Compose 版本均可）。在 Pro 主机的该文件中追加 `M20_MODEL_VARIANT_DEFAULT=pro`，以后即可原样使用 Bot 的部署命令。显式设置的 `M20_MODEL_VARIANT` 优先于主机默认值，两者均未设置时使用驱动配置中的 `standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 标准部署与共享运行时

- 相机依赖 FFmpeg 解码 H.265。对比共用 15 个基础层的 ARM64 镜像 `release.261215.dd16289` 和 `release.261217.5651d44`，加入 FFmpeg 后，APT 层压缩大小从 3,341 字节增至 104,632,509 字节，增加约 99.8 MiB。该层未压缩的 tar 数据增加约 255.1 MiB，实际占用随基础镜像和依赖版本变化。
- 使用公司 Dashboard / PR 镜像部署流程；镜像内的 `/deploy/service.yml` 是正式部署契约。使用 host 网络、只读 fleet DDS profile、固定 Driver ID 与有界日志。
- 本体 ROS Domain 0 只启用 GOS 本机雷达使用的回环地址和经校验的机器人网卡地址（`10.21.31.0/24` 或 `10.21.33.0/24`）。父进程在创建 DDS 参与者前加载机器人配置，`ros.core_domain_id` 为 `null`。独立发布进程使用只读挂载的 `dds-local.xml` 接入 Core Domain 42。缺少该文件或机器人路由时启动失败。
- 现场 M20 Pro 可通过持久环境变量 `M20_MODEL_VARIANT=pro` 或上文的宿主机配置选择型号。切换镜像后核对生效的型号，不要直接修改运行容器。
- 各 Card 在组装阶段通过共享 `nodes.core.create_publisher` 注册 Topic，Bridge 启动前完成注册。连续数据采用有界最新值队列，运动事件保留已入队顺序，队满拒绝新事件并记录丢弃；不是可靠持久化事件总线。后续音频输入/控制订阅需独立验证其队列和生命周期，不能直接假定与输出等价。
- 保留原厂协议和控制路径。传感器接口变化见[已有调用方迁移](#已有调用方迁移)。选配气体/云台授权及 Secret 由对应适配层声明，不纳入通用 Runtime。
- Card 生命周期与业务动作分离：`info`/`start`/`stop` 分别按公司契约返回 `ready`、`ready`（流式可为 `running`）、`idle`；不得把通用启停映射为充电、导航或休眠命令。实际充电使用 `start_charging`/`stop_charging`（原 `start`/`stop` 名称保留给生命周期），实际运动停止使用 `stopmotion`，运动 Card 的生命周期停止仍执行安全停止。共享状态/运动事件发布器由 bundle 管理，Canvas 停止不会关闭其他 Card 的共享资源；该响应不证明硬件已停止发布。独立采样、录音或控制资源必须按各自 Card 契约验证停止及释放。
- 新增或迁移 Card 必须通过生命周期/业务命令分离、共享资源所有权、显式业务动作与错误参数回归测试。注册和生命周期通过不代表真实硬件功能验收通过。
- 回滚：使用公司部署入口恢复之前核验的镜像与持久配置；同一设备只运行一个完整 Driver。公共契约检查：`python scripts/check_service_yml.py deep_robotics/lynx_m20`，回归：`python -m unittest discover -s tests -p 'test_lynx_m20*.py'`。

## 验证状态

在 M20 Pro 上使用提交 `78cb6635` 的驱动，通过 Agent Core 监控 WebSocket 只读采样 10 秒，前后雷达各收到 101 帧，每帧 10,000 个有效点，状态收到 11 帧。统计可能包含连接时的缓存帧。该结果仅覆盖当时的传感器数据流，后续退出和故障恢复修改需单独验证。

当前合并版本尚待真机回归，Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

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

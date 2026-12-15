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

## 已实现接口

- `basic_server` 原生协议：TCP `10.21.31.103:30001` 可靠指令与 1 Hz 心跳，UDP `10.21.31.103:30000` 高频运动指令；包含官方 16 字节帧头、JSON ASDU、响应关联与状态上报缓存。
- ROS 2 / Fast DDS：`/MOTION_STATE`、`/GAIT`、`/NAV_CMD`、`/MOTION_INFO`、`/IMU`、前后雷达、硬急停、选配充电和 GNSS。
- 运动：起立、趴下、软急停、4 种官方步态、归一化轴控制、导航速度与停止。`axis`/`velocity` 支持 `duration`：留空默认 1 秒，大于 0 时持续刷新并到期自动归零，明确设为 0 时持续到独立 `stop`；底层 0.5 秒失联看门狗保持生效。ROS 2 起立会按文档等待反馈后执行 `state=1 → state=17`。
- 运动事件：新增只读 `motion_events` Sensor，发布动作请求/接受、真实运动状态与步态变化、运动开始/更新/停止、定时结束和命令失败；请求接受与真实反馈确认分开记录。
- 选配自主充电：开始、退出和异常强制复位。
- 设备与状态：前后灯、常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池、温度和错误列表。
- [Battery Sensor](#battery-sensor) 提供双电池 DDS 状态与受硬件语义门控的放电分析。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## Battery Sensor

只读 Card `battery` 以 BEST_EFFORT、VOLATILE 从机器人 DDS 域订阅 `/BATTERY_DATA`（`drdds/msg/BatteryData`），在 Core DDS 域通过 `/{namespace}/state/battery` 发布 `data/json`（`std_msgs/msg/String`）。MCP `stop` 清除待发样本，由 Core 子进程确认弃用旧代际后返回 `idle`。确认失败时返回 `stop_unconfirmed` 和错误，确认停发后才可再次 `start`。停止发布期间继续更新 DDS 缓存，MCP 查询可读取缓存及标记为 `unverified` 的原生辅助状态。`published_messages` 统计 IPC 接受的次数，DDS 写出情况可通过下游订阅验证。

输出用槽位 0、1 表示两组电池，包括 SOC、电压 V、电流 A、容量 Ah、温度和有符号功率。`fresh` 表示报文时效，`data_quality` 表示测量质量，默认 3 秒后过期。DDS JSON 同时提供 `slots` 明细和 `battery_0_*`、`battery_1_*` 顶层标量。物理左右对应关系待确认，温度按摄氏度推断并标记 `temperature_unit_verified: false`。

整机净放电功率、累计 Wh 和时间加权平均默认关闭。验证电流方向及双包功率可加性后，才配置 `battery.discharge_current_sign` 和 `battery.combine_pack_power`。积分需要恰好两个有效槽位，异常报文打断平均窗口并保留此前累计量。续航还要求确认 `battery.remaining_energy_model` 的适用性并达到完整的连续放电窗口，窗口默认 180 秒。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

部署 M20 Pro 时，复制完整的 `config.yaml`，设置 `model_variant: pro`，通过 `CONFIG_PATH` 选择容器内的配置路径。两种型号均注册 Battery Card。标准版的 BMS 话题可用性、现场双域 DDS 连接及 Canvas 展示仍待验证。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## DDS 隔离

主进程使用默认 Fast DDS 网络传输连接机器人 DDS，默认域号为 0。自定义 YAML 须保留 `ros.core_domain_id: null`，Core 域 42 由单独的 spawn 进程管理。Core 发布沿用原 Topic、消息类型和 QoS。IPC 按 Topic 轮转，状态和点云各保留一个待发最新样本，运动事件按 FIFO 保留最多 50 个待发样本，满时拒收新事件。MCP `state` 的 `core_ipc_dropped` 按 Topic 统计缓冲覆盖、清空和溢出。Robot 回调和原生控制可继续执行。

`deploy/service.yml` 通过 host 网络和只读挂载提供平台的 `/opt/phanthy-motus/dds-local.xml`。只有 Core 子进程使用经校验的回环配置。配置缺失或无效、子进程启动失败时，Driver 启动失败。子进程运行期间异常退出时，Core 流停止并记录错误，Robot 域和 MCP 仍可运行。重启 Driver 可重新建立 Core 发布。

## 验证状态

协议编解码、能力契约、配置和 Python 语法已在开发机验证。真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。现场曾用另一版本镜像在 M20 Pro 上验证 BMS 底层采样。本分支的 Battery Card 已进行主机验证，官方部署链路的现场验收仍待执行。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

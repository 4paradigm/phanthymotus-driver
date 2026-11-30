# 启元 Q1 探索版

`battery` 是只读传感器卡。在 Motus 画布添加「启元 Q1 探索版 → battery」后，打开「查看数据流」可查看实时电池读数。驱动启动后，卡片每 0.5 秒向 Core 发布一次 JSON，默认话题为 `/primebot_q1/battery`，格式为 `data/json`。

数据来自 `/aima/hal/bms/state`（`aimdk_msgs/msg/Bms`）。画布 JSON 的 `battery` 对象包含以下字段。

| 指标 | 字段 | 单位 |
| --- | --- | --- |
| 荷电状态（SOC） | `percentage` | %，直接取自 BMS 剩余容量百分比 |
| 电压、电流、输出功率 | `voltage_v`、`current_a`、`power_w` | V、A、W，电流为负表示放电 |
| 电池温度 | `temperature_c` | °C |
| 剩余容量 | `remaining_capacity_mah` | mAh |
| 完整循环次数 | `cycle_count` | 次 |
| 累计充放电容量 | `cycle_total_capacity_mah` | mAh |
| 厂商电池状态位 | `status_bits` | BMS 原始位掩码 |

`info` 返回卡片状态、输出话题与最近读数。driver 默认持续发布电池数据，Motus 的系统动作 `stop` 和 `start` 可以暂停和恢复发布。`battery.state` 为 `waiting` 表示等待首个样本，`live` 表示样本在 5 秒以内，`stale` 表示最后读数已过期。`age_s` 给出样本年龄。 已保存的旧画布需要将 `status` 卡换成 `battery`，并将下游连接指向 `/primebot_q1/battery`。

## 移动控制 `loco`

在画布的 `loco` 卡片内选择动作，点击卡片底部的 **执行**。选择 **move**（定时移动）时，卡内展开前进速度、左移速度、左转角速度和持续时间。例如填 `vx=0.25`、`duration=1`，其余两轴留空，即向前发送一秒速度指令。如果 Q1 已折叠，卡片会直接提示先展开并站稳；确认已稳定站立且运控允许切换时，驱动会自动准备走跑模式，然后执行本次移动。提前停车时选择 **stop_move**（停止移动） 并点击 **执行**。每次调用的回执显示在卡片下方。

![Q1 定时移动卡内表单](docs/loco-canvas.png)

| 画布 / MCP 动作 | 行为 |
| --- | --- |
| `move(vx, vy, vyaw, duration)` | 确认当前行走模式为 `RUNNING` 后，按机身坐标以 50 Hz 发布速度。`vx`、`vy` 用 m/s，`vyaw` 用 °/s。正值分别为前进、左移和左转。 |
| `stop_move`、系统 `stop` | `stop_move` 取消待发或正在发布的速度指令。系统 `stop` 停用卡片并取消当前任务，系统 `start` 重新启用。已取得输入源时发送零速并释放输入源。 |
| `status`、系统 `info` | 读取本卡任务状态。姿态检查失败时 `move` 直接返回原因；接受任务后返回唯一的 `action_id`。驱动以同一 ID 向 Core 的 `/api/acp/complete` 回报完成、取消或错误；手动查询可查看 `busy`、`state` 和失败原因 `message`。 |

线速度可填 0，非零时绝对值为 0.2–0.5 m/s。转速 `vyaw` 可填 0，非零时绝对值约为 11.46–57.30 °/s（对应 SDK 的 0.2–1 rad/s）。持续时间为 0.1–5 秒。例如 `vyaw=-30, duration=1` 表示以 30 °/s 向右转动一秒。已保存的非零弧度制参数需换算成度/秒（旧值 × 180/π）。定时结束后 `completed` 表示零速已发送、输入源已释放。系统生命周期回执为 `ready` 和 `idle`；动作终态由 ACP 单独通知。移动完成表示速度指令已归零且输入源已释放。部署时将 `AGENT_CORE_URL` 指向同机 Core 的回环地址（默认 `https://localhost:15678`）。真机验收与控制边界见[移动控制验证事项](移动控制验证事项.md)。

## ARM64 Docker 部署

Apple 芯片 Mac 和 Linux ARM64（Jetson／板载机）使用同一套 Ubuntu 22.04 / ROS 2 Humble 驱动镜像。先启动同一台部署主机上的 Motus Core，并接通 Q1 的机器人网段。主机需要 Python 3、Docker 和 Docker Compose v2。在驱动仓库根目录运行：

```bash
python3 primebot/q1/deploy/q1.py build
python3 primebot/q1/deploy/q1.py start
python3 primebot/q1/deploy/q1.py status
python3 primebot/q1/deploy/q1.py stop
```

`build` 在首次部署或更新驱动源码时运行，生成 `primebot-q1:local`。已有 ARM64 驱动镜像时，可用 `start --image <镜像名>`。启动后，`status` 显示 Core 注册情况和最近的电池样本。看到 `registered` 和 `live` 后，在 Motus 画布添加 `battery` 卡片并打开「查看数据流」。`stop` 停止 Q1 服务，Core 继续运行。

- **Apple 芯片 Mac**使用 Docker Desktop。启动命令同时管理宿主机的 DDS 转发、容器内的 UDP 转发和 driver。见 [Mac 有线联调说明](tests/mac/README.md)。
- **Linux ARM64** 上，Core 和 Q1 driver 都使用主机网络，driver 直接通过 Q1 网段读取厂商 DDS。脚本默认读取主机的 `/opt/phanthy-motus/dds-local.xml`，并连接 `https://localhost:15678`。若本机 Core 使用 HTTP 或 XML 在其他位置，可运行 `start --core-url http://127.0.0.1:15678 --core-dds /实际路径/dds-local.xml`。团队的 Linux 部署流程也可继续使用原有 [部署配置](deploy/service.yml)。

镜像编译启元 SDK 提交 `618d995d4362f981ab5945624f8be9343c2cb68b` 的 `aimdk_msgs` 包。构建从[启元开发者社区](https://dev.primebot.com/download)下载官方 v1.1.8.0 SDK，校验 ZIP 的 SHA-256，将 Q1 固件补充的原生状态消息与 SDK 的 `aimdk_msgs` 一起编译。相同 ZIP 的镜像地址可用构建参数 `Q1_SDK_URL` 指定。colcon 和 rosidl 生成消息接口，`nav_msgs`、`sensor_msgs` 是厂商包声明的消息依赖，Fast DDS 和 PyYAML 分别用于通信与加载驱动配置。机器人读取进程在域 0 使用厂商 DDS 配置，Motus 侧在域 42 使用 Core 的 DDS 配置。Core 通过 `http://localhost:15748/mcp` 访问驱动。驱动沿用 X2 的 Motus 公共运行时。[启元消息源码](https://github.com/PrimebotTech/primebot-q1-sdk/tree/618d995d4362f981ab5945624f8be9343c2cb68b/aimdk_msgs) · [X2 驱动](../../agibot/AimDK_X2/main.py)

编译阶段用 colcon 和 rosidl 生成 `aimdk_msgs`。运行阶段从同一 ROS 基础镜像开始，只复制安装后的 Python 接口、类型支持动态库、ROS 接口描述、环境脚本及 Fast DDS 配置。SDK 源码、生成的 C/C++ 头文件和导出的 CMake 开发配置留在编译阶段。固定的团队基础镜像本身已包含 colcon 和 rosidl；若使用精简的 Humble 基础镜像，编译阶段补装的工具也不会进入运行阶段。

在相同 ARM64 基础镜像、SDK 和 PR 构建上下文下，相比单阶段版本 `c9eb2642`，`docker image inspect` 的 `Size` 从 263,332,998 降至 262,757,833 字节。容器内 `du -sk /q1_ws` 从 17,016 降至 9,424 KiB。前者衡量整个镜像，后者衡量 Q1 工作空间占用。

在已接入 Q1 的 Linux ROS 环境加载启元工作空间后，可用下列命令核对原始 BMS 消息。

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

启元官方快速入门给出开发者模式、Ubuntu 22.04 / Humble 环境、网线直连和 BMS 读取步骤。电池消息字段与状态位可查接口手册。[SDK 快速入门与集成指南](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md) · [接口说明](https://raw.githubusercontent.com/PrimebotTech/primebot-q1-sdk/main/docs/zh/接口说明.md)

本地集成测试及真机验证范围见[验证记录](验证记录.md)。

# Cruzr Y1 驱动

通过板端官方 ROSA Python SDK worker 接入硬件，容器复用 `common.vendor_runtime` 暴露 MCP，并仅在 loopback DDS domain 42 发布 Agent Core 数据。worker 默认监听 `127.0.0.1:15741`，容器使用 host 网络。使用标准 RPC 接口，不猜测机器人内部 ROS topic。

## 卡片与功能边界

| 卡片 | 类型与能力 | 对齐方式 |
|---|---|---|
| `loco` | 执行；`move(vx, vy, vyaw, duration)`、`stop_move`；保留 `drive`、`brake`、`park`、`enter_free_drive` | 与 G1 同名并提供限时速度动作；`drive` 是一次看门狗指令，不是导航 |
| `arm` | 执行；`move_pos(left_positions, right_positions)`、`enable`、`disable`、`info`；保留 `set_positions` | 与 Tianyi 关节位置卡同一职责；角度用度，关节顺序按 Y1 产品定义，不借用其他机器人的顺序 |
| `light` | 执行；文档示例的青色呼吸灯和关闭 | 只暴露已确认灯效 |
| `camera_head` / `camera_depth` | 传感器；头部 RGB / 深度 | 名称与 Tianyi/G1 对齐；`image/jpeg` / `image/depth-zlib` |
| `camera_left_arm`、`camera_right_arm` 及各自 `_depth` | 传感器；左右腕 RGB-D | 位置命名明确，两路流独立启停 |
| `camera_front`、`camera_rear` | 传感器；底盘前后双目中的左目彩色流 | 根据设备报告的流类型和 viewpoint 查询实际 ID |
| `camera_left_depth`、`camera_right_depth` | 传感器；底盘左右 ToF 深度 | 查询设备实际深度流，要求支持标准深度 profile |
| `laser_scan` | 传感器；前侧二维扫描 `sensor_msgs/LaserScan` / `sensor/lidar` | 使用 Tianyi 二维扫描卡名称，不与 G1 的 `lidar_cloud` 三维点云混淆 |
| `joints` | 传感器；实测位置、可选速度和力矩 | 提供实际 URDF 后输出 `sensor/skeleton`；无模型时明确降级 `data/json`，避免显示错误的默认人形几何 |
| `model` | 资源；返回实际 URDF | 与 Tianyi/G1 的 `model` 资源契约一致；无资产则返回 unavailable，不伪造模型 |
| `imu` | 传感器；底盘前侧测量 JSON | 与成熟驱动同名；保留 ROSA 的可用字段，不补零伪造姿态 |
| `estop` | 传感器；底盘及关节急停反馈 | 缺失反馈时返回 `null` / 不完整覆盖；不会把未知报告成急停已解除 |
| `loco_state` | 传感器；底盘里程计 `state/odom` | 使用 `common.odom` 的 `motus.odom/1`、`odom_interface`；保留原始位姿/协方差，未测轴为 null |
| `chassis_state` | 传感器；底盘模式、moving、estop、fault | 与里程计、运动命令职责分开 |
| `nav` | 执行；`move_to(x,y,yaw,map_uuid,speed)`、`cancel`、`action_status` | 使用 Tianyi 导航卡名称及 move_to/cancel 动作；速度明确为 m/s，yaw 为 rad |
| `localization` | 执行；`localize`、`cancel`、`action_status` | 调用内置 Localization 技能，可能重新定位；不是轮速里程计 |
| `lift` | 执行；`move(target_height)`、`cancel`、`action_status` | 调用内置 Lift；与双臂控制分开，占用 torso 资源 |

所有传感器支持 `start`、`stop`、`info`。以上是共享语义的对齐，不宣称 Y1 支持 G1 的步态、预置手势、遥操控制权交接或其他硬件专有动作。

传感器 start/stop 分别确认生命周期 running/idle；data_state 和 info 的动态 state 保留 loading、stale、error 等真实采集状态。运行确认不表示已有有效样本。相机启动 RPC 的 streams 只返回本次请求解析出的流，active_streams 单独列出整台设备已启用的流，卡片只采集和关闭自己请求的流，与 RGB/深度启动顺序无关。

## 动作完成与冲突处理

- `loco.move` 持续刷新底盘看门狗，到时或取消后发 stop，看到 `moving=false` 才完成 ACP。速度 admission cap 默认 0.1 m/s、0.2 rad/s；看门狗默认 100 ms。
- `loco` 画布生命周期 stop 同样取消本卡限时移动并制动；idle 仅指卡片生命周期，physical_state/terminal_confirmed 表示停车反馈是否已确认。后台最终制动和 ACP 完成前保留运动资源，制动失败返回 error；空闲 loco 卡停止不会制动其他卡占用的导航工作流。
- `arm.move_pos` / `set_positions` 返回 action_id，后台等待关节反馈进入 0.02 rad 容差后完成 ACP。SDK JointTarget 的未使用字段显式传 None。并发位置动作会拒绝，不偷偷排队。
- `nav`、`localization`、`lift` 动态读取 `skill-catalog`，使用实际包 ID 和最高已注册版本；跨包同名时拒绝执行。仅允许 Navigation、Localization、Lift 三种技能。用官方 WorkflowRepository 创建本驱动工作流，再通过 WorkflowScheduler 启动和观察。
- 只有 `succeeded`、`failed`、`stopped` 终态能结束对应物理动作。cancel 是请求，不能当成已停止。网络故障或超时保留 action_id / 工作流 ID，报告结果未知，可用 action_status / cancel 恢复核对。
- 技能卡的画布生命周期 `start` 返回 ready；`stop` 走取消路径。取消请求成功后返回 idle 表示卡片生命周期已停止，同时通过 physical_state=cancelling、terminal_confirmed=false 和 action_id 明确工作流尚未确认终止，资源占用保留到实际终态。取消 RPC 失败则返回 error/unknown，不伪报闲置或运动完成。
- 本地速度动作与导航、定位共用底盘所有权；未知结果时保留占用。独立物理急停始终由操作员掌握。工作流记录会保留在机器人仓库，便于排查；不会删除操作员的工作流。
- `list` 查询真实技能目录及其 schema。运动操作要求 `confirm_motion: true`。lift 的单位及上下限未由公开 schema 明确，必须先配置下述已验证值，未配置时拒绝发出运动请求。

## 部署与配置

worker 使用**板端厂商已经提供的官方 SDK Python 环境**；安装器不下载 SDK、不执行 `uv sync`，也不创建或更新虚拟环境。先通过厂商支持的方式准备并验证 SDK，保留对应固件、SDK 版本/制品和解释器环境；导入检查通过不代表硬件兼容性已验证。

将完整 `deploy/worker/` 目录复制到板端，并将仓库的 `common/logsafe.py` 放入该目录的 `common/logsafe.py`。从仓库直接运行安装器时会自动使用共享源文件；镜像 `/deploy/worker/` 已包含该模块，不维护重复源码。指定实际服务账户和包含 SDK 的 Python **绝对路径**（可指向厂商虚拟环境；路径不含空格）：

```sh
WORKER_USER=<实际账户> WORKER_PYTHON=/absolute/vendor-sdk-env/bin/python bash install.sh --check
WORKER_USER=<实际账户> WORKER_PYTHON=/absolute/vendor-sdk-env/bin/python bash install.sh
```

`WORKER_USER` 缺省为当前用户（通过 sudo 启动时采用 SUDO_USER）；`WORKER_PYTHON` 缺省为当前 PATH 找到的 python3，SDK 不在其中时必须显式指定。安装器先以最终服务用户检查 Python >=3.9 及 worker 所需的 ROSA 模块/符号，输出解释器、模块位置和可获得的包版本；检查失败时不写服务文件。`--check` 仅执行预检并打印渲染后的 unit，不安装或启动服务。服务模板中的占位符由安装器替换，**不能直接复制模板到 systemd**。

生成的 unit 使用确定的 User 和绝对 Python 路径直接执行 worker，不依赖 uv 或某个用户的 ~/.local/bin。worker 源文件由 root 管理、运行用户可读；SDK 环境必须由该用户访问。若 SDK 需要额外动态库/运行环境，显式放入下述 EnvironmentFile，不能依赖交互式 shell 的初始化。升级旧安装时会重启服务采用新解释器，旧 .venv 不再使用且不会被自动删除。

头部/腕部硬件在运控板，底盘传感器在导航板；标准 RPC 的跨板连通性仍需实机验证，不能从同机 loopback 测试推断。

可在 `/etc/default/cruzr-y1-rosa-worker` 覆盖 worker 环境：

```sh
CRUZR_Y1_CHASSIS_SERVICE_ID=chassis
# 仅在确认实际 JointControlService 服务名后设置：
# CRUZR_Y1_JOINT_CONTROL_SERVICE_ID=<实际服务名>
```

`chassis` 只是指南示例，可覆盖。未配置 JointControlService 时，joints 保持双臂反馈并声明 coverage；配置后调用 get_joint_ids，订阅全部实际关节，包括设备提供的升降关节。

容器的 `config.yaml` 可通过共享运行时的 CONFIG_PATH 替换。关键部署项：

- `plugins.lift.native_units_per_m`：每米对应的 Lift.targetHeight 原生单位数；必须由 SDK/设备 schema 确认。
- `plugins.lift.min_height_m` / `max_height_m`：相同零点下已验证的绝对目标高度范围，不能把产品行程直接当成绝对限位。
- `plugins.model.urdf_path` 或 `CRUZR_Y1_URDF_PATH`：实际 Y1 URDF；建议放 `/opt/phanthy-motus/data/`，部署片段已挂载该目录。关节名称与模型不一致时拒绝输出错误骨架。
- 相机 `stream_id` 留空时按 get_device_info 的 supported_streams 查询；多路歧义时明确报错，需配置实际 ID / viewpoint，不猜 `color` / `depth`。深度查询 list_supported_stream_profiles 并选择支持的 640×480、16UC1 profile；不支持时明确报错，不误标图像。

相机取帧使用每台相机自己的锁，不阻塞底盘制动。关闭 RGB 只关闭 RGB 流；最后一路流关闭后才关闭相机。worker 状态订阅有超时并释放订阅；RPC 超时取消对应 asyncio task，但不能据此断言硬件未执行。

板端 worker 在导入帮助模块及 SDK 前安装共享 `common.logsafe`，使 Python stdout/stderr 按行原子输出、去除控制字符并限长。HTTP 访问/协议错误记录恢复为带 `[worker-http]` 前缀的日志，请求行使用 unicode_escape 转义并截取最多 200 字符；不记录 RPC 请求体。高频取帧、传感器轮询和底盘看门狗成功请求按固定方法分别统计，仅记录首次及每第 100 次，错误后的首次成功会立即记录；HTTP 错误和 HTTP 200 内的 RPC error 均不采样，低频控制操作保留逐次记录。计数器跨请求线程共享且仅保存固定方法集合。该 writer 保护 Python 输出，不能保证直接写操作系统 fd 的原生 SDK 日志也经过转换。

## 公开资料仍缺少的部分

以下均未声称已经有真实硬件实现：

- **电池**：官方[电池指南](https://ihdev.ubtrobot.com/zh-cn/guides/system-services/system/battery/)为“建设中”，产品页的 48 V / 20 Ah 规格不能替代实时数据服务。
- **末端执行器**：官方[指南](https://ihdev.ubtrobot.com/zh-cn/guides/system-services/hardware-control/end-effectors/)为“建设中”。产品页只说明可更换末端和二指夹爪 Modbus RTU，缺少具体寄存器、地址、反馈与故障协议，不能伪造 hand/gripper 控制卡。
- **模型资产**：已实现加载和资源返回，当前公开产品页/参考中未找到实际 URDF/mesh 下载；不把其他机器人的模型当作 Y1。

已接入的来源：[底盘/里程计](https://ihdev.ubtrobot.com/zh-cn/guides/system-services/hardware-control/chassis/)、[产品实体 ID](https://ihdev.ubtrobot.com/zh-cn/reference/cruzry1/overview/)、[内置技能 schema](https://ihdev.ubtrobot.com/zh-cn/reference/cruzry1/builtin-skills/)、[管理工作流](https://ihdev.ubtrobot.com/zh-cn/guides/skills-and-workflows/manage-workflows/)、[执行工作流](https://ihdev.ubtrobot.com/zh-cn/guides/skills-and-workflows/run-workflows/)。

## 验证

```sh
PYTHONPATH=ubtrobot/cruzr_y1 python3 -m unittest discover -s ubtrobot/cruzr_y1 -p 'test_*.py' -v
python3 scripts/check_service_yml.py ubtrobot/cruzr_y1
PYTHONPYCACHEPREFIX=/tmp/cruzr-pycache python3 -m compileall -q ubtrobot/cruzr_y1
```

离线测试包括卡片清单及成熟驱动名称对齐、里程计字段、急停未知态、模型缺失和关节名称匹配、相机共享流停止、状态订阅超时、限时移动停车失败、技能发现及终态等。测试使用 SDK 替身和 loopback HTTP，不代表实机通过。

官方文档引用的 `cruzry1` SDK 仓库在此前开发环境返回 Repository not found，因此本驱动已移除该 Git 安装依赖，要求使用板端厂商预置/交付的 SDK 环境。真实 SDK 版本与固件兼容性、镜像构建、跨板通信、硬件方向、单位、限位和急停行为仍需验证。容器本身不安装该 SDK，镜像构建与板端环境验证是两项独立事项。

镜像依赖说明：PyYAML 用于配置加载，Pillow 用于 RGB 转 JPEG；两者可能增加镜像体积，`--no-cache-dir` 仅避免保留 pip 下载缓存。当前尚未测量基础镜像已有版本及新增层大小，不能给出可靠的 MB 数值。现有依赖约束也不是完整锁定；需在可运行的 ARM64 构建环境验证具体版本与基础镜像后固定，而不是随意指定未经测试的版本。本次生命周期修复未增加镜像依赖或修改 Dockerfile。

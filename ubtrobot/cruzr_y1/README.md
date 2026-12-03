# Cruzr Y1 驱动

框架与驱动容器部署在外挂 Jetson，容器复用 `common.vendor_runtime` 暴露 MCP，仅在 loopback DDS domain 42 发布 Agent Core 数据。默认 `external_ros` 模式在独立子进程中接收机器人原生 ROS 数据，不依赖 ROSA Python SDK；`rosa_rpc` 模式保留完整 SDK 卡片及 ACP 控制路径。两种模式共用 loopback RPC，默认端口 **18748**，避开框架 ModelHub 的 15741 及 Kuavo 驱动的 15749。MCP 使用 **15751**（`http://localhost:15751/mcp`），避开 PrimeBot Q1 的 15748；升级后需重新创建驱动容器以应用新的 MCP 配置。

## 外挂 Jetson（默认模式）

接线：Jetson `eno1` → 机器人有线网络；导航板 `192.168.1.4`。Jetson 另用 Wi-Fi/另一网口上网，机器人网口不设置默认网关，不修改机器人原有网络或服务。配置一个未占用的 `192.168.1.x/24` 地址；本次读取的机器人 FastDDS 配置将 `192.168.1.254` 列为发现 peer，建议在确认未占用后优先使用该地址。不要占用导航板 `.4`、运控 `.112`、Android `.111`。

在 Jetson 上先确认接口名、链路、地址及路由：

```sh
ip -br link
ip -4 addr show dev eno1
ip route get 192.168.1.4
ping -c 3 192.168.1.4
```

通过 Jetson 的网络管理工具持久设置地址；驱动不自动更改主机网络。无需挂载 SSH 私钥，也无需在机器人安装 Docker 或本驱动。部署原有 `deploy/service.yml` 即可，默认网络参数如下（可通过 Compose 环境覆盖）：

```sh
CRUZR_Y1_BACKEND=external_ros
CRUZR_Y1_ROBOT_INTERFACE=eno1
CRUZR_Y1_ROBOT_IP=192.168.1.4
CRUZR_Y1_ROBOT_DOMAIN=23
```

驱动启动独立 reader 进程，基于 `eno1` 实际 IPv4 生成专用 FastDDS UDP 配置，单独加入 domain 23。读取 BEST_EFFORT、有限队列的 `/odom`、`/imu`、`/scan`；父进程保持原有 loopback domain 42 和共享 DDS profile。reader 异常退出每 5 秒重试，驱动退出时回收子进程。源地址必须与机器人处于同一 /24 子网，禁止使用 domain 42 接入机器人网络。无需 privileged 容器、SSH、ROS discovery server 或额外 Python 依赖。

默认注册完整卡片列表。`loco_state`、`imu`、`laser_scan` 接入原生 ROS 数据，`model` 仍需提供真实 URDF（资源工具可能不显示在传感器卡片列表）。其他卡片以 `[未接通]` 描述和 `available=false` 明确说明 SDK/运行模式限制，info 返回 unavailable，start/运动请求报错且不会发送硬件 RPC；停止返回 idle。卡片可见不表示能力已接通，也不会轮询不存在的 SDK。数据缓存每路只保留最新一份，默认超过 1 秒未更新即报 stale；尚未收到则报 loading，不生成零值、假急停状态或控制命令。loading/stale 以正常 RPC 数据状态传输并由卡片客户端拒绝作为新样本，避免断线期间高频轮询产生大量访问错误日志；真正的 RPC 错误仍逐次记录。`/health` 展示后端、实际收到的源及数据年龄；ready 表示三路数据均新鲜，不代表具备运动控制能力。

```sh
curl -fsS http://127.0.0.1:18748/health
```

2026-12-03 对导航板的只读检查确认：固件 `0.10.0+build.78`，原生 `ros-adapter.service` 启用 domain 23，配置中打开 IMU、odom、ToF 等桥接；二进制包含 `/odom`、`/imu`、`/scan` 标准消息接口。本实现使用三路标准传感器 topic，并可选接收 `/slam/pose` 供定位展示；后续已在运控板原厂 ROS 容器通过单播探测收到三路数据（10 秒内 odom 496 条、IMU 2023 条、scan 152 条）；后续也已在外挂 Jetson 上验证原生数据、预览端口与框架本机 DDS 输出。没有根据二进制方法名猜测控制协议。

导航板系统 Python 3.11 与 `/opt/python3.12` 均未找到可导入的 `rosa` / `cruzry1`。后续运控板检查在原厂容器中找到 `rosa_py 2.0.0`，但缺少本 worker 所需的 `RobotAppContext` / `rosa.hardware`；还找到多套模型候选，尚未确认哪套与当前 Y1 实机一致。详见 [两板检查记录](BOARD_INSPECTION.md)。相机、关节、电池/急停/底盘状态、导航及运动控制仍需官方 SDK 与实际服务发现；只把私钥放入 Jetson 并不能自动提供这些能力。

## 上板验证

启动驱动容器后，先检查 `http://127.0.0.1:18748/health`：应显示 `backend=external_ros_readonly`、三路 `sources_age_s` 均小于 1 秒、`state=ready`，并明确 `control_available=false`。然后在框架检查 `loco_state`、`imu`、`laser_scan` 三张卡的数据。默认模型卡没有提供 URDF 时返回 unavailable，这是当前已知限制。

镜像内提供只读烟测脚本，可独立验证机器人→RPC→卡片→本机 DDS 全链路；使用临时 RPC 18749 和独立测试 namespace，不发出运动指令、不向框架注册新驱动：

```sh
docker exec embodied-ubtrobot-cruzr-y1 bash -lc \
  'source /opt/ros/humble/setup.bash && python3 /work/smoke_external.py --interface eno1 --check-core'
```

成功会输出 `result=PASS`，`core.received` 三项均大于零，随后回收临时 reader。更换网口名时同时修改部署参数和命令中的 `--interface`。错误中出现 `robot_source_loading/stale` 时，先检查网口地址、链路、导航板 `ros-adapter.service` 和 domain 23；不要把框架的 domain 42/profile 改成机器人网络配置。

已在运控板原厂 ROS Humble 容器及外挂 Jetson 上运行同一份 reader、WorkerClient 和卡片代码，验证原生三路数据、激光点云/JSON、位姿展示/odom 都能到达 loopback domain 42。Jetson 上的测试修复先备份后更新到现有容器；这不代替新镜像的 CI 构建验证，重新创建旧镜像容器会丢失热修复。

## 可选：SDK worker 与 SSH 转发

拿到与固件匹配的官方 SDK 后，可在 Jetson 上验证 SDK 跨板发现能力并本地运行 worker，或将 worker 放在已具备 SDK 的机器人板上。后者使用 SSH 只转发 loopback 端口，禁止将无认证的 HTTP worker 绑定到机器人 LAN。`deploy/worker/install.sh` 仍用于该可选路径，不是默认部署的前置步骤。

私钥留在 Jetson 主机 `~/.ssh/3rbadm_id`，权限 600。先通过可信来源核对机器人 SSH 指纹并写入主机 known_hosts。单独启动隧道（默认连接机器人有线地址）：

```sh
chmod 600 ~/.ssh/3rbadm_id
ssh -NT -i ~/.ssh/3rbadm_id -o BatchMode=yes -o IdentitiesOnly=yes \
  -o StrictHostKeyChecking=yes -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
  -L 127.0.0.1:18748:127.0.0.1:18748 3rbadm@192.168.1.4
```

可选 `deploy/cruzr-y1-tunnel.service` 是 Jetson 的 systemd **用户服务**模板；确认账户、地址、私钥、known_hosts 和远端 worker 均正确后再安装。容器继续使用 host 网络，无需访问私钥。随后将 Compose 环境设为 `CRUZR_Y1_BACKEND=rosa_rpc` 并重新创建驱动容器。该模式不启动只读 reader，恢复下表全部已配置卡片；SDK/远端不可用会明确报错，不能以卡片存在作为实机能力已验证的证据。隧道只承载 JSON RPC，相机带宽/延迟需实测；也可在 Jetson 本地运行经过验证的 SDK worker 避免相机走 SSH。

旧 worker 使用 15741 时需同步迁移到 18748（远端 `/etc/default/cruzr-y1-rosa-worker` 设置 `CRUZR_Y1_WORKER_PORT=18748` 并重启）。不要在本机同时启动只读 reader 和隧道/SDK worker 占用同一端口。

## SDK 模式卡片与功能边界

| 卡片 | 类型与能力 | 对齐方式 |
|---|---|---|
| `loco` | 执行；`move(vx, vy, vyaw, duration)`、`stop_move`；保留 `drive`、`brake`、`park`、`enter_free_drive` | 与 G1 同名并提供限时速度动作；`drive` 是一次看门狗指令，不是导航 |
| `arm` | 执行；`move_pos(left_positions, right_positions)`、`enable`、`disable`、`info`；保留 `set_positions` | 与 Tianyi 关节位置卡同一职责；角度用度，关节顺序按 Y1 产品定义，不借用其他机器人的顺序 |
| `light` | 执行；文档示例的青色呼吸灯和关闭 | 只暴露已确认灯效 |
| `camera_head` / `camera_depth` | 传感器；头部 RGB / 深度 | 名称与 Tianyi/G1 对齐；`image/jpeg` / `image/depth-zlib` |
| `camera_left_arm`、`camera_right_arm` 及各自 `_depth` | 传感器；左右腕 RGB-D | 位置命名明确，两路流独立启停 |
| `camera_front`、`camera_rear` | 传感器；底盘前后双目中的左目彩色流 | 根据设备报告的流类型和 viewpoint 查询实际 ID |
| `camera_left_depth`、`camera_right_depth` | 传感器；底盘左右 ToF 深度 | 查询设备实际深度流，要求支持标准深度 profile |
| `laser_scan` | 传感器；首口 `sensor/pointcloud`、次口 `data/json`，保留原生 ROS `/scan` | 对齐 Kuavo5-w：`UInt8MultiArray`，小端 step/count + float32 XYZI，z=0；不是三维雷达 |
| `joints` | 传感器；实测位置、可选速度和力矩 | 提供实际 URDF 后输出 `sensor/skeleton`；无模型时明确降级 `data/json`，避免显示错误的默认人形几何 |
| `model` | 资源；返回实际 URDF | 与 Tianyi/G1 的 `model` 资源契约一致；无资产则返回 unavailable，不伪造模型 |
| `imu` | 传感器；底盘原始测量 JSON，最高 30Hz | 对齐 PR519 的源时间/采集语义；源时钟未验证，不冒充相机 IMU 计算口 |
| `estop` | 传感器；底盘及关节急停反馈 | 缺失反馈时返回 `null` / 不完整覆盖；不会把未知报告成急停已解除 |
| `loco_state` | 传感器；首口当前位姿 `data/json`，次口 Navi `state/odom` | 展示可选 map 定位，缺失时明确回退 odom；Navi 保持 body 速度与 `motus.odom/1`，不混入 map 位姿时间 |
| `chassis_state` | 传感器；底盘模式、moving、estop、fault | 与里程计、运动命令职责分开 |
| `nav` | 执行；`move_to(x,y,yaw,map_uuid,speed)`、`cancel`、`action_status` | 使用 Tianyi 导航卡名称及 move_to/cancel 动作；速度明确为 m/s，yaw 为 rad |
| `localization` | 执行；`localize`、`cancel`、`action_status` | 调用内置 Localization 技能，可能重新定位；不是轮速里程计 |
| `lift` | 执行；`move(target_height)`、`cancel`、`action_status` | 调用内置 Lift；与双臂控制分开，占用 torso 资源 |

所有传感器支持 `start`、`stop`、`info`。以上是共享语义的对齐，不宣称 Y1 支持 G1 的步态、预置手势、遥操控制权交接或其他硬件专有动作。

传感器 start/stop 分别确认生命周期 running/idle；data_state 和 info 的动态 state 保留 loading、stale、error 等真实采集状态。运行确认不表示已有有效样本。相机启动 RPC 的 streams 只返回本次请求解析出的流，active_streams 单独列出整台设备已启用的流，卡片只采集和关闭自己请求的流，与 RGB/深度启动顺序无关。


## 展示与空间计算输入（参照 PR519）

本驱动参考 [Tianyi PR519](https://github.com/4paradigm/phanthymotus-driver/pull/519) 的生产者语义：展示口与计算口分开；原始 ROS `header.stamp` 保留为整数纳秒，单独保留接收时间，不在轮询时刷新测量时间。重复或倒退的非零源时间不更新 reader 缓存；这类来源需要恢复时间递增或重启 reader 建立新会话。缺失源时间时明确标记 read_completion，不凭 SDK timestamp 数值大小猜时间单位。`clock_mapping.verified=false` 表示未完成跨板时钟标定，不能据此声称硬件同步。

- IMU 展示从原来的 50Hz 降到最高 30Hz，保留原始测量与协方差，重复源样本不重发。当前是底盘 IMU；缺少真实 camera_from_sensor 旋转、传感器原点和平移，不声明 PR519 的相机 `sensor/imu` 计算口，也不填单位矩阵/零杆臂。info 明确返回 camera_imu unavailable。
- `loco_state` 提供 `/<ns>/loco/state`（data/json）和 `/<ns>/state/odom`（state/odom）。展示口包含 position、orientation、yaw_rad、body 速度及明确的 frame/来源；存在新鲜 `/slam/pose` 时使用其独立源时间，否则明确显示 odometry/loading/stale。Navi 的速度与时间来自底盘 odom，不会用另一时刻的 map 定位替换。未测轴保持 null。
- 激光按 Kuavo5-w 输出 `/<ns>/state/laser_scan/points`（sensor/pointcloud）和 `/<ns>/state/laser_scan`（data/json）；原生 `/<ns>/scan`（LaserScan）继续供 ROS 消费者使用，不再错误声明为前端 JSON 格式。点云保持真实 laser 轴，不捏造安装到 body 的变换。启动阶段 reader 暂未就绪会自动重试。
- SDK 相机 display header 优先保留明确的源时间；未知 timestamp 单位不猜测，缺失时仅标记展示读取时间。重复帧标识不重复编码/发布。相机 info 的 `metadata.computation` 明确表明尚未验证 registered RGB-D 几何与 capture clock，不声明已提供 PR519 的校准计算输入。当前相机仍未接通；后续接入需要同一采集 owner、真实 K/深度单位、共享 RGB-D 时钟及真实外参，不能用这次格式修复代替这些验证。

升级后需刷新驱动工具列表。旧画布激光节点如果仍保存 `sensor/lidar` 或旧 `/scan` 端口，应重新添加该卡或重新绑定到新 pointcloud 输出；`loco_state` 的展示和 Navi 连接也应分别选择对应的新端口。

## 动作完成与冲突处理

- `loco.move` 持续刷新底盘看门狗，到时或取消后发 stop，看到 `moving=false` 才完成 ACP。速度 admission cap 默认 0.1 m/s、0.2 rad/s；看门狗默认 100 ms。
- `loco.stop_move` 与画布生命周期 stop 只取消本卡持有底盘资源的限时移动；空闲或底盘由 nav/localization 占用时返回 idle，不发送制动。归属检查与制动持有同一把资源锁。显式 `brake` 仍是全底盘制动命令。
- `loco` 画布生命周期 stop 同样取消本卡限时移动并制动；idle 仅指卡片生命周期，physical_state/terminal_confirmed 表示停车反馈是否已确认。后台最终制动和 ACP 完成前保留运动资源，制动失败返回 error；空闲 loco 卡停止不会制动其他卡占用的导航工作流。
- `arm.move_pos` / `set_positions` 返回 action_id，后台等待关节反馈进入 0.02 rad 容差后完成 ACP。SDK JointTarget 的未使用字段显式传 None。并发位置动作会拒绝，不偷偷排队。
- `nav`、`localization`、`lift` 动态读取 `skill-catalog`，使用实际包 ID 和最高已注册版本；跨包同名时拒绝执行。仅允许 Navigation、Localization、Lift 三种技能。用官方 WorkflowRepository 创建本驱动工作流，再通过 WorkflowScheduler 启动和观察。
- 只有 `succeeded`、`failed`、`stopped` 终态能结束对应物理动作。cancel 是请求，不能当成已停止。网络故障或超时保留 action_id / 工作流 ID，报告结果未知，可用 action_status / cancel 恢复核对。
- 技能卡的画布生命周期 `start` 返回 ready；`stop` 走取消路径。取消请求成功后返回 idle 表示卡片生命周期已停止，同时通过 physical_state=cancelling、terminal_confirmed=false 和 action_id 明确工作流尚未确认终止，资源占用保留到实际终态。取消 RPC 失败则返回 error/unknown，不伪报闲置或运动完成。
- 本地速度动作与导航、定位共用底盘所有权；未知结果时保留占用。独立物理急停始终由操作员掌握。工作流记录会保留在机器人仓库，便于排查；不会删除操作员的工作流。
- `list` 查询真实技能目录及其 schema。运动操作要求 `confirm_motion: true`。lift 的单位及上下限未由公开 schema 明确，必须先配置下述已验证值，未配置时拒绝发出运动请求。

## SDK worker 部署与配置（可选）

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

镜像依赖说明：PyYAML 用于配置加载，Pillow 用于 RGB 转 JPEG；两者可能增加镜像体积，`--no-cache-dir` 仅避免保留 pip 下载缓存。当前尚未测量基础镜像已有版本及新增层大小，不能给出可靠的 MB 数值。现有依赖约束也不是完整锁定；需在可运行的 ARM64 构建环境验证具体版本与基础镜像后固定，而不是随意指定未经测试的版本。本次资源隔离修复与 MCP 端口迁移不新增依赖；Dockerfile 仅同步更新 EXPOSE 端口，不增加构建层。

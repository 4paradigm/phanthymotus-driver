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

## motion_state 机身状态卡片

在 Motus 添加「启元 Q1 探索版 → motion_state」。参照 Bumi 的只读 `sensor` 卡片，
没有动作参数或执行按钮，默认每 0.5 秒向 `/<namespace>/motion/state` 发布 `data/json`。
驱动启动后自动出流，画布的 `start/stop/info` 不启动或停止机身运动。

| 字段 | 含义 |
| --- | --- |
| `posture` | 新鲜姿态四元数、横滚／俯仰／偏航角及直立、接近水平、倾斜或倒置的朝向分类 |
| `workmode` | 当前官方模式编号、原始名称、中文含义、运行／切换状态、`switch_ready` 与阻尼保护标志 |
| `motion` | 官方有限状态机、形态、运动／倒地／提起标志、动作名称、播放器状态、进度及任务 ID |
| `action_readiness` | 每个动作的本地前置条件是否满足、中文名称和原因；包含 36 个动作及 `reset` |
| `available_actions` | 当前通过本地前置检查且所需服务可用的动作名称 |
| `fresh/state` | 数据是否新鲜；`live` 为有效、`waiting` 为等待数据、`stale` 为数据缺失或过期 |

`posture.orientation_estimate` 增加直立 `upright`、仰卧朝向 `supine`、俯卧朝向 `prone`、
侧躺朝向 `side_lying`、倒置 `inverted` 和无法判定 `unknown`。它由驱动对机身上报的
四元数进行归一化，将世界重力方向投影到机身坐标系推算；`source_kind=driver_inferred`，
不是厂商直接输出的姿态枚举。`gravity_body_xyz`、`source`、`frame_id` 保留判断依据。
目前只识别已检查的 `/torso_imu_orientation` 或 `/aima/hal/imu/state` 的 `q1_imu_state`
坐标系；其他来源／坐标系、无效或过期数据，以及同时满足多个方向阈值的边界姿态均显示未知。

显示分类参考本机 Q1 运控 `security_guard.yaml` 的重力分量阈值 0.7，采用机身 X 向前、
Y 向左、Z 向上的坐标约定。仰卧／俯卧方向仍需实机验收；它仅表示躯干朝向，不能确认身体
接地或动作完成，`physical_state_confirmed=false`。旧的 `posture.classification` 粗分类、
`upright` 字段及动作检查保持原样，**动作直立门槛仍为 `body_up_z > 0.85`，新显示分类不参与授权**。
`posture.folded.state=unknown`、`confirmed=null`：目前没有接入可确认折叠形态的反馈，
不会由收储模式 1001、仰卧／俯卧朝向或历史指令猜测折叠完成。

来源标注：`posture.provenance` 区分机身四元数与驱动计算的姿态角／粗分类；
`workmode`、`motion` 的 `source_kind=robot_reported` 表示原始运控字段来自机身，
中文及枚举名称映射标为 `labels_source=driver_mapping`；
`assessment.readiness_source=driver_precheck` 表示动作条件是驱动的本地预检查。

卡片和动作卡共用一个厂商 DDS 进程。状态卡只读取订阅缓存，**不调用运动服务，也不周期调用
GetMcAction**。厂商进程以最多一帧的队列传递最新观察；即使动作服务等待回复，订阅仍可更新。
Core 的 `info` 仅返回本地快照，不阻塞服务发现；首次连接可能需要数十秒。

运控和姿态数据分别检查 0.5 秒新鲜度，并在输出时重新计算年龄。
数据过期后清空当前模式／朝向判断，所有相关动作条件变为不可提交，旧样本不会一直显示就绪。
仅姿态过期时，依赖姿态的 36 个动作不可提交；`reset` 沿用动作卡的独立条件，
仍可在新鲜运控数据、适用模式和所需服务均满足时显示可提交。运控过期或整帧缓存过期时，
包括 `reset` 在内的全部条件关闭。`reset` 不表示物理动作已完成，也不是急停。
消费者还须检查 `timestamp_ms`，避免在整个 driver 停止后使用最后一帧。
`action_readiness` 复用动作卡的前置逻辑；状态观察的 `assessment.rpc_verified=false`，
只表示根据实时遥测可以提出请求，动作卡实际执行前仍查询 RPC、核对实时模式和状态，
最终由官方运控决定是否接受。停止动作卡、已有请求处理或所需服务不可用时，不报告可提交。
`can_request=true` 不代表已获得操作者确认；动作请求仍须单独携带 `confirm=true`。

身体朝向与运控模式分开显示：当前接入的 SDK 消息提供姿态角和模式，没有直接给出经验证的
“仰卧／俯卧／收储已完成”分类。新增仰卧／俯卧标签为朝向推算。卡片不会把
`LIE_FACE_UP`、`LIE_FACE_DOWN` 或 `STORE_DEFAULT`
的模式回执当作对应身体姿态完成，也不会把 IMU 直立等同于双脚稳定着地。
收储、仰面躺下、俯卧等保留为运控模式提示；不能确定的物理姿态保持未知。
`is_fallen` 是官方防摔检测标志，可能保持到重新解锁，不等同于对当前躺姿的分类。

本分支基于 #584 的 Q1 基础驱动及 #629 已验收动作卡，在独立 `feat/q1-motion-state`
分支开发。相对这些前置提交，motion_state 增量没有增加 SDK 或系统依赖，也不改变机身官方运控。
完整 Q1 驱动仍需下载校验后的厂商 SDK 并编译消息接口；依赖和镜像体积见下文。

### 独立只读调试部署

`deploy/motion_state_debug.py` 只注册 `motion_state`，复用被动遥测进程，
不注册 `preset_postures` 或任何移动卡片。`start/stop/info` 均不发送机身动作；
退出时关闭自己的遥测进程。该入口可与完整 Q1 驱动并行运行。

默认使用端口 `15759`、Core 注册标识 `primebot-q1-motion-state-debug`、显示名
“启元 Q1 状态卡调试（只读）”，话题为 `/primebot_q1_motion_debug/motion/state`。
部署前检查端口和 Core 注册是否已有占用；可通过 `CONFIG_PATH` 指定独立配置。
调试流的动作条件只是当前遥测下的本地预检查，不代表其他控制实例空闲或已批准运动。

在已具备本分支文件和 ROS 环境的镜像中，从 `/work` 运行：

```bash
source /opt/ros/humble/setup.bash
source /q1_ws/install/setup.bash
PYTHONPATH=/work AGENT_CORE_URL=https://localhost:15678 python3 primebot/q1/deploy/motion_state_debug.py
```

完整驱动的标准构建和入口保持不变。调试容器／镜像应命名为
`q1-motion-state-debug-<commit>`／`q1-motion-state-debug:<commit>`，并记录基础镜像版本；
基于 bot 镜像增量构建的调试镜像不是原始 bot 发布镜像。正式替换共享驱动需统一协调。
独立镜像可在 `primebot/q1` 目录使用 `deploy/Dockerfile.motion-state-debug` 构建，
通过 `--build-arg BASE_IMAGE=<已验证的Q1镜像>` 明确指定包含 ROS、SDK 和公共运行时的基础镜像。
机身部署沿用主机网络和 Core DDS 配置的只读挂载，并将 `AGENT_CORE_URL` 指向实际 Core。

## preset_postures 出厂动作卡片

在 Motus 添加「启元 Q1 探索版 → preset_postures」。布局沿用 Bumi 的
`semantic_action`：一个 `action` 下拉框、每个动作独立的中文说明以及执行按钮，
无需填写 SDK 动作编号或文件路径。卡片类型是 `actuator`，开启画布只准备卡片，
不会自动使能电机、起身或播放动作。

动作 schema 标注 `x-is-dangerous=true`。所有运动选项（含 `reset`）显示 `confirm` 参数，
每次请求必须显式传入布尔值 `true`，例如 `{"action":"wave","confirm":true}`。
该参数没有默认值；缺失、false、字符串或数字均返回 `CONFIRM_REQUIRED`，
在连接工作进程、查询服务或排队动作之前拒绝。确认不会被驱动保存并沿用于下一次请求，
也不会放宽既有姿态、运控、服务和并发检查；若画布保存了勾选值，每次执行前仍须重新核对现场。
`status`、`info` 和只改变卡片生命周期的 `start/stop` 不要求确认，也不发送运动指令。
旧画布／调用方需更新卡片定义并为运动请求提供此参数；只读状态查询接口保持不变。

| 动作类别 | action（中文含义） |
| --- | --- |
| 基础姿态 | `lie_face_up` 仰面躺下（1010）、`lie_face_down` 趴下／俯卧（1009）、`stand_up` 自主站起（1007）、`store_default` 折叠收储（1001） |
| 上肢互动 | `wave` 挥手、`beckon` 招手、`handshake` 握手、`bump_fists` 碰拳、`show_happiness` 开心、`make_heart` 比心、`cheer` 加油、`stretch` 伸懒腰、`speak_a/b/c` 三种讲话、`hug` 拥抱、`refuse` 拒绝、`dance_a/b/c` 三种上肢舞蹈 |
| 全身动作 | `intro_pose7` 亮相、`boxing` 拳击、`dance_locking` 锁舞、`dance_mj` 星际滑步、`dance_go` 跃动时刻、`happy_pick` 元气蹦蹦、`dance_q` 奇妙节拍、`show_enter` 闪亮登场、`show_return` 潇洒退场、`run_jump` 欢乐巡游、`siuzhuan` 进球狂欢、`dream_fly` 梦羽轻扬、`dance_babyq` 星际萌芽、`taiji` 太极、`explosive_gunfire` 爆裂节拍、`xinbaodao` 新宝岛 |
| 操作与查询 | `reset` 动作复位；`status` 只读查询当前运控状态、服务可用性和上次请求结果 |

上肢互动和全身舞蹈执行前，由操作者确认机器人稳定站立、双脚着地、空间平坦防滑且无人和障碍物，
并准备官方急停。驱动检查新鲜有效的机身直立朝向与运控的
`RUNNING/switch_ready`，只从走跑、全身控制或越障模式进行直接切换。
高层运控从 `/torso_imu_orientation` 读取朝向；若原始 IMU 有有效数据则优先使用。
姿态数据缺失或超过 0.5 秒时，`standing=null` 表示未知，禁止执行动作。
当前机身固件的 `GetMcAction` 没有填充切换就绪字段：驱动使用
`/aima/mc/common/state` 中不超过 0.5 秒、且与 RPC 模式及状态一致的数据，
并保留 `rpc_switch_ready` 与 `switch_ready_source` 便于诊断。
无论 RPC 自身的 `switch_ready` 是否为 true，都必须取得不超过 0.5 秒且与 RPC 一致的原生状态。
站立互动、舞蹈和复位要求 `is_fallen/is_lifted/is_moving` 三项明确为 false；
缺失、未知、过期、时间戳在未来或查询不一致均不能授权，也不会显示 ready。
等待姿态数据会计入原生状态年龄，模式切换后及最终发送前再次检查，避免把等待前的样本当作仍然新鲜。
构建补充的消息定义及固件兼容性见 [motion_msgs](motion_msgs/README.md)。
上肢动作通过 `SetMcPresetMotion` 执行（16 个 Q1 枚举）；全身动作通过
`SetMcMotion` 执行（16 个官方公开名称）。下发前分别确认进入
`BIPED_WHOLE_BODY_CTRL` 或 `BIPED_WALK_RUN`，不会从被动、阻尼、躺姿或收储模式自动起身。
枚举来自[官方接口说明](https://github.com/QyroTech/qyro-q1-sdk/blob/main/docs/zh/接口说明.md)，
与既有 v1.1.8.0 SDK 匹配。机身配置中其他未在公开文档列出的动作没有加入卡片。

四个基础姿态通过一次 `SetMcAction` 直接发送对应枚举和名称，不调用上肢动画或全身舞蹈接口。
`lie_face_up/lie_face_down` 要求稳定直立且处于走跑、全身控制或越障模式。
`stand_up` 从地面姿态请求起身，直立时拒绝重复起身；`store_default` 请求官方折叠收储。
后两者不套用“必须站立、不得报告倒地”的条件，具体起始姿态与模式切换是否合法交给官方运控判断。
四个动作都要求新鲜且与查询一致的运控状态、有效朝向、切换就绪、未被提起且未移动，
阻尼保护模式下拒绝执行。驱动不会为满足条件而先切被动、阻尼或自行串联其他动作。
固件拒绝时原样保留 `code/state/reason`，操作者使用官方方式调整后再显式提交。
`status.basic_action_readiness` 分别说明四个动作的本地前置条件；`can_request=true`
仅表示可提交请求，不保证固件接受。顶层 `ready/not_ready` 仍描述站立互动／舞蹈的条件，
因此躺姿下 `not_ready` 不代表不能请求 `stand_up`。
基础姿态回执包括 `target_action`、起始状态和任务编号；随后用 `status` 查询实时模式、朝向和
`last_request`，物理完成由现场观察确认，不把到达某个模式或等待固定时长当作完成。

37 个动作／复位选项在连接就绪后，先返回 `state=request_processing`、唯一 `request_id`
及 `request_finished=false`，后台继续查询、切换模式和提交所选请求，避免 MCP 同步等待
最长 25 秒。通过立即返回缓存的 `info` 查看 `active_request_id`，处理结束后按编号匹配
`last_request.request_id`，读取 `request_finished=true` 及接受／拒绝／未知／取消结果。
`status` 仍为同步只读查询；尚未初始化、停用或繁忙时不生成请求编号，也不排队。

`request_finished` 仅表示请求处理结束；最终 `state=accepted` 和 `task_id` 表示厂商服务
已接受请求，**不代表物理动作完成**。所有结果保持 `execution_confirmed=false`。
目前未接入可确认这些动作物理完成的终态信号，因此不声明 `x-completion`、不返回 ACP
`action_id`，也不发送 `/api/acp/complete` 事件，避免把服务回执当作动作完成释放屏障。
不能用请求处理结束来自动串联物理动作；下一动作仍须结合 `motion_state` 与现场观察确认，
每次实际提交仍重新检查运控条件。发送后的停止不声称机身已停止。

没有使用定时等待伪造完成通知。服务错误同时检查 `header.code` 和 `state`，
运动命令超时不重试；`unknown` 表示可能已发送命令但结果未确认。
ROS 客户端由隔离进程复用，首次服务发现最多等待 8 秒并等待连接匹配。
只有只读 `GetMcAction` 响应超时可重试一次，运动命令不重发。
首次显式操作会启动连接进程。若 ROS 尚在初始化，立即返回 `initializing`，
本次动作不会发送或排队；连接建立后需重新显式执行。这样避免机身启动期间
的 DDS 初始化阻塞 MCP 请求，也不会在初始化结束后突然补发旧动作。
初始化会等待四个服务被发现并预留 1 秒完成客户端匹配；繁忙机身上可能需要数十秒。
重复的并发调用返回 `busy`，不会排队后补发。`start/stop` 是卡片生命周期，
`stop` 取消尚未发送的后续调度，不能保证停止已经送达机器人的动作。

`reset` 是显式操作：全身控制模式发送 `DEFAULT_POS=0` 并允许打断上肢动画；
全身模仿模式请求返回走跑模式。它需要固件允许切换，可能被拒绝，**不是急停**。
官方运控服务不可用时，`status` 显示 `unavailable`；检查 App 开发模式及官方运控服务，
卡片不会擅自修改开发模式、启动官方服务或解除保护。
Core 自动轮询的系统动作 `info` 立即返回缓存及其年龄，不反复创建 DDS 查询进程；
需要更新机身状态时，在动作下拉框选择 `status` 执行。缓存的 `ready/idle` 是卡片状态，
机身是否满足前置条件见 `status_snapshot`，过期缓存不会用于授权动作。

## 测试

纯逻辑测试可在仓库根目录运行（无需 ROS）：

```bash
PYTHONPATH=. python3 -m unittest discover -s primebot/q1/tests -p test_preset_postures.py -v
python3 primebot/q1/tests/test_preset_requests.py -v
```

`motion_state` 的本地回归测试不需要 ROS、DDS 服务或机器人连接，直接运行：

```bash
python3 primebot/q1/tests/test_motion_state.py -v
```

测试使用构造的工作进程快照，覆盖新鲜数据、各来源缺失／过期／未来时间戳、
缓存重新计龄、服务可用性、动作卡停用／繁忙、地面恢复条件，以及卡片的只读调用和发布生命周期。
ROS 边界使用本地替身，测试不创建真实 DDS 节点，也不发送 RPC 或运动指令。

在已加载 `/opt/ros/humble/setup.bash` 和 `/q1_ws/install/setup.bash` 的 ARM64
Q1 镜像内，挂载仓库到 `/repo` 后执行：

```bash
cd /repo
Q1_RUN_DDS_TESTS=1 PYTHONPATH="/repo:$PYTHONPATH" python3 -m unittest discover -s primebot/q1/tests -p 'test_*.py' -v
```

动作集成测试固定使用隔离 DDS 域 **93** 的模拟服务，电池回归测试使用 **87/88**，
不会向真机域 0 下发动作。测试覆盖模式前置条件、取消、错误码、超时不重试、
全部动作映射和实际 ROS 消息编解码。真机物理动作需由现场操作者另行验收。

## ARM64 Docker 部署

Apple 芯片 Mac 和 Linux ARM64（Jetson／板载机）使用同一套 Ubuntu 22.04 / ROS 2 Humble 驱动镜像。先启动同一台部署主机上的 Motus Core，并接通 Q1 的机器人网段。主机需要 Python 3、Docker 和 Docker Compose v2。在驱动仓库根目录运行：

```bash
python3 primebot/q1/deploy/q1.py build
python3 primebot/q1/deploy/q1.py start
python3 primebot/q1/deploy/q1.py status
python3 primebot/q1/deploy/q1.py stop
```

`build` 在首次部署或更新驱动源码时运行，生成 `primebot-q1:local`。已有 ARM64 驱动镜像时，可用 `start --image <镜像名>`。启动后，`status` 显示 Core 注册情况和最近的电池样本。看到 `registered` 和 `live` 后，在 Motus 画布添加 `battery` 卡片并打开「查看数据流」。`stop` 停止 Q1 服务，Core 继续运行。

Dockerfile 默认固定以下已核验的 Linux ARM64 基础镜像；部署脚本默认沿用该值：

```text
bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
```

该摘要与 PR #636 提交 `485c0fb6` 的成功 bot 镜像 `release.261130.484a6f8` 的基础层完全一致。
默认构建需要能够拉取团队镜像仓库；使用其他已验证的 ARM64 ROS Humble 基础镜像时，可显式
传入 `build --base-image <镜像@sha256:摘要>`，或 Docker 构建参数 `ROS_BASE_IMAGE`。
显式覆盖会改变依赖环境，应记录所用摘要并重新验证；默认不再随 `latest` 标签变化。

2026-11-30 核验该固定基础镜像已安装 curl、PyYAML、colcon、rosidl generators、
nav_msgs、sensor_msgs、Fast DDS，但不含 Q1 `aimdk_msgs`，因此仍需下载校验后的 SDK 并编译接口。
默认基础镜像满足既有依赖检查，跳过 apt 安装；显式使用缺少依赖的基础镜像时才会进入 apt 分支。
完整 Q1 镜像确实增加体积，不能将 motion_state 增量“不增加 SDK／系统依赖”的说明用于完整 PR：

| 核验对象 | Docker 未压缩累计镜像大小 |
| --- | ---: |
| 上述固定 ROS 基础镜像 | 735,832,807 字节 |
| bot Q1 镜像 `release.261130.484a6f8` | 748,764,096 字节 |
| 完整 Q1 驱动相对基础镜像增量 | 12,931,289 字节（约 12.33 MiB） |
| 只读调试镜像 `d8536160` 相对其 bot 基础镜像 `release.261130.7fcb9a5` 的增量 | 56,419 字节（约 55.10 KiB） |

以上为 `docker image inspect` 的 `Size` 差值，不是镜像仓库压缩传输量或独占磁盘占用。
上述旧单阶段完整驱动的增量包括厂商消息源码、生成接口和驱动文件；历史调试增量仅覆盖／增加 Python 与 YAML，
不安装新包。`service.yml` 和 `driver.yaml` 负责部署及发现，不引入系统包。

- **Apple 芯片 Mac**使用 Docker Desktop。启动命令同时管理宿主机的 DDS 转发、容器内的 UDP 转发和 driver。见 [Mac 有线联调说明](tests/mac/README.md)。
- **Linux ARM64** 上，Core 和 Q1 driver 都使用主机网络，driver 直接通过 Q1 网段读取厂商 DDS。脚本默认读取主机的 `/opt/phanthy-motus/dds-local.xml`，并连接 `https://localhost:15678`。若本机 Core 使用 HTTP 或 XML 在其他位置，可运行 `start --core-url http://127.0.0.1:15678 --core-dds /实际路径/dds-local.xml`。团队的 Linux 部署流程也可继续使用原有 [部署配置](deploy/service.yml)。

镜像编译启元 SDK 提交 `618d995d4362f981ab5945624f8be9343c2cb68b` 的 `aimdk_msgs` 包。构建从[启元开发者社区](https://dev.primebot.com/download)下载官方 v1.1.8.0 SDK，校验 ZIP 的 SHA-256，仅将 `aimdk_msgs` 放进编译工作空间。相同 ZIP 的镜像地址可用构建参数 `Q1_SDK_URL` 指定。colcon 和 rosidl 生成消息接口，`nav_msgs`、`sensor_msgs` 是厂商包声明的消息依赖，Fast DDS 和 PyYAML 分别用于通信与加载驱动配置。机器人读取进程在域 0 使用厂商 DDS 配置，Motus 侧在域 42 使用 Core 的 DDS 配置。Core 通过 `http://localhost:15748/mcp` 访问驱动。驱动沿用 X2 的 Motus 公共运行时。[启元消息源码](https://github.com/PrimebotTech/primebot-q1-sdk/tree/618d995d4362f981ab5945624f8be9343c2cb68b/aimdk_msgs) · [X2 驱动](../../agibot/AimDK_X2/main.py)

### SDK 构建与运行层隔离

Dockerfile 使用 `sdk-builder` 和最终运行层两个阶段。下载、校验、SDK 源码和 colcon／rosidl
接口生成全部留在构建阶段，最终只复制 `/q1_ws/install`；最终镜像不包含 `/q1_ws/src`、
`/q1_ws/build`、`/q1_ws/log` 或 SDK ZIP。生成接口使用普通安装而非符号链接安装，
运行时保持同样的 `/q1_ws/install` 前缀，不依赖被移除的源码目录。

两个阶段默认使用已经核实的 Linux ARM64 基础镜像：

```text
bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
```

`deploy/q1.py build` 沿用 Dockerfile 的固定摘要，只有显式传入 `--base-image` 才覆盖。
最终阶段仅检查运行依赖 PyYAML、nav_msgs、sensor_msgs 和 Fast DDS；缺少时才补装，
不在运行阶段安装 curl、colcon 或 rosidl 生成器。默认基础本身已经包含这些运行依赖。

该统一 ROS 基础镜像的已有层也包含 colcon／rosidl；本改动不会重建或替换公共基础，
因此不声称最终镜像完全没有构建工具。分阶段隔离的是 Q1 构建工作空间及构建阶段新增包；
对已有基础层执行卸载只会增加删除标记，不能回收下层镜像字节。

既有计量基准为：固定基础 735,832,807 字节，旧单阶段 Q1 镜像
`release.261130.484a6f8` 为 748,764,096 字节，增加 12,931,289 字节（约 12.33 MiB）。
这些是 `docker image inspect` 的累计未压缩大小，不是下载量或独占磁盘占用，
也不是本次分阶段镜像的实测结果。新构建的大小和安装产物可用性在相应 PR 的验证记录中核对。

在已接入 Q1 的 Linux ROS 环境加载启元工作空间后，可用下列命令核对原始 BMS 消息。

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

启元官方快速入门给出开发者模式、Ubuntu 22.04 / Humble 环境、网线直连和 BMS 读取步骤。电池消息字段与状态位可查接口手册。[SDK 快速入门与集成指南](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md) · [接口说明](https://raw.githubusercontent.com/PrimebotTech/primebot-q1-sdk/main/docs/zh/接口说明.md)

本地集成测试及真机验证范围见[验证记录](验证记录.md)。

# Unitree G1 Driver

## 驱动概述

本驱动将 Unitree G1 的运动、手臂、音频、视觉和状态能力接入 Phanthy Motus Agent Core。驱动通过 MCP HTTP 提供卡片，通过 ROS 传输卡片数据，通过 Unitree SDK 访问本体服务。

默认 MCP 地址为 `http://localhost:15701/mcp`。驱动启动后向 Agent Core 注册；默认 Core 地址为 `https://localhost:15678`，可通过 `AGENT_CORE_URL` 指定。

## 能力与卡片

默认配置见 [config.yaml](config.yaml)，市场卡片清单见 [driver.yaml](driver.yaml)。默认启用表示驱动会加载对应功能，实际可用性取决于设备和本体服务。

| 能力 | 卡片 | 默认状态与用途 |
|---|---|---|
| 运动与模式 | `loco`、`switch_mode`、`switch_mode_expert`、`motion_switcher`、`smart_motion` | 启用；运动指令、模式切换和打断控制 |
| 手臂动作 | `arm` | 启用；厂商预设手势和收臂 |
| 双臂遥操 | `teleop_control` | 启用；接收设备输入，控制原厂 G1_23 固定假手双臂，提供对齐反馈及轨迹录制/回放；见[遥操使用说明](motion/README.md#使用) |
| 网页录制技能 | `g1_teaching` | 复用双臂遥操的录制和回放；在原执行卡完成检查、录制、试运行并保存普通 Skill；见[录制技能说明](../../common/skill_workbench/README.md) |
| 实时动作调速 | `motion_speed_control` | 调整正在执行的连续双臂示教轨迹，支持 0.5～2 倍速，实际范围受轨迹及关节限速约束 |
| 导航底盘 | `loco_servo` | 默认启用并空跑，接收 Navi 的单路速度流 |
| 连续控制 | `servo`、`servo_eef` | 关闭；分别接收关节目标和末端位姿目标，按需启用 |
| 音频与灯光 | `mic`、`tts`、`speaker`、`led` | 启用；麦克风输入、文本播报、音频播放和 LED 控制 |
| 视觉 | `camera_rgb`、`camera_depth`、`camera_distance`、`vision_capture` | 启用；RealSense 图像、距离、拍照和录像 |
| 雷达与空间服务 | `lidar_cloud`、`controlled_spatial`、`controlled_spatial_map` | 启用；点云、厂商 SLAM 空间操作及地图数据 |
| 本体状态 | `loco_state`、`loco_motion_state`、`motion_events`、`posture`、`imu`、`battery`、`joints`、`mainboard`、`model` | 启用；运动状态、姿态、电池、关节和模型数据 |
| 外接设备 | `ext_mic`、`ext_camera` | 启用；外接麦克风和相机 |

旧 `slam` 插件默认关闭。独立 `motion_control` 卡片入口已移除；双臂遥操使用 `teleop_control`。旧配置显式启用 `motion_control` 时，驱动会报迁移错误。

## 连接 Navi 底盘速度流

1. 驱动启动时读取 `config.yaml`。启用 `plugins.loco` 后，在画布搜索 `loco_servo`。随包配置和缺少 `plugins.loco_servo.enabled` 的旧挂载默认空跑。缺少此开关却写了 `dry_run: false` 时会提示已忽略该设置。明确配置 `enabled: false` 时不注册。
2. 将 Navi 的 `cmd`（端口 0，`control/velocity`）单独接到底盘卡。不要接 `head_cmd`（端口 2，`control/head_velocity`）。在画布保持空跑，保存配置后立即生效。启动后检查 `info` 中的话题、`dry_run`、来源、序号与 `last_twist`。前后和横向速度用 m/s，偏航用 rad/s。空跑只验证和计数，不向 SDK 发运动或停车指令。
3. 10 Hz 时 Navi 的指令有效期为 200 ms，观测有效期为 500 ms。非零指令到达时，两者都须至少剩余 150 ms。实控下发前再检查一次，剩余不足即拒绝，有未结束的运动时请求停车。不会为凑够 150 ms 延长指令。可用 `info.last.reason` 检查拒绝原因。150 ms 沿用卡片配置下限，固件响应仍待验证。
4. 先在空跑下验证首帧从零限步、分轴归零、全零、暂停和过期。确认设备状态、安全条件和动作授权后才可手动关闭空跑。转实控需通过底盘仲裁，默认还要有新鲜的站立运控状态。仅转向可设 `rotate_only`，切回空跑会先请求停车。
5. 同一会话只接收同一来源的递增序号。暂停、恢复、修改开关和拒绝异常帧都不会清空已接收的序号。切换配置、恢复或重启时，同一毫秒生成的帧无法与旧帧区分，须等下一毫秒的新帧。若重启 Navi 使序号从 1 开始，先停止底盘卡，再重新接线启动两张卡。若停车回执异常，底盘交接和恢复都会被拒绝。确认现场后手动执行 `stop`，收到成功回执才能重启。

当前速度流的顶层或 `control_interface` 回显若携带坐标系、轴序或单位，必须与卡片声明一致。坐标系为 `base_link`，线速度为 `m/s`，角速度为 `rad/s`，描述中的时间单位为 `s`。消息内的 `stamp_ms`、`obs_stamp_ms` 和 `ttl_ms` 字段仍按毫秒填写。

启动时若提示 `input_format` 不匹配，请核对上游声明的格式是否为 `control/velocity`。若提示仅接一路，请核对连线数量和所选端口。

旧版 Core 启动参数和逐帧声明可能缺项。拒绝末段为 `head_cmd` 的话题，已知头部来源 `mcp__actucore__navi_head` 和 `navi_head` 即使误标底盘也会拒绝。其他名称以 `_head` 结尾时，须在每一帧顶层同时带有 `format=control/velocity`、`resource=base`，且所有坐标系及其他回显均无冲突。单独的描述回显不满足条件。若上游同时改名且不标格式，须在画布核对实际端口。

撤除命名保护前，需在同一组 Core 与驱动版本上复核 Core #562 和驱动 #1082 对应的格式、端口声明。确认启动和每一帧都能识别底盘与头部，且在来源改名、端口对调、声明缺失或冲突时均不会误发底盘速度。仍需兼容无标记旧帧的版本保留这项保护。

随包配置和旧挂载缺少 `cmd_duration_s` 时均采用 0.3 秒，与 300 ms 看门狗一致。旧挂载显式设置的 0.15 至 1 秒仍可读取。`start` 和 `info` 同时返回配置值与实际时长上限 `cmd_duration_cap_s`。例如旧配置填 0.5 秒时上限为 0.3 秒，指令或观测剩余时间更短时，单帧时长还会缩短。恢复提示发出后会再检查有效期，提示本身不能证明已下发速度。

收到 `STOP_UNCONFIRMED` 后，查看 `loco_servo.info.stop_fault` 和最近一次停车回执 `last_stop_ret`。驱动运行期间，每次单独发起 `pause` 或触发运动中断、全部中断钩子，锁止中的伺服最多再请求一次 `StopMove`。即使这次收到整数 0，锁止仍保留。定时器、后续速度帧、配置和其他动作的交接检查不会自动重试。确认现场安全后，单独执行本卡 `stop`，它必须收到整数 0 才能解除锁止。随后仍需重新启动卡片。

停车故障锁止只在当前进程中保存。重启会丢失这段记录，不代表底盘已经停稳。请勿通过重启解除故障，必须先核实现场安全、实际速度和控制权。

`loco.stop_move` 即使收到未确认的伺服暂停回执，仍会继续独立停车。在底盘停车结果之外，检查 `servo_pause_error` 是否存在。若伺服已锁止，另一路停车成功也不解除锁止。

驱动传入 SLAM 客户端时，`loco.stop_move` 还会请求暂停导航。启用 SmartMotion 时，由持有导航状态的工作进程在同一停车请求内处理 `PauseNav`。未启用时由主进程直接请求。若明确未能入队，主进程会补发一次导航暂停。已入队但未收到回执时，导航暂停结果标为 `unconfirmed`，不重复发送。

通过 `controlled_spatial` 使用 SmartMotion 导航时，`nav_paused` 运动事件和首次暂停回执带原 `action_id`、`status=paused`、`terminal=false`。暂停仍占用底盘。`resume_nav` 确认后继续等同一编号，`stop_nav` 确认后取消该编号。暂停本身不调用 `/api/acp/complete`，Core 收到该接口的任意状态都会结束等待。若不再恢复，请在确认安全后明确停止导航，避免原任务一直等待至 Core 超时。

底盘的 `ret` 和 `state` 不能证明导航已暂停。请单独核对 `nav_pause`。首次请求成功会同时返回 `status=paused` 和整数 `ret=0`。若 `already_paused=true` 则沿用当前目标先前确认的状态，本次没有发送暂停请求，`ret=null`。若显示 `unconfirmed`，检查 `nav_pause.error`。缺少 `nav_pause` 时导航状态未知。超时后不要自动重发动作。

只读预检失败不占用序号或优先级。进入 `submit` 并完成仲裁后，即使等待 SDK 期间指令过期导致本地拒绝，已使用的序号和优先级仍保留。排障时检查 `last.verdict`、拒绝原因和实际停车回执，不要重放相同序号。

SmartMotion 仅在收到整数 0 后确认暂停或恢复导航。障碍消失和替换目标均不会隐式调用 `ResumeNav`，恢复原目标需显式执行 `resume_nav`。等待导航完成时允许暂停、停车、查询和关闭，重复等待及其他新动作会返回 `busy`。暂停后等待返回 `paused`，不表示已到达。运动中的避障停车和原厂 SLAM 的停障处理保持有效。

保护停车未确认时，`get_state` 中的 `navigation.safety_stop_failed` 为真，底盘仍被占用。先确认现场安全并核对回执。若 `chassis_stop_failed` 为真，需先单独请求 `stop_move` 并确认底盘停车。再显式执行 `stop_nav`，确认目标已清除。任何 RPC 成功回执均不能证明机器人已停稳。

`emergency_stop` 和旧版 `switch_mode` 选择同一急停模式时，暂停失败或抛错后仍调用
`Damp`。分别检查 `servo_pause_error`、阻尼返回值 `ret` 和 `error`。阻尼请求成功不能证明
伺服流已经停发或机器人已停稳。

检查 `loco_servo.info` 时，`last.verdict=DROPPED` 表示过期、乱序等丢弃，单独累加
`dropped`。`REJECTED` 是控制器明确拒绝，`REFUSED` 是本卡联锁等拒绝，后两者计入
`refused`。先读 `last.reason` 定位原因。已有运动时，丢弃和拒绝仍执行原有制动保护。
`dropped_brake_requests` 只统计收到丢弃帧时因仍有运动而发起的停车请求。空闲丢帧、看门狗独立到期和其他拒绝不计入。请求数不能证明停车成功，请同时核对 `last_stop_ret` 和 `stop_fault`。

在 200 ms 指令和 500 ms 观测有效期下，非零帧的指令年龄最多 50 ms、观测年龄最多 350 ms。两项都按下发时刻判断。感知迟滞时可能反复制动，请通过 `info` 检查拒绝原因和状态。查询可能等候当前制动 RPC 返回，50 ms 为 SDK 配置超时，不能当成实际停稳时间。

SDK 回执不能证明实际停稳。当前仅有离线结果，真实画布、传感器、首帧动作、制动时延、停车距离和底盘交接均待现场核实。

## 实时动作调速

主要入口是 `g1_teaching` 的「运行技能」表单：`SPEED_SCALE` 与资产 ID、执行确认等参数并列，范围 0.5～2，默认 1。通过 `preview` / `run` 传入相同的 `speed_scale`，便可从动作开始按所选倍速执行，无需使用实时调速。例如先用 `{"action":"preview","asset_id":"<资产ID>","speed_scale":0.5}` 预览，再按返回的 `execution_arguments` 完成原有确认后执行。修改倍速需重新预览，实际倍速受轨迹限速约束；移向起点和结束交权阶段使用原流程。

补充入口仍保留：运行中在同一张卡片选择「实时调速」，传入 `{"action":"set_speed","speed_scale":2}`；通过「查询当前倍速」或 `{"action":"speed_info"}` 获取状态。运行中调速不要求重新预览或重启动作。

同卡片的 `set_speed` 只调整该 teaching 服务当前执行的动作，以动作 ID 检查归属，不能修改其他控制器的执行。没有可调速动作时返回明确错误，不保存实时设置供下一遍使用；下一遍由该次 run 的 speed_scale 决定，不传则为 1。

当前 Core 按整个 teaching 工具声明的双臂资源对 Agent 调用做互斥，因此 Agent 在示教执行中调用同卡片 `set_speed` 可能等待动作结束。画布手动调用及直接 MCP 调用不受这个 Agent barrier 影响；Agent 需要运行中调速时使用下述独立 `motion_speed_control`。本驱动不修改 Core 调度代码，也不将整个 teaching 工具声明成无资源以绕过运动互斥。

先通过 `g1_teaching` 的预览和执行流程，或 `teleop_control.play`，开始执行已验证的录制。动作进入轨迹执行阶段后，可调用 `motion_speed_control`：

```json
{"action": "preset", "preset": "2x"}
```

也可用 `{"action":"set_speed","speed_scale":0.8}` 设置倍速，用 `{"action":"info"}` 查询当前状态。预设包含 `0.5x`、`0.75x`、`1x`、`1.05x`、`1.1x`、`1.25x`、`1.5x`、`2x`。

调整会在当前动作进度上平滑生效，不重新开始动作。返回值包含请求倍速、目标倍速、当前倍速及允许范围；超出当前轨迹允许范围的请求会被限制。没有可调速动作时返回 `no_adjustable_replay`。启动卡片只准备服务，不会执行动作。

第一版适用于通过连续性和速度校验的双臂录制；包含 `hold` 或未通过校验的轨迹继续使用原执行流程。移向起点和结束交权阶段不受调速影响。厂商预设手势、实时遥操输入、行走和全身运动不在此卡片的能力范围内。

## 构建

G1 使用 `unitree/g1/Dockerfile`，默认从 `bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest` 安装系统库、数值依赖、Pinocchio wheel 和 CycloneDDS，再复制业务源码。普通 pip 依赖统一维护在 `requirements.txt`，Dockerfile 在编译 CycloneDDS 库后通过 `pip install -r` 安装，包括从源码安装其 Python 绑定。依赖步骤位于业务源码 COPY 之前，正常构建可复用 Docker 缓存。

在仓库根目录执行本地 ARM64 构建。与现有 build.sh 一样，构建上下文需要包含共享 common 目录：

```sh
G1_BUILD_CONTEXT=$(mktemp -d)
cp -R unitree/g1/. "$G1_BUILD_CONTEXT/"
cp -R common "$G1_BUILD_CONTEXT/common"
docker build --platform linux/arm64 \
  --build-arg PYPI_MIRROR=https://pypi.tuna.tsinghua.edu.cn/simple/ \
  -t local/g1:dev "$G1_BUILD_CONTEXT"
```

非 Docker 环境安装 requirements 前，也须先安装 CycloneDDS 0.10.5 库并设置 `CYCLONEDDS_HOME`；之后仍须按下一节安装带校验的定制 Pinocchio wheel。

`ROS_BASE_IMAGE` 可指定 ROS 基础镜像，`PYPI_MIRROR` 可指定 Python 包索引。原有 `./build.sh unitree/g1` 入口保持可用，但该脚本会按 `.env` 配置推送镜像。

镜像沿用数值库的线程默认值。IPOPT 对实际姿态求解仍限制为 65 毫秒 CPU 时间和 30 次迭代，
超时或不收敛仍拒绝动作。首次启动自检还包含数值库加载时间，详见下方反馈和自检说明。

### 重新生成 Pinocchio wheel

普通 PyPI `pin` wheel 不包含所需 CasADi 绑定。Dockerfile 通过 `PIN_WHEEL_URL` 单独安装预编译 wheel，并使用 pip 原生 URL 哈希校验 `#sha256=${PIN_WHEEL_SHA256}`；内容不匹配时构建失败。该 wheel 适用于 Linux ARM64、Python 3.10 和 glibc 2.35 及以上版本。已有依赖保持不变，pip 使用 `--no-deps`；安装后沿用版本和 CasADi 模型检查。开发环境先导入 `casadi`，再导入 `pinocchio.casadi`；缺失绑定时明确报错。

需要重新生成 wheel 时，在已安装相同数值依赖的 Linux ARM64 环境执行：

```sh
CMEEL_JOBS=1 CMEEL_RUN_TESTS=OFF \
CMEEL_CMAKE_ARGS="-DBUILD_WITH_CASADI_SUPPORT=ON -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -Dcasadi_DIR=/usr/local/lib/python3.10/dist-packages/casadi/cmake" \
python3 -m pip wheel --no-cache-dir --no-build-isolation --no-deps --no-binary=pin \
  --wheel-dir /tmp/pin-wheel pin==4.1.0
```

当前默认 SHA-256 为 `bde8d1726200b93ee2fd291128ccc97d32123db6e1b49dfaa4b311cbfcaa28ef`，来源是2026-10-12已验证的 Linux ARM64 构建产物及当日构建记录；不是以当前下载内容重新确定的期望值。

重新发布时，先在验证后的原始构建产物上计算 `sha256sum` 并保存构建记录，再上传。构建时同时设置 `PIN_WHEEL_URL`（不带 URL fragment）和 `PIN_WHEEL_SHA256`。只换下载地址仍会使用原哈希并拒绝不同内容。`CMEEL_RUN_TESTS=OFF` 仅关闭依赖上游的打包测试，项目回归须单独运行。

## 安装与启动

在 Agent Core Web 界面的部署页选择 Unitree G1 Driver 和已发布版本，完成部署。驱动注册后，在 Canvas 中添加所需卡片。通用操作见[仓库部署说明](../../README.md#deploy-via-web-dashboard-recommended)。

本地开发需要先具备 ROS Humble、项目 ROS 消息包、Unitree SDK 和 G1 运行依赖。准备方法见[运行环境与构建说明](#构建)。在仓库根目录执行：

```sh
source /opt/ros/humble/setup.bash
source /ros_ws/install/setup.bash
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
python3 unitree/g1/main.py eth0
```

将 `eth0` 替换为连接机器人网络的实际网卡。将 ROS 消息包的 setup 路径替换为本机工作空间路径。启动前配置 ROS 环境，要求见“运行配置与限制”。

驱动默认读取同目录的 `config.yaml`；使用 `CONFIG_PATH` 可指定其他配置文件。`mcp_port` 设置 MCP 端口；`ros_namespace` 为空时使用规范化后的主机名。

## 运行配置与限制

- ROS 使用 FastDDS、domain `42` 和 `/opt/phanthy-motus/dds-local.xml`。部署模板设置 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION` 和 `FASTRTPS_DEFAULT_PROFILES_FILE`；本地运行也需提供这些环境变量及配置文件。
- Unitree SDK 使用 CycloneDDS、domain `0` 和启动参数指定的机器人网卡。容器入口默认使用 `eth0`，可通过 `NETWORK_INTERFACE` 修改。
- G1 的 `LowStateSource` 独占 `rt/lowstate` 订阅，通过独立线程读取和解码，使用 `KeepLast(1)`。状态插件与手臂执行器共享缓存；重复或延迟样本不会刷新源数据时效。停止时先等待读取线程退出，再关闭订阅。
- [Driver SDK 适配层](sdk_adapter.py)通过原有 `ChannelFactory.CreateChannel` / `Channel.SetReader` 创建通道，不创建额外 DDS participant。G1 随包 SDK 增加可选 `Channel.IterRead`，仅由无监听器的反馈回调线程使用。连续读取时复用等待对象，空闲 100 ms 后重新建立。停止时由读取线程先释放迭代器再关闭通道。旧 SDK 仍走有界单次读取。LowState、执行器 FSM 与 `rt/arm_sdk` 观察订阅均保留最新一帧；需要回调的反馈由 Driver 自有线程执行有界读取，停止后 join 并只关闭底层 reader 一次。其他 SDK 订阅和 RPC 回复仍沿用 SDK 回调与可选队列机制；适配层仅过滤自身读取作用域内由 `StopIteration` 产生的空读告警，其他线程及真实异常日志保留。SDK 读异常可能只返回空值，安全判断仍依赖反馈时效，不能以订阅存在证明反馈有效。
- G1 数值进程首次自检时先用已知解的二元问题检查 IPOPT 后端，失败即拒绝就绪。该检查不含关节数据，也不写入求解历史。随后仍须在真实模型上按原 65 毫秒 CPU 和 30 次迭代上限完成测量姿态自检。
- 动作 99 的 no-reply 发送封装位于 Driver 适配层，发送成功不代表姿态完成；不改变现有 Reset/停止/交权状态机，也不让原本不发 99 的操作新增动作。
- [部署模板](deploy/service.yml)使用宿主网络并挂载设备和持久数据目录。相机、麦克风、雷达和空间操作分别依赖对应设备或厂商服务；卡片注册成功不代表已收到传感器数据。
- `servo` 和 `servo_eef` 默认关闭。启用前核对关节布局、夹爪和腰部配置，并阅读对应模块说明。驱动没有统一的多控制器仲裁，不要让多个控制源同时控制同一组关节。
- SDK 请求成功与实测动作完成是不同状态。检查返回结果和本体反馈；软件检查不能替代物理动作验收。

## 开发与验证入口

- [仓库构建流程](../../CONTRIBUTING.md#building-docker-images)：业务镜像构建与发布入口。
- [G1 专项说明](motion/README.md)：遥操使用、运行依赖、数值实现和隔离验证。
- [关节连续控制](servo.py)与[末端连续控制](servo_eef.py)：输入契约、硬件配置和执行限制。
- [G1 测试目录](tests/)：音频、视觉、状态和遥操测试；[共享测试目录](../../tests/)另含 G1 SDK、连续控制和导航测试。

测试环境要求和结果边界以对应测试说明为准。离线测试通过不代表设备、DDS 通信或机器人动作已验收。

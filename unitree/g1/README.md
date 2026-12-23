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
| 连续控制 | `servo`、`servo_eef` | 关闭；分别接收关节目标和末端位姿目标，按需启用 |
| 音频与灯光 | `mic`、`tts`、`speaker`、`led` | 启用；麦克风输入、文本播报、音频播放和 LED 控制 |
| 视觉 | `camera_rgb`、`camera_depth`、`camera_distance`、`vision_capture` | 启用；RealSense 图像、距离、拍照和录像 |
| 雷达与空间服务 | `lidar_cloud`、`controlled_spatial`、`controlled_spatial_map` | 启用；点云、厂商 SLAM 空间操作及地图数据 |
| 本体状态 | `loco_state`、`loco_motion_state`、`motion_events`、`posture`、`imu`、`battery`、`joints`、`mainboard`、`model` | 启用；运动状态、姿态、电池、关节和模型数据 |
| 外接设备 | `ext_mic`、`ext_camera` | 启用；外接麦克风和相机 |

旧 `slam` 插件默认关闭。独立 `motion_control` 卡片入口已移除；双臂遥操使用 `teleop_control`。旧配置显式启用 `motion_control` 时，驱动会报迁移错误。

## 右臂接触探测预研（只读）

`arm_contact_probe` 面向 G1_23 的右臂关节 22–26。默认关闭，不列入默认市场清单。
仅当 `plugins.arm_contact_probe.enabled` 为 `true` 时注册。它与其他插件共用
`LowStateSource`，无独立 DDS 读者、运动发布器或控制权。启动插件不会采集。

| 调用参数 | 结果 |
|---|---|
| `{"action":"reference","seconds":10}` | 采集操作者确认的无接触参考，完成后替换内存中的旧参考 |
| `{"action":"observe","seconds":10}` | 采集并与最近成功的参考比较，需相同机型、负载和动作 |
| `{"action":"status"}` | 查询 run_id、reference_id、状态、窗口总数和匹配数 |
| `{"action":"trace","run_id":2,"offset":0}` | 每页至多 20 窗，只读本次采集；下一次采集会替换这份明细 |
| `{"action":"cancel"}` | 取消本次采集，不影响机械臂或原有参考 |

采集时间为 1–60 整秒。首次响应 `recording` 仅表示已受理。约每 5 ms 读取最新快照，
按设备 tick 去重，按采样时间聚合 100 ms。每窗至少 5 个样本；无效电机状态、非有限数、
反馈过期、断流或采样不足时返回 `failed`。重启进程清空记录。明细含首个 tick、样本数、
q（rad）、dq（rad/s）、tau（估算力矩，N·m）的均值。

对照时，仅在每个关节角度差不超过 0.05 rad、速度差不超过 0.25 rad/s 时选取归一化距离
最近的参考窗。匹配尺度仅用于筛除不同姿态。残差 `residual_nm` 为观测减参考；
`peak_nm` 是已匹配窗口中最大绝对残差，`peak_tick` 对应该窗口首个 tick。
任一窗口未匹配则整体为 `inconclusive`，未匹配窗口残差为 null。
`completed` 只说明记录或比较完成。当前版本始终返回 `contact: null`，
不能用于判定已接触、无接触、触发动作或保护停机。取消与停止仅影响采集。

离线验证：`python -m pytest unitree/g1/tests/test_arm_contact_probe.py`。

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
- [Driver SDK 适配层](sdk_adapter.py)组合 SDK 既有 `ChannelFactory.CreateChannel` / `Channel.SetReader` 接口，不修改 SDK、不创建额外 DDS participant。LowState、执行器 FSM 与 `rt/arm_sdk` 观察订阅均保留最新一帧；需要回调的反馈由 Driver 自有线程执行有界读取，停止后 join 并只关闭底层 reader 一次。其他 SDK 订阅和 RPC 回复仍沿用 SDK 回调与可选队列机制；适配层仅过滤自身读取作用域内由 `StopIteration` 产生的空读告警，其他线程及真实异常日志保留。SDK 读异常可能只返回空值，安全判断仍依赖反馈时效，不能以订阅存在证明反馈有效。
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

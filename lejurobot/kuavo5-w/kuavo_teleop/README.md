# 乐聚 Kuavo 5-W PICO 遥操预览

本阶段完成 PICO 输入接收、操作会话、双臂 FK/IK、头部映射与反馈。
`teleop_control` 已注册到乐聚 Driver，默认 `mode: preview`。
所有输出都是模型计算值；模块没有机器人指令发布器，`actuation_enabled` 始终为 false。
下一步是用真实 PICO 验证输入、按键和头显显示，再开发和验收真机执行。

开发分支为 `feat/kuavo5w-pico-teleop`，VS Code 继续打开原来的
`phanthymotus-driver` 仓库，代码入口为 `lejurobot/kuavo5-w/kuavo_teleop/`。
本轮开发改动位于乐聚目录；原天轶预览版本已单独归档备份。

沿用 G1 的公开输入协议及 X+A、Y+B、Grip 操作习惯，实现位于独立的
`kuavo_teleop` 包。共享代码仅使用 `common.teleop_contract`，不导入 G1 执行器。

## 当前能力与边界

| 项目 | 当前行为 |
| --- | --- |
| 输入 | `std_msgs/String` JSON，`motus.teleop.command/1`，domain 42 |
| 路由 | Canvas 提供 `input_topic`；设备默认发布 `/teleop/command` |
| 双臂 | 每臂 7 关节，`zarm_l1..7_joint` / `zarm_r1..7_joint`；末端为 `zarm_l7_end_effector` / `zarm_r7_end_effector` |
| 映射 | 相对确认基准，去除初始头部 yaw，手柄平移缩放 0.5；朝向采用相对旋转 |
| IK | 有限迭代阻尼最小二乘，关节限位；收敛阈值 3 mm / 0.03 rad |
| 头部 | 相对头显朝向，输出 yaw/pitch 两轴 `zhead_1_joint` / `zhead_2_joint`；roll 仅保留为诊断值 |
| 输入中断 | 超过 300 ms、跟踪丢失、非法输入或 IK 失败时清除预览，要求松握重握 |
| 重连与空间重置 | 清除映射，重新长按 X+A；来源设备或实例切换要求 stop/start |
| 反馈 | `/teleop/state`，`motus.teleop.feedback/1`；仅 IK 骨架，实测骨架为空，对齐状态 unavailable；`feedback_fresh` 随预览有效性变化 |
| 执行 | 双臂可下发（`mode: live`，需标定）；头部仍只做预览；未实现轨迹录制或回放 |

## 真机输出（mode: live）

默认 `preview`，不驱动电机。`mode: live` 时双臂与头部同时下发：

- 双臂 `/kuavo_arm_traj`，14 关节角度
- 头部 `/robot_head_motion_data`，yaw/pitch 角度，限幅 ±30°/±25°

**前置条件**：机器人必须已经处于 BaseArm 模式并使能。本卡不自动恢复、不切模式、不按 A 键，
`calibrate` 也不会让机器人动。关节反馈必须新鲜，否则拒绝输出。

**不需要符号标定**。基准直接取自实测原始关节角（运行时 URDF 的 raw q），不使用 `arm` 卡的
显示约定，因此没有 `joint_signs`。若配置里写了非单位映射，构造直接报错
`raw_runtime_urdf_mapping_required`。

```yaml
plugins:
  teleop_control:
    enabled: true
    mode: live
    live:
      rate_hz: 20
      max_joint_speed_rad_s: 0.3
      max_head_speed_rad_s: 0.3
      max_engage_jump_rad: 0.25
```

首次上机流程：

1. 机器人双臂自然下垂、头部朝前，确认已在 BaseArm 模式并使能。
2. 画布启动项目，`teleop_device` 和 `teleop_control` 就绪。
3. 调 `calibrate`（无参数）：只读采集一次实测基准，机器人不动。
4. 松双 Grip → 长按 X+A 建立映射 → 松键 → 双握，开始输出。

输出门控（任一条不满足立即停止下发并交还租约）：

| 门 | 行为 |
| --- | --- |
| 未采集基准、输入超过 300 ms、IK 未收敛 | 拒绝输出，要求重新标定 |
| 单周期增量 | 限制在 `max_joint_speed_rad_s × dt` |
| 接通或运行中模型与实测差超过 `max_engage_jump_rad` | 拒绝并报 `*_recalibrate` |
| 下肢/躯干移动超过 0.025 rad | 拒绝，基准失效 |
| 关节限位、头部 ±30°/±25° | 每次发布前校验，越界拒绝 |
| 控制权 | 一次性占用 `arms`、`head`、`lower_body`、`base` 四个通道租约 |

停止语义：松握、超时或出错只是**停止下发指令**，返回里明确写
`physical_stop_confirmed: false`，不声称机器人已物理停止。`arm` 卡或官方 VR 模式占用时本卡
启动失败，不会并行。

`plugins.teleop_control` 显式配置优先；该键缺失时按 `{enabled: true, mode: preview}` 启用并打印
`[bundle] plugins.teleop_control absent: enabling preview default`，因此旧部署无需手改 `config.yaml`
也能看到卡片。写下 `enabled: false` 仍然可以彻底关闭。`mode` 目前只接受 `preview`。

模型来自随仓库保存的 v63 监控用 `resource/kuavo5w_model.urdf`，根坐标系为 `base_link`。
该文件保留官方关节几何，来源和用途限制见 [模型说明](../resource/README.md)。
本阶段仅用于几何预览计算，不用于真机运动、动力学或标定。
头部 yaw 限幅 ±1.57 rad、pitch 限幅 ±0.526 rad；不把固定相机倾角加到头部关节上。
腰腿固定为零，双臂起点为合成弯臂姿态 `[0, 0, 0, -0.4, 0, 0.4, 0]` rad。
不能把预览的合成基准用于真机接管；真机版本需要从新鲜关节反馈建立基准，
并实现执行频率、限速、控制权和停止确认。当前模型没有碰撞检测。
后续执行适配应核对现场轮臂的 `/mm/two_arm_hand_pose_cmd`、`/kuavo_arm_traj`
和 `/robot_head_motion_data` 接口及控制器版本；当前预览不调用这些 ROS1 运动接口。

## 不接设备的验证

在仓库根目录运行，不要求 ROS、NumPy、pytest 或机器人 SDK：

```sh
python3 -m unittest discover -s tests -p test_kuavo_teleop.py -v
PYTHONPATH=.:lejurobot/kuavo5-w python3 -m kuavo_teleop.offline --demo
```

演示使用虚拟时钟及合成输入，依次经过等待确认、映射预览、松握暂停、
超时和停止。`--jsonl PATH` 可离线重放已录制的输入 JSONL；保留其原始时钟身份、
接收时间和序号，在虚拟时钟下运行，不向 ROS 发布。

真实 ROS2 收发验证使用隔离容器：

```sh
docker build -f tools/kuavo-teleop-preview.Dockerfile -t kuavo-teleop-preview:test .
docker run --rm --network none --read-only --tmpfs /tmp kuavo-teleop-preview:test
```

Docker Hub 不可达时，可使用相同官方镜像的公开镜像源，不需要修改 Docker 全局配置：

```sh
docker build --build-arg ROS_BASE_IMAGE=public.ecr.aws/docker/library/ros:humble-ros-base \
  -f tools/kuavo-teleop-preview.Dockerfile -t kuavo-teleop-preview:test .
```

验证容器只包含公共模块、预览模块、URDF、测试及必要的参考源码，
不包含乐聚 SDK 或本体设备映射。脚本要求启用的网络接口只有 loopback，使用真实 DDS
检查发现、输入、基准确认、双臂 IK、PICO 显示字段校验、松握、超时、停止重启，
以及独立预览进程的收发和 SIGTERM 清理。成功时最后输出 `"passed": true`。

## 下一步：借到 PICO 后

准备 PICO 4 Ultra、左右手柄，以及运行现有 PICO Driver 的 Linux/ROS2 Humble 主机。
头显和这台主机在同一局域网；预览程序和 PICO Driver 在同一 Linux 主机的 domain 42，
并使用同样的 loopback DDS 配置。Mac Docker 的隔离测试不等于跨容器设备部署已通过。

### 没有机器人时的独立入口

这个入口自动启动一个预览消费者，按秒打印 JSON 状态，不启动乐聚 `main.py`，
也不依赖 Agent Core。真实 PICO 输入仍由已有设备 Driver 负责。
在运行 PICO Driver 的 Linux 主机上，选择以下一种方式运行。

已有 ROS Humble 环境时，在仓库根目录：

```sh
source /opt/ros/humble/setup.bash
PYTHONPATH=.:lejurobot/kuavo5-w python3 -m kuavo_teleop.preview
```

使用上面的预览镜像时，在 Linux 主机：

```sh
docker run --rm -it --network host --read-only --tmpfs /tmp \
  kuavo-teleop-preview:test python3 -m kuavo_teleop.preview
```

进程仅加入 domain 42 的 loopback 通信。Ctrl+C 或 SIGTERM 会停止订阅和反馈并清理 ROS。
`--duration 5` 可运行五秒后退出，`--status-period 0.5` 可调整控制台状态间隔。
此入口没有 MCP 服务，不会自动在 Canvas 中新增卡片。

### 设备配对与输入

1. 按 [PICO Driver 说明](../../../pico/4ultra/README.md) 部署现有设备 Driver，
   在 `teleop_device` 齿轮中设置四位管理 PIN。
2. 在头显浏览器访问 `https://<Linux主机局域网地址>:15743/onboarding`，
   下载并安装现有 APK，输入 PIN，选择“连接这台机器人”并打开 App。
   页面中的“机器人”此时指运行设备 Driver 的测试主机。
3. 在 Canvas 启动 `teleop_device` 的采集。独立预览入口已经启动，直接接收
   `/teleop/command`；此时只运行一个预览消费者。
4. 查看预览控制台，确认 `accepted_inputs` 持续增加、`input_fresh: true`、
   `reason: waiting_baseline_confirmation`。
5. 松开双 Grip，以舒适姿势保持头显和手柄，长按左 X＋右 A 一秒。
   看到 `mapped: true` 后松开组合键，再按下双 Grip。
6. 小幅移动左右手柄并转头；控制台应有两组 7 维 `preview.arms.*.joints`、
   二维 `preview.head.radians`（yaw、pitch），`reason: preview_only_no_motion`。
   头显应能接收 IK 骨架。当前 APK 的状态文案沿用 G1，预览中可能显示
   “等待机器人就绪”；以 Driver 的 `mode: preview` 和数值输出确认本阶段状态。
7. 松开任一 Grip 后预览清除；完全松握再双握恢复。松开双 Grip、长按 Y+B
   一秒清除基准。断开设备或重置跟踪空间后，按状态提示重新建立基准。

### 使用完整 Driver 的 Canvas 卡片

以后部署完整乐聚 Driver 时，连接 `teleop_device → teleop_control`，由 Canvas 启停。
`info/start/stop` 是卡片 action；`info` 返回预览状态，
`start` 要求传入有效的绝对 `input_topic`，
缺少连线时报错。重复启动同一输入幂等，更换输入先 stop。
不要同时运行独立预览入口和 Canvas 控制卡，否则 PICO 会收到两个反馈来源。

## 录制与回放（录制在 teleop_control，回放在 kuavo5w_teaching）

卡面与 G1 的 `teleop_control` 对齐：`record_start` / `record_stop` / `recordings` / `inspect` / `start_difference` / `play` / `action_status` 都在本卡上，参数名为 `filename`。`kuavo5w_teaching` 卡按 G1 `g1_teaching` 的卡面提供 start/info/preview/run/stop，回放录制文件；两张卡共用同一个录制器。启动项目时本卡会自动恢复控制，无需额外动作。

`record_start` 开始录制，`record_stop` 结束并落盘。录的是**实际下发的关节指令**
（双臂 14 维 + 头部 2 维，弧度），不是实测反馈，所以回放复现的是操作者的指令路径。

- 文件：`/config/kuavo5w/teleop_recordings/kuavo5w-<id>.jsonl`（可用
  `live.recording_dir` 改目录），写完才原子重命名，中途失败留 `.partial`
- 上限：20000 帧或 64 MB；时间戳必须单调
- `recordings` 列出已录文件；`play` 回放。**不传参数时自动回放最新一条完整录制**，
  `speed` 默认 1.0（0.1–2）。画布不渲染这个动作的参数，所以直接点执行即可

回放规则：

| 项 | 行为 |
| --- | --- |
| 前提 | 机器人必须先 `prepare`；遥操正在接通时拒绝回放（`stop_teleop_grips_before_playback`） |
| 首帧 | 夹紧到实测姿态 ±0.25 rad，避免开机就跳 |
| 每帧 | 关节限位校验，头部再夹到 ±30°/±25° |
| 控制权 | 占用 `arms`/`head`/`lower_body`/`base` 四个通道，结束自动交还 |
| 停止 | `play_stop` 或任一租约被抢占；停止只保证停止发指令 |

回放和遥操不会同时运行：同一时刻只能有一个指令源。

## 代码入口

| 文件 | 职责 |
| --- | --- |
| `__init__.py` | 卡片定义、启动取消、停止和重启 |
| `session.py` | 校验、身份和代次、基准、握把、反馈 |
| `model.py` | 真实仓库 URDF 的 FK、数值 IK、头部映射 |
| `transport.py` | 专用线程拥有 ROS 订阅、反馈发布器及销毁 |
| `offline.py` | 合成输入演示、JSONL 虚拟时钟重放 |
| `preview.py` | 无机器人、无 Core 的真实设备输入入口 |
| `../../../tests/test_kuavo_teleop.py` | 离线模型、协议与生命周期测试 |
| `../../../tools/validate_kuavo_teleop_ros.py` | 隔离的真实 ROS2 收发验证 |

## 验证记录

- 2026-12-10，Mac / Python 3.9.6：46 项乐聚遥操离线测试通过。
- 同日，ROS Humble / Linux amd64：46 项测试与真实 DDS 隔离验证通过。
  覆盖输入、基准、双臂 IK、PICO 显示字段、暂停、超时、重启及独立入口的 SIGTERM 清理。
- 同一隔离容器挂载源码只读，现有乐聚 `test_driver.py` 167 项、`test_main.py` 24 项通过。
  包含新增遥操卡的输入绑定和 bundle 关闭清理；机器人控制使用替身。
- 验证镜像为 `kuavo-teleop-preview:test`，基础镜像为公开镜像源 `ros:humble-ros-base`，
  manifest digest `sha256:a18afd4a42ad603579d03b9012385dfeaf2e848423f0a6c41699766e7849c86c`。
- 完整机器人 Driver 镜像、现场 Canvas 部署及 ROS1 真机接口尚未验证。
- 尚待真实设备：PICO 位姿方向、组合键、配对、头显显示、断连重连及跟踪空间重置。
- 尚待机器人：URDF 校准、实测反馈、双臂及头部执行接口、限速、停止和控制权验收。

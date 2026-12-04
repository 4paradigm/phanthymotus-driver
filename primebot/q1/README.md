# PrimeBot Q1 Explorer Bundle

`battery` is a read-only sensor card. Add **PrimeBot Q1 Explorer Bundle → battery** on the
canvas and open its data stream to see live battery readings. From driver startup the card
publishes JSON on `/primebot_q1/battery` (`data/json`) every 0.5 s.

Readings come from `/aima/hal/bms/state` (`aimdk_msgs/msg/Bms`). The `battery` object holds:

| Reading | Field | Unit |
| --- | --- | --- |
| State of charge | `percentage` | %, the BMS remaining-capacity percentage |
| Voltage, current, output power | `voltage_v`, `current_a`, `power_w` | V, A, W; negative current is discharge |
| Battery temperature | `temperature_c` | °C |
| Remaining capacity | `remaining_capacity_mah` | mAh |
| Full cycles | `cycle_count` | count |
| Cumulative cycled capacity | `cycle_total_capacity_mah` | mAh |
| Vendor status bits | `status_bits` | raw BMS bitmask |

`info` returns the card state, output topic and latest reading. `stop` and `start` pause and
resume publishing. `battery.state` is `waiting` before the first sample, `live` while the
sample is at most 5 s old and `stale` after that; `age_s` gives the sample age.

## preset_postures 出厂动作卡片

在 Motus 添加「PrimeBot Q1 Explorer Bundle → preset_postures」。布局沿用 Bumi 的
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
不能用请求处理结束来自动串联物理动作；下一动作仍须结合 `status` 实时状态与现场观察确认，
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

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The driver uses host networking: the BMS reader runs in its own process on
DDS domain 0 with the vendor Fast DDS profile and reaches the robot network directly, while the
card publishes on domain 42 through the host's loopback profile. Core reaches the driver at
`http://localhost:15748/mcp`.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`), downloaded from the
[PrimeBot developer site](https://dev.primebot.com/download) and checked against its SHA-256.
Build argument `Q1_SDK_URL` points to a mirror of the same ZIP.

### SDK 构建与运行层隔离

Dockerfile 使用 `sdk-builder` 和最终运行层两个阶段。下载、校验、SDK 源码和 colcon／rosidl
接口生成全部留在构建阶段，最终只复制 `/q1_ws/install`；最终镜像不包含 `/q1_ws/src`、
`/q1_ws/build`、`/q1_ws/log` 或 SDK ZIP。生成接口使用普通安装而非符号链接安装，
运行时保持同样的 `/q1_ws/install` 前缀，不依赖被移除的源码目录。

两个阶段默认使用已经核实的 Linux ARM64 基础镜像：

```text
bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
```

标准镜像构建沿用 Dockerfile 的固定摘要，只有显式设置 `ROS_BASE_IMAGE` 构建参数才覆盖。
最终阶段仅检查运行依赖 PyYAML、nav_msgs、sensor_msgs 和 Fast DDS；缺少时才补装，
不在运行阶段安装 curl、colcon 或 rosidl 生成器。默认基础本身已经包含这些运行依赖。

该统一 ROS 基础镜像的已有层也包含 colcon／rosidl；本改动不会重建或替换公共基础，
因此不声称最终镜像完全没有构建工具。分阶段隔离的是 Q1 构建工作空间及构建阶段新增包；
对已有基础层执行卸载只会增加删除标记，不能回收下层镜像字节。

既有计量基准为：固定基础 735,832,807 字节，旧单阶段 Q1 镜像
`release.261130.484a6f8` 为 748,764,096 字节，增加 12,931,289 字节（约 12.33 MiB）。
这些是 `docker image inspect` 的累计未压缩大小，不是下载量或独占磁盘占用，
也不是本次分阶段镜像的实测结果。新构建的大小和安装产物可用性在相应 PR 的验证记录中核对。

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Tests

`tests/test_battery.py` runs inside the driver image with a local BMS publisher on isolated
domains 87 and 88; it needs no robot. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py'
```

### Preset posture tests

纯逻辑测试可在仓库根目录运行（无需 ROS）：

```bash
PYTHONPATH=. python3 -m unittest discover -s primebot/q1/tests -p test_preset_postures.py -v
python3 primebot/q1/tests/test_preset_requests.py -v
```

在已加载 `/opt/ros/humble/setup.bash` 和 `/q1_ws/install/setup.bash` 的 ARM64
Q1 镜像内，挂载仓库到 `/repo` 后执行：

```bash
cd /repo
Q1_RUN_DDS_TESTS=1 PYTHONPATH="/repo:$PYTHONPATH" python3 -m unittest discover -s primebot/q1/tests -p 'test_*.py' -v
```

动作集成测试固定使用隔离 DDS 域 **93** 的模拟服务，电池回归测试使用 **87/88**，
不会向真机域 0 下发动作。测试覆盖模式前置条件、取消、错误码、超时不重试、
全部动作映射和实际 ROS 消息编解码。真机物理动作需由现场操作者另行验收。

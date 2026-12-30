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
| 转腰 | `waist` | 默认加载，每次启动后停用。支持转腰、保持、相对转动与回正 |
| 双臂遥操 | `teleop_control` | 启用；接收设备输入，控制原厂 G1_23 固定假手双臂，提供对齐反馈及轨迹录制/回放；见[遥操使用说明](motion/README.md#使用) |
| 网页录制技能 | `g1_teaching` | 复用双臂遥操的录制和回放；在原执行卡完成检查、录制、试运行并保存普通 Skill；见[录制技能说明](../../common/skill_workbench/README.md) |
| 实时动作调速 | `motion_speed_control` | 调整正在执行的连续双臂示教轨迹，支持 0.5～2 倍速，实际范围受轨迹及关节限速约束 |
| 双臂 IK | `arm_servo` | 默认注册并空跑，需现场使能。G1_23 可直接规划，G1_23 和 G1_29 均支持外部关节流 |
| 连续控制 | `servo`、`servo_eef` | 关闭；分别接收关节目标和末端位姿目标，按需启用 |
| 音频与灯光 | `mic`、`tts`、`speaker`、`led` | 启用；麦克风输入、文本播报、音频播放和 LED 控制 |
| 视觉 | `camera_rgb`、`camera_depth`、`camera_distance`、`vision_capture` | 启用；RealSense 图像、距离、拍照和录像 |
| 雷达与空间服务 | `lidar_cloud`、`controlled_spatial`、`controlled_spatial_map` | 启用；点云、厂商 SLAM 空间操作及地图数据 |
| 本体状态 | `loco_state`、`loco_motion_state`、`motion_events`、`posture`、`imu`、`battery`、`joints`、`mainboard`、`model` | 启用；运动状态、姿态、电池、关节和模型数据 |
| 外接设备 | `ext_mic`、`ext_camera` | 启用；外接麦克风和相机 |

旧 `slam` 插件默认关闭。独立 `motion_control` 卡片入口已移除；双臂遥操使用 `teleop_control`。旧配置显式启用 `motion_control` 时，驱动会报迁移错误。

## 通用 IK 与 arm_servo

### G1_23 独立双臂控制

在画布上用 `remote_message` 的消息输出连接 `decision_core`，将它的绿色执行工具线接到 **`arm_servo`**。可以把同一台 G1 的 `joints` 连到 `arm_servo` 的 `sensor/skeleton` 输入口。省略该线时直接使用本机 LowState。独立模式无需安装 ActuCore IK。旧画布如果只显示一个输入口，先刷新驱动信息，重新添加卡片再接线。

| 输入 | 处理方式 |
|---|---|
| 无数据输入 | 读取本机 LowState，独立规划 |
| 本机 `/<namespace>/state/joints` | 使用具名关节反馈规划。执行时直接使用本机 LowState，收到新鲜的 joints 时继续交叉校验 |
| 一个外部 `control/joint` | 保持原有流式执行，拒绝独立动作。支持 G1_23 和 G1_29 |

一个项目只选一行。直接控制时不再接外部 IK 输出。默认启动为空跑，不接管双臂。建议先在此模式下核对下文的预览与现场条件。动作的 `preview=true` 只禁止本次轨迹下发，不改变项目接管状态。

接入本机 `joints` 时，规划前和受理前都要求这份 10 Hz 反馈在 250 ms 内。执行时若 ROS 副本迟到，驱动仍逐帧检查原始 LowState 的 200 ms 时效、电机模式、角度和真机 FSM。仅使用原始反馈的帧数记在 `last_result.local_only_frames`。原始反馈过期或两路有效角度相差超过 0.1 rad 会暂停，动作结束也必须用新的原始反馈确认到位。此规则仅适用于本机独立规划，外部关节流的看门狗保持不变。外部流在通过 ControlSink 后仍需在命令 TTL 和源观测时限内完成反馈复核。真机写入前任一时限已到则拒绝该帧并暂停，保留上一次已成功下发的目标。

独立回放提前计算当前实测姿态的自碰撞间隙。两臂共用一份时钟，偶发迟到时按原顺序顺延，不跳过轨迹点或突发补帧。迟到达到 100 ms 时，必须取得原定时刻之后的底层反馈并通过检查。单次检查超过 100 ms 会丢弃结果，最多重新检查一次。连续两帧严重迟到、写入间隔达到 250 ms、累计落后达到 5 秒或无法确认反馈时暂停。不会自动重启动作。

`get_pose.last_result` 和 ACP 终态中的 `resyncs` 统计重新对齐时钟的严重迟到帧。`max_ms` 记录各阶段的最大毫秒数，包括唤醒延迟 `wake`、读反馈 `feedback`、碰撞检查 `clearance`、写入前迟到 `late`、相邻写入起始间隔 `gap` 和复核及下发 `apply`。每帧 SDK 写入耗时计入 30 Hz 周期预算。写入超过周期的三分之一时，下一次写入至少再等一个周期。`playback_hz` 是首末两帧提交间的平均频率，`sink_counters` 统计这次动作的公共检查结果。`max_ms.observation_age` 记录提交时用于碰撞复核的最大反馈年龄，`peak_tracking_rad` 记录目标与复核反馈之间的最大关节偏差。SDK 写入前还会重读并检查最新反馈。真机末帧后的 `endpoint` 给出误差最大的关节、目标角、实测角、检查时间和反馈年龄。`initial_error_rad` 与 `final_error_rad` 是该关节在首个及最后一个新样本的绝对误差。`measured_velocity_rad_s` 是同一末次采样中该关节的实测角速度，缺失或非有限值时为 null，便于区分仍在收敛和静止偏差。`samples` 只统计不同时间戳的新样本，`feedforward` 标明是否启用重力前馈。顶层 `final_error_rad` 保留原含义，未取得新反馈时为 null。

1. 启动后在卡片选 `get_pose`。独立模式默认应看到 `standalone=true`、`dry_run=true`、`owns_arms=false`、`paused=false`。返回的 `position_m` 为固定假手的 URDF 质心，`wrist_position_m` 为原有手腕坐标，均使用躯干坐标系和米。图形依据假手质心规划，不控制手指和朝向。
2. 在 `remote_message` 发送「左手画直径 20 厘米的圆，右手画边长 20 厘米的正方形，以 0.8 倍速同时连续画 2 圈，只预览」。智能体应只调用一次 `draw`。可选 `circle`、`square`、`triangle`、`heart`、`figure8`，默认左圆右方。上述指令对应下列参数。

```json
{"action":"draw","left":"circle","right":"square","size_cm":20,"speed_scale":0.8,"laps":2,"preview":true}
```

| 参数 | 范围 | 含义 |
|---|---|---|
| `size_cm` | 2–30，默认 8 | 两手共用的标称尺寸，圆用直径，正方形用边长，自定义轮廓用宽高中的较大值。三角、爱心和八字按外框宽高计算。大于 10 cm 时根据图形和大小将准备位向外调整 |
| `left_size_cm`、`right_size_cm` | 各 2–30，可选 | 单独指定左手或右手的尺寸，未指定的一侧沿用 `size_cm` |
| `speed_scale` | 0.5–2，默认 1 | 本次 `draw` 或 `follow_path` 的目标倍速，双臂同步。准备阶段保持原速，下一次调用独立设置 |
| `laps` | 1–5 | `draw` 默认 3 圈，`follow_path` 默认 1 圈。开放路径只能执行一次 |

预览或受理结果中，`speed_scale` 是请求值，`planned_speed_scale` 是按整帧计算的计划倍速。若 `speed_limited=true`，至少一侧关节限制了提速。闭合轨迹的 `lap_duration_s` 表示匀速阶段每圈的计划秒数，`duration_s` 包含准备和首尾缓动。预览不会发出本次动作，确认现场条件后再明确要求执行。

例如发送「左手画直径 20 厘米的圆，右手画高宽均为 30 厘米的菱形，1.2 倍速同步画 2 圈，只预览」。智能体可将右手设为 `custom`，生成 `right_outline`。左手同理使用 `left_outline`。两手都能自定义。

```json
{"action":"draw","left":"circle","right":"custom","right_outline":[[0,0.5],[0.5,1],[1,0.5],[0.5,0]],"left_size_cm":20,"right_size_cm":30,"speed_scale":1.2,"laps":2,"preview":true}
```

每个轮廓按顺序传 3–16 个 `[向内, 向上]` 顶点，坐标取 0–1。向内指从对应手臂外侧向身体中线。卡片按比例缩放、自动闭合并圆滑过角，适合菱形、梯形、五角星等轮廓。起点由卡片选择。相邻点不能重复，所有点不能共线。两手沿各自轮廓同步走完每一圈。

3. 其他动作由智能体给出成对的控制点，整条路径调用一次 `follow_path`。例如「先抬双臂到准备位，左手往左上方移动，右手向上移动，然后同时回到起点，只预览」。可直接用下列参数离线核对。

```json
{"action":"follow_path","origin":"ready","points_cm":[[0,0,0,0,0,0],[0,1,2,0,0,2],[0,0,0,0,0,0]],"preview":true}
```

每行按左 x、y、z 和右 x、y、z 排列。单位为厘米，相对各自起点，前、左、上为正。首行六个零，2–25 行，单手偏移半径至多 15 cm，分段细分后最多 60 段。画布文本框可直接粘贴二维 JSON 数组。默认从当前姿态开始。仅在允许先抬起双臂时指定 `origin=ready`，自然垂臂可能不满足起始间隙。回到零偏移的路径可指定 `laps`，开放路径只允许一次。样条会圆滑经过拐角，不能用于要求精确经过每个控制点的任务。

独立规划使用 G1 现有 [motion](motion/) 中的 Pinocchio 数值模型。整组求解通过后使用同一个 30 Hz 时钟。五次 B 样条在圈间连续，首尾平滑加减速。调速时重新采样整条轨迹，保持下发频率。1 倍速以每圈 3.3 秒起算，按较大图形超过 10 cm 的部分每厘米增加 1 秒预算，再按双臂关节速度、加速度和加加速度约束延长。加速同样受这些约束，已经接近上限的图形可能无法进一步提速。

含准备动作在内总时长上限为 100 秒。超时或任一侧不可达时拒绝整组，可减少圈数或尺寸后重新预览。轨迹为圆滑近似，实际运动范围会偏离标称尺寸。大图形需给双臂外展和转弯留足空间。模型间隙检查不包含外部障碍物，网格几何用近似碰撞体表示。

`accepted` 表示规划通过，返回 `action_id`、帧数、总时长和闭合路径的单圈时长。用 `get_pose.last_result` 或 ACP 终态查看发出的帧数和结束原因。真机要求最后一次写入之后的新反馈在 750 ms 内达到最大关节误差 0.03 rad 以内。空跑的 `completed` 仅表示模拟执行结束。暂停、故障或停止会取消当前路径，恢复后需要新指令。完成后的普通新消息不会令空闲的独立卡片暂停。动作中断时保留暂停保护。动作启动与使能配置通过同机 Agent Core 调用。

### 外部 IK 兼容模式

使用 [ActuCore IK #544](https://github.com/4paradigm/phanthymotus/pull/544) 或 [#558](https://github.com/4paradigm/phanthymotus/pull/558) 时，保持 `joints → ik / spatial_action_sequence → arm_servo`，将工具线接到外部规划卡，控制流设为 30 Hz。不要再给 `arm_servo` 接第二路数据。

### 接管和交权

随包配置为 `enabled: true`、`model: g1_23`。每次启动都先空跑，真机接管需操作员手动确认。`dry_run` 表示当前运行状态。缺少 `state` 时驱动跳过这张卡，缺少 `loco` 时仍可空跑，但会拒绝接管。

| model | 左臂 / 右臂电机编号 | IK 自动选择的末端 |
|---|---|---|
| `g1_23` | 15–19 / 22–26 | 左右 wrist_roll_rubber_hand |
| `g1_29` | 15–21 / 22–28 | 左右 hand_palm_link |

- `info.control_interface` 提供分组 `arm_l` 和 `arm_r`，角度单位为 rad。模型从 `/<namespace>/arm_servo/urdf` 获取，基座为 `torso_link`。不控制腰、腿或手指。29 自由度模型将没有反馈的手指固定在 URDF 零位，保留连杆。实际手型、工具和负载可能超出模型，碰撞检测不能覆盖这些差异。
- 使用 #544 时，确认空跑模式生效后再启动测试项目，用 IK 的 `get_pose` 核对两臂。空跑测试可用 `{"action":"move_by","arm":"arm_l","dz":0.005}`，检查下游 `info` 中的 `accepted_frames`、`sink.counters` 和 `last_error`。5 轴手臂不保证能同时满足任意位置和姿态。空跑测试后先停止项目。

**真机使能分两步，运行中无需编辑齿轮。** 每次接管前核对机型、活动范围、双臂空载、机器人稳定、人员远离、急停可用、FSM 500、其他控制源已交权且没有排队动作。

1. 智能控制停止时，在左侧工具栏打开 `arm_servo` 齿轮，将「真机运动使能」选为 **Yes** 并保存。No 只允许空跑。运行中平台会锁定齿轮。
2. 开启智能控制。G1_23 在画布卡片选择 `get_pose` 并执行，确认 `enable_motion=true`、`dry_run=true`、`owns_arms=false`。此时可 `preview=true` 预览轨迹。待确认时会拒绝实际画图请求，不排队、不重放。
3. 现场再次确认安全后，在画布卡片的 **ACTION** 下拉框选 **Confirm Takeover of Both Arms (Real Robot)**（`confirm_takeover`），单击 **执行**。此操作会立即渐入接管。确认返回 `state=running`、`owns_arms=true`、`dry_run=false` 后再通过 `remote_message` 发新动作。切回 `get_pose` 可复核状态。已有暂停、正在执行、近 250 ms 仍有外部流输入或反馈不合格时拒绝接管。
4. 结束时在可安全交权的条件下停止智能控制，确认 `owns_arms=false`。已保存的 Yes 可以保留，下次启动仍需手动确认。要改回 No，请在停止状态下保存。配置重放不会触发接管，重复确认也不会重开 SDK。

**SSH 命令行可替代第 3 步**。仅限已在现场完成上述确认的操作员。在 G1 本机终端运行，默认驱动地址为 `http://127.0.0.1:15701/mcp`。先执行只读查询确认本次会话确实已启动且允许真机。若未授权，请停止智能控制后按第 1 步操作。

```bash
curl -fsS http://127.0.0.1:15701/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"arm_servo","arguments":{"action":"info"}}}'
```

**下条命令会请求实际接管双臂。** 画布已完成确认时无需再执行。请求超时或结果不明确时先查状态，不能盲目重发。

```bash
curl -fsS http://127.0.0.1:15701/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"arm_servo","arguments":{"action":"confirm_takeover"}}}'
```

接管动作不进入 `decision_core` 的工具列表。驱动拒绝带智能体追踪参数、来自非回环地址或带浏览器 Origin 的直接接管请求。画布经本机 Agent Core 转发。回环地址不能验证操作者身份，需要限制平台和 G1 本机访问权限。

- 仅允许新鲜的 FSM 500，拒绝所有 801 子状态。手势、遥操、示教、其他手臂伺服及转腰卡可以保留注册，运行时互斥。手势后先用 `arm release`。默认启用遥操时，手势占用由共享流的 `ownership_held` 报告，覆盖 `_legacy_pending`。没有共享流时才由 `_gesture_owned` 记录手势占用。
- 两种接线均直接使用 `common.control.ControlSink` 做时效检查、仲裁、单步限幅和硬限位检查。外部流发生限幅时，`arm_servo` 在写入回调中额外核对原始关节目标。若目的角越界，双臂均不下发，不推进已下发位置，也不刷新运动看门狗。仲裁已记录的序号不能重用。
- 独立动作每次使用新实例，按真实反馈年龄、100 ms 指令有效期逐帧提交，若公共检查要限幅则拒绝整步并暂停，避免偏离预检路径。外部流启动和恢复从最后保持角限幅，超出单步范围的有效指令计入 `sink.counters.clamped`。仅随新帧前进，轨迹结束时可能尚未到位。跟踪误差超限、反馈失效、机型异常或写入失败会拒绝启动或暂停。`pause` 保留控制权，`resume` 重建订阅，`stop` 渐出交权。交权失败时检查机器人并重试 `stop`，不要切换控制源。
- 独立动作完成后销毁该次检查实例，允许动作之间空闲。外部流收到过有效指令后，连续 250 ms 无有效帧进入 `holding`，停止发送新目标，下一条合法指令会自动恢复。连续 5 个超时周期进入 `stood_down`，保留控制权和序号历史，仅接受携带升级后新观测的合法指令恢复，避免空闲时突然交权。用 `info.state` 和容器日志查看保持、升级及恢复。结束使用请显式 `stop`。

### G1_23 独立动作的重力前馈

仅手动接管且未连接外部关节流时启用。接管前校验 [固定手配置](motion/body23_fixed_hand.json) 和模型摘要，用新鲜 LowState 固定腿部及腰偏航的姿态。复用 `arm_stream.GravityCompensation` 计算目标角的静态重力矩。接管期间随 SDK 权重渐入，位置增益保持原值。动作受理前检查整段轨迹的前馈，实际下发前逐帧重新验证力矩、反馈、取消状态和时限。使用同一 `rt/arm_sdk` 写入者，交权时保留最后有效力矩并渐出权重。外部流与 G1_29 仍走原位置输出。

这一模型仅适用于匹配的 G1_23 固定假手、无外加负载的稳定站姿。模型或反馈不合格时拒绝接管。末帧后不追加偏置或补发关节目标。若收到 `arm endpoint not confirmed`，核对关节、模型、负载及首末误差，保留错误和暂停状态，先排查原因。

### 参数依据与验证范围

跟踪与时序阈值参考 30 Hz 目标下发频率和 10 Hz 关节话题周期估算，尚未逐关节、逐负载标定。

| 参数 | 依据 |
|---|---|
| 单步 0.01 rad | 目标速度 0.3 rad/s 除以 30 Hz，首帧和恢复同样适用 |
| 速度上限 0.6 rad/s | 取目标速度两倍，为调度抖动留出半周期余量。正时间差小于约 16.7 ms 的满步仍可能被拒绝 |
| 逐轴重力前馈 | 采用固定手配置，每轴不超过 5 N·m，且不得超过该关节 URDF effort。非有限值或超限会拒绝，禁止截断后继续 |
| 跟踪误差 0.1 rad | 相当于 10 个最大步长，为正常跟随滞后留出余量，同时限制目标持续领先实测位置。写入前任一关节超差即拒绝。回执的 `peak_tracking_rad` 使用碰撞复核时的反馈，写入前还会重新取样 |
| 反馈 200 ms、FSM 500 ms | 反馈沿用 LowState 发布检查，约两个 10 Hz 周期。FSM 采用较宽的半秒状态更新窗口 |
| 独立帧 TTL 100 ms | 从本帧复核开始计时，给读反馈、碰撞复核和调度留出 3 个下发周期，避免沿用过期计算结果。观测年龄从传感器采样时刻另计 |
| 累计顺延 5 s | 占用 ACP 额外 10 s 预算的一半，余量用于到位与回执 |
| 终点误差 0.03 rad | 停止推进目标后，将允许偏差收紧到 3 个最大步长。需在同一份新反馈中所有受控关节均达标。该条件不保证手部空间精度 |
| 终点确认窗 750 ms | 留出 3 个看门狗周期等待机械收敛和末帧后的新反馈。只观察，不补发目标，超时仍未达标则报告失败 |
| 观测时效、指令 TTL 上限、看门狗均 250 ms | 约 2.5 个关节发布周期，容纳一次更新延迟和传输抖动，同时限制断流等待时间。外部流按指令自身更短的期限执行，`ttl_ms > 250` 的帧直接拒绝 |

2026-12-30，上海 009 号 G1_23 使用固定假手模型和重力前馈完成两次独立回放。下表取自 `86284558` 的驱动回执。两次终点最大误差都出现在 `left_shoulder_roll_joint`，均在末帧后的首个有效样本达标。第二次为 25 cm 左圆右方、同步两圈。回执没有逐轴跟踪峰值或实测负载数据，模型仅适用于无外加负载。

| 动作 ID 后缀 | 下发帧数 | 跟踪峰值 rad | 碰撞复核最长耗时 ms | 最大下发间隔 ms | 最大观测年龄 ms | 终点确认耗时 ms | 终点误差 rad |
|---|---:|---:|---:|---:|---:|---:|---:|
| `c7824fccce7a` | 1724 | 0.05535 | 22.97 | 44.57 | 87 | 88.4 | 0.01785 |
| `b0d5e10b612a` | 1409 | 0.03117 | 20.31 | 44.68 | 107 | 120.8 | 0.01987 |

旧版 `34a7798c` 的两次 20 cm 左圆右方、同步两圈均发完计划帧。左肩在 720.2 和 736.4 ms 的最后有效样本仍分别相差 0.05617 和 0.05498 rad，均未通过终点确认。两版动作参数不同，无法据此确定偏差原因。这些记录只说明上述运行中判据的表现，未验证其他负载、G1_29 或外部流断流恢复。

2026-12-29 上海 009 号 G1_23 使用 `release.261229.e11f1b8` 和 #544 真机联调。现场确认机械臂运动，左臂 3 次、右臂 6 次 `move_by` 和右臂 7 点往返 `execute_sequence` 均收到完成回执。Agent 会话发布和接收各 2,878 帧，其中 8 帧限幅。另有 21 次规划未收敛（含整圆）和 6 次参数错误。未测量跟踪精度。该记录仅覆盖上述版本，新版互斥、断流升级及异常交权仍需实机复测。

### 规划与执行分工

Agent Core 理解指令并选择图形或提供自定义路径点。G1 的 [arm_paths.py](motion/arm_paths.py) 在下发前完成双臂样条插值和统一定时。[arm_position.py](motion/arm_position.py) 在现有 Pinocchio 环境中使用模型的关节顺序、正运动学、雅可比和质量矩阵，双手只约束位置。保留实际腰腿观测参与碰撞检查。原遥操依旧使用带姿态目标和历史滤波的求解器，连续画图不跨请求复用滤波状态。[arm_playback.py](arm_playback.py) 只负责动作接口、预检调度、回放与回执。

固定手 [间隙模型](motion/arm_clearance.py) 改编自 [Core 的碰撞几何](https://github.com/4paradigm/phanthymotus/blob/2bab1af72eb6bbf8612c7ad0ee45d3860d203888/actucore/plugins/motion_core/collision.py)，保留 [Apache-2.0 许可](motion/LICENSE)。使用 51 个胶囊和 1076 对检查，排除同一刚体与直接相邻刚体。预检、回放和末帧检查使用同一几何模型。模型升级需复核固定手质心、碰撞对和关节顺序。外部 IK 通过关节流独立接入。

### 离线复测

在具备镜像数值依赖（Pinocchio 4.1.0、NumPy 2.2.6 和 SciPy）的测试环境中，从驱动仓库根目录运行以下命令。仅在测试环境安装额外依赖，驱动镜像无需改动。

```bash
python -m pip install "pytest>=8" "PyYAML>=6"
python -m pytest -q tests/test_g1_motion_core.py tests/test_g1_arm_ik.py tests/test_g1_arm_servo.py tests/test_control_sink.py

# 额外回归 LED 和 Pico 反馈时，另起 pytest 进程以隔离模拟 ROS 模块。
python -m pip install "jsonschema>=4.18" "aiohttp>=3.9"
python -m pytest -q -rs tests/test_g1_led_cycle.py tests/test_pico_feedback.py tests/test_pico_feedback_dds.py
```

双臂测试使用真实 URDF 与求解器、模拟 SDK 和反馈，覆盖两种独立接线、画布参数、双臂同时运动、跨圈速度、不可达拒绝、暂停取消、末帧反馈及 MCP 回执。Pico 真实 DDS 测试还需按 [Pico 说明](../../pico/4ultra/README.md) 配置隔离的 ROS 2 环境，缺少 `rclpy` 时会跳过。离线结果无法验证真机跟随、智能体选工具或现场避障。

现场验收需区分空跑与真机，记录版本、机型、现场观察、接管与交权、`action_id` 和最终回执。分别验证 `draw` 和 `follow_path` 的实测跟踪、帧间隔、模型间隙和到位误差。另测手势与遥操互斥、外部流短时和长时中断后恢复、暂停和停止。交权故障用隔离的模拟写入器验证，占用未清除时禁止启动其他控制源。

在驱动仓库根目录运行 `python -m pytest -q tests/test_g1_arm_servo.py`。将 [ActuCore #544](https://github.com/4paradigm/phanthymotus/pull/544) 的仓库根目录加入 `PYTHONPATH` 并安装 NumPy 后，两个集成用例会加载真实 IK 插件。验证版本为 `9f5de5346e3ec022b271b97ed634d439f28f5ecc`。测试替代 ROS 传输与 ACP 回调，按理想跟随回填合成反馈，覆盖左右臂独立位移、另一臂保持和双臂同步。未连接 DDS 或实机。

## 转腰 `waist`

仅支持 **23 自由度 G1、常规运控 FSM 500**。每次驱动启动后，先用 `start` 启用腰部卡。
**大角度转动前清空机器人四周，双臂会随躯干扫过。** 保持期间不要用遥控器行走，这种组合未经验证。
卡片能检查机身倾角，无法检测机器人被提起。

| `turn` 参数 | 范围与默认值 | 含义 |
|---|---|---|
| `yaw_deg` | −145° 至 +145° | 正值向机器人自己的左边转，负值向右。首次相对正直站立指定目标，不能为 0 |
| `duration_s` | 0.5 至 10 秒，默认 1.5 | 单程时间，只能放慢。余弦轨迹按 0.6 rad/s 峰值自动延长，零位移用时为 0 |
| `hold_s` | 0 至 10 秒，默认 1 | 到位后保持时间。填 0 时实测角可能仍在变化 |
| `keep` | 布尔值，默认 `false` | 设为 `true` 时忽略 `hold_s`，持续保持到回正、停止或故障；保持中再发 `turn` 时省略 `keep` 会继续保持，显式 `false` 则到位保持 `hold_s` 秒后回正并交还 |
| `confirm` | 每次都必须显式传布尔值 `true` | 确认机器人已站稳，腰和双臂活动范围内没有人或障碍物 |

[G1 URDF](motion/models/body23.urdf) 与 [servo_eef.WAIST_YAW_LIMIT](servo_eef.py) 的腰关节限制为 ±2.618 rad（约 ±150°）。
卡片两端各留 5° 余量。0.6 rad/s 沿用 Q1 的保守取值，不是硬件极限。
2026-12-25 在上海 G1 真机（提交 `d91d506`）自测了 12 次接管，左右均到 145°、峰值 0.6 rad/s：指令与实测最大相差 1.73°，机身最大倾斜 1.8°，双臂最大偏移 1.16°，到位稳定 0.3 秒后实测与目标最多差 0.36°；保持 145° 时 `docker stop` 整个驱动用 12.5 秒。
同日在提交 `2d79ff5b` 上用软件注入故障，在 10° 和 30° 保持时各测一遍：反馈中断、倾斜超过 25°、受阻超过 20° 时，约 2 秒把权重降到 0，腰随之回正，最快 20.6°/s；受阻超过 10° 时先限速回正再交还。交还得不到确认时（10°）报失败并拒绝再次转腰。机身倾斜没有变化。
**仍未在真机验证**：真实的受阻和倾倒（上述故障只改了读到的数值，没有外力），保持中切阻尼，超过约 1 分钟的保持，转着腰行走，以及保持中真实的遥操、示教认领和伺服卡（默认关闭）。

### 控制与完成时机

启动要求 LowState 和 FSM 反馈均在 0.1 秒内，`fsm_mode=0`，横滚和俯仰各不超过 8°，
腰和双臂每个关节的速度绝对值不超过 0.1 rad/s。卡片核对 23 自由度的电机使能状态，
因为权重也会接管其他机型的腰侧倾和俯仰。其他模式请先切回 500，尤其不要在 801 下接管，
[arm_sdk.py](arm_sdk.py) 记录了该模式下可能无法恢复行走的风险。

卡片先观察 `rt/arm_sdk` 0.5 秒，有其他非零权重就拒绝。首帧权重为 0，最多等 1 秒匹配订阅者，
失败则不接管。匹配计数是 DDS 原始总数，本驱动开着遥操监听者时要求至少 2 个订阅者，但无法确认其他订阅者的身份；该计数读取 SDK 内部字段，SDK 升级后若不匹配，会拒绝 `turn` 并报错，需要核对 [arm_sdk.py](arm_sdk.py) 的 `subscriber_count`。
之后以 100 Hz 发帧，2 秒内按进度平方升权重，腰和双臂保持接管时的实测角。
转腰期间双臂关节角保持不变。回正指回到**本次接管时的腰角**。回正后稳定 0.3 秒，
2 秒线性降权重到 0，再发 5 帧零权重，关闭通道。随后最多等 2 秒让 `fsm_mode` 回到 0，超时不算失败。

- 普通 `turn` 在保持、回正和交还后才报告 `completed`。结果中的 `target_yaw_deg` 是目标角，
  `transition_s` 是单程轨迹时间，`transition_completed` 表示指令轨迹已完成。可用 `measured_yaw_deg`
  核对回正前的实测角。关节状态过期或不完整时为 `null`，原因见 `measurement_note`。
- `keep=true` 到位稳定 0.3 秒就报告 `completed`，该快照中 `busy=false`。
  `status` 和 `info` 仍显示 `state=held`、`held=true`、`busy=true`，持续发帧，无时间上限。
  再发 `turn` 时把角度加到保持目标上，例如 +30° 后再转 −10° 会保持在 +20°。
  累计超过 ±145° 或上一条仍在转动时拒绝，原轨迹不变。
- `center` 从保持姿态限速回正，交还后报告 `completed` 和 `centered=true`。未保持时只返回说明。
  在相对转动中回正，会取消尚未完成的 `turn`。
- `stop_move` 和两种中断钩子都请求限速回正，未完成的 `turn` 报 `cancelled`。
  首帧前停止不发帧。升权重时停止，按当前权重缩短交还时间，跳过回正和稳定。
  `waist` 空闲时，`stop_move` 也停止 `loco` 和正在运行的 `loco_relative_move`。
  `stop` 停用卡片并只取消本卡任务。

### 身体互斥

保持时 `turn` 已经完成，Core 认为资源已释放。驱动仍占用底盘、腰和双臂，冲突会以工具错误返回。
保持时先用 `waist.center`，转动时等待完成或用 `waist.stop_move`（保持中的相对转动途中也可以用 `waist.center` 回正）。

| 卡片或控制者 | 腰部占用期间 | 转腰前 |
|---|---|---|
| `loco`、`switch_mode`、`switch_mode_expert`、`loco_relative_move`、`controlled_spatial`、`spatial` | 允许读取、停止和不驱动机器人的生命周期动作。两种切换卡的急停入口（`switch_mode` 的 `emergency_stop`、`switch_mode_expert` 的 `fsm_id=0/1`）始终放行 | 等待底盘空闲、相对移动结束、其他动作调用返回 |
| `loco_servo` | 可查询、暂停或停止，禁止启动与恢复 | 其余检查通过后自动暂停速度流 |
| `arm`、遥操、示教 | 拒绝执行手势、交还和新的遥操认领 | 先结束遥操或示教。手势完成后仍占用时先用 `arm release` |
| `arm_servo`（真机）、`servo`、`servo_eef` | 禁止启动与恢复 | 先用 `stop` 交还，暂停仍占用双臂 |

`switch_mode` 的 `emergency_stop` 与 `switch_mode_expert` 显式传入 `fsm_id` 为 `0`（零力矩）或 `1`（阻尼）的急停入口在转动和保持期间都始终放行；`switch_mode_expert` 未传 `fsm_id` 或传入其他模式仍拒绝。`loco.stop_move`、`loco_relative_move.stop_move` 和 `smart_motion.interrupt_motion` 也会请求腰部回正。
以后新增的卡只要声明会用到底盘、腰或手臂，腰部占用期间默认拒绝，只放行读取、暂停和停止。

### 故障与恢复

故障会停止推进轨迹，状态为 `failed`，未完成的请求收到 ACP `error`。保持期间发生故障可查 `status` 的 `message`。

| 触发条件 | 卡片动作 | 恢复 |
|---|---|---|
| 实测腰角与指令相差超过 10° | 从当前指令角限速回正。回程误差超过 20° 时停止回正，按下行渐退 | 清除障碍，检查腰部和双臂活动范围 |
| LowState 或 FSM 超过 0.1 秒未更新、数值无效、机身横滚或俯仰超过 25°、写入失败、切到 500 以外的平衡模式 | 保持最后指令姿态，无需反馈，按腰偏移量除以 15°/s 线性降权重，至少 2 秒。写入失败仍尝试交还 | 检查连接与姿态，用遥控器恢复常规运控 500，确认已站稳再操作 |
| 切到无平衡控制的 FSM 0 至 4，包括紧急阻尼 | 立即发零权重，不再回正 | 确认现场安全后用遥控器恢复站立和常规运控 500 |
| 零权重写入始终未成功 | 报告并记录“腰和双臂可能仍由 arm_sdk 控制” | 停止发布不会释放权重。先扶稳或吊住机器人，再用遥控器切到阻尼，确认安全后重新站起并恢复常规运控 500，再用 `start` 重新启用腰部卡；`start` 会核对 FSM 500 且 `fsm_mode` 为 0（以及反馈新鲜、机身直立、关节静止），通过后解除锁定，不必重启驱动 |

阈值依据：启动倾斜 8° 为估计值，转动中 25° 与 `loco_relative_move` 的 `tilt_threshold_deg` 一致，均未做倾倒实测；受阻 10° 为估计值（约为自测最大偏差 1.73° 的 6 倍，真机未做受阻试验），回程放宽到 20° 给已受阻的腰留出退回余量。

驱动关闭时先停腰部卡。回正、稳定和交还共用 12 秒，途中故障只用剩余时间，到期仍尝试写零权重。
另留 0.5 秒给线程退出，跳过等待 `fsm_mode`。部署保留 30 秒宽限期，供腰部和后续插件依次停止。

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

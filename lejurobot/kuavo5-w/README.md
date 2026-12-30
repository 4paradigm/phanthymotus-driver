# Leju Kuavo 5-W Driver

基于乐聚 [Kuavo 5-W 接口使用文档](https://kuavo.lejurobot.com/manual/basic_usage/kuavo-ros-control/docs/4%E5%BC%80%E5%8F%91%E6%8E%A5%E5%8F%A3/Kuavo%205-W%20%E6%8E%A5%E5%8F%A3%E4%BD%BF%E7%94%A8%E6%96%87%E6%A1%A3/)实现。
开发约定参考仓库 `README_dev.md`、`unitree/g1`、`x-humanoid/tianyi2.0`，以及 Agent Core 的 MCP / ACP 契约。
补充核查了官方 WebSocket SDK、轮臂真机示例和控制器源码；仓库位置、固定提交、字段映射及版本差异见 [SDK_ANALYSIS.md](SDK_ANALYSIS.md)。
2026-11-16 真机上位机的双机 ROS 拓扑、控制接口状态及 DDS 配置检查见 [ROBOT_INSPECTION.md](ROBOT_INSPECTION.md)。
SDK 底层同样是 `roslibpy → rosbridge → ROS1`。本驱动保留同协议的薄适配层，不要求在 ROS2 容器里安装完整机器人 SDK。

## PICO 双臂遥操与示教

`teleop_control` 接收 `teleop_device` 的标准输入，只控制双臂各 7 个关节，不控制头部。
首次部署默认为 `mode: preview`，画布启动不会准备 BaseArm 或发布手臂指令。显式改为 `mode: live` 后才允许运动；默认须松握并长按 X+A 一秒建立实测基准，松开按钮后再双握跟随，松开任一握把暂停下发。
已有 `/config/config.yaml` 保持原样。旧配置若没有 `plugins.teleop_control`，升级后不会自动启用遥操；需要现场确认后显式加入：

```yaml
plugins:
  teleop_control:
    enabled: true
    mode: live
    live: {require_chord: true}
  kuavo5w_teaching: {enabled: true}
```

只写 `enabled: true` 而不写 `mode: live` 时保持 `preview`，不发布运动指令，也不能回放。
未配置 `require_chord` 时也要求 X+A 确认；只有持久配置显式设置布尔值 `false` 才保留旧版直接双握的操作方式，升级不会自行关闭确认。
实时控制前需确认机器人稳定站立、双臂反馈和运行时模型有效、官方 VR 控制已退出、移动空间畅通；停止仅确认驱动停止发送命令，不等于机器人已物理静止。
遥操故障会锁定下发，故障恢复后仍需松开双手握把再重新双握；持续双握不会自动恢复中断动作，PICO 会显示恢复提示。
录制回放 `teleop_control.play` 会接管双臂并先移向录制起点，每次须确认移动路径、回放空间和双臂接管，并显式传 `confirm: true`。卡面默认不勾选确认。
无机器人时可使用独立预览入口；配对、录制及验收步骤见 [遥操与示教说明](kuavo_teleop/README.md)。

`teleop_control.play` 和 `kuavo5w_teaching` 共用回放器逻辑。显式取消或控制权被撤销时停止发送轨迹，等待录制中的长间隔时也会检查控制权。普通取消由 ACP 回报 `cancelled`，发布失败或反馈异常回报 `error`。若全局暂停已回报终态，回放线程不会重复回报。

## 双臂预设动作 arm_gesture

`arm_gesture` 直接使用 Kuavo 的双臂关节接口，无需 PICO、遥操卡、示教卡或录制文件。启用 `arm` 时本卡默认开启，可用 `plugins.arm_gesture.enabled: false` 关闭。构造、`start` 和 `info` 均不发送运动指令。

卡面只显示以下七个动作。`side` 默认 Right，可选 Left 或 Both。敬礼使用单独的 `salute_side`，可选 Right 或 Left。接口参数仍使用小写的 `right`、`left`、`both`。复位始终作用于双臂。

| 卡面选项 | 接口动作 | 效果 |
| --- | --- | --- |
| Salute | `salute` | 单臂敬礼，大臂接近水平，屈肘把手收向头侧 |
| Welcome | `welcome` | 挥手迎宾，摆动时肩和腕保持固定，由肘部带动小臂左右摆动 |
| Raise arm | `raise` | 举手 |
| Shake hands | `shake_hands` | 向前伸臂，在空中模拟握手 |
| High five | `high_five` | 在空中做击掌姿势 |
| Arms out (hold) | `arms_out` | 侧平举后保持，放下双臂需另行确认并执行 Reset |
| Reset | `reset` | 双臂复位，14 个关节均以零角为目标，与 `arm.zero` 一致 |

前五个动作结束后回到本次起始实测姿态。`speed` 限制关节插值速度峰值，范围 0.2–0.8 rad/s，默认 0.3。`cycles` 仅用于挥手和握手，取 1–5 的整数，默认 2。

1. 先用 `info` 核对控制状态与关节反馈，选择动作和手臂。确认机器人稳定，双臂往返路径和周围空间畅通。敬礼时还要检查手臂前伸和靠近头部的空间。**本卡只控制手臂关节，无手指动作和接触力控制。握手、击掌仅作隔空演示，请勿与人或物接触。**
2. 每次执行都须显式确认 `confirm`，接口只接受布尔值 `true`，复位也需要确认。执行时驱动可能自动恢复控制并切换到 BaseArm。单臂动作也独占双臂通道，不能同时执行 `arm` 动作、遥操或示教回放。
3. 用受理返回的 `action_id` 核对 ACP 终态和现场实测动作。正常停止本卡调用 `stop`，取消后续轨迹并在控制及反馈有效时发送实测姿态保持指令。`on_interrupt_motion` 和 `on_interrupt_all` 均调用 `stop` 并传 `whole_body: true`，请求全身软件暂停。停止发送命令不能证明机器人已物理静止。

预设角度由本驱动 `resource/kuavo5w_model.urdf` 的轴向和正运动学推导，数值见 `arm_gesture.py`。执行前要求实时手臂链几何与参考模型一致，并取实时控制器、实时 URDF 和参考 URDF 的限位交集。单臂动作保留另一臂的起始实测角，首帧前起点变化超过 0.035 rad 会拒绝继续。动作从当前实测姿态直接插值到动作目标，收势直接返回本次起始姿态，不经过固定准备姿态或恢复姿态。挥手和握手只保留动作本身需要的摆动。驱动按 60 Hz 做五次插值，整套动作的起点和终点速度、加速度均为零。挥手和握手相邻的肘部摆动在换向处速度过零，进出两段的规划角加速度相同。驱动通过 `/kuavo_arm_traj` 同步下发位置和解析导出的关节速度并检查反馈。位置内部用 rad，速度用 rad/s，按厂商 `ArmTrajReceiver` 的 ROS 接收格式转换为度和度每秒。停止、反馈等待超出采样间隔预算和到达端点时清零速度前馈。驱动按实际经过时间推进轨迹，每帧最多推进 25 毫秒。正常发送耗时计入当前周期。一次发送用掉半个周期或更久时，从发送完成重新计时，不补发积压帧。速度前馈也随轨迹减速和时钟推进上限缩放，不因调度延迟保持原来的前馈速度。默认速度 0.3 rad/s 下，正常 60 Hz 时每帧关节步长不超过 0.005 rad，调度延迟时也不超过 0.0075 rad。摆动极值之间不等待到位或插入停留，每帧仍核验控制状态、模型、关节限位和目标跟踪误差。展示和最终姿态的停留时间不会带入下一段轨迹。发送延迟后不连续补发。

动作完成后，`info.last_result` 的 `velocity_feedforward` 表示轨迹帧已带关节速度，`feedback_wait_frames` 与 `rate_limited_frames` 分别记录等待反馈和减速帧数，`repeated_feedback_frames` 是等待中因样本未更新的帧数，`max_send_ms` 记录单次发送最大耗时。`frames_sent` 是下发帧数，`max_frame_gap_ms` 是连续运动内相邻两帧发送完成时间的最大间隔（毫秒），包含摆动换向处，不包含展示和最终姿态的到位等待与停留。该间隔只反映驱动发送节奏，实际关节跟随情况需在真机上核对。

展示姿态和最终目标须收到下发后的新关节样本，最大关节误差须在 0.035 rad 以内，且稳定至少 0.2 秒。摆动极值作为连续轨迹目标，不逐点停车验收到位。完成回执的 `completion_basis` 为 `measured_arm_display_and_final_targets`，`verified_waypoints` 列出已实测验收的目标。单姿态等待预算为 5 秒加停留时间，整次动作上限 105 秒。本卡使用独立的手臂保护预算，每个候选目标相对实测关节的最大领先量不超过 0.12 rad（约 6.9°）。接近领先预算时先连续降低轨迹推进速度，避免在全速和停止之间反复切换。若发帧时关节样本尚未更新，驱动在运动锁外短暂等待新样本并重新校验。峰值速度下采样间隔预算为 25 毫秒，速度较低时最多约 41.7 毫秒。上一帧最大关节速度乘以该预算不能超过一次允许的最大位移，单帧仍只推进最多 25 毫秒的轨迹。届时仍无更新、超过领先预算或可用跟踪速率低于 5% 时冻结轨迹进度，清零速度前馈，最多等待 1 秒。恢复后不追赶已暂停的时间，位置和速度使用同一推进比例，每帧最多恢复全速的 1/6，超时则终止本次动作。已下发目标与实测关节的最大误差超过 0.20 rad（约 11.5°）时直接中断，展示和最终到位阶段使用相同中断阈值。失效后保持运动锁定，不因反馈恢复而自行重启。参数可在 `info.tracking_policy` 查看。这些值是收紧的软件保护预算，尚未经过手势真机标定，不作为已测得的硬件安全限值。驱动没有做全路径碰撞检测，七个动作的现场验收记录见[手势真机验收表](GESTURE_ACCEPTANCE.md)。

Dockerfile 复制新增的 `arm_gesture.py`。没有新增 apt/pip 依赖或基础镜像，源码体积变化和实际压缩镜像增量以构建结果为准。

## 头部动作 head_gesture

`head_gesture`、`head` 和 `head_servo` 共用头部通道。执行手势时会暂停 `head_servo`，手势结束后需要显式 `resume` 才能恢复已连接的导航输入。若 `head` 正在执行动作，手势会返回忙碌。本卡在新安装和未写本卡项的持久配置中均默认开启，显式设置 `plugins.head_gesture.enabled: false` 仍会关闭本卡。注册仍依赖 `head`，关闭 `head` 也会关闭本卡。构造和启动卡片均不发运动指令，`info` 可查看实测角度、当前头部占用者和控制状态。默认开启仅用于发现卡片，两张手势卡每次运动均须显式传布尔值 `confirm: true`，默认值为 `false`，头部归中也需要确认。缺少确认或传字符串 `"true"` 均在接管控制、恢复使能及发送指令前拒绝。执行动作可能自动恢复控制并切到 BaseArm，请先确认工作空间和控制权。视觉导航可能依赖头部跟随，导航时请勿插入头部动作。

卡面动作选项为英文 `Nod`、`Shake head`、`Scan`、`Reset`，不显示本卡取消或全身软件暂停选项。生命周期 `stop` 保持本卡停止能力，两个全身中断钩子调用 `stop` 并传 `whole_body: true`。旧画布的 `cancel` 和 `stop_move` 调用继续兼容。

卡面参数参考 [Panther #914](https://github.com/4paradigm/phanthymotus-driver/pull/914) 的动作参数和 [Q5 #901](https://github.com/4paradigm/phanthymotus-driver/pull/901) 的下拉标题。点头、摇头和扫视默认各做 2 次，`cycles` 可选 1–3。每次动作以正前方为中心，起始偏差超过 1° 时先平滑归中。

| 动作 | 参数与效果 |
| --- | --- |
| 点头 `nod` | `nod_amplitude_deg` 向下 5–25°，默认 22°，每次点头后回正 |
| 摇头 `shake` | `shake_amplitude_deg` 单侧 5–25°，默认 25°，左右交替后回正 |
| 左右扫视 `scan` | `scan_amplitude_deg` 单侧 5–25°，默认 25°。每侧到位后停留 `scan_hold_s` 秒，范围 0.2–1，默认 0.8 |
| 归中 `reset` | 回到偏航、俯仰均为 0° 的位置 |

默认幅度只在请求未指定该参数时生效。旧画布已经保存的幅度会保留，清空幅度输入框可使用新默认值。

四个头部动作使用固定的分轴速度上限，卡面没有速度选择。旧画布保留的 `speed` 值不会改变轨迹。偏航（摇头、扫视）指令峰值上限为 96°/s，俯仰（点头）为 40°/s。摇头和扫视各转动段的名义时间约为此前 48°/s 版本的一半，扫视到位后的停留时间保持原值。独立 Reset 和动作前归中继续使用此前 48°/s 的偏航规划及 230.4°/s² 的偏航加速度，两轴同步到达。按余弦插值，偏航限制 ±30°、俯仰 ±25°。卡面俯仰正值向上，控制器正值向下。

驱动每 10 毫秒采样一次，正常单帧偏航不超过 0.96°、俯仰不超过 0.40°。遇到调度延迟或低频反馈时，按实际间隔采样，最多计入 40 毫秒。单帧角度增量独立于速度上限，仍为偏航不超过 0.96°、俯仰不超过 0.80°。低频反馈和调度延迟时会放慢轨迹推进，避免加速后的单步位移变大。短行程按分轴名义加速度上限延长，避免把完整速度用于小角度修正。上述速度和加速度约束规划曲线，发送耗时波动和反馈限速会改变实际发帧节奏。仅看规划轨迹，从中心到单侧 25° 约 0.41 秒，从中心向下点头 22° 约 0.87 秒。实际耗时还包括反馈限速、到位确认和扫视停留。

插值时，同一条头部反馈最多推进一帧。样本未更新时先在本帧的 40 毫秒预算内等候新反馈。当领先量从 5° 接近 6.5° 时连续降低每帧允许的角度变化，已足够慢的收尾段可按原计划推进。若反馈样本未更新、候选目标与实测姿态的最大轴差超过 6.5°，或剩余推进速率低于 5%，驱动等待新反馈满足条件后再下发该帧，最多等待 2.5 秒。已下发目标与实测姿态的最大轴差超过 8°、反馈过期或等待超时时，本次动作报错并请求全身软件暂停。

受理返回的 `cycles` 表示本次请求次数。完成结果和 `info.last_result` 中的 `cycles`、`completed_cycles` 分别表示请求次数和已经实测确认的完整次数，独立 Reset 两者均为 0。摇头和扫视每到达一组左右峰值计为一次，点头每下点后回中计为一次。最终回中也通过校验且次数相符后才回报完成。中途保护停止时，状态为错误，已完成次数会保留在 `info.last_result`，不会把部分执行当作全部完成。

头部 `info.last_result` 和 ACP 结果中的 `frames_sent`、`max_frame_gap_ms`、`max_send_ms`、`feedback_wait_frames`、`repeated_feedback_frames`、`rate_limited_frames` 可区分正常发送、处理延迟、反馈重复与反馈限速，最大帧间隔不包含到位等待和停留。

运动返回 `action_id` 后，通过 ACP 回报终态。命令始终围绕绝对零位，不放大角度补偿误差。开始归中后保留一次实测姿态作为本次动作的固定基准，未触发开始归中时使用动作起始实测姿态。每个峰值和最终回程都须有新鲜反馈，两轴绝对误差均不超过 5°。峰值还要求动作轴从上一经确认的实测端点沿本段指令方向完成至少 60% 的指令位移。换向以相邻两个端点间的位移核验，避免把同一归中残差重复叠加到反方向峰值。保持轴仍受绝对误差和跟踪保护约束，相对固定归中基准的漂移也不得超过幅度的 40% 且最多 5°。回中时，动作轴相对本次固定归中基准的偏移不超过幅度的 40% 且最多 5°。归中基准在整次动作中保持不变。40% 是软件验收策略，尚未经硬件标定。冻结反馈或运动方向错误仍会拒绝，不能只凭指令已发出判断完成。

绝对误差不超过 1° 时按正常到位处理，最终需稳定 0.3 秒。中途峰值的近似到位须稳定 0.2 秒，最终归中和开始归中的近似到位仍须稳定 1 秒。固定归中基准和两轴绝对残差检查持续生效。开始归中和独立 `reset` 沿用 `head.move_pos/zero` 的 5° 近似上限。`approximate` 和 `max_waypoint_error_deg` 始终报告原始绝对误差，`center_measured_deg` 给出本次基准，`max_relative_error_deg` 给出峰值位移不足量或回中基准偏移的最大值，单位为度。带残差的基准不会被当作绝对零位，也不会改写指令。

阈值依据及验证边界见下表。

| 参数 | 依据与限制 |
| --- | --- |
| 5° 近似上限 | 来自既有头部卡的软件策略，不是测得的固定偏移。[历史现场记录](ROBOT_INSPECTION.md#用户多目标头部反馈复核2026-11-19) 有约 3.4–3.9°、随接近方向反号的残差；[SDK 记录](SDK_ANALYSIS.md) 另有请求 5°、实际只移动 1.464° 的样本 |
| 40% 相对误差 | 软件设计选择，用于核验实际峰值与回程，未由真机统计拟合 |
| 6.5° 候选目标领先上限、8° 跟踪中断阈值、2.5 秒等待预算 | 软件保护参数，尚未完成 Kuavo 跟踪时延、速度或负载标定 |
| 偏航 96°/s、俯仰 40°/s | 偏航规划速度在 48°/s 版本基础上加倍。俯仰沿用原值。此处发送位置目标，单步、反馈领先量和跟踪中断约束仍生效，尚未标定硬件实际速度 |
| 偏航 921.6°/s²、俯仰 230.4°/s² | 偏航按名义时间减半调整规划加速度，俯仰沿用原值。只约束规划曲线，不表示实测加速度或硬件极限 |

用户后续日志两次报告归中目标最大轴误差 1.95°，没有逐轴轨迹，不能据此推断固定偏移或跟踪时延。卡面 5°–25° 的范围只约束请求，现有记录不足以保证最小幅度一定可达。小动作实际响应不足、未按要求回程或反馈过期时会报错并请求暂停；不会为了完成动作放宽门槛。`info.gesture_validation.hardware_validated` 当前为 `false`。固定偏差和冻结反馈等模拟回归验证软件判定逻辑，真机运动验收仍待完成。

合并前仍需补齐本提交固定速度上的 `nod`、`shake`、`scan`、`reset` 和动作中停止的真机记录。[验收记录表](GESTURE_ACCEPTANCE.md) 当前各项均为未执行，不能用旧版 `head.move_pos` 或离线测试代替新运动路径的验证。

停止本卡或调用兼容的 `cancel` 接口会取消当前手势，并在反馈和控制有效时发送一次实测姿态保持指令。不会自动归中，也不能据此确认物理静止。语言模型发起的普通调用可能排队。运动中断钩子通过 `stop(whole_body=true)` 请求全身软件暂停，兼容接口 `stop_move` 具有相同作用。中断正在进行的控制恢复、反馈失效、跟踪异常或发送失败也可能触发全身暂停。软件暂停不能代替硬件急停。

## 接入架构

机器人侧已确认只有 `/opt/ros/noetic`。本驱动采用两个独立运行环境：

```text
Kuavo ROS1 Noetic 控制器
  ↕ 官方 ROS1 topics / services
rosbridge_server（机器人侧，WebSocket :9090）
  ↕ rosbridge v2 JSON 协议
本驱动（ROS2 Humble 容器，MCP :15749/mcp）
  → ROS2 String / UInt8MultiArray / CompressedImage，domain 42，FastDDS loopback profile
Agent Core（同一主机，https://localhost:15678）
```

ROS1 没有 DDS domain。本驱动负责 ROS1 → ROS2 消息转换，Agent Core 侧固定为 domain **42**。
`deploy/service.yml` 使用 host 网络，并挂载、选择 `/opt/phanthy-motus/dds-local.xml`，与本机 Agent Core 的隔离传输保持一致。
独立预览入口同样读取舰队配置 `/opt/phanthy-motus/dds-local.xml`，也可用 `FASTRTPS_DEFAULT_PROFILES_FILE` 或 `--dds-profile` 指定外部文件；缺失时在导入 ROS 前拒绝启动。镜像不再携带第二份 DDS profile。
驱动数据面通过 WebSocket/DDS 访问机器人；安装面通过SSH分发镜像自带程序。容器不申请 `privileged`，
不挂载Docker socket或宿主机根目录；仅挂只读DDS profile和独立可写配置目录，用于配置、SSH信任及私有凭据。
启动前检查该 profile 是文件；缺失、误挂成目录或 RMW 配置冲突时拒绝创建 ROS2 participant。

ROS2 / Agent Core 与驱动容器需要在同一 Linux 主机；机器人 ROS1 可以在本机或另一台可达主机。
容器内提供 ROS2 Humble，机器人宿主机无需额外安装 ROS2，也不需要构建 ROS2 版 `kuavo_msgs`。
ROS1 自定义消息的加载由机器人侧 rosbridge 完成。
MCP 仅监听 `127.0.0.1:15749`，只接受本机无 `Origin` 的服务端请求，并校验 `Host` 为该端口的
`localhost`/`127.0.0.1`；浏览器预检、任意浏览器来源及外部客户端均被拒绝，不返回通配 CORS。
页面通过 Agent Core 调用驱动，不直接访问运动端口。这是同机进程信任边界，不是本机进程之间的身份鉴权。
原默认端口15747已由主分支Helios驱动使用；本驱动加载旧配置时将该值映射到15749，
不改写持久化文件，其他自定义端口保持原值。15748仍是独立宿主机runtime manager端口。

### 首次部署与自动准备

镜像包含全部自有配套程序和安装器（`bootstrap.py`、`host/bootstrap_remote.py`、`host/`）。
Dashboard/PR镜像部署片段把宿主机 `/opt/phanthy-motus/drivers/lejurobot-kuavo5-w/` 挂到 `/config`；
首次允许Docker创建目录，驱动仅在指定路径缺失时独占创建 `/config/config.yaml`（0600）。
已有操作配置、关节限位、禁用设置和凭据不被镜像默认值覆盖；不再要求部署前手工创建配置文件。
`CONFIG_PATH` 显式指向其他路径但文件缺失，或已有YAML损坏时仍报错，不悄悄回退。

整机连接默认值统一位于 `connection_defaults.py`：`DEFAULTS` 保存三台主机的地址、账号、ROS IP，
`DEFAULT_PASSWORDS` 保存对应默认SSH密码。`base_drive`及其他执行卡不再提供连接参数configSchema或config动作；
不需要往画布放置额外配置卡。日常动作走ROS1/rosbridge，SSH供统一后台准备/修复三台主机及麦克风音频采集。

按操作人员要求，镜像内置当前5-W/Jaten现场确认的默认值。正常部署无需填写账号密码；
默认值变化时修改上述模块，重新构建镜像并重建容器生效，重启旧镜像不会获得源码修改。
包内YAML不再重复地址/账号/ROS IP，避免遮蔽模块默认值。
这些值不作为所有批次、所有官方文档版本的通用凭据声明。

兼容已有部署的显式覆盖仍保留：环境变量、操作配置中的角色字段及0600私有凭据文件优先于模块默认值。
因此修改模块后，若旧部署曾配置相同字段，需同时移除或更新对应覆盖；驱动不会擅自覆盖已有操作配置。
也可通过 `KUAVO_HOST/CONTROLLER/CHASSIS_SSH_PASSWORD`、相应 `SUDO_PASSWORD` 环境变量，
或宿主机配置目录内0600权限的 `ssh-secrets.json` 提供连接信息：

```json
{
  "host": {"password": "<上位机SSH密码>"},
  "controller": {"password": "<控制下位机SSH密码>"},
  "chassis": {"password": "<独立底盘SSH密码>", "sudo_password": "<若与SSH不同>"}
}
```

支持在各角色私有配置中设置 `key_file`（容器内私钥路径），或使用相应 `KUAVO_<ROLE>_SSH_KEY`。
显式配置私钥时优先使用非交互公钥认证，不因内置密码阻止私钥使用。
每台主机可设 `use_default_credentials: false` 禁用其内置密码回退，改用公钥/显式凭据；只尝试选定的一套凭据，不轮询猜密码。
空环境默认值不遮蔽私有文件，空格密码不被trim。OpenSSH使用accept-new首次信任并持久化known_hosts；
主机密钥变化报错，不用StrictHostKeyChecking=no绕过。无法登录时MCP仍可提供分主机诊断错误，
不会因此伪造传感数据或放开运动。

默认ROS网络：上位机容器通过127.0.0.1登录本机，ROS_IP=192.168.26.12；
控制下位机192.168.26.1/lab；独立底盘192.168.26.22/jt；ROS master为192.168.26.1:11311。
`provisioning` 可覆盖master、每台机器的address/user/ros_ip/workspace及上位机head_workspace；
地址/账号也可用 `KUAVO_<ROLE>_ADDRESS/USER/ROS_IP/WORKSPACE` 环境变量覆盖。
自动发现对应用户及/home下的厂商应用/控制工作区，匹配不唯一就报错，不猜测另一份工作区。

### 部署时提供凭据（无需卡片配置）

以下都是可选的部署级覆盖，整机只配置一次。按操作人员要求，本版本保留内置默认密码；
默认账号密码未变时，不要求额外提供文件。镜像升级不会修改机器人账号密码。
内置值会出现在源码和镜像中，不作为私密凭据；不希望使用时可按角色关闭回退并提供私有密码或密钥。

**方式一：宿主机私有文件（现有部署可直接使用）。** 部署片段已将
`/opt/phanthy-motus/drivers/lejurobot-kuavo5-w/` 映射到容器 `/config`，无需新增挂载。
在机器人上位机执行下列命令；touch不覆盖已有文件，编辑时保留其他角色的已有内容：

```sh
sudo install -d -m 0700 /opt/phanthy-motus/drivers/lejurobot-kuavo5-w
sudo touch /opt/phanthy-motus/drivers/lejurobot-kuavo5-w/ssh-secrets.json
sudo chmod 0600 /opt/phanthy-motus/drivers/lejurobot-kuavo5-w/ssh-secrets.json
sudoedit /opt/phanthy-motus/drivers/lejurobot-kuavo5-w/ssh-secrets.json
```

填写上文host/controller/chassis的JSON，将占位内容替换为真实SSH密码；sudo密码相同时不用另填。
文件不提交Git、不复制入镜像。后台每轮准备时重新读取，通常下一轮约30秒内使用，无需重建镜像。
只要显式覆盖了所有需要密码认证的角色，就不会为这些角色使用内置密码。

**方式二：环境变量。** 现有Compose片段已转发三台主机的SSH及sudo密码变量。
例如用交互输入给出上位机密码，避免在命令字面量中写密码；其他两角色同理：

```sh
read -rs KUAVO_HOST_SSH_PASSWORD; echo
export KUAVO_HOST_SSH_PASSWORD
# 使用实际部署的Compose文件和project参数：
docker compose -p your-project -f /path/to/docker-compose.yml up -d --force-recreate
unset KUAVO_HOST_SSH_PASSWORD
```

另两角色为`KUAVO_CONTROLLER_SSH_PASSWORD`和`KUAVO_CHASSIS_SSH_PASSWORD`；
sudo密码不同时分别设置相应`KUAVO_<ROLE>_SUDO_PASSWORD`。
必须在运行Compose的同一环境设置，宿主机export不会改变已运行容器，单纯docker restart也不注入新值。
非空环境密码优先于秘密文件；环境变量可被有容器管理权限的人查看，因此优先考虑私有文件或密钥。

**方式三：SSH密钥。** 为部署生成密钥，将公钥分别加入三台主机对应账号的authorized_keys；
私钥留在上位机专用目录（例如宿主机配置目录的ssh/id_ed25519，权限0600），不要提交或复制进镜像。
现有目录挂载后，秘密文件中的三个角色可分别写`{"key_file":"/config/ssh/id_ed25519"}`，
也可以使用各自独立密钥。注意这里填写的是容器内路径，并移除同角色旧password字段及非空SSH密码环境变量，
避免显式密码继续选择密码认证。密钥存在时不会回退内置密码；sudo需配置目标机非交互权限，
否则在该角色的秘密文件记录中单独提供sudo_password。

| 目标 | 容器自动完成 |
| --- | --- |
| 控制下位机 | 查找版本63轮臂工作区和Drake，取得该控制器生成的kuavo_msgs；分发开机监管、安装systemd单元，首次本次开机未尝试过时启动，完成初始化→BaseArm确认→软件暂停 |
| 上位机 | 分发并安装loopback rosbridge、rosapi消息覆盖层、电池转发、固定操作管理器、头部RGB/深度launch及转发器；确保基础服务启动，头部卡缺帧时按需启动相机服务 |
| 独立底盘 | 分发PCM播放服务、准备用户PulseAudio；确保厂商jaten.service运行，以提供左右相机、二维雷达、IMU、里程计等；扬声器首块PCM才创建播放器 |

所有自有源码随镜像构建复制，不依赖助手留在/tmp下的文件。分发使用固定文件白名单和固定安装目的地，
不接受画布传入shell命令；以文件/配置哈希、systemd单元及消息覆盖层检查进行幂等校验。
普通进程探测或端口存在不能替代部署校验。每轮约30秒检查，缺少/损坏的自有文件或单元会修复，
停止的非电机服务会启动，健康服务不反复restart。运行状态见 `base_drive.info.feedback.host_runtime.provisioning.targets`；
controller/host/chassis分别报告checking/ready/blocked及错误，不传输私有凭据到状态中。

容器默认不需要源码仓库、额外pip脚本或手工SSH安装。必要前提仍是机器人已有**厂商ROS Noetic、控制程序、
匹配的硬件/标定、Orbbec驱动工作区及底盘jaten程序**，并允许SSH/sudo管理。
缺少通用rosbridge、Python图像依赖或PulseAudio运行包时，自动从目标机配置的软件源安装固定白名单包；
需要可用软件源，也可设 `provisioning.install_missing_packages: false` 只报告缺失。
不会从网络下载并猜测安装专有控制固件、Drake、标定或整套厂商SDK；不支持的控制版本明确阻止运动。
缺少真实麦克风、未核验的关节限位或不兼容的导航协议，也不会靠自动部署变成“全部可用”。

### 控制器自动启动的边界

随包默认 `host_runtime.controller_boot_required: true`、`provisioning.auto_initialize_and_pause: true`。
首次自动部署在确认本次开机未启动过监管服务后请求一次启动；容器重启只观察已运行程序，
**不重启电机、不重复初始化**。自有控制进程故障/退出、被人工停止，或记录表明本次开机已尝试过时，
不自动再次拉起；需要现场排障。源码升级可安装到磁盘供下次开机使用，不重启当前控制器。
关闭auto_initialize_and_pause会禁用该服务未来自动开机启动，保留当前运行进程；不把配置切换当成急停。

监管服务等待厂商H12服务/ROS master，检查真实控制节点和原始关节发布者，忽略joy、bridge及自身订阅者。
启动前检查 `/opt/drake/lib/libdrake.so`，显式传入库路径。固定版本63/20关节及厂商服务来源通过后，
只请求一次初始化，等待其后新鲜BaseArm(mode=3)反馈，再请求enable=false并确认新false。
超时不重发、不假报complete。若已有外部控制器，仅在其已初始化且已暂停、型号/测量匹配时观察接管，
不抢占另一控制者。`boot_pause_confirmed`是开机历史结果，当前使能仍以独立新鲜反馈为准。
开机状态超过3秒未更新会阻止运动。新运动动作在参数/限位通过后自动恢复，不恢复旧目标；
相机、音频或基础遥测的start/info不会触发enable=true。

默认开启的 `host_runtime.remote_ready_on_first_boot: true` 仅在上述开机初始化并确认暂停完成后，
等待底盘 WebSocket 反馈与已核验的回中 G12 摇杆就绪（180 秒窗口内），通过持久化的一次性主机/控制器开机许可
执行**单次** H12 遥控交还（启用 BaseArm 并接通底盘速度桥，不发送运动目标）。容器重启、软件停止或人工接管后
均不重放；如需开机后保持暂停由人工手动使能，可将该项设为 `false`。

### 数据桥接、相机和人工排障

上下位机kuavo_msgs可能同名但MD5不同；自动部署会从实际控制器导出生成的Python msg/srv，
仅供bridge/rosapi进程优先加载，不覆盖厂商工作区。消息映射变化时重载bridge，不重启控制器。
本地固定助手每5秒检查基础bridge/电池服务；头部RGB/深度卡缺帧时分别请求固定的head/depth操作，
不接受任意unit或命令。wrapper将旧版rosbridge绑定到loopback，设置TCP_NODELAY/2MB缓冲；不改系统ROS包。
底盘遥测子进程（`battery_relay.py`）仅在自身进程内将厂商局域网主机名（默认 `m485-73`，可通过环境变量 `KUAVO_BATTERY_CHASSIS_HOSTNAME` 覆盖）解析到底盘 IP，不修改宿主机 DNS。

默认自动输出joints/imu/loco_state/battery/laser_scan及四路图像；运行中的相机卡缺帧约每5秒重试，
未运行的头部卡不启动相机。speaker.start同时唤醒底盘服务检查。首次安装尚未完成时卡可能返回starting/error，
通过分主机状态排除凭据/厂商运行时问题后可重新start；安装不是运动动作，不伪造ACP完成。
如显式禁用host_runtime或provisioning，就由外部自行管理，不再承诺自动准备。

`host/install.py`、`host/install_controller.py`、`host/install_speaker.py` 仍是容器实际调用的安装器，
可在排障时手工执行，但不再是正常部署前置步骤。升级会保留现场配置及禁用开关。
完整断电后的时序仍需在另一台同款出厂机器复验；单台既有环境的成功不能代替该验收。

### 构建依赖

FastDDS/std_msgs/sensor_msgs以及新增openssh-client/sshpass仅在基础镜像缺失时安装；后两者用于自动跨机部署，
无需SSH服务端或容器特权。密码通过环境/标准输入传递，不放进SSH argv。PyYAML/websocket-client保持requirements声明，
复用已有PyYAML及 `/ros_ws/install/audio_msgs`；没有消息生成工具链或新增厂商SDK。
新增SSH客户端和源码有镜像体积成本，不能称零增长。基础镜像若使用只能内网解析的腾讯apt源，
构建可显式传 `--build-arg UBUNTU_APT_MIRROR=https://ports.ubuntu.com/ubuntu-ports`；默认不改已有软件源。
2026-11-18已在真机用本Dockerfile构建候选，基于既有release由736907954增至743100785字节
（+6192831字节，约6.19MB，含新增SSH客户端和源码）。此为相对既有驱动release的增量，
不是生产ros-base全新构建的总增量；完整基线对比仍需发布构建核实。

### 外设卡与现场型号

| 卡片 | 数据与启动行为 |
| --- | --- |
| `battery` | `/battery` 主电池的 SOC(%)、电流(A)、温度(°C)；保留另两路厂商来源及不同 status，不把主电池0V当成有效电压 |
| `laser_scan` | 首路 `sensor/pointcloud` 原生二进制点云，次路原始 `/scan` JSON，并声明 `motus.scan/1`（含底盘 `base_link -> laser` 平面外参 `/motus/kuavo5w/laser_mount`） |
| `camera_left` | 左路 `/camera_1/color/image_raw/compressed`，原生 ROS2 `CompressedImage` / `image/jpeg` |
| `camera_right` | 右路 `/camera_2/color/image_raw/compressed`，同上；保留源时间戳，空 frame_id 保持为空 |
| `camera_head` | 头部 Orbbec Gemini335L，640×480 RGB JPEG；宿主机已有 Orbbec ROS1 驱动和 OpenCV/numpy 时安装转发 |
| `camera_depth` | 头部640×480 uint16毫米深度，经Orbbec SDK软件D2C对齐头部RGB；`image/depth-zlib` 无损压缩，0无效；仅在运行时验证像素几何一致后发布 |
| `imu` | 优先独立 `/imu`，全身 raw 为备用；不再要求全身控制器存在才能读取 IMU |

电池转发器校验现场三种已核实 topic/type/MD5 组合，动态加载发布者提供的有界定义，输出标准 String。
四路图像分别使用独立 WebSocket 接收器和发布线程，目标上限10Hz；只保留最新帧，DDS BEST_EFFORT/depth1。
底盘 JPEG 不重新编码；头部通过宿主机已有 OpenCV/numpy 编码，未增加驱动镜像依赖。
现场旧版 ROS1 缺少 compressed_image_transport 插件，`host/head_jpeg.py` 保留原始 header、处理行填充，
以 latest-only 方式将头部原始 RGB 转 JPEG。按现场授权，头部共用RGBD进程开启深度及深度激光，RGB/深度均为640×480@15Hz源流。
`host/head_depth.py` 保留原始header，将已由厂商驱动换算为毫米的16UC1图像转换为小端无损zlib；不使用PNG/RVL compressedDepth格式，不增加镜像依赖。
RGB和深度卡共享物理相机进程，启动任一头部卡可能同时打开两路源流；只有处于运行状态的卡输出DDS数据。

头部中继按源时间戳配对后唤醒编码线程，以最多10Hz输出最新帧；头部两路不再叠加rosbridge的100ms限速。
`info.feedback.source_age_at_receive_ms`显示源时间戳到驱动接收的观察帧龄，
`publish_delay_ms`只表示接收后到DDS发布的耗时；前者依赖SDK时间戳，不代表已验证的采集时钟映射。
两者均不包含Core转发、网络和浏览器显示延迟。厂商原始深度的滞后不会被重写时间戳掩盖。
WebSocket 使用 CPython 严格 UTF-8 解码和 JSON 校验，避免纯 Python 逐字节校验造成积压，不放宽非法编码检查。
安装器自动检测 `/home/<user>/kuavo_data_pilot` 或指定 `--head-workspace`，仅在找到已构建 Orbbec 驱动时安装固定头部服务。
底盘源时间戳为0，无法据此测得端到端延迟；卡片 info 中 publish_delay_ms 仅是驱动接收至 DDS 发布耗时。
传感卡 stop 停止该卡输出，相机 stop 不关闭其他卡或进程共享的物理图像流。
现场 USB 音频说明要求 EB03_LJ 声卡，上位机未枚举到该卡；Pulse source 仅为播放 monitor，不是麦克风。
因此暂不注册 `mic`。扬声器已在独立底盘电脑的ALC897模拟输出完成现场听音确认，见下文 `speaker`。
已发现 Livox MID360 配置和 SDK，但专用网口无物理 carrier，未见第二雷达有效发布者；当前点云只来自底盘二维雷达。

`KUA5W0710701302138` 是操作人员提供的机身标识，可在现场配置 `robot_serial` 中记录；
没有证据可把它等同于控制器 `robot_version`。当前资源URDF来自现场版本63控制器的biped_s63，
20关节名称及文件几何已对齐；未独立测量实物尺寸或校准。
`joints.info.skeleton_model` 明示 `reference_only` / `hardware_geometry_verified`；缺少全身 `/humanoid_description`
或实测关节流时不伪造姿态。现场 `/robot_description` 是底盘模型，不能替代全身 URDF。
必须取得匹配的全身模型、关节顺序及现场核验限位后才能验证关节控制。

### `vision_capture` 拍照与录像

将 `vision_capture` 拖到画布，开启智能控制。卡片直接读取已有 RGB 流，无需连线。
默认配置会启动头部 `camera_head`、底盘左侧 `camera_left` 和右侧 `camera_right`。
旧配置只要启用了其中一路，就会显示此卡。可在 `plugins` 下设置 `vision_capture: {enabled: false}` 关闭。
`enabled` 只接受 YAML 布尔值 `true/false`，不接受带引号的字符串或数字。
卡片不会自行打开相机、移动头部、采集麦克风或在启动时写入影像。

| ACTION | 操作与验收 |
|---|---|
| `capture_photo` | 选择 `camera`，默认优先头部。`image_name` 留空自动命名，或填 `desk_01` 等不带后缀的名字。最多等 5 秒，收到请求后的新帧才保存，成功返回 `captured`、实际宽高和文件路径。同名照片不覆盖。 |
| `record_video` | 选择机位和整数秒数 `duration_s`，默认 5 秒，范围 1–300 秒（最长 5 分钟）。`queued` 表示已受理。收到对应的 `completed` 后，核对 `info.last_recording.action_id`，从 `result` 获取 MP4 路径，也可查看 `list`。 |
| `info` | 在 `cameras` 中确认目标机位 `running` 和 `valid` 都为 `true`。若已停用自动启动，先启动对应的 RGB 相机卡。查看 `active_recording`、`last_capture` 和 `last_recording`，完成后的文件路径在 `last_recording.result`。停止超时的原因在 `stop_error`，不影响本次状态查询成功返回。 |
| `cancel` | 取消本次录像并清理未完成文件。正常取消不改变卡片启用状态；收尾超时则返回 `RECORD_STOP_TIMEOUT` 并停用卡片，需 `start` 确认收尾后恢复。 |
| `list` / `delete` | 按时间倒序列出照片和录像。删除时将 `filename` 原样填入 `name`，例如 `desk_01.jpg`。停止拍摄后仍可管理已保存的文件。 |
| `stop` / `start` | 停止或重新启用本卡。停止时取消未完成的拍摄，其他卡仍可继续使用相机。 |

`record_video` 声明 `x-completion.background: true`。主代理可以继续调用其他卡、结束本轮对话，
也可以在录像时拍照、查询进度或管理已保存文件。录像及其完成回调收尾期间，
再次录像会返回 `RECORD_IN_PROGRESS`。此时请等待上一次回调结束后重试。
完成结果已出现在 `last_recording`、但回调仍在收尾时，`active_recording` 保留本次录像，
并以 `phase: notifying` 标明通知收尾，直到录制槽释放后才清空；看到空值后可再次开录。
显式调用 `sync` 仍会等待。录像受理结果的 `expected_duration_s` 等于请求秒数，
ACP 登记的超时预算另加 45 秒，覆盖首帧等待、编码封装和完成回调。

普通语音打断、`on_interrupt_speak` 和 `on_interrupt_all` 都不会自动停止录像。
需要取消时，明确调用 `cancel`，或用 `stop` 停用本卡。
本卡将 `cancel` 绑定到自定义钩子 `on_interrupt_vision_capture`，使取消可绕过等待，
并与关节录制的 `on_interrupt_recording` 分开。后台录像的终态由驱动通过 ACP 回报。
`arm`、`arm_gesture`、`leg`、`head`、`head_gesture`、`base_drive` 和 `controlled_spatial` 声明各自的运动资源，
与 `vision_capture` 分离，取消录像时保留这些运动卡在 Agent Core 中的在途动作。
验收时可让主代理开始长录像，期间查询 `info`，再明确要求取消录像。
核对同一 `action_id` 收到 `cancelled`，`info.active_recording` 清空，`list` 没有新增半成品。

`stop` 返回 `idle` 表示拍摄输出已停止，正在进行的同步拍照也已完成收尾。
若录像输出已结束、仅剩 ACP 通知，`stop/cancel` 返回 `idle` 并附带
`completion_pending: true`；`last_recording.status` 已为 `completed` 的视频保留，结果不会被改写为录制失败。
此时 `active_recording.phase` 为 `notifying`，通知收尾前仍不接受新录像。
只有编码或文件清理超出等待窗口时，才返回 `error` 与 `RECORD_STOP_TIMEOUT`，并保持卡片停止。
该保护同样适用于显式 `cancel`，避免未完成的收尾与新的拍摄重叠。
后续 `start` 会重新确认输出收尾，成功后恢复 `ready`；也可重试 `stop`。
停用期间，`info` 仍返回 `ok: true`、`state: idle` 及已有诊断数据，
停止错误单列为 `stop_error: {code, message}`。恢复成功后该字段清除。

机器人上的文件默认保存在 `/opt/phanthy-motus/data/vision_capture/kuavo5w/` 下的
`photos/` 和 `videos/`。拍摄结果的 `file_path` 是机器人路径，`channel_reply_path`
是 Agent Core 可读取的路径，例如 `/work/resource/vision_capture/kuavo5w/photos/desk_01.jpg`。
在同一台 Agent Core 上使用 `channel_reply` 发送媒体时选后者。
编码期间的临时 MP4 使用 `0600` 权限，编码完成后在发布前设为 `0644`，供其他用户身份的渠道进程读取。
保留 `kuavo5w` 子目录是为了继续读取此前部署已经保存的照片和录像，避免升级后旧文件从列表中消失。
库瓦索适配器使用共用模块原有的 `build_channel_path(path, output_dir)`，
以 `vision_capture/` 为挂载根映射文件，相对路径中保留 `kuavo5w/`。
路径随 `PHANTHY_CHANNEL_OUTPUT_DIR` 设置更新，不为此机型新增共享路径参数。
共享录制槽提供只读 `active_action_id`，供状态查询与开录使用同一占用判定；
编码、取消、回调和槽释放的时机保持原有行为。

拍照、列表和删除的状态变化会写入 MCP 日志，重复查询仍按 5 秒窗口汇总。
异步录像完成通过 ACP 回调返回，同时单独记录包含 `action_id`、`status` 和 `state` 的终态日志。

`dc6d178` 和 `c0ea613` 的真机记录涵盖三路拍照、20–30 秒录像及文件列表。
5 分钟录像、后台执行、取消钩子和渠道挂载映射的验证使用模拟相机，仍需在目标部署验收。

录像使用 FFmpeg 编码无声 H.264 MP4，按 10 帧/秒采样。单次只允许一路录像，开录前需至少
64 MiB 的保留空间加本次视频预算。短视频预算至少 24 MiB，随时长增加，5 分钟预算最高 128 MiB，开录最多需要 192 MiB 可用空间。拍照前需至少 66 MiB。存档不会自动轮换，请定期用 `list` 和 `delete` 管理。断流超过 0.5 秒、分辨率变化或编码跟不上时，录像失败并清理临时文件。0.5 秒按 10 帧/秒下五个采样周期选取，用于容忍短时抖动并拒绝冻结画面，属于工程阈值，尚未测量相机延迟分布。
检查失败时先看 `info` 中的 `cameras`、`encoder_available` 和 `last_recording.result`。

在仓库根目录运行 `python3 -m unittest discover -s lejurobot/kuavo5-w/tests -p 'test_vision*.py' -v`
可离线验证卡片。安装带 libx264 的 FFmpeg 后还会执行实际编码、解码和断流测试。

离线长录像验证使用模拟的 1280×1024 RGB 画面，以 10 帧/秒连续采样 300 秒。
本次 MP4 经 `+faststart` 封装后为 112,655,659 字节，完整解码得到 3000 帧，
低于 134,217,728 字节的单片上限。此结果不代表机器人已完成 5 分钟真机验收。

### 手动安装与排查

`/opt/ros/noetic` 的存在不代表已安装 rosbridge。未使用上面的安装器时，可手动准备包并排查：

```sh
sudo apt-get update
sudo apt-get install ros-noetic-rosbridge-server
source /opt/ros/noetic/setup.bash
# 接着 source 机器人实际使用的 Kuavo catkin 工作空间 devel/setup.bash。
# 使用真实工作空间路径，确保 kuavo_msgs、ocs2_msgs 等厂商包可被 ROS 找到。
roslaunch rosbridge_server rosbridge_websocket.launch address:=127.0.0.1 port:=9090
```

上述地址适用于驱动与机器人 ROS1 在同一主机。远程连接时，将 `address` 设置为机器人可达的网卡地址，
并将宿主机操作配置的 `rosbridge_url` 设置为对应 WebSocket URL；需要覆盖配置时，在 Compose 执行环境或
其 `.env` 中显式设置 `KUAVO_ROSBRIDGE_URL`。未设置或为空时使用配置值，不强制 localhost。
直接运行源码可用非空的 `ROSBRIDGE_URL` 覆盖配置；两者都未配置时才默认 `ws://127.0.0.1:9090`。
该接口能够发布运动命令，应仅在受控机器人网络上开放。
ROS master、多机 ROS 的 `ROS_MASTER_URI` / `ROS_IP` 应在启动 rosbridge 的 ROS1 环境中正确配置。

启动前可检查：

```sh
rostopic type /mobile_manipulator/lb_mpc_control_mode  # std_msgs/Int8
rostopic type /enable_control_state                  # std_msgs/Bool
rosservice type /mobile_manipulator_mpc_control      # kuavo_msgs/changeTorsoCtrlMode
rosservice type /rosapi/get_param                    # rosapi/GetParam
rosservice type /rosapi/publishers                   # rosapi/Publishers，只读使能来源检查
rosparam get /robot_type                             # 1 = wheel-arm
rosparam get /use_shm_communication                   # 决定传感器话题；缺省 false
rostopic type /sensors_data_raw                      # kuavo_msgs/sensorsData；SHM 模式加 _shm
rostopic type /odom                                  # nav_msgs/Odometry
rosmsg show kuavo_msgs/robotHeadMotionData
rosmsg show kuavo_msgs/twoArmHandPoseCmd
```

下位机已显式安装的开机服务负责初始化后暂停；驱动容器本身不创建硬件控制进程。
普通执行动作会按需恢复控制并确认兼容MPC模式，已移除对外的 `switch_mode` 卡。
`motion_enabled` 默认 `true`，未配置该字段时也默认开启；双臂/下肢关节动作还必须配置现场核验的限位，见下节。
该开关仅允许处理运动请求，后台检查、读取传感器、卡片start/info不会触发恢复或发运动目标；原有运行时检查仍生效。
如需只读运行，可在实际加载的配置文件中设置 `motion_enabled: false` 并重启驱动；此时拒绝运动、
恢复控制及模式切换，仍允许状态/传感器/模型读取、软件暂停和 `stop_move`。该字段必须是 YAML 布尔值。
`base_drive.info.feedback.motion_enabled` 与执行卡 `info.motion_enabled` 可确认当前配置。
机器人必须处于允许运动的状态，且收到本次 WebSocket 连接内的控制状态和新鲜模式反馈后才接受运动指令。
启动和重连后，独立线程经 rosapi 探测机型、robot_version、自由度、SHM 参数及 `/humanoid_description`。
必须确认 wheel-arm=1、下肢4、双臂14、头2后才能运动；探测失败时可通过 `base_drive.info.feedback.robot_discovery` 查原因。
参数缺失不回退到 SDK 的双足默认配置。后台探测在每轮结束约1s后重新读取完整身份参数和 URDF；
成功读取的身份有效期为3s，从该轮读取开始计时，慢查询不会在完成时伪造新租约。
查询失败、身份过期或模型/限位绑定变化会拒绝/终止相关动作，不依赖 WebSocket 重连；
相同来源和连接代次不重复订阅原始传感器。状态在 `robot_discovery.identity_verification` 查看。
轮询不是参数变更通知或原子快照，仍存在检测窗口；必须在机器人停止且无在途动作时修改控制器参数，
不支持边运动边更换模型或标定。现场还需确认 rosapi 查询时延满足3s有效期。

## 卡片与官方接口

| 卡片 | 动作 | 官方 ROS1 接口 |
| --- | --- | --- |
| `base_drive` | `move`、`move_relative`、`stop_move` | `/cmd_vel`；相对位姿动作使用新鲜 `/odom` 闭环 |
| `base_servo` | `pause`、`resume`、`config`（`speed_preset` / `dry_run`）；生命周期 `start/stop/info` | ActuCore navi 的 `control/velocity` → `/cmd_vel` |
| `head_servo` | `pause`、`resume`；生命周期 `start/stop/info` | ActuCore navi 的 `control/head_velocity` → `/cmd_head_vel`（默认开启供 `navi` 头部跟随，未连线 `start` 前不订阅也不发控） |
| `arm` | `set`、`zero`、`stop_move` | `/kuavo_arm_traj` |
| `arm_gesture` | `salute`、`welcome`、`raise`、`shake_hands`、`high_five`、`arms_out`、`reset`、`start/stop/info` | 复用 `/kuavo_arm_traj` 和双臂实测关节反馈 |
| `leg` | `set`、`zero`、`move_joints`、`stop_move` | `/lb_leg_traj` |
| `head` | `move_pos`、`zero`、`stop_move` | `/robot_head_motion_data`；停止残余速度用`/cmd_head_vel` |
| `head_gesture` | `nod`、`shake`、`scan`、`reset`、`cancel`、`stop_move`、`start/stop/info` | 复用 `head` 的绝对角度话题及实测关节反馈 |
| `vision_capture` | `capture_photo`、`record_video`、`cancel`、`list`、`delete`、`info`、`start`、`stop` | 读取 `camera_head`、`camera_left`、`camera_right` 已接收的 JPEG |
| `controlled_spatial` | 建图、保存、打点、载图、按坐标/语义点导航、`stop_nav` | 原生 Leju 导航服务 + JaTen 地图 API |
| `speaker` | `start`、`stop`、`info`、`set_volume`、`get_volume` | ROS2 `AudioChunk` → 独立rosbridge → 自有底盘PCM播放服务 |
| `joints` | 系统 `start`、`stop`、`info` | 两路：`sensor/skeleton` 骨架姿态 + `data/json` 原始 joint_state |
| `imu` | 系统 `start`、`stop`、`info` | 同一原始消息的 IMU；`data/json` |
| `loco_state` | 系统 `start`、`stop`、`info` | 两路：map/odom 位置、角度、速度 JSON + 独立 `state/odom` / `motus.odom/1` |
| `model` | resource 读取 | 本地 `resource/kuavo5w_model.urdf` 参考骨架；离线可读 |

`base_servo` 是轮式底盘连续伺服卡。在画布将 ActuCore navi 的 `control/velocity` 输出连接到它；Agent Core 在 start 传入 `input_topic`，并从返回值读取 `control_interface` 描述符。相机/深度连接对应传感器，里程计连接 `loco_state` 的 odom 流。

视觉导航接线：`camera_head → vop → navi`（检测结果）、`camera_depth → navi`（米制深度）、`loco_state` 的 `state/odom → navi`、`laser_scan → navi`（2D 雷达避障，声明 `motus.scan/1`），输出分别连到 `navi → base_servo`（底盘）和 `navi → head_servo`（头部跟随）。需要预览叠加时，也可将 `camera_head` 的图像直接连入 navi。**不要把底盘 camera_left/right 的检测框与头部 camera_depth 混用**；它们来自不同镜头，像素位置不对应。底盘RGB如需视觉深度，应从同一路RGB生成 visual_depth。`camera_head` 与 `camera_depth` 不再重复暴露独立的 `state/extrinsic` 输出端口（旧画布若连接该端口需删除）；动态外参（`motus.camera_mount/1`，`origin: ground_projected`）统一随 `camera_info` 携带。

四路相机在 `info/start` 返回 `motus.camera/1` 声明；分辨率取实际JPEG或深度图，内参K/D来自各自ROS CameraInfo，不复制其他型号的FOV。缺少标定时保持 unknown。头部深度只有在 `depth_registration=true`、RGB/深度都使用color optical frame、分辨率和K一致时，才与RGB共享镜头ID并输出有效帧；等待校验时为 loading。VOP沿输入传递镜头ID和分辨率，navi按声明的 `image/depth-zlib` 绑定深度，而非依赖话题名后缀。更新后须重新启动上游和navi，以刷新启动时冻结的声明。

对照[PR519](https://github.com/4paradigm/phanthymotus-driver/pull/519)的空间观测差异和真机只读核对结果见
[SPATIAL_INPUT_AUDIT.md](SPATIAL_INPUT_AUDIT.md)。已补实时URDF＋实测关节角的动态机身到头部相机外参（厂家模型估计，未做安装标定）；
相机IMU的计算端口存在也不代表原始gyro/accel一定在输出。融合/建图前应检查实时数据，不能只看服务active或参数enabled。

`base_servo.info.control_interface.footprint` 优先读取真机 `/humanoid_description` 中 `base_link` 的直立圆柱碰撞体，标注 `source: vendor-spec`、`scope: chassis`，附运行时URDF哈希；当前v63模型半径0.37m，因此前/后/半宽均为0.37m，不另加规划器padding。此为厂家底盘模型，非全身实测包络，机器人高度仍为null。模型缺失/不支持时退回厂商costmap多边形加padding并标记estimate；若costmap包络更大则保留更大的估计值。当前现场costmap为±0.34m加0.01m padding。伸臂、头部姿态和实际避障效果须另行验证。


速度协议与 R1 一致：ROS2 `std_msgs/String` JSON，`motus.control/1`、`mode=twist`、`dof=6`，机身系 `[vx,vy,vz,wx,wy,wz]`，单位 m/s、rad/s，vz/wx/wy 必须为零。复用主节点 domain 42 的隔离 DDS，工作线程经 rosbridge 转发 ROS1 `/cmd_vel`。期望10Hz、最大20Hz；校验序号、TTL和观测时间，300ms断流发零速、拒绝1000ms以上旧观测（适配头部 Orbbec Gemini 335L 软件 D2C ~500ms 硬件对齐滞后，实测全链路 670–788ms）；支持通过 `config` 动作设置 `speed_preset`（`low`/`medium`/`high`）与 `dry_run`；慢速使能完成后再次检查首帧是否过期，不执行积压旧目标。ROS2回调仅保留最新消息，不等待SSH或控制服务。

`pause`及全局中断锁存暂停，需`resume`才接收后续帧；普通`base_drive.move/move_relative`优先暂停伺服。与厂商导航/建图共用内部base通道互斥。速度流不创建ACP pending，视觉导航到达由ActuCore navi负责ACP。容器启动不会自动订阅速度流。`info`返回输入话题、描述符、底盘准备状态、最近校验结果和执行次数。厂商控制器的速度超时机制保留。

`base_servo.start` 成功接受输入订阅统一返回执行器生命周期 `state: ready`；
`stream_state` 与 `startup` 单独报告 paused/loading/running 和底盘准备结果。
ready 仅表示卡片生命周期已接受，不表示底盘已完成准备或已使能；未完成准备时不执行速度输入。
当 `base_servo` 处于 `running` 且底盘空闲无原生导航任务时，后台会自动预热上位机速度桥并将底盘 mux 切至 `nav_mpc_move_base`（`prewarm_upper_route`），以便首帧速度直通并保持 H12 遥控就绪。
`info` 保留实际流状态，重复 start 同样返回 ready，且不重新接管其他底盘动作。

速度依据为2026-11-19真机只读核对：正在使用的 `humanoid_wheel_interface/config/kuavo_s63/task.info` 中 `wheel_move.max_vel=[0.8,0.8,1.6]`；底盘 `leju_node.launch` 及运行时 `/leju_node/max_linear_vel`、`max_angular_vel` 均为1.0。驱动取交集：平移合速度0.8m/s、旋转1rad/s。这是厂商软件命令包络，不宣称硬件极限；其他固件仍可能进一步限幅。官方《轮臂控制API》给出了单位和停止语义，没有统一的硬件最高速度数字。`controlled_spatial`仍遵守厂商路径规划器自己的速度限制。

新增模块复用既有 `common/control`、std_msgs及rclpy，无新增pip/apt依赖。旧的持久化配置需加入`plugins.base_servo: {enabled: true}`，显式禁用配置仍受尊重。404项离线测试覆盖速度流、断流、旧帧、全局暂停、动作抢占、重连及使能期间暂停的晚响应竞态。新镜像已验证domain 42下的真实DDS收发和断流零速，ROS1端使用内存替身，不连接电机；尚未以新档位执行真机运动或验证整条视觉导航到达。

sensor/actuator 卡片实现系统生命周期动作；`model` 为读取型 resource。
`model.start/stop/info`仅返回独立生命周期状态，不加入传感器发布循环；
显式`read`或不带action的模型请求返回普通`{"urdf": "..."}`字典，保持前端骨架读取兼容。
业务参数通过 `x-action-params` 分组并声明动作各自的 required；`dispatch()` 返回普通 dict，HTTP 层只包装一次 MCP content。
`config.yaml` 的 `plugins.<card>.enabled` 决定卡片是否暴露。

初始化流程等待实际BaseArm反馈（mode=3），再进入软件暂停；新的运动动作自动恢复控制。
不提供单独的模式切换/恢复卡，底盘、手臂等执行卡的 `stop_move` 和中断 hook 仍会全身软件暂停。
底盘执行卡已从 `loco` 更名为 `base_drive`，动作、单位、ACP及`base`资源锁保持一致。
旧部署配置的`plugins.loco`自动迁移为新名称；若同时指定`plugins.base_drive`，以新键为准。
旧画布上的loco卡需替换为base_drive。遥测卡`loco_state`及其已有双流主题不随执行卡改名。

诊断通过任一执行卡的系统 `info.feedback` 读取，例如 `base_drive.info`；旧画布中的switch_mode卡应删除。
`controller_not_ready` 表示控制器前提缺失，不能通过填入默认参数绕过。
`stop_move` 不依赖机型探测，仍会尝试零速、取消在途动作及请求暂停；若控制服务/反馈缺失，
返回 `physical_stop_confirmed: false`，不能假报暂停成功。查询返回的 `state: ready` 仅表示查询成功。

左右/头部 RGB、头部深度、电池、二维雷达点云、扬声器已适配；未发现可用麦克风，暂不提供 `mic`。

### controlled_spatial：建图、打点和导航

动作名称与天轶2.0保持一致，后端使用本机实际安装的 Leju/JaTen 协议，不能调用 Slamtec 接口：

| 动作 | 参数 | 行为 |
| --- | --- | --- |
| `start_mapping` | `map_name` | 按厂商流程启动 Cartographer，随后恢复上位遥控器所需的 AUTO 速度通路；不覆盖已有同名地图 |
| `stop_mapping` | 无 | 保存地图/路网、重启厂商地图服务，载入并确认地图文件身份 |
| `tag_place` | `name`，可选 `description` | 保存当前 map 系 x/y/yaw；建图期间先绑定当前建图会话 |
| `untag_place` / `list_tags` | `name` / 无 | 删除/列出当前地图语义点，列表含相对距离和方向 |
| `list_maps` / `load_map` | 无 / `map_name` | 列出底盘和上位机归档地图 / 如有需要从归档恢复到底盘，再载入并切回自动模式 |
| `delete_map` | `map_name`、`confirm_delete: true` | 永久删除非活动地图在底盘和上位机的文件，以及关联点位。支持仅存于上位机的地图 |
| `navigate_to_pose` | `x`、`y`（米）、`yaw`（弧度），可选 `speed` | 按 map 系目标导航 |
| `navigate_to_tag` | `tag_name`，可选 `speed` | 只精确匹配当前地图中的语义点 |
| `stop_nav` | 无 | 全身暂停，同时取消原生导航并核实新鲜里程计停稳 |

`base_drive.start` 与 `controlled_spatial.start` 共用底盘启动准备：检查硬件急停/碰撞/故障，
调用厂商 CANCEL_CURRENT_TASK(2) 取消旧任务，确认新鲜里程计连续停稳，再在软急停有效时
调用 CANCEL_SOFT_STOP(1)，最后核实原始反馈、界面状态与停稳；首次立即返回 `state: loading` 和英文消息 `Checking chassis status in background, please wait. Control will be ready automatically.`；`info` 可查询 loading/running/error。两张卡共享同一后台检查，同一次连接且未停止时不重复取消任务。停止或重连后重新检查。
这一步不发送移动目标，不恢复旧任务，不使能全身控制；后续显式运动仍按既有流程恢复控制。
启动只要求新鲜的`agvState/state`故障与行驶状态，不依赖地图定位帧；实际导航仍必须收齐`pose2d/agvState/state/localizationStatus`并通过定位校验。每次快照使用新连接，所需帧的接收年龄须≤2s。启动快照超时或断连时最多读取3次，期间保持loading并显示缺失字段；仅重试读取，不重复取消任务或解除请求。持续失败返回`fresh_navigation_state_unavailable: missing=...; reason=...`，方便区分缺帧与连接故障。中断或关闭会阻止后续准备。
两张卡的 `info` 只读，显示地图、定位、急停、在途任务和建图阶段。
`motion_enabled: false`、硬件故障或已存在的在途/未确认动作会阻止准备，不会强行清除。
停止可抢占准备：较早解除请求返回后，再设置软急停(0)、取消任务并核实反馈；
若解除请求因网络/ROS传输失败仍可能在执行，则保留持久化未确认状态、禁止运动，也不假报已停止。
明确返回的拒绝或反馈异常在重新确认软急停后可重试 start。
把新卡片加入画布后使用。已有 `/config/config.yaml` 不会被镜像覆盖，旧部署需在
`plugins` 下增加 `controlled_spatial: {enabled: true}`；新部署的镜像默认已开启。
`spatial_map` 是独立的地图预览卡，读取上位机的 `<data>/maps/kuavo5w` 快照，
默认展示最近归档的地图版本。`list_maps` 列出可预览地图，`select_map` 切换预览。
导航卡的列表还显示尚未归档的底盘地图。仅在上位机存有归档的地图标记为 `archive_only`，可直接用 `load_map` 载入。
要删除底盘正在使用的地图，请先用 `load_map` 切换到另一张地图。
画面显示占据栅格、点位标记及其方向，`info` 返回点位名称和坐标。
点位按栅格和路网指纹匹配，活动导航地图仍由 `controlled_spatial.load_map` 切换。

连接参数共用 `provisioning.chassis`，不需要每张卡重复填写 SSH 信息。
SSH RPC 辅助源码随镜像构建，每次在底盘执行固定操作，使用当地已安装的 ROS 消息类；
不需要手工安装新服务，不额外开端口或复制一个可能不兼容的消息工作区。

导航的提交、查询和取消均核验为同一服务提供者。ACP 使用厂商返回的 task_id 跟踪，
到达还需核对地图、位姿和零速反馈；不是“服务返回 success 就完成”。
速度上限默认0.15m/s、可设范围0.05–0.5m/s，实际速度由厂商规划器和避障决定。避障距离为0.5m。
`base_drive` 和新卡共用内部 base 动作锁及 Agent Core 的 base 资源声明，中断走 `stop_nav`。地图流程每次ChangeMode均等待实际模式反馈再发下一条命令，不把接口应答当作模式已切换；载图若收到厂商8211模式前置条件拒绝，保留错误ACP但不遗留“远端仍在执行”的锁，允许重试。超时/断连仍保留未确认状态。
停止会先请求全身禁用，不因旧导航提交阻塞这一步，再按顺序原生取消并核实停稳。

**载图不等于定位成功**。载图/保存不会伪造 positionInitialized、解除底盘软件急停、硬件急停、
碰撞或故障。定位未就绪或软件急停仍有效时，导航明确拒绝；软件急停可由卡片 start 按上述顺序准备，定位仍需按厂商操作恢复。
`load_map` 确认地图身份后会短暂等待厂商定位反馈，返回 `localization.state`。
`initialized` 表示厂商已报告在所选地图上完成初始化，并附带可用的原始匹配分数。
`unconfirmed` 表示载图成功，但还没有确认定位。打点记录的是导航目标，不能作为机器人当前位置的默认值。
新建地图会记录建图开始时的静止位姿，并与保存后的地图指纹绑定。
载图后，若全身已暂停且底盘软急停有效，驱动用实时激光在该起点附近匹配地图。
匹配明确时才向 Cartographer 发初始位姿，并用激光与回读位姿复核。
如果起点匹配不明确，载图结果会提示定位未确认。回到起点附近、停稳后重新调用 `load_map`。
旧地图没有建图起点记录时，继续使用厂商原有的定位流程。
`base_drive`和`controlled_spatial`可以同时start；start共用准备结果，不因卡片都开启就占用运动锁。只有正在执行的动作互斥。建图前停止自动位姿/速度动作并暂停`base_servo`输入，松开遥控器；停稳检查使用连续新鲜原始`/odom`，不以网页残留的非零velocity误判。`start_mapping`在厂商MANUAL模式启动建图后切回AUTO，并同时确认建图仍有效和AUTO模式反馈；全身板G12遥控器经MPC使用底盘的自动速度源，若一直停留在MANUAL，输入会被底盘仲裁屏蔽。AUTO在这里表示速度输入通路，不代表自动探索，驱动不发送探索目标。全身软件暂停或底盘软急停仍会阻止遥控运动；切换底盘模式不会解除这两层暂停。驱动不关闭厂商遥控节点，但自动命令与遥控命令会共享厂商底盘控制链路，不能保证同时操作的结果；不要在自动动作期间拨动摇杆。`stop_move`是全身软件暂停，也会影响经过全身控制器的遥控输入，并非只取消MCP请求。
建图、保存、载图和导航都返回 action_id 并通过 ACP 报终态。保存地图含厂商最终轨迹优化，可能耗时数分钟；保存响应最多等待25分钟，保存及随后的自动载图最多共30分钟。单独载图和启动建图最多150秒。HTTP调用立即返回executing，不等待优化结束；`info`在此期间显示saving及英文等待说明。保存期间缺少地图TF/定位帧不代表优化已失败，不要重启建图或重复提交保存。

地图数据统一使用上位机持久目录 `/opt/phanthy-motus/data`（Compose 同路径挂载）：

- 语义点、地图身份、未确认操作和最近一次地图流程耗时：`/opt/phanthy-motus/data/kuavo5w/controlled_spatial.db`。
- 地图文件备份：`/opt/phanthy-motus/data/maps/kuavo5w/<地图名>/versions/<快照指纹>/`，包含 `.pgm`、`.yaml`、`.pbstream`、`.path` 和 `manifest.json`；`<地图名>/current.json` 指向最后完整核验的快照。
- 厂商运行原件仍在底盘 `/home/jt/jmap_config/jmaps/`。上位机副本用于持久保存。显式调用 `delete_map` 会删除两处文件。

升级首次启动会用 SQLite backup 将旧 `/config/controlled_spatial.db` 迁入新目录，保留旧文件；目标已存在时绝不覆盖，显式 `controlled_spatial.db_path` 也不会被改写。容器删除/重建保留宿主机数据。手工运行需设置 `KUAVO_DATA_DIR=/opt/phanthy-motus/data` 并挂载该目录；未设置时保持旧数据库路径，地图备份关闭。
后台备份在启动和地图操作完成后触发，空闲时每分钟重试；建图/地图转换期间让路。逐块传输并核对大小、SHA256和传输前后文件状态，完整成功后才原子更新快照指针；失败不覆盖旧快照，也不阻断导航或ACP。`info.storage` 显示实际路径和备份状态。新增代码与数据卷不增加运行依赖，地图数据不进入镜像。

语义点绑定地图名、**PGM+YAML 的 SHA256**和路网 MD5；同名地图内容/坐标配置变动后，旧点不会继续导航。
保存建图成功后才把会话内的点绑定到最终地图身份。
丢失提交/地图操作确认时不自动重试，也不因容器重启忘掉在途状态；`info` 可查看 pending。
已知任务可再次 `stop_nav` 请求取消；提交去向、解除请求或地图变更仍不明时保持阻断，
需要现场核对厂商状态后恢复，不提供“忽略错误继续运动”的复位入口。若`stop_mapping`已在SaveCartoMap阶段超时，可再次调用`stop_mapping`接续收尾：只读等待原保存生成完整文件（含在同步保存完成后写入的有效`.path`，且所有文件连续2秒不变），不会再次提交SaveCartoMap；随后载图并绑定原会话的语义点。保存未确认前`load_map`仍会拒绝，不能清除记录强行载图。地图转换与原生导航的阻断原因分别提示；被阻断的leg等运动请求不会发出目标或主动暂停机器人。`stop_nav`仍请求全身暂停，但不会把未确认的地图操作当作已完成。
运行期间不要用另一客户端切换地图/改变坐标原点：周期核对不是原子的跨系统锁。

离线测试覆盖任务ID、取消顺序、重启保留、地图指纹、语义点、地图转换和两卡互斥。
已在真机只读确认服务同源、地图列表/PGM/YAML指纹及新鲜状态；
已有现场建图、保存、载图和小范围导航/取消记录；这些不代表全场景运动验收，不能以单元测试替代现场验证。

#### 厂商保存与载图耗时

`SaveCartoMap` 是同步的地图收尾调用，包含 Cartographer 最终优化及地图输出，并非只写一张 PGM 图片。现场 2026-11-20 的一次保存从约 00:31:59 持续到 00:51:08；期间仍有优化进度和剩余工作项，约19分钟主要发生在厂商内部。该实例不能作为正常固定耗时；轨迹、约束积压和计算资源都会影响保存，驱动不通过中断优化或改厂商SLAM参数来假装加速。保存之后仍按厂商流程重启地图服务、载入栅格/路网并确认模式。

驱动减少了可避免的开销：模式已由新鲜反馈确认时不重复切换；载图等待使用轻量地图名查询，完成时再核对完整地图指纹；同一张内容未变、此前已确认载入且仍定位初始化的地图，重复 `load_map` 不再重载 Cartographer/路网，保留当前定位。内容变化、定位未初始化或无法证明状态时仍走完整载图流程。模式切换始终等待实际反馈，不能仅凭命令应答跳过前置条件。
`info.map_transition.stage`、`map_stage_elapsed_s` 和 `last_map_operation`，以及地图ACP中的 `timing`，给出当前阶段/累计耗时和各命令阶段耗时（含模式确认），用于区分厂商优化、重启、加载与通信等待。它们是实测耗时，不是预计完成百分比。

厂商编号音效不是任意PCM接口；本驱动使用已实际听到声音的底盘标准音频输出。

### 外置麦克风

提供多实例传感器卡 `ext_mic`，输出标准 `AudioChunk` / `audio/pcm-16k`：
16 kHz、单声道、S16_LE，32 ms 一块，可连接 ASR/VAD。
目前没有确认可用的内置麦克风，因此不暴露 `mic` 卡；旧配置中的 mic 不会重新开启该卡。

1. 将标准 USB Audio Class 麦克风插到上位机、控制下位机或独立底盘之一。
2. 设备后台每15秒只读探测一次；插入后稍等并刷新驱动卡片列表，在全局变量控制中选择麦克风。
3. 开启传感器卡即开始采集，关闭即停止；没有业务执行动作或“执行”表单。每个 ext_mic 实例独立选设备。
   无设备时显示“No USB microphone detected”，不会将主板录音接口或扬声器回放作为可用麦克风。
   start仍会重新探测，以确认设备未被拔出。

设备选择只显示 USB ALSA 采集端点，隐藏 PulseAudio 重复别名、Jetson APE 路由端点和未验证的模拟接口。
已保存的模拟输入选择也会拒绝启动。配置仅为 `device_index`，不需要每张卡填写 SSH 账号密码。
复用三台机器共享 SSH 设置；私有覆盖优先于内置默认值。固定 helper 随镜像打包，开启时经加密 SSH 执行，
无需手工安装常驻录音服务、开放新端口或挂载容器 /dev/snd；不新增音频 pip/apt 依赖。
远端需要已有 arecord，USB 专用声卡/特殊驱动需另行验证。

不自动录音、不保存录音、不向第三方发送。info提供真实字节数、RMS、peak和错误；
它们证明采集数据通路，不等于验证了人声。无设备/断连时不发布合成静音，不自动恢复录音。
每路独立工作线程、小队列BEST_EFFORT，远端帧时间用于顺序与延迟检查，DDS时间为驱动接收时间。
关闭卡片/容器会终止采集，SSH关闭或10秒无心跳时远端helper退出并关闭录音进程。

2026-11-20 三板未枚举到 USB 音频设备。模拟输入虽有 capture 接口，但测试为全零、低噪声或无数据，
底盘启动瞬态衰减后也只有低噪声，因此没有证据确认内置麦克风可收人声。
之前模拟通路的MCP/DDS测试不作为USB实物或声学验收；外置麦克风需实际接入后验证。

### 扬声器安装与使用

正常部署由容器自动安装到底盘。以下仅为人工排障时的等价命令，在**独立底盘电脑**执行：

```sh
sudo python3 host/install_speaker.py --user jt --master http://192.168.26.1:11311 --ros-ip 192.168.26.22 --volume 50
```

仅使用该机已有ROS Noetic、`paplay/pactl`和PulseAudio；不安装SDK、声卡库或TTS引擎，不在播放器中保存SSH凭据；默认连接值集中于驱动，私有覆盖密码另存于部署配置。
安装 `kuavo5w-speaker.service` 并启用音频用户linger，允许用户音频服务开机运行；
自动启用该用户的 `pulseaudio.socket`，无需先登录桌面。轻量ROS服务随系统启动，但无音频数据时不启动播放器。
服务只访问音频，无控制器/电机操作；`speaker` 不依赖 `motion_enabled` 或恢复电机。

画布将TTS/音频节点的 `audio/pcm-16k` 输出连接到 `speaker`，Core在 `start` 传入 `input_topic`。
输入为标准 `audio_msgs/msg/AudioChunk`，16kHz、单声道、小端signed int16；接受Core的
`pcm_16k_16bit_mono`格式标识和TTS的 `audio/pcm-16k`，EOF魔数只用于结束标识，不会当声音播放。
复用基础镜像 `/ros_ws/install` 已有消息定义，Docker启动时加载并在构建时检查导入，不增加消息构建依赖。
`start` 检查服务及已核实的模拟sink，分配新会话；服务缺失或声卡不可用时返回错误，不退回假输出。

每张扬声器卡有独立WebSocket和播放线程，ROS2回调只校验/入队；最多100个100ms块，
按实时速率转发，底盘队列上限1秒、非阻塞写入播放器。过载/进程异常停止，不无限堆积。
会话token和递增序号拒绝旧会话/重复包；独立1.5秒墙钟租约在输入链路丢失后停止本服务的播放器，
重连不会重放旧流。`stop` 销毁订阅、清空缓存并确认底盘停止；无法确认则明确报错。
不提供独立interrupt动作或interrupt hook；打断由前方TTS/PCM生成器处理，speaker只消费上游送达的流。
EOF只作结束标记跳过，后续PCM继续播放；如需清空已排队PCM，显式stop后重新start。保留mouth资源。
与其他驱动的流式speaker一致，这张卡以start/stop维持数据平面，不给每个PCM块伪造ACP动作；
运动卡原有ACP不变。本卡不提供逐句声学播放完成ACP。

`set_volume(volume=0..100)` 设置本PCM播放流的数字增益；0静音、100原始幅度。
百分比使用原PulseAudio的立方增益曲线，避免同为30%时升级后突然变响。
底盘确认request_id后才返回成功，`get_volume`实时读取底盘值，可在未start时使用，也可播放中更改。
音量变化不重启播放进程/会话；`--volume`只设服务启动默认值50%。`info.output_status.volume_percent`显示底盘值；
不修改系统主音量、不停止厂商导航提示音。`output_status.bytes_written`是写入播放器的字节数，
不是麦克风回录证明。2026-11-18现场已通过完整ROS2→rosbridge→底盘链路播放三遍“待命中”，
124416字节全部写入，操作人员确认听到，stop确认idle；完整断电后音频自启动仍待复验。
此前静音测试的interrupt属于旧接口历史结果；当前版本已移除该动作，stop和断连租约保护保持。
接口快照、可行性及导航取消/ACP 适配前提见 `ROBOT_INSPECTION.md` 的能力核查记录。

参数单位与约束：

- 底盘速度：本体系 `vx/vy` 单位m/s，平移合速度≤0.8；`vyaw` 单位**度/秒**，范围±57.2957795131。`duration` 必填，0.1–10s，或 `-1` 持续运动至 `stop_move`。连续动作返回running/continuous，不注册永远无法完成的ACP pending；保留本地通道占用、心跳与安全检查，停止/断连/反馈失效时终止。有限时长与位姿动作仍保持正常ACP等待及资源屏障。
- 底盘位姿：`x/y` 为米，`yaw` 为**度**，三个值均必填。`move_relative` 的x/y是动作实际发送时机身系相对位移，yaw是相对转角。已移除`move_to`：odom原点由厂商里程计初始化/重置决定，本驱动没有可复现的绝对零点管理；地图绝对位置使用`controlled_spatial.navigate_to_pose`。位置反馈来自新鲜带时间戳的原始`/odom`，按20Hz发送有界`/cmd_vel`。末段使用有限幅、抗饱和积分补偿，只有新测量才累积；2cm/1°内连续0.3s新测量属于精确完成。另允许近似完成：残差≤10cm/5°且连续1s新测量漂移≤2mm/0.2°时，先发零速，再用至少1.1s新测量确认稳定（最多等4s），才发送成功ACP。近似完成明确返回`approximate: true`、`measured_convergence: false`以及目标、实测、剩余距离/各轴误差和英文说明；精确完成返回`approximate: false`。不以缓存的重复帧、旧反馈、明显未停稳或范围外误差宣称成功。各轴组在进入容差后发零速并清除积分，不提高所选速度档位。`info.motion`显示目标、实测、误差及速度；8s无实质进展、缺少反馈、坐标系改变或110s总超时会暂停并报告误差。`expected_duration_s`是按距离/转角与速度档估计的时间，`timeout_s`才是总超时。
  `speed` 可选 `low`（默认：0.24m/s、17.1887°/s）、`medium`（0.48m/s、34.3775°/s）、`high`（0.8m/s、57.2958°/s），按厂商控制链命令上限的30%/60%/100%设置，接近目标时减速。位移上限5m；实测位置误差≤2cm、角度误差≤1°且不同样本持续0.3s为精确完成；上述稳定小残差分支为近似完成，附实测误差。没有避障规划，避障导航使用`controlled_spatial`。
- 双臂 `set` 可填写`left_joint_1_rad`…`left_joint_7_rad`、`right_joint_1_rad`…`right_joint_7_rad`中的任意关节，单位**rad**。左右臂1、4、7号关节相对于厂商原始数据反向；其余保持厂商方向。只转换明确填写的目标，未填关节保留实际位置，原始joint_state及URDF不反向。
  省略、null或空白表示保持当前实测位置；0是有效目标；全部为空拒绝。实际发送前重新取未指定关节的实测值。`zero`同时归零全部14个手臂关节。字段description包含实时限位（rad/度），方向反转后的上下界也同步转换；未发现限位时不声明虚构范围且拒绝执行。旧完整`move_joints`度数组保持原始厂商方向，未在UI展示。
- 下肢 `leg` 包含膝、腿、腰俯仰与偏航，删除重复的`waist`卡。`set`接受`knee_deg`、`leg_deg`、`waist_pitch_deg`、`waist_yaw_deg`的一个或多个绝对**度**值；省略时保持实测值。`zero`归零全部4关节。兼容`move_joints(positions)`四个度值。
  `set_height(height)`接受`waist_yaw_link`原点在`base_link`坐标系中的绝对Z坐标（m），不是头顶离地高度。厂商轮臂API的`/cmd_lb_torso_pose.linear.z`及控制器`task.info`中的`baseFrame/torsoFrame`定义了这一参考系。此前0.74–1.06只是驱动固定筛选值，没有足够依据作为该机器人的实际工作范围，现已移除。先调用`get_height`获取实测`height_m`与当前姿态下的`reachable_height_intervals_m`：由实时URDF和关节限位求解析边界，保持躯干x/俯仰及腰偏航；这些是运动学可达区间，并非碰撞/负载安全认证。不可达请求返回当前值和区间，不静默夹紧。通过厂商`/cmd_lb_torso_pose`联动膝、腿、腰，ACP仍用真实关节收敛确认；不支持的几何或缺失反馈在恢复控制前拒绝。 `get_height`另返回`head_top_height_m`：基于实时URDF头部球形碰撞包络和当前姿态的最高点估计，参考系仍为`base_link`，不是实测离地身高；缺少可用头部几何时为null并提供原因。`set_height`立即返回动作前当前头顶高度、`requested_height_m`及`target_head_top_height_m`预测值，`height_sample_phase=before_motion`；动作完成ACP再返回收敛后的当前高度（`after_measured_convergence`），不把目标值当作已到达实测值。
- 头部 `move_pos(yaw,pitch)` 为绝对**度**，yaw范围[-30,30]、pitch[-25,25]；**Pitch正值向上、负值向下**，只转换卡片输入，原始反馈不改。至少填一轴；省略轴在实际发令前取实测角度。`zero`两个轴归零。
  实机厂商位置环存在数度偏差，目前没有经过验证的反馈补偿参数。`move_pos/zero`返回`executing/action_id`，通过真实`joint_state`对应的关节反馈判断完成：各轴≤1°并连续稳定0.3s为精确完成；各轴残差≤5°且连续1s漂移≤0.2°可近似完成。ACP返回`approximate`、`target`、`measured`、`error`（yaw/pitch，度，均使用卡片方向）和说明，不再仅以指令发送成功回执。必须使用新鲜、不同且指令后采集的帧；旧帧、断流、失去控制或8s内无法稳定会报错并暂停。中断只发一次cancelled；没有修改增益、零点或伪造joint_state。

`controlled_spatial.motion_music_enabled: false`（默认）在容器启动后独立后台执行，无需启动底盘卡；连接暂不可用时每30秒重试，不触发取消任务、解除急停或电机使能。仅把已核实的厂商ID-1运动曲目`1_flower.mp3`替换为有效静音MP3；原件与SHA256记录保存在同目录`.motus-motion-music/`，设为true可恢复。保留ID-2告警、充电、障碍提示和TTS，不改变系统音量、不重启底盘管理节点。使用底盘已有ffmpeg，不自动安装新包；未知文件布局、缺少ffmpeg或操作员已改动曲目时返回unsupported/blocked，显示在`info.startup.motion_music`。已经开始的播放可能到本次结束后才静音。

`controlled_spatial.standby_voice_enabled: false`（默认）同样在容器启动时关闭厂商ID-7“待命中”曲目`7_standby.mp3`，独立备份至`.motus-standby-voice/`；设为true恢复。状态显示在`info.startup.standby_voice`。两项音频设置独立处理，任一失败不会阻止另一项；不关闭speaker/TTS或报警音。

上述速度和时长上限属于**驱动策略**，不代表厂家最大能力或完整的工作空间、关节限位及碰撞保护。
末端和躯干目标仍需由调用方根据机器人实际安全工作空间设置；关节限位检查不等同于碰撞保护。

### 关节限位配置

默认 arm/leg 的 `*_limit_source: vendor_runtime` 与厂商SDK的运行时模型取限位方式一致：
读取实际 `/humanoid_description` 中14个手臂及4个下肢关节的有限上下界，再与 `/kuavo_configuration`
的20关节度制上下界取交集。要求关节类型、名称、数量、顺序及版本身份校验通过；
按1s周期刷新，身份租约失效或参数缺失时拒绝新动作并终止在途关节动作。
不使用随包显示模型、通用±π或其他型号的限位兜底，也不截断越界目标。
这是厂商运行时配置校验，**不等同于独立硬件认证**；健康状态明确标记 `hardware_verified: false`。

需要现场核验记录的部署可改为 `arm_limit_source: commissioned`；省略该键的旧配置仍使用此严格策略。
下肢也可设置 `leg_limit_source: commissioned` 要求现场核验记录。显式填写 `sensors.joint_limits` 时优先使用该记录，
记录错误或缺少arm字段不会退回厂商配置。记录格式如下：

| `sensors.joint_limits` 字段 | 要求 |
| --- | --- |
| `verification` | 非空、最多512字符的现场核验记录引用，记录应能追溯机器人硬件及标定 |
| `robot_version` | 与运行时参数的值及类型完全一致 |
| `runtime_urdf_sha256` | 运行时 `/humanoid_description` 原始字符串按 UTF-8 编码的 SHA-256 |
| `arm.joint_names` | 原始20关节顺序的 `[4:18]`，左臂7 + 右臂7，名称/顺序完全一致 |
| `arm.lower_deg` / `arm.upper_deg` | 各14个经现场核验的有限角度值，单位度，逐项 lower < upper |
| `leg.joint_names` | 原始20关节顺序的 `[0:4]`，名称/顺序完全一致 |
| `leg.lower_deg` / `leg.upper_deg` | 各4个经现场核验的有限角度值，单位度，逐项 lower < upper |

可只配置 `arm` 或 `leg`，未配置的卡片关节动作继续拒绝。上下界允许取等值；不接受布尔值、NaN 或 Inf。
`verification` 是操作人员对核验记录的声明，驱动只能校验格式和运行时绑定，不能自动证明限位经过硬件验证。
URDF 名称匹配或文件含有限位也不构成该证明，本说明不提供未经核验的限位数值。
在机器人已 source 正确 ROS 环境后，可只读获取原始参数指纹：

```sh
python3 -c "import hashlib,rospy; print(hashlib.sha256(rospy.get_param('/humanoid_description').encode('utf-8')).hexdigest())"
```

不要对 `rosparam get` 的 YAML 输出计算指纹。配置需重启加载；可用性及核验记录引用在
`base_drive.info.feedback.robot_discovery.joint_limits` 查看。运行时模型指纹或配置身份不匹配时不允许关节动作。

模式：0=NoControl（被动）、1=ArmOnly、2=BaseOnly、3=BaseArm、4=ArmEeOnly。
所有执行卡统一要求3=BaseArm，包括兼容保留的双臂末端接口；不再因单独使用手臂或底盘保留ArmOnly/BaseOnly。
动作参数及关节目标/限位先校验，再按需恢复并等待恢复后的新鲜MPC反馈，最后准备模式及发布目标。
当前模式为BaseArm且反馈新鲜时不重复切换；其余模式在没有在途动作时统一切回BaseArm，等待实际反馈后发令。
现场版本63的厂商实现实际固定执行并发布BaseArm：模式服务虽会接受其他编号，
但不会改变实际运行模式。该机器正常动作直接沿用反馈中的BaseArm，不依赖切换到ArmOnly/BaseOnly；
驱动不暴露这些无效的手动模式操作，也不把服务受理冒充生效。
恢复后也会重新核实模式；失败或被停止打断时不发送原运动目标，并尝试软件暂停。
执行结果 `control_preparation` 报告是否恢复、是否改变模式及最终模式。
这不是绕过检查的强制恢复：开机未确认、反馈过期、目标越界、发送不确定或旧控制请求未结清仍会拒绝。
驱动不会调用 `/enable_lb_arm_quick_mode`，该服务会绕过MPC。
部署时应确认其他客户端没有开启 quick mode；本驱动没有该模式的官方反馈来源，不能自动判断外部设置。

## 卡片控制权与组合使用

**BaseArm是全身控制模式，AUTO/MANUAL是厂商底盘模式，速度通路是第三项独立状态。**
驱动不再在卡片之间切换ArmOnly/BaseOnly；原生导航只交接底盘速度输出，不停用手臂、头部或下肢。

| 卡片/操作 | 实际执行者与通路 | 控制模式 | 组合规则 |
| --- | --- | --- | --- |
| `base_drive.move/move_relative` | 驱动定时/里程计闭环 → `/cmd_vel` → 上位机MPC → 底盘 | BaseArm；上位机速度输出开启 | 独占base；可并行arm/head/leg；显式命令会暂停base_servo |
| `base_servo` | ActuCore navi速度流 → ControlSink → `/cmd_vel` → 上位机MPC → 底盘 | BaseArm；上位机速度输出开启 | 独占base；可并行arm/head/leg；显式底盘/导航命令优先，之后须resume并发送新帧 |
| `controlled_spatial.navigate_*` | 厂商MoveToTarget → 原生路径规划/跟踪 → `nav_mpc_path_track` | BaseArm、底盘AUTO；上位机速度输出关闭 | 独占base；目标已确认且任务正常时可并行arm/head/leg；不与遥控器/其它底盘动作同时控制 |
| `controlled_spatial.start_mapping` | 厂商Cartographer；遥控采图走G12 → 上位机MPC | 全身保持BaseArm；建图切换后确认底盘AUTO及上位机速度输出开启 | 建图转换期间占用base；采图时只选一个底盘输入，遥控器与自动速度流不要同时发令 |
| `controlled_spatial.stop_mapping/load_map` | 厂商地图服务 | 只在底盘停稳后切换底盘MANUAL，结束恢复AUTO；不改全身BaseArm | 地图转换独占base；未确认的转换不能被新底盘运动覆盖 |
| `arm`、`arm_gesture` | `/kuavo_arm_traj` → 厂商全身控制器 | BaseArm；不修改底盘速度开关 | 独占arms，与base/head/leg独立 |
| `head`、`head_gesture` | `/robot_head_motion_data` → 厂商头部控制 | BaseArm；不修改底盘速度开关 | 独占head，与base/arms/leg独立 |
| `leg` | 下肢关节轨迹/躯干位姿 → 厂商MPC/WBC | BaseArm；不修改底盘速度开关 | 独占lower_body，包含腰；与base/arms/head独立 |
| `speaker` | PCM流 → 底盘播放服务 → 扬声器 | 不参与运动模式 | 可与执行/传感器卡并行 |
| `joints/model/imu/loco_state/battery/laser_scan/camera_*` | ROS反馈、模型及独立图像/点云转发 | 不参与运动模式 | 不占运动通道，不改变控制权 |

卡片处于启动状态不等于占有底盘：启动另一张底盘卡不会取消正在执行的底盘任务。
`base_servo`在底盘已被占用/未确认时允许连接输入，但保持paused，必须等当前操作结束后resume。
底盘动作之间仍互斥，`base_drive`和原生导航之间须等完成或stop后再发令；伺服流不能反抢离散动作。
正常切换底盘速度通路以及底盘预检不会暂停正在运行的独立关节动作。
没有在途动作时才允许全身恢复/全局模式准备；外部模式改变、反馈过期或真正的未确认写入仍安全拒绝/暂停，不能以“兼容”为由忽略。

`base_drive/arm/head/leg/base_servo/controlled_spatial.info.control_ownership`只读显示：
BaseArm策略、实测模式、确认的使能状态、底盘速度通路、厂商实际速度源及其回执年龄、在途资源拥有者、当前控制转换。
`active_resources`表示驱动持有的动作通道；遥控器不在驱动内仲裁，不能由空通道推断摇杆中位。
自动底盘运动时不要同时操作遥控摇杆；硬件急停始终保留。

停止范围必须区分：`stop_move`、`controlled_spatial.stop_nav/stop`和运动异常走**全身软件暂停**，取消所有在途动作；
`base_servo.pause/stop`只暂停该伺服流并向其拥有的底盘通道发零速，不停止其它独立通道。
正常ACP完成不会软件暂停全身，也不会取消其它卡片。

## ACP、并发和停止语义

底盘、双臂和下肢的持续/轨迹动作声明 `x-completion`，返回唯一 `action_id`，
结束后 POST `${AGENT_CORE_URL}/api/acp/complete`。驱动内部通道为 `base`、`arms`、`lower_body`、`head`；头部同样使用ACP，按实测到位或稳定后的有限残差结束，并报告误差。
`leg` 独占下肢通道，包含腰部关节。同通道在途动作收到新命令会返回 busy，调用方应等待完成或显式停止。
底盘速度/位姿也共享 busy 通道，避免位置指令被尚未过期的速度指令覆盖，或无效新参数误取消旧 ACP。
全局恢复/模式准备由驱动内部仲裁，不另行暴露执行卡；其短状态转换同步等待反馈。
同为BaseArm时不同资源可并发；若改变全局模式需要影响其他在途动作，则返回busy，不能静默重置它们。
每个暂停、恢复或模式服务分别使用最多2s的“受理+状态确认”总预算，而不是分别等待5s和2s；
一个动作可能依次需要恢复、等待恢复后的MPC流、切换模式，最多三段各2s准备预算，准备阶段等待不持有发布锁。
前台发令争用控制锁最多等待0.25s，未取得锁时明确返回 busy。反馈超时返回错误，要求查询状态后再决定，
不自动重试或改为后台继续等待，确认期间重连也不能以新会话反馈证明旧请求成功。
其中限时锁只适用于普通请求：控制服务采用“锁内验证并发送、锁外等待响应/状态”。
`stop_move`/中断hook 不走0.25s busy 拒绝路径，会优先阻止运动、发送零速、取消 ACP，
并使此前恢复/模式切换的令牌失效，再发全身暂停请求。旧请求尚未发送时不会继续发送，
已发送请求的迟到结果也不能解除本地运动阻塞。停止确认仍受网络和厂商服务是否受理的限制。
本地取消/超时不等于 ROS 端取消：每个已发送的恢复请求还单独保留未决记录，
只有同一连接代次内收到明确拒绝，或受理成功并观测到本次请求后的有效 `enable=true` 终态，才可结清。
存在未决恢复时，停止仍立即发送零速、取消 ACP 并尝试 disable，但返回
`physical_stop_confirmed: false`，不会因一次 False 反馈或缓存 False 宣称 `paused`。
即使旧恢复在该次 disable 等待期间才结清，该次停止仍不确认；调用方须在结清后显式再次暂停，
使最终 disable 发送在旧恢复终态之后。不会自动重试控制服务或自动重新启用。

`base_drive.info.feedback.remote_resume_unresolved` 暴露该状态；未结清时拒绝新恢复/模式切换。
只保留至多一个未决恢复的响应句柄，超时/本地取消后仍能收到迟到响应；传输断开不是控制器拒绝，
重连和新会话 False 不会消除旧请求的不确定性。无法取得旧请求终态或发生部分发送/断线时，
需现场核实并处置控制器状态；重启驱动本身不证明远端请求已取消。
模式写入同样保留最多一个未决响应，`remote_mode_unresolved` 为true时不允许新动作恢复并覆盖旧写入。
现场版本63的模式服务在修改模式后返回终态result；保留到该结果可避免旧写入在新准备之后才生效。
模式服务终态并不代替运动前的新鲜模式话题确认。
所有运动执行卡声明 `on_interrupt_motion` hook；speaker不声明打断hook。

位姿运动订阅相应的 `/lb_*_reach_time`（`std_msgs/Float32`），只使用指令发送后收到的反馈。
反馈须在3s内到达，估计值接受0–110s；ACP fallback timeout 为125s。
双臂/下肢 `move_joints` 发令前要求运行时 `/humanoid_description` 通过关节映射/名称校验，
并有0.5s内实测关节位置、上述策略认可的限位且目标在限位内；模型/限位缺失、不匹配或在途验证失效均拒绝/终止关节动作。
关节时间基准由`sensors.joint_timebase`选择，默认`auto`。已现场核对的版本63硬件循环每轮成功readSensor后用当前ROS时间填`header.stamp`，
而`sensor_time`从启动时间累加固定周期，会相对墙钟漂移。因此auto仅在运行时robot_version为整数63时采用`kuavo_v63_cycle`：
以header检查0.5s发布新鲜度（未来容差0.05s），以合法非零sensor_time辨别独立采样；两种时间均须递增，
相邻周期/头时间增量相差超过0.05s时拒绝。重复sensor_time即使带新header也不刷新测量，倒序header亦不接受。
其他版本auto使用`wall`，仍对sensor_time本身检查同样的0.5s/0.05s墙钟年龄；可显式配置wall，
不因时间过旧而自动学习偏移或切换策略。显式kuavo_v63_cycle也要求运行时版本63；两台主机墙钟必须同步。
缺失、零值、陈旧或明显未来的所选时间戳不用于关节测量，不以回调时间或header.seq代替时间证据。
关节动作不依赖reach-time：现场v63的 `/kuavo_arm_traj` 路径未产生该估计反馈。
要求实测目标关节误差≤0.035rad，不同的指令后采集帧在原始周期时间与新鲜测量时间两个基准中都覆盖≥0.2s，
再返回 `measured_convergence: true`。回调重放、接收间隔及容忍的时钟误差均不能推进采集跨度。
未核对的启动相对时间、其他模拟时钟或固件时间语义变化需单独适配，不能关闭新鲜度检查绕过。
关节动作发令后115s内未收敛、实测丢失/异常会返回 ACP error 并尝试全身软件暂停。
底盘和躯干/双手笛卡尔动作的完成时间仍依据**官方到达时间估计**，明确标记 `measured_convergence: false`。
这些反馈没有命令 ID，因此需要保证本驱动独占所用命令话题及 `/enable_control`；
外部客户端同时发令可能导致反馈归属不明，也不在本驱动的控制顺序保证之内。

速度动作以20Hz发送，时长到达后归零，底盘额外等待文档规定的1s停止窗口，头部等待0.3s。
ACP 同样标记为时长/控制器超时推断。WebSocket发送成功仅代表写入连接，不代表 ROS 控制器确认执行。
发布器在连接时预先建立，并等待1s连接准备窗口；关节指令以实测收敛确认结果，笛卡尔指令以reach-time反馈估计结果。

首次运动发送抛异常也可能已部分或完整送达控制器。驱动在释放发令锁之前设置
`motion_blocked` 和 `motion_send_uncertain`，随后在锁外等待全身暂停，取消在途 ACP 并以 error 结束一次。
请求返回原 `action_id`、`command_delivery: uncertain` 和 `physical_stop_confirmed: false`，
不会因错误返回就遗忘可能已执行的目标。暂停仍发送零速和 disable，但即使收到 False 也不宣称停止已确认。
该不确定性在进程内锁存，重连不会清除，拒绝新运动、恢复和模式切换；退出时仍尝试暂停。
必须现场核实并处置控制器遗留目标后再重启恢复，重启驱动本身不能证明旧目标已取消。

执行卡系统 `start`/`stop` 是立即返回 `ready`/`idle` 的生命周期标记，不访问机器人或等待控制锁。
`info` 另行报告实际连接状态和控制反馈；生命周期 `ready` 不表示已连接或允许运动。
已接受的动作仍由驱动运行时和 ACP 跟踪，不因生命周期标记而丢失；需要停止运动时必须调用
`stop_move` 或触发执行卡的中断 hook。驱动退出时会清理在途动作。

`stop_move` 和中断操作会发底盘/头部零速度并请求 `/enable_control=false` **全身软件暂停**，
以避免位置目标在零速度命令退出后继续执行；它们会影响其他部位并取消所有在途 ACP。
停止后不重放任何旧目标；下一次显式提交的新运动动作会自动准备恢复和模式，无需单独点resume。
停止会使尚在参数检查、等待发令锁或准备控制的旧请求失效，旧请求不能随后重新恢复或取消更新的动作。
服务 `success=true` 只表示受理，暂停/恢复以 `/enable_control_state` 确认；保护窗口或重复请求被拒会返回错误。
暂停确认失败时返回 `physical_stop_confirmed: false`，并继续阻止本驱动发运动命令。

发布、取消和控制请求发送使用同一把短时锁；服务/反馈等待以及 ACP HTTP 回调不持有该锁。
断线、模式反馈超过2s未更新、使能验证失效、控制暂停或连接代次变化都会终止在途动作并尝试软件暂停。
**断网时软件指令不能保证停止真机**，物理安全仍需机器人原有控制器和现场急停保障。
回调失败有日志和有限重试，驱动退出有有限的回调排空时间。
ROS 消息处理异常按话题记录首次失败，持续异常每5s采样并累计失败数，恢复时记录一次恢复；
日志字段继续限长并转义，不会为每个异常帧打印一行。ACP HTTP 回调保持有限重试策略。
MCP 请求日志在所有 HTTP 连接间共享采样器，重复成功/失败请求分别每5s汇总抑制数；
实际卡片状态变化单独记录，`info`/模式查询轮询不产生状态变化日志。HTTP 200 中的 MCP 工具错误仍归为失败。
重连仅恢复发布器/订阅，清除旧反馈，绝不重放运动命令或重试超时服务。

### 使能状态的只读确认

固定版本官方控制器将 `/enable_control_state` 作为 latched Bool，在初始化及状态变化时发布，
不是周期心跳。驱动不因“正常状态长期不变”直接判为失效，也不会重复发送 enable=true 来刷新状态。
独立线程在每次检查结束约1s后再次检查：通过 `/rosapi/publishers` 确认恰好一个来源，
再使用同一 rosbridge subscription id 重订阅，请求重新投递 latched 状态，不取消原有订阅。
发布者查询和重新投递分别最多等待0.5s；只有实际收到检查开始后的状态投递才续期3s验证租约。
查询失败、来源缺失/冲突或未重新投递时立即使租约失效；没有新消息也不会自动给旧缓存续期。

运动及恢复/模式切换要求有效租约和租约期内接收的使能状态；过期的 True 不能作为已启用依据，
过期的 False 不能跳过暂停请求。恢复时验证未知则拒绝请求，等待只读检查，不擅自调用启用服务。
`base_drive.info.feedback.enable_verification` 提供有效性、年龄、来源及错误。
ROS 图查询和 latch 重新投递是状态通路检查，不是带生产者时间戳的硬件心跳，也不证明物理静止；
ROS master 缓存、具体 rosbridge 版本和真机控制器行为仍需现场核实。

## 传感输出与能力边界

已移除公开 `state` 卡；控制安全检查的内部反馈订阅仍保留。
诊断通过 `base_drive.info.feedback` 获取，包括连接、控制反馈、robot_discovery 和 host_runtime，
不再发布原来无助于传感展示的 control 流。

`joints/imu/loco_state` 按10Hz输出，battery/laser_scan按5Hz输出：

| 卡片 | 输出话题 | 内容 |
| --- | --- | --- |
| `joints` | `/<namespace>/state/joints` | 经运行时模型校验的20关节 `sensor/skeleton` 姿态；缺失实测时 invalid |
| `joints` | `/<namespace>/state/joint_state` | 原始 joint_q/joint_v/joint_vd/joint_torque、来源和采集时间；独立于骨架模型，供诊断，不用于绕过控制校验 |
| `imu` | `/<namespace>/state/imu` | 实测 wxyz quaternion、rpy、角速度和加速度；不猜安装 frame |
| `loco_state` | `/<namespace>/state/loco_state` | 扁平 x/y/z、roll/pitch/yaw、yaw_deg 和速度；优先新鲜 `/move_base/amcl_pose` map 定位，缺失时明确回退到 odom frame |
| `loco_state` | `/<namespace>/state/odom` | 独立 `motus.odom/1` 本体系 vx/vy/wz 窗口均值；未知轴 null，不将 map 位姿混入标准 odom |
| `battery` | `/<namespace>/state/battery` | 扁平 main_/chassis_/small_ 标量字段，单位写在键名中；保留不同状态码，不将0V或缺失数据当作有效测量 |
| `laser_scan` | `/<namespace>/state/laser_scan/points` | 首路 `sensor/pointcloud`：UInt8MultiArray 中 `<u32 step=16><u32 N><float32 x,y,z,intensity × N>`；z/intensity=0 |
| `laser_scan` | `/<namespace>/state/laser_scan` | 原始 angle/range 元数据及测距 JSON；无效测距 null |
| `camera_depth` | `/<namespace>/state/camera_depth` | CompressedImage，format=`image/depth-zlib`；zlib解压后640×480小端uint16毫米深度，0无效，RGB对齐后使用color optical frame并保留采集时间 |

前端默认使用 topic_out 首路，因此雷达首路改为可视化点云，loco_state 首路改为位置/姿态展示。
旧画布保存的卡名/输出可能需刷新驱动或重新添加卡片，驱动兼容旧配置 camera_rgb/camera_rgb_right 的开启设置。

0.5s无测量或数据不合法会输出 `valid:false`；缺失力矩/速度不补零。
`model` 与 G1、天轶 2.0 一样读取驱动 `resource/` 下的 URDF，前端无需 STL 即可显示静态骨架，
不依赖机器人在线或控制器启动。模型来源、固定版本和许可证见 [resource/README.md](resource/README.md)。
该文件与现场版本63控制器使用的biped_s63一致，尚未独立核实实物尺寸及标定，不能用作控制模型。
实时更新仍要求实测 q；真机 `/humanoid_description` 缺失，或其20个受测关节名称与本地模型不一致时，
`joints` 输出 invalid、空关节数组和原因，静态 `model` 仍可读取。`base_drive.info.feedback` 中的
`robot_discovery.model_error` 表示运行时模型校验错误，`skeleton_model` 记录本地来源与名称校验状态。
参考姿态不代表测得的 q=0。原始20关节不含底盘轮角/手指；这些不属于本卡的实测能力。

SDK 对 effort 单位同时允许 N·m 或 A，因此默认 tau=null、单位未知，保留 `vendor.joint_torque`。
只有在真机核实所有输出为关节端 N·m 后才配置 `sensors.joint_torque_unit: N*m`，届时才输出标准 tau。

`loco_state.info` 返回 `odom_interface`；消息携带时间来源、原始 frame、窗口样本数，空窗口不重发旧速度。

`odom_interface` 明确提供输出 `topic`、10Hz频率和 `timing.stamp_source: received`。速度摘要的顶层时间戳固定为驱动收到ROS消息的主机时间；厂商时间和选择原因保留于 `vendor.source_timing`，原始ROS header及 `pose` / `vendor.motus_slam` 的采集时间保持不变，避免把接收时间冒充测量时间。跨板时钟及测量到接收的延迟上限尚未验证，因此不虚报 `max_measurement_delay_ms`；navi仍可提示未声明测量延迟并保留通用有效期。当前Agent Core还必须将该声明按连线话题转发为navi的 `odom_interfaces`，仅在驱动info中存在声明不等于navi已经收到；此驱动不修改ActuCore或Agent Core。
底盘里程计的只读输出独立于全身控制栈的启动/机型探测；探测失败会阻止运动，不会阻止读取已存在的有效 `/odom`。
默认仅接受 child_frame_id 为 base_link/base_footprint 的 odom；真机名称不同时先核实 TF/发布器，再配置 `sensors.odom_body_frames`。
不将未经定位和漂移核实的 pose 提升为标准导航位姿。

未将 `currentMpcTarget`、`optimizedState_mrt` 等期望量当作传感器；尚未实现 `motus.control/1` 连续控制入口。
未因通用 SDK 列出相机、电池、手爪、语音或双足步态，就假定该台 5-W 安装并开放了这些功能。

## 构建和部署

仓库 `build.sh` 会将驱动目录内容作为构建上下文，并将 `driver.yaml` 的 `../../common` 复制为 `common/`。
Dockerfile 已按此布局配置，并将部署片段放入镜像 `/deploy/service.yml`。
基础镜像已提供 `python3-pip`；Dockerfile 仅在缺失时安装 ROS2 FastDDS RMW、`std_msgs` 和 `sensor_msgs`，
并条件补充openssh-client/sshpass，分别用于DDS participant、遥测/图像及跨机自动部署。
`vision_capture` 在容器内用 FFmpeg 编码 H.264。
对照构建解析到的 ARM64 基础镜像为
`bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f`。
在同一 digest 的无编码器基线中，`command -v ffmpeg` 无结果，`dpkg-query` 未发现
FFmpeg/libx264 包，Python 也没有 `imageio_ffmpeg`。该基线不能直接编码 H.264 MP4。
构建从 `PYPI_MIRROR` 按 `common/requirements.media.lock` 安装锁定版本和 SHA-256 的
Linux ARM64 独立编码器包，与 A3 使用同一锁文件，避免两款驱动的版本和编译选项分化。
安装后用包内编码器执行一帧测试图检查 libx264。基础镜像标签可能更新，更换 digest 后需重新核实其依赖。
两款驱动均通过 `common.ffmpeg.ffmpeg_executable()` 定位编码器，优先使用 wheel 的可执行文件。
开发环境缺少可用 wheel 时，再查找 PATH；两者都缺失则报告 `ENCODER_UNAVAILABLE`。
卡片直接执行解析后的路径，使用 wheel 时无需创建 `/usr/local/bin/ffmpeg` 链接。
库瓦索卡片在初始化时定位一次并缓存编码器，状态查询和录制受理使用该缓存。
安装或更换编码器后需重启驱动使其生效。
容器内 `du -sk /usr/local/lib/python3.10/dist-packages/imageio_ffmpeg*` 测得包目录为
127,944 KiB（约 124.95 MiB），其中编码器可执行文件为 130,865,896 字节。
该值表示解包后的编码器目录占用，完整镜像的压缩层增量另行测量。
以 `e3440851` 为对照，用相同 ARM64 基础镜像和构建参数构建原版及本卡的 `69957bbf` 版本，
通过 `docker image save` 导出并逐一累加 `manifest.json` 所引用的 gzip 层大小，
测得原版为 263,797,334 字节，本卡版本为 328,098,060 字节，增加 64,300,726 字节（约 61.32 MiB）。
统计不包含镜像配置与签名，也不代表注册表请求的协议开销。
FFmpeg 的版本和 ARM64 wheel 哈希统一保存在 `common/requirements.media.lock`。
Kuavo 与 A3 从各自已有的 `common/` 构建上下文读取同一文件，原来两个驱动内的重复锁文件已删除。
A3 只调整锁文件来源，保留安装参数和编码器检查，编码器版本与哈希均不变。
这是本次涉及 A3 Dockerfile 的原因，不增加它原有的编码器依赖。

编码器是 MP4 输出所需依赖。当前基础镜像缺少它，因此此版本会增加镜像体积；
选择仓库已采用的独立 wheel，保留哈希校验并避免安装 Ubuntu 图形依赖。
不安装本地 ROS2 `geometry_msgs`：
厂商 ROS1 `Twist` 是 rosbridge JSON 消息，由机器人侧解析。
常规 Python 运行依赖为配置解析用 PyYAML 和连接 rosbridge 用 websocket-client；
视频编码器另由上述媒体锁文件安装，不安装完整厂商 SDK。
遥操包和共用示教工作台属于新增运行源码；共用包位于 `common/skill_workbench`，随两款驱动已有的 `COPY common/` 入镜像。库瓦索不引用 G1 目录，也不重复复制工作台或 DDS profile。源码文件体积与压缩镜像层大小不同，最终镜像增量须构建后测量。
这些是运行所需的依赖；实际基础镜像是否已提供及最终镜像增量仍需容器构建核实，不能用离线测试替代。
Kuavo 与 A3 共用的媒体锁只固定了 Linux ARM64 wheel 的哈希，两款生产镜像的目标平台均为
`linux/arm64`。在 x86_64 开发机上也应指定 `--platform linux/arm64`，并使用支持 ARM64 的
构建节点或仿真环境；仓库 `build.sh` 已指定此平台。源码运行时查找 PATH 的兜底
不代表此锁文件支持原生 x86_64 镜像构建。
本地仅构建、不推送的示例（从仓库根目录运行）：

```sh
BUILD_CTX=$(mktemp -d)
cp -R lejurobot/kuavo5-w/. "$BUILD_CTX/"
cp -R common "$BUILD_CTX/common"
docker build --platform linux/arm64 -t lejurobot-kuavo5-w:dev "$BUILD_CTX"
```

通过 Agent Core 安装时使用 `deploy/service.yml`。默认连接 `ws://127.0.0.1:9090`；
远程 ROS1 可通过部署环境 `KUAVO_ROSBRIDGE_URL=ws://<robot-ip>:9090` 覆盖。
直接启动 Python 时使用 `ROSBRIDGE_URL`；`CONFIG_PATH` 可指定配置文件，`ros_namespace` 默认使用规范化后的 hostname。
MCP 端口15749，Agent Core回调默认 `https://localhost:15678`，可通过 `AGENT_CORE_URL` 覆盖。
注册请求携带与 `driver.yaml` 一致的 id、名称、URL、`transport: http` 和 `category: driver`。
当前 Core 的注册匹配仍以 URL/名称为准，不依赖请求 id；显式字段与共享注册工具保持一致。
本驱动使用局部 topic 命名空间，不修改其他驱动或 Agent Core 的 DDS domain。

## 检查与真机验收

从仓库根目录运行离线检查（只需 Python、PyYAML，无需 ROS）：

```sh
PYTHONPYCACHEPREFIX=/tmp/kuavo5w-pycache python3 -m unittest discover -s lejurobot/kuavo5-w/tests -v
PYTHONPYCACHEPREFIX=/tmp/kuavo5w-pycache python3 -m py_compile lejurobot/kuavo5-w/*.py
python3 scripts/check_service_yml.py lejurobot/kuavo5-w
```

MCP 探测示例（只查询状态）：

```sh
curl -s http://localhost:15749/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/list","params":{}}'
curl -s http://localhost:15749/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"base_drive","arguments":{"action":"info"}}}'
```

真机仍需验证：

1. ROS1 上述类型/服务正确，rosbridge/rosapi 能加载厂商消息和参数，模式持续50Hz更新；确认使能 latched 重投递和发布者查询可用，验证发布者消失/探测超时后阻止运动。
2. 分别 start 传感卡，确认 domain42 收到 joints/joint_state/imu/loco_state/odom 及外设数据，字段、URDF名称、方向和 frame 正确，外部网络不接收该 DDS 数据。
3. 在现场有人监督且接口就绪时，分别以小幅度验证底盘、双臂、下肢、躯干和头部的方向与单位；检查每个动作的 ACP 成功/取消/错误。
4. 验证软件暂停、过渡窗口拒绝、恢复后需重新发目标、rosbridge 断线后不重放指令，以及多个执行卡共享通道的仲裁；在恢复/切换模式等待时触发停止，确认停止不因 busy 被丢弃，旧请求不能重新放开运动。
5. 检查关节 ACP 在实测到位后才成功；卡住、数据中断或误差超限不能成功。测量位姿 reach-time 估计的偏差，评估进一步闭环。

离线测试不能替代容器构建、DDS 互通和真机运动验证。


2026-11-16 最新现场验收：Agent Core内连续30秒收到深度300帧、左右相机各300帧、头部RGB299帧，全部格式有效。
头部深度640×480 uint16毫米，保留原始采集时间，采集至DDS回调最大257.5ms；未测试浏览器最终渲染或端到端时延。
IMU301帧、位置展示和标准odom各300帧且全部有效，电池/雷达点云各150帧，点云末帧3201点。
停止深度卡与relay后，基础检查不会启动闲置深度；重新start卡能自动恢复服务与有效数据。
全身joints/joint_state仍因无真实发布者明确invalid。199项离线测试、Python编译和部署片段检查通过。
详细检查记录见 ROBOT_INSPECTION.md 文末。

### 2026-11-19 卡片调整验证边界

新增方向、限位转换、同步头部回执、下肢实时限位/升降逆解、底盘三档闭环速度/持续运动和共享后台启动的离线回归测试。读取了三个板子的厂商源码与配置；新增的升降及底盘位姿反馈控制尚未做旁站运动验收。指令限速不等于实测速度保证，关节限位也不等于碰撞保护。

本轮388项离线测试、Python编译和service.yml检查通过。上位机候选镜像基于当前release构建；只读验证确认arm/leg实时限位有效、重复waist已移除、头部同步发送语义生效。单独关闭ID-1运动音乐的操作返回disabled，其他曲目未改。未向电机发送测试目标；升降、连续运动和三档位姿闭环仍待旁站验收。

2026-11-19 有人旁站验证：低速 `move_relative(x=0.2,y=0.2,yaw=90)`；原比例控制停在约0.072m/2.35°残差，末段积分修正后约13.1s完成ACP，完成时原始里程计残差约0.0182m/0.987°，测试后软件暂停。仅覆盖本次姿态/地面/速度；建图修复已在真机以只读原始里程计停稳探针验证，未创建或切换地图。

近似完成是驱动的任务结束策略，不代表厂商精度保证；应用于`base_drive.move_relative`、`head.move_pos/zero`及`head_gesture`，不改变`controlled_spatial`的原生任务/地图到达确认，也不改变arm/leg的测量收敛要求。

重启恢复：`controlled_spatial.info`在四类导航反馈尚未齐备时返回`loading`及`feedback_status.missing`，保留后台启动结果，不将一次状态读取超时当作启动失败；实际导航仍严格要求新鲜完整反馈。底盘speaker进程每2s核对自身start/stop/status的ROS注册，启动宽限10s、连续三次缺失/无法验证即退出，由systemd自动重启并重新注册；处理控制板ROS Master重启而底盘进程仍存活的情况，不重放音频start或PCM。

### Native navigation velocity ownership

Native navigation uses the chassis path tracker. Before submitting its goal,
`controlled_spatial` disables the upper controller's `/enable_vel_control` and
requires fresh `/enable_vel_control_state` feedback after changing it. This
state is latched, not a periodic heartbeat: a confirmed value is retained within
the same bridge connection and invalidated on reconnect. Otherwise upper MPC output
can select `nav_mpc_move_base` and override the native navigation velocity.
After confirming the upper velocity switch, the goal RPC calls the chassis
`SetDispatchMode.STATUS_IDLE` to return control to the factory dispatcher. It
submits `MoveToTarget` only after that call succeeds. If the chassis still reports
`nav_mpc_move_base` five seconds after accepting the goal, the driver stops and
cancels the task.
`navigate_to_pose` and `navigate_to_tag` accept a 0.05–0.5 m/s linear speed
limit (default 0.15 m/s). The factory planner and obstacle handling determine
the actual speed.
`base_drive` and `base_servo` restore this switch before publishing; starting
mapping restores the upper MPC remote-control route without resuming motors.
Stops retain the software stop and require native cancellation plus fresh
stationary odometry. Factory historical task queries can retain status 1 after
a goal has been replaced; that history alone does not prove it is still active.

On the commissioned robot, a supervised `navigate_to_pose` test with a 0.2 m
forward target and 0.1 m/s requested speed kept `nav_mpc_path_track` selected.
Map feedback recorded approximately 0.150 m displacement and 0.050 m remaining
error; native status changed from 1 to 2 and the driver completed after its
stationary check. The factory request uses a 0.1 m position threshold. The test
ended with confirmed whole-body disable and chassis software stop. This checks
the short navigation/control-ownership path, not long-route or obstacle trials.

### 2026-11-20 camera/navi geometry verification

Compared the shared camera/control contracts with Bumi, Tianyi 2.0, R1 and the
ActuCore navi consumer. Added camera-owned declarations and live factory costmap
footprint provenance; no new Python/APT dependencies. The head SDK launch now
requests software depth registration and frame sync. The installed Orbbec SDK
supports SW D2C on Gemini 335L; runtime verification confirmed both CameraInfo
streams use 640×480, `camera_head_color_optical_frame`, and identical K
(fx=367.468933, fy=367.310486, cx=320.404572, cy=245.939484). The depth stream uses
the RGB lens identity only after these checks; native/mismatched frames are
rejected. Depth is uint16 millimetres with 0 invalid, compressed losslessly.

A no-motion live integration test used head RGB → VOP, RGB-aligned hardware
depth, and body-frame odometry. ActuCore correctly bound
`/ubuntu/state/camera_depth` by its explicit `image/depth-zlib` declaration;
this also requires the companion ActuCore role-binding fix, not only a driver
update. The site ran an older ActuCore image without the newer declaration
reader, so its local validation image also backported that reader and start
argument forwarding. A future normal release should build from the updated
ActuCore source rather than depend on the local validation image.

That initial integration used a patched ActuCore validation image. For the
older unmodified release, the driver now declares the hardware depth card's
primary output as `/ubuntu/state/camera_head/visual_depth` (namespace-dependent),
which its existing suffix-based binder recognises even before DDS discovery.
The card remains named `camera_depth`; the wire format stays `image/depth-zlib`
and the source remains measured head-camera depth, not a visual-depth model.
`/ubuntu/state/camera_depth` remains a backwards-compatible alias publishing
the identical bytes and source header while the card is running. CameraInfo
describes both endpoints with the same calibrated lens identity. Existing
canvas links should resolve the current port-0 topic from `info()` on the next
project start; a stale direct topic override must be refreshed. This producer
compatibility path does not require changing ActuCore or adding a visual_depth
inference card. Older navi can still omit its optional RGB overlay if its
separate graph lookup runs before discovery; depth role binding is independent
of that graph lookup.

This compatibility path was verified against the unmodified site ActuCore
`release.261113.a332240-jetson-jp5.11`: navi started with the new depth endpoint,
the objects endpoint and `/ubuntu/state/odom`, and decoded measured depths for
visible detections. An eight-second independent DDS observation received 78
depth images, 80 odometry messages and 64 detection messages; the latest depth
had 94.2% valid pixels. Its optional RGB preview was not bound because that
version still relies on an immediate graph lookup for RGB. This does not block
the objects/depth navigation inputs, but the preview limitation remains.
No hardware control sink or navigation target was enabled during validation;
temporary navi/VOP instances were stopped afterwards. The change is in the
driver only; the ActuCore image and source were not altered for this test.

VOP forwarded 640×480, K and the head lens ID; navi reported
`objects_frame=[640,480]` and normalised all eight boxes in one sampled frame.
An independent eight-second DDS read received 80 depth, 81 odom and 33 detection
messages; the latest depth had 83.9% valid pixels. Navi adopted horizontal
half-FOV 0.716 rad from K and the factory ±0.35 m estimated envelope. Remaining
notes concerned that estimate, negotiated speed caps and adoption of real
camera geometry, rather than missing inputs. These observations establish data
compatibility, not navigation clearance or physical arrival performance.

The project was stopped before the update, whole-body control remained software
paused, `base_servo` had no input subscription and applied zero commands. No
navigation target was sent. Temporary navi/VOP instances were stopped after the
test; the project remains stopped for the operator to reconnect and start.
The head must face forward and stay stationary during this navigation mode;
head-to-base motion compensation and a measured full-body envelope remain
outside this verification.

### PR #519 camera, depth, IMU and odometry compatibility

The Kuavo producer follows the numeric layouts reviewed in driver PR #519
(head `090231d1477af7a60a4398d58e21d99d867694b4`). These are additional
computation interfaces; the body IMU display and navigation velocity window
keep their existing semantics.

| Output | Format and parameters |
| --- | --- |
| `camera_head` | `image/jpeg`, 640×480; camera-owned `motus.camera/1` containing effective K, zero D, optical frame, lens ID and source-clock provenance |
| `camera_depth` | `image/depth-zlib`, lossless little-endian uint16 millimetres, 640×480, zero invalid; the same rectified optical rays, K and lens ID as head RGB |
| `imu.camera_imu` | Named `sensor/imu` output on `/ubuntu/state/camera_imu`; `std_msgs/msg/String` JSON with `schema=motus.imu/1` |
| `loco_state` odom output | `state/odom`, `motus.odom/1`; body-frame velocity plus source `/odom` pose, xyzw quaternion, frames and covariance |

One shared host RGB-D relay owns both public head image streams. It applies
the measured RGB distortion and registered depth calibration to common
rectified rays, rather than merely changing the metadata. Images and their
CameraInfo retain each original source header. Pairing permits at most 50 ms
capture skew. Its bounded 16-frame source buffers tolerate software registration
transport delay without widening that capture-time bound; only the latest
completed pair waits for encoding. Independent transport/consumer drops can
still remove one member of a published pair. Left/right chassis cameras retain
their own calibration and lens IDs and are not paired with head depth.

The camera IMU port preserves integer `stamp_ns` and `accel_stamp_ns`, raw
`angular_velocity` xyz in rad/s and `linear_acceleration` xyz in m/s². It carries
SDK-internal `camera_from_gyro`/`camera_from_accel` rotations and the actual
sensor origins as `camera_from_gyro_translation`/`camera_from_accel_translation`
in metres. Raw vectors are not pre-rotated. The helper associates gyro/accel
within 20 ms, drains bounded batches, and never substitutes body IMU values or
invented zero lever arms. The existing first `data/json` output remains the
independent body IMU display. Connect the named `camera_imu` port when using
RGB-D IMU assistance, not that display output.

Odometry includes `pose.stamp_ms`, `frame_id`, `child_frame_id`, position,
quaternion and covariance. `vendor.motus_slam.stamp_ns` preserves exact source
nanoseconds independently of the averaged navigation twist and its receipt-time
fallback. A missing/invalid source pose is reported unavailable; it is not
replaced by map localization or a fabricated pose. Wheel odometry drift remains
unbounded.

The host helpers and launch configuration are shipped in the image/bootstrap
bundle and installed through the existing managed provisioning path. No new
Python/APT dependency is required; rectification uses host OpenCV/NumPy and
camera-internal transforms use the installed ROS1 SDK TF. The obsolete separate
depth relay is stopped during upgrade.

The new `state/extrinsic` output supplies capture-associated model estimates of
`body_from_camera`. The host relay also joins `base_link` to the SDK depth root
using runtime URDF kinematics and measured joints. These interfaces do **not**
supply an installation-calibrated mount or verified cross-board clock synchronization. The articulated head must remain
forward and stationary for the current navi path. SDK camera-internal IMU
geometry is distinct from a measured camera-to-robot mounting transform. The
installed Perception version does not include the PR371 RGB-D fusion backend;
numeric producer compatibility and navi input tests do not establish full
fusion, SLAM accuracy or navigation performance.

2026-11-20 follow-up verification: 504 driver tests passed (one local OpenCV
test skipped); all four RGB-D geometry/pairing tests passed on the actual host
with OpenCV. The companion ActuCore navi suite passed 290 tests with 21 skips.
A final eight-second DDS observation with the sensor cards explicitly started
received 70 RGB images, 70 depth images, 989 camera IMU packets and 71 odometry
packets. The latest depth had 89.3% nonzero pixels; the observed IMU gyro/accel
skew was at most 0.0771 ms with no duplicate IMU timestamps. These are observed
sample counts, not guaranteed output rates or calibrated timing accuracy.
Independent readers can lose image pairs: the 50 ms bound belongs to the
source relay's pairing, not nearest timestamps after separate DDS losses.

The installed SDK also exhibited native IMU silence after camera service
restarts. Restarting only the relay did not recover it; invoking the factory
camera-only `reboot_device` service restored the native streams. This remains
a restart-reliability limitation; no automatic camera reboot policy was added
and the short successful data check does not establish reboot endurance.
The project remains stopped, whole-body control software paused and base_servo
disconnected with zero applied commands. Temporary navi/VOP instances were
stopped; the final image is a local validation build, not a published release.

2026-11-23 stationary follow-up: the new model-mount candidate produced 160/160
available capture-associated matrices, with successful body-to-optical TF lookup.
The candidate was reverted after validation; this is not a full live container
upgrade. Native IMU silence was reproduced even in an independent SDK reader as
root, then recovered by a camera-only device soft reboot. See the spatial input
audit for timing, geometry limitations and deployment status.

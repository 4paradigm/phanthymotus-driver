# PiPER 运动轨迹规划器卡片

对应团队任务 `tasks/03.md` 第 2 项，卡片名 `trajectory_planner`，默认关闭。

## 1. 定位

参考 MoveIt 的“目标位姿 + 速度 + 动作模式”使用形态，但**不重新实现 IK、碰撞检测或轨迹生成器**：
底层继续调用本驱动已有的 `arm_control` 三条任务（`pose` / `set_joints` / `stop_motion`）。
这样许可开关、退出示教、关节限位、反馈新鲜度、任务互斥和取消路径全部沿用现有实现，
不会出现第二条运动通道。SDK 的直线运动模式（`MotionCtrl_2` 线性路径）负责生成实际轨迹。

## 2. 输入

| 字段 | 类型 | 范围 | 含义 |
| --- | --- | --- | --- |
| `mode` | string | `run` / `reset` / `stop` | 三选一模式；`run` 执行目标位姿，`reset` 回零，`stop` 停止当前轨迹 |
| `x_mm`, `y_mm`, `z_mm` | number | −1000…1000 mm | 相对机械臂基座的夹爪末端平移目标 |
| `roll_deg`, `pitch_deg`, `yaw_deg` | number | −180…180° | 夹爪朝向；与现有 `pose` 一致，R = Rz(yaw)·Ry(pitch)·Rx(roll) |
| `speed_percent` | integer | 0…100 | 0 最慢、100 最快；线性映射到 SDK 允许的 1–10% |

位置范围只是表单边界，不代表已做工作空间或碰撞校验；可达性由 SDK 与现场判定。
速度映射：`1 + (n × 9) // 100`，即 0→1%、50→5%、100→10%。`stop` 模式不需要速度。

动作下拉只有 `execute`（执行）；三选一通过 `mode` 字段配置，与 Bumi 转腰卡的
`run/reset` 选项形态一致。`start` / `stop` / `info` 是框架生命周期动作。

## 3. 三种模式的行为

- **run**：把六个输入组装成 `pose_mm_deg=[x,y,z,roll,pitch,yaw]`，以 `motion_mode=linear`
  和映射后的速度调用现有 `pose` 任务。要求 `intent_control.tcp_verified: true` 且已标定
  `tcp_offset_mm_deg`；未标定时在发任何命令前拒绝，并说明原因。
- **reset**：**忽略**表单里的坐标和角度（即使填写了非法值也不解析），以固定官方六零位
  `[0,0,0,0,0,0]` 调用现有 `set_joints` 绝对目标；即使配置里另有 `reset_joints_deg`
  也不采用。夹爪状态不变。速度仍按输入映射。
- **stop**：调用现有 `stop_motion`，取消正在准备或执行的轨迹并尽力保持，不释放电机力矩。
  之后可再次 `run` 从实测姿态重新规划。

执行结果会附带 `planner` 字段，记录请求模式、请求/生效速度、委派的动作和实际目标，
便于现场核对；真正的任务状态与 ACP 完成回执仍由 `arm_control` 统一发布。

## 4. 前置条件与约束

沿用 `arm_control` 的全部安全链：本次控制许可已开启、无其他控制器占用、退出示教、
CAN 控制、六轴使能、反馈新鲜、无故障、关节在有效限位内、同一时刻只允许一个任务。
目标被拒绝不会自动清故障、不会重试、不会偷偷改变路径。
本卡不提供避障、碰撞场景或严格直线保证；低速大范围运动可能超过 60 秒等待窗口。

## 5. 启用与验证

默认 `trajectory_planner.enabled: false`。启用需把该项改为 `true` 并重启驱动；
画布上才会出现卡片。离线验证命令：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest tests/test_piper_trajectory_planner.py -q
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest tests/test_piper_unified.py tests/test_piper_intent.py -q
```

离线测试使用记录型模拟 SDK，不需要 ROS、真实 SDK 或机器人。

## 6. 真机验收（待现场）

1. 卡片默认关闭时不出现；开启后工具列表出现 `trajectory_planner`。
2. 未标定 TCP 时 `run` 在发命令前被拒绝；标定后可提交小范围位姿目标，核对实际末端位置与朝向。
3. `reset` 时任意填写坐标/角度，实际仍回到六轴零位。
4. 运动中执行 `stop`，核对实际停止、力矩保持，且 Get status 显示取消/停止结果。
5. 速度 0 与 100 的最低/最高档行为差异，以及许可关闭、示教未退、关节超限时均不发命令。

真机动作、停止延迟、路径安全性均尚未验证；不得以离线测试替代现场验收。

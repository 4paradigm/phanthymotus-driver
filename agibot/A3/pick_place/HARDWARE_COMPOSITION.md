# A3 受监督抓取编排与调试

## 实现边界

`vision_pick_and_drop` 是唯一新增行为实现。它复用同一 A3 bundle 内已经存在的：

- `mc_mode.get_state`：只读确认机器人处于 `MOTION` 且 `ready_for_motion=true`；
- `arm_control.send`：按经检查轨迹向右臂发送有界位置保持；
- `hand_control.send`：接近前张手、抓取点使用实测软闭手型、放置点再次张手；
- A3 关节缓存：检查起点误差和各阶段末端跟踪误差。

本卡不创建新的 ROS/DDS publisher，不复制上述卡片的协议，也不修改它们的实现。
bundle 的唯一配套改动是把既有卡片实例注入本卡。

## 默认配置和解锁条件

默认值必须保持：

```yaml
hardware_execution_enabled: false
right_hand_open_profile: null
right_hand_soft_close_profile: null
```

两份 profile 均为目标机器人右手 O10Hand 的 10 通道实测值，范围 0..4096；禁止用猜测值填充。
第一轮只允许右臂、固定工位、无人员进入臂展范围、软轻物体、低速和现场监督。

执行前必须同时满足：

1. 物理急停位置、触发和恢复方式已经由现场人员确认；
2. `offline/prepare` 使用 `side=right` 成功，记录返回的 `trajectory_id`；
3. 空手检查桌面、墙体和人体均不在代理路径及误差裕量内；
4. `inspect` 返回依赖和手型均 ready；
5. 用户显式传入 `confirm=SOFT_OBJECT_SUPERVISED` 和同一个 `trajectory_id`。

## 执行与取消语义

轨迹原始帧经过 IK 和代理碰撞检查。每次 `arm_control.send` 从当前反馈读取左臂 7 个关节，并与规划的右臂 7 个关节一起发送；依赖卡内部管理重复发布。每个手部动作前先请求手臂保持，随后请求手部动作并等待发送窗口及设定的等待时间，再进入后续阶段。`published` 是发送请求被接受，不表示机械臂到位或手指已停止。

取消或执行失败后，本卡尝试对曾发起的手臂输出调用 `arm_control.stop`，报告 `software_stop_confirmed`；该回执不表示实体已停止。现有 `hand_control` 的发送是后台有界发布，其 `stop` 不能确认中断该发布；取消后手部输出可能持续到原有窗口结束。不可将此机制当作物理急停。手臂状态、实际发布频率与窗口衔接仍需目标环境验证。

手臂卡每次 send 内部会查询运动模式。本卡的逐目标发送频率与模式查询约束及连续窗口衔接尚未经过真机验证，因此离线编排通过不代表已具备真机抓取条件。

## 分级测试

1. 离线回放：必须得到 `simulation_completed`、`hardware_commands_sent=0`。
2. 依赖检查：tools/list 能看到本卡与三个依赖卡；`inspect` 的 dependencies/profile 均 ready。
3. 空手低速：先把末端工作区移到无桌面区域，用现场急停监护，只验证短路径、cancel 和跟踪误差。
4. 软轻物体：物体可压缩、低价值、无液体、无尖角；先小闭合量，人工观察夹持后再增加。
5. 放置：目标区铺软垫，先缩短抬升/转移距离；任何碰撞趋势、振荡或跟踪超差立即急停。

真机通过标准是：命令序列结束、关节误差在阈值内、人工观察物体确实离开支撑面并稳定放下。
当前 `physical_grasp_confirmed=false` 是有意保留；视觉复核闭环完成前不能改成 true。

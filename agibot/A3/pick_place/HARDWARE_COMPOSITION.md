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

轨迹原始帧仍全部经过 IK/代理碰撞验证。执行器按 `command_stride_frames` 选择目标，
每个目标只调用既有 arm_control。手指动作期间，本卡在另一个有界调用中继续使用
arm_control 保持该抓取/放置姿态，避免指令中断后立即退回阻尼。

`cancel` 会阻止后续目标及手指动作。已经进入依赖卡的当前有界发送无法被本卡强制撤回，
最多持续当前配置窗口；返回值因此不声称 `physical_stop_confirmed=true`。紧急情况直接使用
已确认的物理急停，不等待网页、MCP 或软件 cancel。

## 分级测试

1. 离线回放：必须得到 `simulation_completed`、`hardware_commands_sent=0`。
2. 依赖检查：tools/list 能看到本卡与三个依赖卡；`inspect` 的 dependencies/profile 均 ready。
3. 空手低速：先把末端工作区移到无桌面区域，用现场急停监护，只验证短路径、cancel 和跟踪误差。
4. 软轻物体：物体可压缩、低价值、无液体、无尖角；先小闭合量，人工观察夹持后再增加。
5. 放置：目标区铺软垫，先缩短抬升/转移距离；任何碰撞趋势、振荡或跟踪超差立即急停。

真机通过标准是：命令序列结束、关节误差在阈值内、人工观察物体确实离开支撑面并稳定放下。
当前 `physical_grasp_confirmed=false` 是有意保留；视觉复核闭环完成前不能改成 true。

# PiPER 左臂画 8

在已启用运动许可（PIPER_MOTION_ENABLED=1）的 PiPER 驱动中使用
`piper_trajectory`。左臂接 can_b，六个电机均须已使能。
如果使用旧版自定义配置，请移除或显式开启旧的
`trajectory.execution_enabled: false` 开关。卡片仍尊重显式禁用。

`get_status` 只读查询运动许可与最近的反馈，不会主动连接。connected=false
可能表示尚未建立 CAN 连接。该卡片不自动上使能、复位或清除故障。

已在 CAN_CTRL 时直接选择 `draw_eight`。如果处于 TEACHING_MODE，
须先停止录制或回放。仅当现场人员确认已停止拖动、松手、退出运动范围并授权交接时，
才为本次动作设置 `take_control=true`。仅需切换时选择 `exit_teaching_and_hold`。
要切换后直接画 8 时选择 `draw_eight`。两者都调用同一示教退出流程，
要求支持无缝退出的 PiPER 1.x 固件（至少 1.8.5），按实测关节角保持，
确认控制器进入 CAN_CTRL 并稳定后才继续。交接失败不会下发画 8 的目标点。

画 8 以切换后实测的 SDK 末端位置为交点，在基座 XZ 平面
先画上半圈，再画下半圈，回到起点。宽 100 mm，高 150 mm，保持 Y 和
末端姿态。启动卡片、查询状态均不会触发运动。

- `execution_status` 查询最近任务，核对 task_id 和 action。running 表示已受理。
  切换任务 completed 仅表示 CAN 控制已确认。画 8 任务 completed 表示最后一个点已收到到位反馈。
- `cancel_execution` 或「机械臂控制」中的停止动作可取消。stop_unconfirmed 表示尚未确认停稳。

控制器以 MOVE_L 依次执行 80 段，每段至少 125 ms。若到位较慢，总时长会超过
10 秒。单段超过 1 秒、反馈过期或控制器报错时停止继续下发轨迹。
不做画布占用、环境建模或整条轨迹的可达性预检。运行前确认起点周围的路径可达且无障碍。

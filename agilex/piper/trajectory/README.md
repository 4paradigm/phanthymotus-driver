# PiPER 左臂画 8

在已启用运动许可（PIPER_MOTION_ENABLED=1）的 PiPER 驱动中使用
`piper_trajectory`。左臂接 can_b，电机已使能且处于 CAN 控制模式。
如果使用旧版自定义配置，请移除或显式开启旧的
`trajectory.execution_enabled: false` 开关。卡片仍尊重显式禁用。

选择 `draw_eight` 一次。卡片以当前 SDK 末端位置为交点，在基座 XZ 平面
先画上半圈，再画下半圈，回到起点。宽 100 mm，高 150 mm，保持 Y 和
末端姿态。启动卡片、查询状态均不会触发运动。

- `execution_status` 查询进度。running 表示已受理，completed 表示最后一个点已收到到位反馈。
- `cancel_execution` 或「机械臂控制」中的停止动作可取消。stop_unconfirmed 表示尚未确认停稳。

控制器以 MOVE_L 依次执行 80 段，每段至少 125 ms。若到位较慢，总时长会超过
10 秒。单段超过 1 秒、反馈过期或控制器报错时停止继续下发轨迹。
不做画布占用、环境建模或整条轨迹的可达性预检。运行前确认起点周围的路径可达且无障碍。

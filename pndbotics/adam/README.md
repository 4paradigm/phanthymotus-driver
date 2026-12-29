# Adam 与 Navi 的底盘速度只读联调

> **预览会限制 Navi 的输出。** 启动时 Navi 读取这张卡的预览限值（`limits_source=preview_policy`）。前后速度上限为 0.5 m/s，横向为 0，不预览横移，偏航角速度上限为 0.75 rad/s。这些数值只用于联调，不能作为实动参数。请把 `cmd` 单独接到预览卡，确认没有实动卡订阅同一话题。换卡前先停止项目并断开预览连线。

在画布搜索 `loco_servo`，用它检查 Navi 发出的速度指令，并对照 Adam 原有状态订阅收到的运动信息。该卡始终空跑，不能移动、制动、切换控制域或解除保护。随包 [RL 协议](proto/robot_control_pb2_grpc.py) 将 `SetVelocity` 标为「预留，当前不接入」。目标固件的支持情况待核实。

## 接线与启动

1. 使用包含本卡的驱动镜像。随包 [config.yaml](config.yaml) 默认启用 `plugins.state`、`plugins.loco` 和 `plugins.loco_servo`。指定 `CONFIG_PATH` 时，驱动启动时读取对应文件。只读预览依赖 ROS 2 和状态插件的运动反馈接口。关闭 `plugins.loco.enabled` 后，`loco` 运动卡隐藏，`loco_servo` 仍可独立显示。旧挂载缺少 `loco_servo` 段或该段缺少 `enabled` 时默认启用预览。将 `plugins.loco_servo.enabled` 或 `plugins.state.enabled` 设为 `false` 后预览隐藏，重启驱动生效。预览不会启用其他动作卡，也没有实动开关。
2. 只接 Navi 的底盘 `cmd` 输出到本卡，格式为 `control/velocity`，默认话题为 `/actucore/navi/cmd`。不要接头部、图像或第二路控制源。无需触发旧 `loco.move`，该动作可能请求切换控制域和行走状态。
3. 启动画布后，本卡在 Core 的 ROS 2 域订阅唯一输入，部署默认域为 42。机身数据由原有状态插件在独立的 DDS 域读取，随包默认域为 1。只读卡不启动新的机身通道。没有数据时，先用 `info` 检查 `topic_in`、`reason` 与 `feedback`。

## 验证顺序

- 先确认 `dry_run=true`、`physical_output=false`。出现 `ready` 表示订阅已建立。收到 Navi 的有效 `motus.control/1`、`twist` 帧后，`accepted` 增加。检查 `preview` 的顺序为 `[vx, vy, vz, wx, wy, wz]`，线速度单位 m/s，角速度单位 rad/s。只预览前后与偏航，横移能力未确认。限制仅用于预览，未声明实测车身尺寸。
- 再看 `feedback`。机身缓存与预览独立更新。检查 `dds_reader_available`、`status`、`last_tick` 和 `receipt_age_ms`。接收时间由本机记录，真实采样年龄未知，`sample_age_ms` 为 `null`。接收超过 500 ms 时，沿用腿部里程计的时效窗口，返回 `stale`，三轴均未知。重复、倒序、缺失或非法的 `tick` 不更新诊断时间，也不再生成新的腿部里程计样本。
- 核对 `wz_rad_s`，它取自 IMU 陀螺仪 Z 轴。有效姿态以归一化 `quaternion_wxyz` 表示。Adam Pro 启用 `leg_odometry` 且具有连续有效的关节、姿态和时间差时，`vx_m_s` 与 `vy_m_s` 给出本帧腿部运动学估计，精度未验证。ROS 里的里程计使用窗口均值，两者可能有差异。停用里程计仍可查看 IMU。未知值为 `null`，不可当作零速。
- 最后检查拒绝和断流。多路输入或请求 `dry_run=false` 会报错。错来源等协议错误使 `rejected` 增加并清空预览。迟到、重复或乱序时查看 `dropped` 和 `last_drop_reason`，这些帧不会清空或延长上一帧的预览。有效期一到，下一次 `info` 显示归零。暂停清空预览，恢复等待新帧，停止释放订阅。预览归零不能证明机器人已停稳。

离线测试使用合成传感器数据、模拟控制器和隔离 ROS 2 回环。真实机身反馈、目标固件、部署镜像及现场画布尚未验证。

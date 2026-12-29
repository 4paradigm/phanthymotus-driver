# 智元灵犀 X2 的 Navi 底盘速度联调

> **预览会限制 Navi 的输出。** 启动时 Navi 读取这张卡的预览限值（`limits_source=preview_policy`）。前后速度上限为 0.5 m/s，横向为 0.3 m/s，偏航角速度上限为 0.75 rad/s。这些数值只用于联调，不能作为实动参数。请把 `cmd` 单独接到预览卡，确认没有实动卡订阅同一话题。换卡前先停止项目并断开预览连线。

`loco_servo` 用于在画布核对 Navi 生成的速度、方向、时效和机身传感器记录。该卡**只读**，始终返回 `dry_run: true` 和 `physical_output: false`。它不会注册运控输入源、切换模式、发布运动指令或停车。原来可以向机器人发指令的 `locomotion` 是另一张卡，联调时无需调用。

## 接线与操作

1. 驱动启动时读取镜像内的 `config.yaml` 或 `CONFIG_PATH` 指向的挂载文件。默认和未写新开关的旧挂载都会注册预览。将 `plugins.loco_servo.enabled` 或 `plugins.locomotion.enabled` 设为布尔值 `false`，重新启动驱动后隐藏预览。这里仅说明预览卡的注册条件，请勿把配置开关当作设备急停。沿用现有双域配置，默认机身域为 0，Core 域为 42。
2. 在画布搜索 `loco_servo`。将目标检测结果和可用的深度输入接入 Navi，再将 Navi 的 `cmd` 端口 0（`control/velocity`）单独接到预览卡。不要接头部端口 2 或同时接多个速度源。启动时由画布传入唯一绝对话题，默认是 `/actucore/navi/cmd`。未接线、接多路或请求 `dry_run: false` 时预期为 `error`。
3. 调用 `info` 核对 `topic_in`、`accepted`、`rejected`、`reason` 和 `preview`。Navi 发送 `motus.control/1` 的六轴 `twist`，预览顺序为 `vx, vy, vz, wx, wy, wz`，仅前后、左右和偏航有值，正方向为前、左、逆时针。线速度为 m/s，角速度为 rad/s。预览会限步，过期或无效时归零，限值只用于联调。先确认方向和分轴归零，再核对断流、暂停及恢复。暂停 `pause` 后预览归零，恢复 `resume` 后等待新帧，停止 `stop` 后取消订阅。
4. 同一次 `info` 的 `feedback` 显示已有传感器缓存。先看状态、源时间与接收时长，再看数值。Navi 的预览和传感器记录彼此独立，数值一致不能证明指令已执行或机器人已停稳。

## 反馈字段

| 字段 | 如何解读 |
| --- | --- |
| `x, y, yaw` | 当前随包接口缺少可验证的三轴实测速度，均为 `null`，状态为 `unverified`。不把指令、未填写的里程计速度或估算值填入这里。 |
| `pose_interval` | 读取现有 `/slam/lidar_odom` 的两帧 `map → torso_link` 位姿。按源时间间隔求水平位移速度，投影到当前躯干朝向，偏航角差取最短弧。状态 `estimate` 表示区间估算，`x, y` 为 m/s，`yaw` 为 rad/s，`interval_ms` 为间隔。重定位跳变、躯干摆动和采样误差都可能使结果偏离底盘瞬时速度。 |
| `torso_imu.angular_z` | 读取 `/aima/hal/imu/torso/state` 中 `base_link` 帧的角速度 Z 分量，单位 rad/s。仅供观察胯部传感器，不用胸部数据补缺，也不直接等同于底盘偏航。 |
| `age_ms, received_age_ms` | 分别按消息头时间和本进程接收时刻计算。任一达到 500 ms 即标过期并隐藏数值。500 ms 沿用 Navi 默认观测窗口，仅用于显示。IMU 头时间是机器人收到数据的时刻。 |

未收到数据时显示 `missing`，只有一帧有效位姿时显示 `need_previous`。接收时源时间超前的样本始终标为 `future_stamp`，稍后再查也不会恢复为有效值，不参与后续位姿差分。时间倒退、无效姿态、坐标系不符或传感器声明不可用时保留原因，相关数值为空。选装 SLAM 没有数据也可以单独检查 Navi 速度流。本卡不启动 SLAM，不重定位，不请求模式或控制权。

[原厂整机参数](https://x2-aimdk.agibot.com/zh-cn/latest/about_agibot_X2/robot_specifications.html)给出的宽、厚、高分别为 460、210、1310 mm。预览按对称静态矩形估算半宽 0.230 m、半长 0.105 m，标注 `source: estimate`。未核实相对基座的前后净距、摆臂和跨步范围。反馈字段依据[原厂选装 SLAM](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/perception/SLAM.html)和[传感器说明](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/hal/sensor.html)。[原厂走跑控制](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/control_mod/locomotion.html)给出的是开环目标速度，[当前输入源查询](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/control_mod/MC_control.html)也不能单独证明控制源尚未超时。上述公开说明需结合目标固件核对。

从仓库根目录执行 `python -m unittest discover -s agibot/AimDK_X2/tests` 可离线验证注册、接线、反馈与无动作输出。测试使用模拟消息，尚未在 X2 真机验证。

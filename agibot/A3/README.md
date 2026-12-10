# A3 Ultra sensor notes

The two wrist D405 camera topics are advertised by the robot's
`hal_depth_camera_node`, but on the inspected A3 Ultra they have no image
samples (four-second best-effort probes returned none). The driver therefore
does not expose wrist camera cards or subscribe to those topics. This is a
robot HAL/firmware issue, not a frontend topic-name issue; restore the entries
in `config.yaml` and `driver.yaml` only after the vendor node produces samples.

The joints card combines arm, hand, neck, waist, and leg feedback. Pelvis IMU
orientation is published as `imu_quat` for root tilt; a lying pose cannot be
represented by joint angles alone.

The remaining camera preview streams are rate-limited before JPEG encoding.
This bounds queue growth and keeps the latest frame available to the dashboard.

## PICO 双臂遥操

`teleop_control` 是 A3 Ultra Driver 的遥操卡。在同一台 Motus 上位机上
运行 PICO 和 A3 Driver，在测试画布连接
`teleop_device → teleop_control`。启动后可在控制卡的「查看数据流」查看
`/agibot_a3/teleop_control/state`。`waiting_input` 表示还没收到有效帧，
`input_clock_mismatch` 表示输入与 Driver 的主机时钟不匹配。

AimDK 要求在稳定的 `MOTION` 状态下独占双臂命令话题。测试前由现场人员按智元手册处理
`motion_player` 并确认已释放该通道，因为停用它会影响原厂动作播放。
卡片会核对 DDS 发布者、运控状态和反馈，现场配置仍由操作人员管理。
[AimDK v3.2 关节示例](https://open.agibot.com/docs/en/aimdk/a3-ultra/v3_2/dev_guide/06-second_develop_quick_start)
· [AimDK v3.2 运动控制](https://open.agibot.com/docs/en/aimdk/a3-ultra/v3_2/dev_guide/07-01-motion_control)

启动画布后先松开两只 Grip，长按左 X 与右 A 一秒确认。松开按键后再同时
握紧 Grip。首次下发采用当时实测的 14 个关节角度，后续用 A3 URDF 求解左右腕目标。
按键交互参照 [G1 双臂遥操流程](../../unitree/g1/motion/README.md#使用)。模型在躯干坐标系解腕部位姿，
头显朝向用于建立手柄前向基准。试跑时腕部平移按 0.5 倍映射，每次接通
最多平移 12 cm、旋转 0.35 rad，关节指令限速 0.45 rad/s。

松开任意一侧 Grip、输入或反馈失效、急停、IK 不收敛或命令错过时限时，
停止发送控制帧。普通松手后双手松开再握紧即可，以当时实测姿态重新起步。
失效或重连后需要重新用 X+A 确认。左 Y 与右 B 可结束本轮并取消确认。
画布状态里的 `motion.active` 显示是否正在发帧，`motion.reason` 与
`motion.robot_interlock` 可用于定位等待、失效和命令通道冲突。

离线检查覆盖双臂求解、运动限幅、输入断流和停止下发。现场还需实测
左右方向、机械间隙、持续发帧间隔和松手后的本体反应。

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

## A3 双臂示教卡 `teach`

A3 Ultra 3.3 的运控话题通过 HDU `10.42.10.10:11811` 和 MDU `10.42.10.12:11811` 的 Fast DDS 发现服务器发现。部署配置将它们提供给驱动和 Jazzy relay 的机器人域 232。Agent Core 的域 42 桥接进程继续使用本地 DDS profile。若旧固件使用组播发现，可在调用 Compose 的环境中将 `A3_ROBOT_DISCOVERY_SERVERS` 显式设为空。

在真机首次使用前，由机器人 master 核对控制模式、回起点速度和加速度，并按现有控臂流程停止 MDU 的 motion_player。可先在机器人 ROS 环境运行 `ros2 topic hz /motion/control/arm_joint_state` 和 `ros2 topic echo --once /motion/control/arm_joint_state`，检查频率、时间戳与双臂 14 个关节名称。

`CheckArmCompliance` 在这台 A3 Ultra 上通过 `header.msg` 返回 `enabled` 或 `disabled`。AimDK 3.3 的柔顺接口允许在 `state` 为 `CommonState_SUCCESS` 且状态文字符合对应操作时返回 `header.code = "1"`。关闭柔顺仍以查询回读为准。其他固件可通过 `plugins.teach` 的 `compliance_field`、`compliance_on_value`、`compliance_off_value` 设置映射；未知回读会报错。

画布操作顺序为 `record(name)` → 查看 `status` 进入 `recording` → 手动拖臂 → `save`。按 `play(name)` 开始后，状态依次为 `approaching`、`playing`、`idle`；异步错误在 `status` 中查看。首次验收选择短时、小幅动作。用 `list`、`info(name)`、`delete(name)` 管理持久化目录中的动作。

录制保留实际反馈时间戳，源时间戳间隔和本地接收间隔上限均为 100 ms。保存和回放前会校验轨迹，相邻两帧的每个关节位移最多为 0.30 rad，平均速度最多为 4 rad/s。回放启动、缓速回起点及播放期间，最近一次有效关节反馈的接收时间距当前最多可为 75 ms。回放按时间戳插值，以 100 Hz 下发关节指令，指令间隔上限为 30 ms。

启用 `plugins.teach.pause_camera_previews` 时，录制和回放都会先等待 Jazzy 中继暂停画布预览编码、退订仅用于预览的相机输入，并确认关节反馈稳定。回放从缓速回起点到最后一帧都暂停预览。地图使用的胸部深度输入和雷达继续工作。保存、回放完成、中止或出错后会释放暂停请求。驱动异常退出且无法清理时，暂停最迟在最后一次续期后 45 秒失效。若同时有任务依赖实时预览，应先结束该任务或关闭这项设置。

`abort` 可在录制、回起点或回放阶段调用。卡片停止发布轨迹，然后下发关闭柔顺并回读。若报告 `fault`，应现场核实手臂状态；通信恢复后可再次调用 `abort` 重试关闭。断电和失联时的停稳行为需按真机控制器配置验收。

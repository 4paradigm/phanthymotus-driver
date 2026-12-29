# Adam Pro 传统 MPC 运动控制

## 控制域检查

默认仅接受控制域 0。实验配置 `plugins.loco_mpc.allow_domain_1_walk` 默认为
`false`，仅在模拟服务上验证。打开时，控制域 1 只允许在已处于 Walk 时尝试
SetSpeed，不自动进入 Walk。此选项不会切换控制域，也不判断 RL Demo 是否运行。
两次状态查询返回的控制域必须一致，状态转换期间控制域发生变化时取消本次移动。
控制域 1 下固件是否支持传统速度接口尚未确认。

`preview_move` 只读模拟忽略控制域时的步态判断。返回的下一步不代表实际授权，
也不会发出模式或速度指令。

## 默认配置

当前驱动使用[厂商 MPC 协议](https://github.com/pndbotics/pnd_grpc/blob/766e60691bfecd83c6e6d9ab29486a1dd21ade0b/mpc_client/proto/adam_control.proto)，接口说明见[厂商文档](https://wiki.pndbotics.com/robot/grpc_interface_mpc/)。

默认部署为 `GRPC_API=mpc`、`GRPC_PORT=6666`。更新镜像时需同步更新服务环境，旧容器的 `GRPC_API=rl` 会覆盖配置文件。MPC 不注册 RL motion 卡，也不会调用 SetControlMode。原有 RL 部署需显式配置 rl 和 50051，启用 loco 并按需启用 motion。

- 上线前先只读核实 GetControlState 成功且 domain_id 为 0，GetRobotState 返回 current_control_mode 为 0、fsm_name 和 mode_enable_list。旧固件缺少上述接口时请核对版本，不回退到 RL。
- loco_mpc.move 仅接受 Walk 或允许转入 Walk 的 Stand。进入 Walk 后才发速度。驱动不代做启动、起身、清错或复位。禁止与其他运动控制者同时使用。
- duration_s 必填，范围 0.1–5 秒。SetSpeed 使用厂商限时模式，驱动到时另发零速度。网络中断可能导致运动持续至厂商时限。控制域 0 的定时移动在零速度确认后重新核对控制域，若仍在 Walk 且允许 Stand，则请求一次 Stand。等待约 5 秒，只有同时读到 Stand 和低速反馈才报告完成。切换被拒、控制域变化或超时均报告失败。手动停止、项目取消和实验性控制域 1 仅发零速度，不切换模式。Stand 回读不能证明机身没有受外力移动。loco_mpc.stop 不能替代实体急停。
- 测试通过并不代表已适配现场固件。真机验收应由现场人员按厂商安全流程进行，确认实体急停可用、场地净空及控制权独占。

## 定时移动的停止反馈

`duration_s` 从首次请求速度时开始计时。控制器没有任意秒数的速度参数，驱动按单调时钟安排零速请求。首次速度请求的等待上限为时长和 1 秒中的较小值，超时也尝试发零速。定时器调度、网络和步态调整均可能带来延迟，不能保证物理停稳时间。

控制域 0 下，归零请求成功后读取控制器的 `x_vel`、`y_vel` 和 `yaw_vel`。平移合速度超过 0.02 m/s 或角速度绝对值超过 0.03 rad/s 时，若仍为 Walk 且尚未请求 Stand，最多补发一次零速并重新检查状态。这是驱动采用的反馈容差，未经真机标定。若已回到 Stand 但速度持续超限，返回 `VELOCITY_TIMEOUT`。协议中未填充的速度标量可能默认为 0，反馈不能替代独立位移测量。

用动作编号查找 `[loco_mpc]` 的 `timed stop` 日志。各时间均相对于首次速度请求，以毫秒计。`zero_sent_ms` 和 `zero_reply_ms` 分别为调用零速接口和收到结果的时间，`first_velocity` 为首次回读的三轴速度，`zero_retry_ms` 仅在补发时出现，`first_low_speed_ms` 为首次观测到低速的时间，`stand_request_ms` 为请求站立时间，`finish_ms` 为结束确认时间。

## 转向与腿部里程计

画布的 `vyaw_deg_s` 表示转向角速度（°/s），范围为 −57.29 至 57.29。驱动按原有接口约定将度/秒转换为弧度/秒后传给 `yaw_speed`。它不指定目标角度。旧调用的 `vyaw` 仍按弧度/秒解析，禁止同时传两个字段。更新画布后请检查已保存的转向参数。

驱动启动后默认持续采集，不需要保持监控页面开启。在画布添加传感器 `leg_odometry`，进入「监控」，在 `/<namespace>/state/leg_odometry` 选择「最新」。不需要连接运动卡片。默认每秒发布 10 次。先确认 `stamp_ms` 正在更新，再记录动作前后的读数。

- `pose_m_x`、`pose_m_y` 是相对初始朝向的平面位置，净位移为 `hypot(Δx, Δy)` 米。
- `distance_m` 是累计路程，两次读数相减得到区间路程。暂停再启动不会清零，不要跨驱动重启相减。
- `yaw_deg` 为相对初始朝向的角度。小于半圈的转向可用 `(结束角 - 起始角 + 180) % 360 - 180`，多圈需要累加连续采样的角度差。
- `linear_vel_m_s_x`、`linear_vel_m_s_y` 是机身坐标系速度估计。原始 `angular_vel_rad_s_z` 仍为弧度/秒。

里程计依赖关节运动、IMU 和支撑脚估计。吊起、脚底打滑或支架带动时，估算可能偏离地面实测。它不会自动控制运动卡片停止。

## 持续记录

Adam Pro 的腿部里程计独立订阅 DDS Domain 0 的 `rt/lowstate`。共享 DDS 域仍为 1，手臂和手部继续使用原来的独立通道。里程计初始化失败会报告 `LEG_DDS_UNAVAILABLE`，不会改用共享域补数据。

默认开启 `plugins.leg_odometry.record`。驱动运行且传感器处于采集状态时，每个新发布的 JSON 样本都会进入后台写入队列。显式停止里程计或状态插件会暂停记录，断流期间不重复写入旧样本。缺少新数据时请检查时间戳，不能把上次的读数当作当前动作的结果。

- 开发板和容器共用 `/opt/phanthy-motus/data/adam/leg_odometry.jsonl`。单文件约 16 MiB，另存 3 份历史文件，按从旧到新读取 `.3`、`.2`、`.1` 和当前文件。
- 每行包含采样时间 `stamp_ms`（Unix 毫秒）、`session_id`、`dds_domain_id` 及监控页面的平面位置、累计路程、朝向、速度和触地估计。用同一会话内动作起止时间附近的采样计算差值，检查中间是否有断流。
- `leg_odometry` 的 `info` 返回 `recording.last_stamp_ms`（最近成功写入样本时间）和 `recording.dropped`（队列满或写入失败时丢弃的条数）。写入失败后间隔 5 秒再尝试。关闭记录不会删除已有文件。

## 接口定义

完整定义见 [adam_control.proto](../proto/adam_control.proto)，包括 `GetControlState` 和 `GetRobotState`。客户端用法见[厂商 MPC 例程](https://wiki.pndbotics.com/robot/grpc_example_mpc/)。

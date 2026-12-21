# A3 5 Hz 视觉伺服首轮验证

ADU 实测（单画布 VOP）：RGB HAL 约 30 Hz，压缩 RGB 在 domain 232/42 约 5.6 Hz，VOP 5.61 Hz，采集至发布平均 112.8 ms、最大 169.1 ms。VOP image_stamp 从 RGB header.stamp 传递。初始控制周期 200 ms，观测年龄上限 500 ms，单次虚拟 Cartesian 步长 5 mm、关节增量上限 0.02 rad；连续三次新观测位置误差不超过 5 mm 才报告虚拟收敛。均为离线试验参数，未认定为真机安全参数。

## 画布/回放顺序

1. 用 `offline` / `prepare` 加载已校验的 sample，右臂，确认 scene 和初始关节。使用真实录制样本时必须核对配准及标定。
2. `servo_prepare` 从该 sample 的原始关节和碰撞模型初始化虚拟状态。
3. 用 `stream_frame` 输入同一时钟域的 RGB 和已注册深度，用 `stream_observe` 提供同一 RGB 的 VOP image_stamp、目标和 profile。
4. `servo_step` 消费最近有效反馈；每 200 ms 或新观测到达时调用。`servo_status` 返回虚拟关节、误差、步数、状态。重复帧不推进；目标缺失或过期等待新观测；IK/碰撞失败终止；`servo_cancel` 取消。
5. 重复步骤 3、4，检查误差下降和 `converged`。`hardware_commands_sent=0`。回放时使用一致的虚拟 Unix 时钟。

本轮仅虚拟位置接近、保持初始末端方向。采集时相机相对于基座的外参假定固定；关节历史同步、动态相机位姿、实时 ROS ingress、手部视觉定位、抓握和真实伺服发送仍待实现验证。不能由虚拟收敛推出抓取成功或真机可动。

## 真机筹备

- 保留现场正在运行的 1921e07 部署及恢复方式；用本人分支新 PR 镜像，旧 e63b5ca 无真实执行功能。记录镜像 digest、容器配置和回滚命令。现场人员负责切换及监护，避免并行控制。
- 首先保持 hardware_execution_enabled=false，只验证 tools/list、inspect、stream_*、servo_*，检查 D457 RGB/深度和关节源时间戳，同帧注册及基座标定。用固定柔软轻物体，VOP 单实例，测丢帧、观测年龄与 IK 耗时。
- 原始回放轨迹的受监督真机执行与视觉伺服是两个不同能力。目前执行器不消费 servo 结果。参见 HARDWARE_COMPOSITION.md，确认 O10Hand 实测手型、关节单位、姿态、急停及空手低速路径。任何真机试验由 master 现场监督；先验证短路径和停止，再逐步接近软物体。
- 真机视觉闭环需先实现带 timestamp 的 ROS 适配、同一时刻关节状态、控制资源和安全停机/保持，并验证单段实际控制周期、跟踪误差、碰撞约束及失效超时。测试镜像默认保持硬件执行关闭。

## 自动观测与同步（第二轮）

`stream_joint` 接受 `{name, group}`，group 使用原来的 a3.joints/1 中单组结构，必须明确单位、手型布局/别名（需要时）。`stream_joint_match` 将五组关节状态按最新 RGB 的 image_stamp 匹配，每组最大 25 ms，等距候选拒绝；观测有效期 500 ms。已有 joint history 时，servo_step 缺少配对关节会等待。实测关节只用于同步诊断，虚拟机械臂仍由其自身模型状态推进。

`python -m agibot.A3.pick_place.ros_observe vision --config vision.json --seconds 30` 可在 ROS domain 42 读取已启动的 D457 RGB、深度和 VOP；`python -m agibot.A3.pick_place.ros_observe joints --config joints.json --seconds 30` 在 domain 232 读取五组原始 JointState。两进程均调用同一 driver MCP，只发送 stream_frame/stream_observe/stream_joint，均无运动动作。脚本需要在可导入该包与 rclpy 的环境运行，配置由现场给定；默认 MCP 为 127.0.0.1:15719。外部环境的 discovery/QoS 使用此前 ADU 验证过的配置，两个进程分别设置 ROS_DOMAIN_ID。脚本仅在 Windows 离线测试了消息转换和有界队列，ROS 实机端尚未运行。

vision.json 须提供 topics（键 chest_front_d457_rgb、chest_front_d457_depth、vop）、profile、provenance、target_label、place_id。provenance 和 profile 必须是当前相机真实配准与标定；脚本不会将未配准深度冒充已配准。joints.json 须提供 groups，arm/hand/neck/waist/leg 每项含 topic、unit，以及实际需要的 aliases、layout、trailing_positions。参考已有录制样本的字段，勿将样本的实测标定或单位未经确认直接套用到另一机器。输入桥每个来源只保留最新待发送消息，过载丢弃计数显示为 replaced；关联缺帧时等待，不复用不匹配的深度。

动态目标测试覆盖模拟位置变化、目标丢失后恢复、异常位置跳变、观测过期、停止和代理碰撞。目标超过 10 cm 单次跳变或会话超过 90 秒会终止虚拟伺服。该阈值仅为初版离线配置，需真实场地验收前复核。真实视觉伺服执行器仍待开发与受监督验证。

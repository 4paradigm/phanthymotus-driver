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

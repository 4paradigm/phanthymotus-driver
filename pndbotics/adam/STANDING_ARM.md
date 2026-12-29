# Adam Pro 站立手臂控制实验

这是 #1001 的 Standing 后端增量。部署时选择同一张 `arm_control` 卡的执行路径。仅在 Jetson 配置 `ADAM_ARM_BACKEND=standing_mpc` 后生效。NUC 使用相同版本的 `adam-standing.pyz`，启动参数增加 `--arm`。两个协议独立握手，旧版头部服务不会接收手臂动作。这个进程不注册头部跟随、行走、手指、直接腰颈控制或 LowCmd 写入器。原有 Developer 部署不变。

## 现场流程

1. 使用有可靠防跌防转保护、双手空置、周围净空的 Adam Pro。现场人员看守实体急停。关闭其他执行器和自动流程。仅用于受控验证，未经真机验收。没有碰撞规划、力控或自动平衡恢复。不要直接复用开发者模式的大幅动作。
2. 使用配套镜像、双端现有 TLS 证书以及 NUC 本机 ROS 2 Domain 0 服务。按原 Standing 部署生成包可运行 `python3 standing_deploy/package.py OUT TAG`，其中通用 compose 文件还需指定上面的手臂环境变量，NUC 用 `bash run.sh --arm`。不能只换镜像。部署后检查启动日志含 `arm_control: standing_mpc (exclusive SPPRO)`，在新画布中只添加 arm_control。
3. 确认厂商 Traditional MPC Stand。启动画布，查看手臂状态。等到 `phase=waiting_retarget` 后，现场按厂商流程开启遥操接收。接入本身可能摆臂、张手。在 `ready` 核对姿态、实际角度与净空。启动和查询均不创建运动发布者。
4. 确认现场条件后用一次部位动作开始，无需 follow。使用绝对角度，先在安全方向验证单关节小幅运动。保留 set_shoulder、set_elbow、set_wrist、reset。内部 set_joints 接口可同步下发多关节。参考从接入后的实测姿态开始，腰颈和未选关节保持参考。每个新目标从当前参考平滑改向，未完成的其他目标继续执行。指令取最新值，不排队。
5. `get_state` 中 requested_id 是本地接收编号，applied_id 是 NUC 已发布的请求编号。segment_complete 只表示对应插值结束。对照 target_deg、reference_deg、mpc_deg、actual_deg、displacement_deg、goal_error_deg 判断是否实际运动以及最终精度。toward_deg 按本次动作起点计算朝目标运动的角度，response 沿用旧终端 0.05° 指示值。moved 仅说明观察到同向变化，unconfirmed 也不阻断下一次动作。无需逐点到位或确认。保持动作 hold 或暂停冻结参考，恢复不会续跑旧目标。reset 回到本次接入姿态，沿插值直达，不做避障。
6. 结束时执行 end_control，查看 finished 和 publishing=false，现场退出厂商遥操并核实实际站姿、retarget end 与控制权，再停画布。停止发布不保证实际交权、保持或卸力。异常时按厂商现场应急流程处置。恢复前确认接收结束、故障解除并重启画布，旧目标不会续发。

## 验证和故障边界

- 复用 #1001 的进入静稳、单接收者、反馈和手部目标检查、MPC/PAC、会话以及链路超时。接入时的 wait_offset 只检查发布前切换，未用于动作中的到位判定。若接入失败，请检查日志中的关节偏移和接收状态，退出厂商接收后再开新会话。
- 沿用 5d8ef3e3 终端的五次曲线和 10°/s 峰值上限（原 50 Hz × 0.2°，现 100 Hz × 0.1°）。单周期最多推进 10 ms，调度晚到会拉长运动。原卡机械限位不保证当前固件或姿态下的可达性。
- 站立手臂新增跟踪保护，防止编码器持续落后时继续推进。原接入检查不覆盖运动阶段。比较实测与上一帧已发参考，沿用 Standing 的 10° 偏差值，用一个反馈有效期 150 ms 排除瞬时偏差。该组合为实验参数，尚无手臂实机标定。持续超差会停止发布并报告关节、角度与持续时间。正常数度误差只记录。若触发，核实负载、干涉和反馈，再按上面的流程重新接入。
- 新增独立握手避免混用头部和手臂服务。与姿态误差无关，连接失败先核对两端版本、--arm 和 TLS，再重新启动卡片。所有离线测试只验证软件行为，未验证厂商是否采纳各轴、负载下平衡、断流后物理状态或真实急停时延。

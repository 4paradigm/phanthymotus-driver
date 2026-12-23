# 单步手臂测试准备

本入口位于 vision_pick_and_drop，复用现有 arm_control。单步指一次有界 send：依赖卡仍会在该窗口内重复发布，不是只发一帧。新增预览不调用任何依赖卡。

## 网页预览

部署包含本轮修改的新镜像后，保持 hardware_execution_enabled=false。手动添加 vision_pick_and_drop，先选择 ACTION=arm_test_preview：

- 检查当前姿态：TEST_JOINT 留空，DELTA_RAD 留空或 0，TEST_DURATION_MS=200。
- 检查单关节目标：TEST_JOINT 选择现场确认的右臂关节，DELTA_RAD=0.005 或 -0.005，TEST_DURATION_MS=200。正负方向必须按现场姿态确认，不提供通用推荐关节或方向。
- 预期 state=preview，hardware_commands_sent=0，motion_ready=false；核对 current_rad、target_rad、changed_joint 和 command。arm_test_status 读取的是执行回执，不保存这次预览。
- ARM_FEEDBACK_STALE 表示现有关节缓存源时间超过 200 ms 或来自未来；需检查数据源。没有完整 14 关节反馈时不构建目标。预览不执行碰撞检查或底层限位检查，执行时仍由既有 arm_control 检查限位及模式。

## 后续现场单步顺序

本次仅准备。后续实际执行需用户现场启动，使用包含本轮修改的镜像。当前单步执行保留 hardware_execution_enabled、arm_test_enabled 和 arm_test_handover_confirmed 三个配置门槛，以及 CONFIRM=SOFT_OBJECT_SUPERVISED；最后一个配置项是本卡既有的人工作业确认记录，不是程序验证厂商控制权的结果。先核对现场适用的厂商接口运行条件，不在本卡内停止或修改厂商程序。

1. 预览当前姿态，再执行 arm_test_hold，时长 200 ms。回执 bounded_command_accepted 仅表示命令被接受。执行从最新反馈重新构建目标。
2. 执行 arm_test_stop，记录 software_stop_confirmed，结合现场观察和关节反馈验证。该回执不代表物理急停或机器人实体已停止。
3. 停止确认后 arm_test_reset。与上次发送尝试至少间隔 5 s，再预览并执行 arm_test_move。首次建议增量绝对值 0.005 rad（约 0.29 度），时长 200 ms；最大允许增量绝对值 0.1 rad。
4. 运动请求只改变一个右臂关节，其余 13 个关节取本次最新反馈值。观察与记录实际位置变化，再停止。没有自动回原位动作。

这里的 5 s 是本卡现有单步调用节流，不是机械臂底层发布周期。预览与执行没有相同快照保证：预览不能锁定机械臂姿态。不得以单步或小增量为依据宣称没有碰撞或目标突变风险。

## 证据边界

离线测试使用模拟卡片，证明预览零调用、参数映射、重新取反馈、增量约束和取消路径。机器实际发布频率、实体响应、停止与恢复尚需现场验证。Git 由用户提交，本记录不代表已部署。


## 单目标反馈检查入口 arm_test_smooth

单关节小动作只调用一次现有 arm_control.send，发送目标并在窗口结束后检查双臂反馈，其他关节使用起始反馈作为保持目标。每次发送尝试的最小间隔仍由 ArmCardProbe 的单调时钟限制为 5 秒，不能由重复请求绕过。staged_output 记录目标、实际反馈和误差。0.03 rad 跟踪误差阈值是当前实现选择，物理停止依靠现场观察。现有 arm_control 的发送窗口、停止行为及双臂保持需现场验证。本入口不声称生成平滑轨迹，也未自动接入视觉伺服。接近、抓取、抬升等任务阶段使用已有规划中的关键目标，不能将此单步入口当作完整抓取规划。

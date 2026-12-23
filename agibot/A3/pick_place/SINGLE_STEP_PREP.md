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


## 分段目标入口 arm_test_smooth

沿用 CONFIRM、TEST_JOINT、DELTA_RAD、TEST_DURATION_MS 参数及原硬件开关。由抓取卡片将总目标分解为五次曲线上的中间关节目标，每次目标增量不超过 0.01 rad。每段只调用现有 arm_control.send，持续 TEST_DURATION_MS 后读取关节反馈，再决定是否继续。对侧与未指定关节保持序列起点目标，避免随漂移不断重置保持位置。

0.05 rad 增量产生 10 段，每段 200 ms 时至少持续 2 秒，另有每次卡片调用的实际耗时。每段的目标和反馈误差、调用耗时、调用起点间隔通过 arm_test_status 的 staged_output 返回。0.03 rad 跟踪误差阈值是当前实现选择，异常或取消后通过现有 arm_control.stop 请求停止。硬件发送计数按已接受的分段调用累计。

现有 arm_control 内部仍有模式 RPC 和发送窗口切换，分段调用不能保证实际 100 Hz 输出连续或间隔小于 30 ms。需要现场记录命令帧验证；本轮仅完成离线集成。序列为同步调用，状态请求可能等待该请求结束；停止请求在等待卡片锁前设置取消事件，阻止后续阶段。视觉目标更新仍通过已有视觉会话入口处理，这个入口先验证分段关节执行。

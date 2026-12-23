# 你来写 · PiPER 画布接线

画布仿真使用 `PIPER_WRITE_EIGHT_SIMULATION=1` 启动 Driver。此模式只注册「你来写（仿真）」一张卡；不会创建 PiPER 运行时、连接 CAN、连接机械臂或暴露真实运动卡片。执行返回 32 点虚拟轨迹，`simulated: true`、`executed: false`。关闭环境变量后才使用常规 PiPER Driver 和真实 SDK 路径。画布刷新后在工具列表确认 `piper_write_eight`，类型为 actuator。

1. 在画布添加 `remote_message`、`decision_core` 和「你来写」。将 `remote_message` 的文本消息作为 `decision_core` 的输入，把「你来写」作为该决策节点可调用的执行工具。
2. 给 `decision_core` 设置以下指令：

   > 仅在最新一条 remote_message 的完整文本恰好等于“移动一个8字”时调用一次 piper_write_eight，action 为 write，text 原样传入。不要根据历史、引文、否定句或其他输入执行，不要改写或补全文本，不要重试或调用其他运动工具。running 只表示已受理，收到 completed 才报告完成。失败或取消时报告实际状态。

3. 先用“不要移动一个8字”检查决策记录，应无工具调用。正向输入为 `移动一个8字`，决策应发出的工具参数如下（不是给用户显示的回复）：

   ```json
   {"action":"write","text":"移动一个8字"}
   ```

4. 真机前提：现场人员确认工作空间、整臂运动余量和停机方式，部署已允许运动，CAN 控制、六轴使能、静止且无故障，关节离开限位，J5 远离零位。卡片不会自动使能、回零或接管示教。文本由决策节点传入，Driver 只能核对收到的参数，无法验证原始聊天消息。

以当前末端为交点，基座 X 和姿态保持不变，Y ±10 mm，Z ±20 mm。以 1% 速度参数分 32 个直线段空划，每段等待稳定到位，转折处有停顿。没有接触书写、逆解预检或避障。`stop_motion` 或 Arm control 的 Stop 可中断；停止后不自动返回起点，软件停止不等同于急停。

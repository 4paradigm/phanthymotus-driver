# 第四阶段：统一轨迹执行器的离线闭环

范围：样本回放 → 状态单位映射 → A3 IK → 代理碰撞 → 带时间关节轨迹 → 回环反馈模拟。没有连接机器人，真实 execute 固定拒绝，不包含真实ROS/SDK传输器。

## 1. 新增模块与复用路径

| 模块 | 职责 |
|---|---|
| trajectory.py | 将六阶段IK结果转换成限速、限加速度的关节轨迹，并检查实际输出点 |
| executor.py | 单一执行所有者、逐tick调度、反馈校验、取消、保持和故障处理 |
| pipeline.py | 从录制样本运行整条离线链路，提供CLI和故障注入 |

复用前三阶段的样本哈希、相机输入、O10单位映射、合并URDF、参考IK和代理碰撞模块。没有再建相机、ROS节点或机器人连接。

当前卡片旧 simulate 动作仍是早期阶段计时演示。**本阶段经检查的轨迹执行入口是 pipeline CLI/库，不把旧 simulate 回执当轨迹执行验收。**未来接入控制台或真实传输前需完成接口与所有权整合；本轮没有把真实 publish_joint_command 改造成可执行的机器人控制器。

## 2. 轨迹如何生成与复核

必须有 approach、grasp、lift、transfer、place、retreat 六阶段IK/代理路径检查结果。编译时还会用实际URDF重算端点，确认与检查目标、根坐标和掌心末端一致，不能只信 converged 字段。

段内使用五次插值。默认输出间隔0.01秒，最大速度0.25rad/s、最大加速度1rad/s²；这些是离线测试参数，不是已确认的机器人性能配置。按速度与加速度确定段长，包含具名全模型状态及速度。

每个实际输出点再次做限位和代理碰撞检查；起点也检查。模拟 close/release 事件只出现在grasp/place段末，且该点手臂速度为零。事件是逻辑替身，没有生成真实手指闭合轨迹或证明物体接触。

轨迹保存检查来源、模型、场景与内容指纹。取得模拟资源后重新检查轨迹内容、场景版本、起始状态、时间间隔和速度/加速度；过期或修改后的对象不能绕过预检直接开始发送。

这些仍是采样代理检查，不是mesh或连续碰撞证明；输出始终 motion_ready=false。

## 3. 单一执行与反馈

OfflineExecutor 只接受显式 LoopbackTransport，不能传一个普通真实发布器冒充执行后端。传输器回显模拟状态，记录完整trace；没有网络、硬件发送或物理ACP完成事件。

VirtualClock由调用者显式推进，每tick最多发送一个轨迹点。超出允许调度迟到不突发补发，时钟回退会进入待接管。推进前检查上次反馈时效，发送后校验ack、递增序列、时间、完整关节状态、跟踪偏差及模拟持物标志。

SimulationLease只在离线对象间管理所有权，不是现有A3直控卡片或动作播放器的真实仲裁器。第二个执行器不能在同一lease仍被占用时开始；开始后也不能直接reset。

## 4. 取消、保持与故障语义

| 情况 | 行为 |
|---|---|
| 首次发送前取消 | 不发送轨迹，结束模拟任务并释放模拟资源 |
| 已确认反馈后取消 | 停止轨迹推进，按最后新鲜观测姿态进入模拟保持，不继续未来阶段 |
| 模拟抓住后取消 | 保留holding标志与资源，后续tick继续无松手事件的位置保持 |
| 发送结果不明、反馈丢失/过期、跟踪不符 | needs_operator，保留资源，不用旧反馈盲目回退或继续推进 |
| close/release反馈不满足条件 | 任务失败，不进入后续阶段；有新鲜姿态时可维持模拟位置保持 |
| 场景变化、调度超时、时钟回退 | 阻止新目标，报告原因；无法确认姿态时不伪造停稳 |

任务结果与控制状态分开。例如simulation_cancelled可以同时处于simulated_holding；simulation_failed可以同时处于needs_operator。physical_stop_confirmed始终为null，未提供真机停止证据。

**停止策略的边界：**这里的保持是回环模拟中冻结已观测姿态，不能证明真实A3制动、承载或取消过程的加速度安全。正常轨迹的限速限加速度不等于真实停止策略已经验证，不能把LoopbackTransport替换成发布器就解锁机器人。

reset_simulation仅清理模拟对象与lease，不发送“张手”或真实恢复动作。CLI保持状态只在虚拟tick中演示，不会在命令结束后留下后台硬件保护程序。

## 5. 命令行调试

从正式仓根目录执行：

```powershell
cd E:\projects\A3_WS\phanthymotus-driver-devel
$env:UV_CACHE_DIR = 'E:\projects\A3_WS\.uv-cache'
$env:PYTHONUTF8 = '1'

# 新建可通过数学检查的合成样本；输出目录必须不存在
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.pipeline make-demo --output ..\reports\samples\my-checked-demo

# 正常离线链路
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.pipeline simulate ..\reports\samples\my-checked-demo

# 模拟抬升阶段取消；应保留模拟持物状态，不发release事件
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.pipeline simulate ..\reports\samples\my-checked-demo --cancel-phase lift

# 模拟反馈过期、发送结果不明、跟踪异常、释放未确认
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.pipeline simulate ..\reports\samples\my-checked-demo --fault stale_feedback
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.pipeline simulate ..\reports\samples\my-checked-demo --fault send_error
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.pipeline simulate ..\reports\samples\my-checked-demo --fault tracking
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.pipeline simulate ..\reports\samples\my-checked-demo --fault release_stuck
```

`--trace`可输出全部模拟帧。默认只输出轨迹ID、时长、帧数、事件、轨迹摘要和最终状态，避免输出大量关节数据。

退出码：0=模拟流程完成，不是物理取放成功；1=输入/轨迹等错误；2=IK或代理路径检查拒绝；3=模拟取消或故障。示例只构造可达的小幅数学动作，桌面与代理是虚构测试参数，不可作为现场标定或实用抓取配置。

旧样本与模型代码指纹不同会拒绝回放。保留旧样本，检查差异后从原始文件新录一个样本，不覆盖原证据或强行篡改manifest。

## 6. 验证与尚未完成的工作

专项测试覆盖时间参数、速度/加速度、正常反馈完成、首次发送前取消、多阶段取消、发送回调内取消、连续保持、模拟资源冲突、反馈过期/序列错误/跟踪偏差、释放失败、计划/场景修改、时钟与调度异常、CLI退出码和重复trace。

测试命令：

```powershell
uv run --offline --frozen --project .. python -m unittest discover -s agibot/A3/tests -p 'test_pick_place*.py' -v
```

真实传输、与原直控卡共享的硬件仲裁、手指轨迹、接触与持物反馈、真实制动策略、mesh/全身碰撞、现场标定和真机验收仍未完成。完整A3回归的旧环境/计时问题没有在本阶段被宣称修复，见既有VALIDATION.md。

后续应先与master核实控制周期、手部通道、制动/保持和反馈语义，再设计真实执行适配，逐级验证空手轨迹与停止；不能直接尝试完整抓取。本轮不执行这些现场步骤，Git仍由用户自行提交。

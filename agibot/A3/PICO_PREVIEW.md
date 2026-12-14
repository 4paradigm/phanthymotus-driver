# A3 Ultra PICO 4 Ultra 双臂遥操部署与实测说明

## 范围与能力

`teleop_control` 支持两种运行模式，共用同一套隔离协调进程（`teleop_process.py`）、ROS 域隔离桥接（`teleop_bridge.py`）、T3D0 独立数值子进程（`teleop_worker.py`）和参考执行器（`teleop_executor.py`）：

- **`live` 模式（`config.yaml` 默认启用，用于真机 14 关节双臂遥操）**：
  - 启动前强制主动探测 MDU `10.42.10.12:56444`，确认 `motion_player` 未监听（端口开放或不可达则 fail-closed 拒绝启动）。
  - 实时监测 MDU `GetAction`（`MOTION` / `RUNNING`，4 秒低频查询）、急停开关（三路硬件/无线/软件急停显式解码）及 `/motion/control/arm_joint_command` 外部写入流；任一条件不满足或检测到外部命令立即暂停。
  - 通过共享 `RobotReferenceBus` + `RosJointReferenceWriter` 以 100 Hz 发布完整 14 关节 `JointState`（velocity/effort 置零，严格 `gap_policy=halt`，默认限速 `0.5 rad/s` + `120 ms` 平滑）。
  - 数值跟随使用连续指令种子与 `4 cm / 0.25 rad` 单步上限，避免小步长被静摩擦/重力下垂抵消；腰部平衡微动容差为 `0.15 rad`，超限时优雅暂停提示重标定。
  - 生产 Dockerfile 仅打包正式运行模块，不包含离线工程脚本（`teleop_behavior.py`、`teleop_probe.py`、`teleop_evidence.py`）。
- **`preview` 模式（显式传入 `mode=preview` 或在无机器人环境下默认）**：
  - 只读接收 PICO 输入与关节反馈，离线计算 FK/IK；机器人域子进程不创建任何命令发布器，头显反馈为 `preview/hold`。

本版本尚不包含头显 A3 骨架绘制和示教录制/Skill 回放（属里程碑 B）。

## 真机实测验证记录（A3_ULTRA_T3D0, ADU aarch64）

1. **受保护行为验证（2026-12-11）**：
   - 同姿态接管 + `HOLD` + `CUT`（`behavior-20261211T101141Z`）：持续 20.5 s、下发 1791 帧、`first_fault=null`、`max_gap=21.99 ms`（`over_30ms=0`）、`HOLD→CUT` 12 s 最大漂移 `0.00153 rad`、`CUT→+5s` 最大漂移 `0.01862 rad`（断流后原地保持，无下坠泄力）。
   - 单关节微幅跟随（`behavior-move-20261211T101353Z`）：跑满 30 s 预算、2627 帧、`first_fault=null`、`max_gap=21.43 ms`；`MOVE left_wrist_yaw_joint +0.015` 实测跟踪 `+0.01404 rad`（误差 `< 0.001 rad`）。
2. **PICO 4 Ultra 真机实时双臂遥操（2026-12-14，镜像 `release.261211.262b000`）**：
   - 完整跑通配对 → X+A 标定 → 双 Grip 接通 → 右臂独立向上抬升 **22 cm**（`base_R Z=-0.234 m` → 实测 `meas_R Z=-0.015 m`，左臂保持原位 `±1 cm`）。
   - 实测性能：882 次 IK 求解均值 **1.60 ms**（P95 **3.73 ms**，**0 次拒绝**），881 次安装端到端均值 **16.89 ms**（P95 **23.92 ms**），1360 帧 100 Hz 输出间隔均值 **10.007 ms**、最大 **24.67 ms**（**0 次 > 30 ms**）。

## ARM64 镜像体积实测（ADU）

- 实测镜像：`bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/agibot/a3-ultra:release.261211.262b000`（`sha256:c1f8311aa97688fb5c33dfec0ccb7cbeb96f65b7d3b4c43d761cedb7208cfce1`）
- 镜像总大小：`1,950,804,589` bytes（约 1.95 GB / 1.82 GiB）
- `docker history --no-trunc` 实测各层增量：
  - `requirements-teleop.txt`（Pinocchio 3.4.0 / NumPy 2.2.6 / CMeel / Boost / URDFDOM / Coal / Eigenpy，用于 14-DOF 实时 FK/IK，`ros-base:latest` 未自带）：**`497 MB`**
  - 既有 `requirements.media.lock`（ffmpeg）：`131 MB`
  - 既有 `requirements.txt` + `a3_aimdk`：`39.4 MB`
  - `colcon build`（`audio_msgs` + `ros2_plugin_proto`）：`2.96 MB`

## 局部参考与原始目标

### T3D0 本体模型

遥操模型现为 `resource/a3_ultra_t3d0_arms.urdf`，来自本体正在加载的A3_ULTRA_T3D0完整URDF（源SHA256：051ac9ffc2fb6c66197fe0c220e474ec73bb5d889e085eba453965c395b8a99d）。仅提取pelvis、三腰关节、双臂和两个固定掌部，共17个可动关节、2个固定关节，不复制mesh、惯量或手指模型。逐项比较19个joint的origin/axis/limit/parent/child与原文件完全一致；40组关节样本FK与完整模型分量差为0。

T3D0掌部frame为left_palm_Link/right_palm_Link，腕末端固定偏移0.048m且不旋转。旧T2D5模型使用0.08m并带安装旋转，不能重用旧目标四元数或旧标定。更新镜像后必须重新X+A；原PICO配对与TLS不受模型变化影响。原a3_ultra.urdf保留供既有显示功能和历史回归，不悄然替换其他卡片的模型。

descriptor分别报告裁剪模型SHA和源模型SHA；前者只保护当前FK/IK文件，后者绑定现场原始本体型号。模型掌部参考与实际工具TCP仍是两个概念，本次没有测量手掌外部操作点。历史现场样本明确标为旧模型参考，回归中通过腕部变换转换后再测试新模型，避免把旧姿态误当新坐标目标。

现场测试发现，标定后约 26 mm 位移与姿态变化在当前 A3 构型下会使原始直接 IK 生成大幅关节变化。数值链路现分两层：

- `solve()` 是严格完整目标求解，保留 1 mm/1 mrad 残差门槛及 0.35 rad 种子变化上限。连续性约束现参与求解迭代，而非只在求解末尾检查；仅修改 A3 求解器，不修改共享 CLIK 或 G1。
- 默认数值子进程使用 `solve_reference()`，从本次实测 FK 朝原始目标生成有界中间参考，每轮至多 2 mm/0.02 rad；采用共同插值比例，维持双臂请求的相对推进。若局部求解失败，只允许两次进一步减小参考步长，仍不放宽严格验收门槛。根据模型链长明确超出肩部可达球的输入不通过小步掩盖。

此方式参考 G1 区分“请求目标”与“可执行 IK 目标”、在求解/执行中控制连续性的分层；并非照搬 G1_23 五自由度权重或假手参数。A3 不在 Grip 接通时重新标定，不自动吸附操作者到另一个坐标基准。

`accepted=true` 仅表示当前中间参考通过校验。`error_reference=bounded_reference` 时，position_errors_m/orientation_errors_rad 对应中间参考；`ik_diagnostics.reference` 单独保留原始目标、参考目标、插值比例、原始目标残差及 requested_goal_reached。不能将中间参考的成功解释为完整动作目标已到达。

参考从新鲜实测姿态推进，不从上一次虚拟 IK 解累积。因此预览期间机器人不动，重复求解不会让虚拟参考持续走远；真实运动阶段仍需要独立执行器和现场停止保护。2 mm/0.02 rad 是离线几何步长，不是速度、硬实时或无碰撞保证，后续需 ARM64 与现场验证。接近模型可达球内的局部不可行姿态仍可能被拒绝，尚无全工作空间通过声明。

info 增加 session 与 first_rejection，首个真实失败在本轮基准内保留，不被之后松握导致的 obsolete_or_expired_result 覆盖；新标定或重启清除首错记录。

## 镜像依赖和构建自检

`requirements-teleop.txt` 固定数值依赖。基线为 Linux ARM64、CPython 3.10、NumPy 2.2.6、Pinocchio 3.4.0，使用标准 CLIK，不需要 CasADi。已核实依赖的 CPython 3.10 Linux ARM64 wheel 元数据；实际安装、动态库和 ROS 兼容性以构建结果为准。cmeel-boost 在 Python 3.10 上要求 NumPy >=2.2，因此不照搬 Mac Python 3.9 的 NumPy 2.0.2 环境。

Dockerfile 只接受二进制 wheel，运行 `pip check` 和 `teleop_selfcheck --image`。自检执行 ROS 消息导入/序列化、模型摘要、FK、真实数值子进程 IK 和进程回收；不会初始化 ROS 节点或连接机器人。基础镜像 Python 版本不匹配、NumPy ABI 或数值依赖错误时应中止构建。

若基镜像已有依赖与 NumPy 2 冲突，不跳过 pip check，也不忽略 ABI 错误。应在构建环境复核后调整兼容方案。当前使用的 `ros-base:latest` 仍是浮动引用，验收时记录实际镜像 ID/digest。

## 本地不联网自检

在已配置好的 Mac 仓库根目录：

```bash
/usr/bin/arch -x86_64 .venv/bin/python -m agibot.A3.teleop_selfcheck
/usr/bin/arch -x86_64 .venv/bin/python -m unittest discover -s agibot/A3/tests -p 'test_teleop_*.py' -v
```

Mac 不加 `--image`。Linux ARM64 镜像离线检查可运行：

```bash
docker run --rm --network none --entrypoint /bin/bash <本项目镜像> -lc \
  'source /opt/ros/humble/setup.bash && source /tmp/a3_ws/install/setup.bash && python3 -m agibot.A3.teleop_selfcheck --image'
```

这是无宿主挂载、无机器人设备映射的数值检查，不使用镜像默认 CMD。默认 CMD 包含既有 A3 相机 relay 等启动行为，不能拿它当离线自检。

## PR 镜像流程

1. 本地测试通过后，明确授权提交、推送当前分支并创建 PR。
2. 按 landing 流程评论 `/request_bot_review`，等待构建和评审结果。
3. 保存镜像标签、源提交、构建自检输出。构建失败时先修复，不直接部署。
4. 与同事约定测试窗口，记录当时部署片段和镜像，确认恢复方式。
5. 按机器人负责人确认的步骤部署 bot 给出的镜像，不并行更换同一容器。

仓库 `build.sh` 在有 registry 配置时会推送镜像；不要把它误认为纯本地无副作用命令。本说明不提供未经验证的手工构建上下文，沿用仓库支持 common extras 的镜像构建流程。

## 首次现场只读验证

镜像构建成功只证明构建环境中的安装和自检通过，不能替代机上 DDS、实际反馈、PICO 和共享负载测试。先完成本节只读联调，再进入真实运动适配。

部署位置为 ADU，不在 MDU 上安装或运行开发服务。不在机器人宿主机安装数值包或修改 ROS 域、系统配置。

1. 确认镜像及 Core 在线，查看 `teleop_control` 的 info，必须为 `mode=preview`、`output_active=false`。启动成功后 actuator 状态为 `ready`，停止后为 `idle`；这不代表机器人已可运动。
2. 由操作者手动连接 `teleop_device` 输出与 `teleop_control` 输入。PICO 配对沿用 `pico/4ultra/README.md`。
3. 启动项目，预览桥在独立进程中访问域 42 和官方域 232。首次确认真实关节名、源时间戳、QoS、臂/腰频率及模型手部配置，不假定现场一定符合当前严格校验。
4. 在握把松开状态长按 X+A；成功后松键，双握进行计算预览。机器人不得因为此卡运动。头显目前只显示预览状态，骨架字段为不可用。
5. 松开任一握把、Y+B、停止项目、断开 PICO，检查预览暂停、旧结果不恢复和子进程退出。数值进程故障后显式 prepare；若桥接故障，先查明原因，再停止并重启卡片。
6. 输入队列满、源时间戳缺失、未知关节别名等错误应保留日志，不补零或刷新旧时间掩盖。

本版本不读取真实 MOTION/急停来授权输出。反馈中的模拟条件仅服务内存执行器，不能据此开始真机运动。真实 TCP、控制源退出/恢复、反馈时效、实际停止和急停监测仍是后续硬件输出的前置验证。

## 记录和恢复

记录源提交、镜像、平台/Python/依赖版本、自检结果、卡片 info、关键错误日志、输入和反馈序号/年龄、停止后进程结果。共享测试结束后，按预先确认的方式恢复原部署，并由当班调试人员确认。

不要清除技能、配对凭据、证书或数据卷；不要将带凭据的 inspect 输出、配对信息或登录密码提交到仓库。

## 分段时延与首故障事件记录

### 专用协调进程

ROS桥接子进程的JSON事件现在使用独立继承的socket，不再复用stdout。serve入口在导入ROS前安装logsafe，并设RCUTILS_LOGGING_USE_STDOUT=0；stdout/stderr只作为普通日志，Python日志受原子行保护。JSON发送仍有专用锁与128KiB单包边界，不经过logsafe的日志截断。ROS或原生库即使写stdout，也无法写入协议socket；非法协议记录仍故障退出，不静默跳过或自动重启。数值子进程入口也安装logsafe，其JSON原本即使用独立socket。

`device.py` 现在注册 `TeleopProcessCard`，实现 `PREFIX` 和 `(plugin_config, namespace, executor)` 构造接口。通用 A3 主进程仅保留低频 MCP 生命周期/状态代理，不在其中加载运动学、接收 PICO 帧或计算 FK。标准参数被保存供框架识别；当前只支持固定的单设备预览协议，不新增可配置任意 topic 或硬件控制选项。

画布 start 才启动专用协调进程；此前的 TeleopPreviewCard 作为其内部运行时，承载会话、反馈/FK、IK结果消费、参考安装及调度线程。它再启动域42/232桥接和数值子进程。MCP父代理与协调器使用本地有界JSON socket，原始时效/代次门槛保持不变。info新增coordinator_pid，timing_trace全部来自协调进程，不混入通用驱动的时钟统计。

专用协调器及所有后代属于独立进程组。正常stop先请求运行时清理；若start或查询堵塞，则关闭socket并终止该进程组，有限等待后强制清理，不能误杀其他驱动进程。start被取消、协调器崩溃或IPC失败均不自动重放目标；重新start必须新建会话/标定。Core/PICO服务和厂商进程不属于该进程组。当前分离只消除通用驱动解释器内的GIL/热路径耦合，不能保证系统级抢占或DDS延迟消失。

本地真实协调进程测试使用合成ROS桥、真实FK/IK子进程。父进程忙算2秒且不发info时，模拟参考从7帧增至207帧，会话保持接通、无故障，数值调用P95约1.32ms；这是Mac一次探针，不是ADU性能承诺。测试还验证启动取消、正常停止、崩溃后不自动恢复、重复启动复用及整个进程组不遗留运行后代。

`info` 的 `timing_trace` 为有界内存诊断，不写日志或文件，不保存 PIN、配对 token 或完整输入包。每次重新启动卡片建立新记录；第一次故障在执行器线程内冻结当时的事件和统计，后续松握、查询或旧结果不会覆盖。实时窗口仍继续更新。

- 最近事件最多 192 条；普通 snapshot 只显示最近 48 条，首故障保留最多 192 条。不同帧率下覆盖时长不同，不宣称固定秒数。
- 每类耗时最近 256 个样本用于 p50/p95；count/mean/max 为本次运行累计值。最多 64 个指标名，指标和事件数量有界。
- `source_to_session`：PICO Driver 接收时间至会话处理。它不包含头显采样至 Driver 的无线传输耗时，不将头显时钟直接与主机相减。
- `bridge_pipe_and_reader`、`bridge_inbox_wait`：子进程发出事件至父读线程接收，以及父缓存至主循环处理；不是精确单向网络延迟。
- `feedback_receive_to_fk_end`、`feedback_fk`：反馈在桥内接收后的总等待和 FK 阶段耗时。
- `card_lock_wait`、`input_feedback_batch`、`card_step_interval`、`card_step_wall/cpu`：卡片锁等待、每批输入处理、循环间隔及当前线程 wall/CPU 计时。
- `numerical_thread_queue`、`numerical_call_wall`：提交任务至等待 IPC 的线程开始，以及整个数值调用；不能把其总耗时等同 IK。
- `ik_child_wall/cpu`：子进程数值求解墙钟/当前线程 CPU 计时。wall 包括子进程被调度出去的时间，不是纯算法时间。
- Linux 上的 `ipc_outbound_and_child_dispatch`、`ipc_return_and_decode`：请求发送至子进程收到、子进程求解结束至父调用完成；各段包含序列化、管道等待及相应线程调度。
- `result_wait_for_poll`：数值调用完成至主循环消费结果，直接识别“已算完但主循环迟到”。
- `poll_to_install`、`source_to_install`：消费结果至安装参考，以及输入至安装。目标剩余期限仍保存在 target_installed 事件和 last_target_install 中，不因测量而延长。
- `reference_frame_gap`：成功模拟帧间隔；首故障还记录到期时刻、最后目标序号、剩余期限和当前反馈年龄。

跨进程绝对时间只在同一主机、单调时钟可比较时相减。已发现 Mac Python 3.9 的 monotonic_ns 使用进程相关原点，因此本地只报告子进程内部时长和合并 IPC/调度时长，不伪造单向数值；ADU Linux Python 3.10 可使用跨进程时间。任何原始时间都不被刷新为“当前”来延长候选。

本地回放与压力探针：

```bash
# Mac 仓库根目录；不连接机器人。
/usr/bin/arch -x86_64 .venv/bin/python agibot/A3/tests/replay_teleop_timing.py
/usr/bin/arch -x86_64 .venv/bin/python agibot/A3/tests/stress_teleop_worker.py
```

第一项用真实 session/pipeline/IK/参考执行器和可控时钟注入各阶段延迟，区分“计算慢”和“算完等消费”，并复现旧目标只剩20 ms、当前输入/反馈仍新鲜却到期的情形。它是合成时序，不是全部现场数据重放。第二项使用真实数值子进程对现场几何样本各求解30次，比较无竞争和一个父进程 CPU 线程竞争的往返时延；不会改变核亲和性、调度优先级或厂商进程。其结果只代表运行该命令的主机。

新镜像部署后，协助人员可在 ADU 握持期间取一次完整可读快照：

```bash
curl -fsS --max-time 15 http://127.0.0.1:15719/mcp \
  -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"teleop_control","arguments":{"action":"info"}}}' \
  | python3 -c 'import json,sys; reply=json.load(sys.stdin); payload=json.loads(reply["result"]["content"][0]["text"]); print(json.dumps(payload,ensure_ascii=False,indent=2))'
```

发生一次故障后不重启卡片或重新标定，先保存/回传 timing_trace.first_fault、当前 metrics、last_installed_result 和 reference_executor.first_fault。无需为了取首错反复握持。取证本身有开销，不进行高频 MCP 轮询；尚未证明主循环满足所有真实输出时限，不把诊断版本称为持续性修复。

## 镜像体积取证（命令）

在具有 Docker 的构建/测试主机上比较，不需要启动容器。选择不含本 PR 数值依赖、且基镜像一致的 A3 镜像作为基线；同事随机测试镜像不一定是有效对照。

```bash
BASE_IMAGE='<经确认的原始 A3 镜像>'
PREVIEW_IMAGE='<本次修复后 bot 生成的镜像>'
docker pull --platform linux/arm64 "$BASE_IMAGE"
docker pull --platform linux/arm64 "$PREVIEW_IMAGE"
docker image inspect "$BASE_IMAGE" "$PREVIEW_IMAGE" \
  --format '{{.RepoTags}} ID={{.Id}} OS={{.Os}} Arch={{.Architecture}} SizeBytes={{.Size}} Digests={{json .RepoDigests}}'
docker history --no-trunc "$PREVIEW_IMAGE"
```

记录两者 SizeBytes、差值和镜像 digest，并将数值依赖安装层大小一并贴入 PR。这里的 Size 是 Docker 本地镜像大小，不是 registry 压缩传输大小，也不是宿主增量磁盘占用。若基镜像不同，差值不能全部归因于本 PR。

当前 Pinocchio FK/IK 是实际运行依赖，NumPy 为其数值基础；CMeel、Boost、URDFDOM、Coal/EigenPy 等由所选二进制 wheel 的依赖及动态库链要求。Dockerfile 不安装测试工具、CasADi 或源码构建链。不能仅删除 requirements 中的传递依赖行并声称镜像减小，pip 仍会安装必需依赖。

不声称该依赖组合已被证明为体积最小：若构建基础镜像已含可复用且兼容的 Pinocchio/NumPy，应先取得版本、ABI、自检和层大小证据，再评估复用；将数值依赖迁到其他服务也会改变架构。未经实际验证，不随意删除 wheel 依赖或用自制 IK 替换已测试算法。

## 后续阶段及门槛

### 真实执行后端整合状态

`teleop_output.py` 为原参考执行器提供 `RobotReferenceBus`，与内存后端共用调度/平滑/有效期状态机，不引入第二套遥操控制链。`RosJointReferenceWriter` 只将已经验收的完整14关节参考转为标准JointState，零velocity/effort；由调用者拥有机器人域node，它不创建循环、线程、模式切换或默认增益。

`ControlStateCache` 分别记录真实模式、急停和控制源证据的接收时间，未知不等于false，不因新急停数据而刷新旧模式查询。急停JSON缺失三类开关字段时保持unknown；protobuf适配需通过消息API读取默认值，不把任意稀疏JSON解释为无急停。模式监测的可接受时效仍需与官方低频RPC约束协调，不通过每帧RPC弥补。

旧arm_control的重复发送改为单个可取消通道，与新后端使用同一共享数据卷文件锁；它只约束参与协议的本地Motus写入者，不能排除厂商topic发布者。新后端不确认收尾时保留租约并故障，不把“停止请求成功”改写为物理停止。

这些适配器目前未接入预览卡的真实使能路径。尚缺经过确认的臂级保持/停止策略与交权确认来源；当前不得通过填写合成MOTION或虚假的confirmed回调开启运动。只读批量采集结果已经核实MOTION时刻状态、完整关节及O10手型，无需再重复相同握持。后续在一个整合窗口补齐急停解码、控制来源与停止依据，随后才接通真实ROS发送。

1. 修复 PR 审核项、重新构建，完成镜像大小记录和部署审批。
2. 约定 ADU 测试窗口，执行本说明的只读反馈、PICO 标定/Grip/Reset/断连及资源清理测试，记录真实错误和负载。
3. 根据现场反馈修复预览；核验手部型号和 TCP，增加与 G1 对等的 A3 头显骨架/目标及误差反馈。
4. 与 Master 确认真实 MOTION/急停监测、控制源互斥、motion_player 退出/恢复、松握保持和断流停止语义，接入真实唯一关节发布器。先离线/无运动后端验证，再构建新镜像。
5. 经确认后进行低速小幅单臂、另一臂、双臂联动、异常恢复、持续运行及相机负载测试。每项单独反馈，通过后再推进。
6. 适配示教录制、起点准备、试运行、保存 Skill、回放和动作包；完成离线及真机验证。
7. 汇总回归、日志和演示材料，Master 联合验收，完成审核及合并。

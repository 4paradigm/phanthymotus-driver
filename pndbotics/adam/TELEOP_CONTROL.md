# Adam Pro 双臂 PICO 遥操

本卡会通过 Adam 驱动下发完整的 **31 轴 LowCmd**。59e4cc6 已在真机实现双臂跟随。本轮保持与限速策略仍待真机复验。只用于可靠悬挂、静止、开发者模式下的独占操作。参阅[厂商开发说明](https://wiki.pndbotics.com/robot/quick_development/)及[操作指南](https://wiki.pndbotics.com/robot/operations/)。

## 现场前提

- 双臂自然下垂，周围及下方净空，先空手测试。操作员戴头显时由另一人监护并掌握实体急停。卸力时双臂可能下落。没有动态平衡、全身碰撞规划、力控或负载保护。
- 先关闭智能控制和自动启动，停止行走、轨迹、头部伺服、其他控制器及任何其他 LowCmd 发布者。软件互斥仅覆盖本驱动进程。已知 RL 活动、定时移动未结束或本进程请求过 RL 且未确认 STOP 时拒绝启动。开发者模式下 RL 服务可能离线，gRPC 无响应无法证明独占。必须另行现场核实。
- 画布停止、握把、网络和软件急停监测均不能替代实体急停。异常运动、异响或急停状态异常时，按现场应急流程处理，不要仅等待画布响应。

## 构建与部署（现场批准后）

在新工作树根目录使用能访问 ROS 基础镜像的 ARM64 构建环境。只构建本地镜像。Dockerfile 需要仓库的 common 目录，运行环境已有 NumPy，无需安装 MuJoCo。

```bash
ctx=$(mktemp -d)
cp -R pndbotics/adam/. "$ctx/"
cp -R common "$ctx/common"
docker buildx build --platform linux/arm64 --load -t local/pndbotics-adam:pico-v1 "$ctx"
docker save -o "$ctx/adam-pico.tar" local/pndbotics-adam:pico-v1
# ADAM_SSH 指向运控板，先确认远端空间足够并使用新的文件名
scp "$ctx/adam-pico.tar" "$ADAM_SSH:~/adam-pico.tar"
ssh -t "$ADAM_SSH" 'sudo docker load -i ~/adam-pico.tar'
```

最后一行仅导入镜像，按远端提示认证。记录原部署配置和镜像 ID。在现有部署管理器中只替换 `pndbotics-adam` 服务的镜像并重建该服务，保留 [service.yml](deploy/service.yml) 的 NVIDIA 运行时、host 网络、设备和挂载。确认仅一个 `embodied-pndbotics-adam`、MCP 端口 15722 正常，配置为 pro、state/estop/arm/teleop_control 启用。外置配置若覆盖镜像内 config.yaml 也需同步。启用扳机还需 hand 和新鲜手部反馈。回退前先停卡确认已释放，恢复原镜像和原配置。

### 沿用双板配对

PICO 和 Adam 驱动同在运控板，使用相同 Linux 启动时钟、ROS 2 域 42 和本机回环 DDS 配置。Adam SDK 使用独立的机器人网口和 DDS 域 1。Wi-Fi 板的 TCP 18443 转发到运控板的 18443，WebRTC 数据通道由 ICE 协商。保留原配对入口、TLS 身份、管理 PIN 和配对持久卷。

先核对常驻 PICO 服务的挂载。若练习时使用独立卷，需经现场授权将相同版本的正式 PICO 驱动切换到该卷，保留原容器便于恢复。确保只有一个 PICO 服务。启动时配置 state_dir 指向卷挂载目录，public_host 指向原配对入口，bind_host 指向运控板。在使用独立卷的环境中检查 default.json、default.config.json、management-pin.json 和 tls 目录，切勿复制凭据到仓库或日志。

练习程序可能使用计数器代替 ROS 发布。正式服务要通过驱动 main.py 启动 teleop_device，由 RosTransport 发布。WSS 重连、ICE completed 或 MCP 注册只能证明各自环节，必须在 Adam 卡确认 source_sequence 和 input_stats.intervals 持续增加。

## 画布与操作

仅连接 **PICO teleop_device → Adam teleop_control**。输入为 `/teleop/command`，状态回传到 `/teleop/state`。单实例支持 `config`、`start`、`info`、`pause`、`resume`、`stop`。画布操作区用 **查看遥操状态**（status）查询，用 **结束遥操并交权**（end_teleop）执行显式 stop。启动前在齿轮保存配置，画布解析唯一的 input_topic 或单元素 input_topics。修改参数前先停卡。

| 字段 | 默认 | 取值与用途 |
| --- | --- | --- |
| allow_full_body_hold | false | 满足现场前提后人工确认。stop 撤销授权 |
| hold_timeout_s | 5.0 | 正常松握后的等待秒数，非负有限数。0 关闭 |
| empty_hands_clear | false | 仅在本轮全程空手、无负载且下落路径净空时勾选。手指控制已启用或未勾选时不自动卸力 |
| position_scale | 0.55 | 0.1–1.0，手柄相对位移倍率 |
| wrist_scale | 0.4 | 0–0.6，手柄相对转角倍率。0 固定三个腕关节 |
| max_grip_percent | 0 | 整数 0–30，0 禁用手指输出。百分比表示位置插值 |

1. 首轮把腕倍率和握持上限设为 0。启动两卡，查看 info 中 source_sequence 持续增长、writes 为 0。若序号为空，核对连线、前台连接和 ROS 域。buttons_unavailable 表示缺少具名按键。
2. 面向机器人期望的前方，双臂下垂。松开握把及扳机，同时长按左 X 和右 A 一秒。松键，保持两个握把都松开至少一帧。mapped 应为 true，此时尚未接管电机。
3. 同时握住两侧握把。首次接通以当下全身反馈为起点，先分别小幅验证左右手前后、左右、上下和停住时的跟踪。确认映射方向、反馈与松握行为后再另开一轮测试手腕。
4. 松任一握把进入 hold，继续发保持包，手指停止更新，机械臂仍可能追赶最后目标。松开两个握把及扳机，再双握，以当前手柄和保持目标重新取零。正常运行时画布 pause 会启动卸力，等待结束再 resume 并重新 X+A。硬故障后 pause 和 resume 只返回状态。
5. 单独空手验证扳机前，先确认两手已张开、反馈可靠、方向正确，再从小上限起步。首次接通允许的张开误差为一个常规手部步长。左右扳机独立，超过 5% 死区后按余下行程线性插值已有开合与拇指曲线，按原手部过渡时间限速。重新接通前放开扳机，未重新触发的一侧保持原目标。结束不会自动张手。
6. 放下物体，把双臂带回自然下垂附近。松开两个握把，长按左 Y 和右 B 一秒。确认 last_release_reason 为 operator_finish，等待 releasing 结束、lowcmd_active 为 false。Y+B 结束本轮，仍占用软件资源。下一轮需重新标定。停止画布或 stop 后核对 reserved 和 release_uncertain 均为 false。

### 松握超时与退出

- 默认等待时间为 5 秒。驱动无法感知负载，禁用手指也不能证明空手。先在齿轮声明本轮空手及净空条件，再看 auto_release_enabled。更改负载或场地时停卡并清除声明。只在实际接管后松开任一握把时开始倒计时，移动手柄和重复松握帧都不会续期。有效重握取消倒计时并重新取零，有效 X+A 重置倒计时，Y+B 正常结束。启动前、纯输入超时或硬故障不会启动松握计时。
- 查看 grip_hold、hold_remaining_s 和 releasing。进入 hold_timeout 后按 Y+B 相同方式在约 1.5 秒内衰减上半身 Kp，保留 Kd 和腿部增益。腕、肘、肩、腰、颈均可能在重力下移动或摆动。没有归零轨迹，未保证最终下垂姿态。卸力期间不接受重新双握。末帧成功后保留卡片预约，需重新 X+A、松键再双握。若要退出并让出资源，直接选 **结束遥操并交权**。
- 遇到故障时先由现场人员按厂商安全流程处置。确认安全悬挂、下落路径净空、排除故障且全身静止后，用 **查看遥操状态** 核对原因。若为单纯写入断档，显式结束可尝试一次新鲜实测姿态的零上半身 Kp 末帧，可能立即失去上半身支撑。不会重新接管或补发故障前的轨迹。若报告未确认，先处理反馈、供电、DDS 匹配或其他报错，满足条件后再显式结束，禁止反复盲点。详细条件见下文。

## 输入间隔与断流验收

先保持双握把松开，不按标定键。查询 info，确认 writes 和 hand_writes 都为 0。建议在目标场地保持正常网络负载并活动手柄至少 5 分钟，定期保存 input_stats，观察偶发长间隔。仅采集输入时不要触碰其他控制器。统计随新会话清零。

| 统计项 | 含义 |
| --- | --- |
| intervals、window | 会话内有效间隔总数及滚动窗口样本数，窗口最多 1024 个 |
| p95_ms、p99_ms、max_ms | 最近窗口的两个分位数及会话最大间隔。使用 PICO 驱动接收时间，排除重复帧、跨代、画布暂停及卸力间隔 |
| over_limit、limit_ms | 有效间隔严格超过上限的次数，当前上限为 60 ms |
| max_delivery_ms、stale_frames | 已接收帧从 PICO 驱动到 Adam 进锁校验时的最大本机延迟，以及时间戳超出有效范围而被拒绝的帧数 |
| timeouts | 已有输入超过时限的事件数，连续静默只计一次。即使没有下一帧也能检测，触发卸力后不把卸力时间计入帧间隔 |

接管后，输入年龄一旦超过 60 ms 即取消本次握持，不能继续推进旧目标。在反馈、供电及写通道正常时，仅允许保持上次成功目标至上次收帧后 120 ms 的判定点。

- 短时恢复且仍为同一跟踪空间时，状态为 hold，原因可能为 input_gap_regrip。**双手松开握把和扳机再双握即可**，无需重新 X+A。一直握住不会自行恢复。保持包仍施加增益，实测关节可能继续接近上一成功目标。
- 若输入仍未恢复，达到 120 ms 后首次检测即清除标定并卸力。已过期的到达帧、丢失跟踪、切换连接或空间等仍直接取消标定。卸力完成后须重新 X+A。60 ms 写入断档保护优先，不能用保持窗口延长。
- info.input_stats.limit_ms 为运动截止年龄，release_ms 为持续静默的卸力判据。last_timeout 记录首次失效现场，release_events 中另记实际卸力判据。静默卸力事件的 timeout 记录首次超时，若同源新帧在卸力过程中抵达，还会补充 next_sequence、收帧间隔 gap_ms 和本机延迟 delivery_ms，不接纳运动指令。调度和采样可能使检测时刻晚于判据。

新诊断字段、基准结果及验收方法见 [遥操时序复盘](TELEOP_TIMING.md)。

72 Hz 下平均每帧约 13.9 ms。连续缺 3 帧会出现约 55.6 ms 的间隔，再叠加本机转发和调度延迟就可能触发超时。连续缺 4 帧约为 69.4 ms。间隔还会受到最新帧合并的影响，不能直接换算成 Wi-Fi 丢包率。若出现反复超时，先区分输入间隔、DDS 延迟与写线程超时，暂停接通测试，保留统计再决定如何调整。

## 模型与保护依据

- 对照[关节表](https://wiki.pndbotics.com/robot/body_joint_motor/)、[厂商手臂例程](https://wiki.pndbotics.com/robot/arm_control/)和本机 arm_control_config.json，零基下标左 17–23、右 24–30，顺序均为 shoulderPitch、shoulderRoll、shoulderYaw、elbow、wristYaw、wristPitch、wristRoll。另 17 轴保持首次接管姿态，接管前校验 31 轴状态、限位和速度。
- 可视化 URDF 缺腕滚转。采用 pndbotics/pnd_mujoco 的 adam_pro.xml（84873eb3）躯干至腕滚转轴的七轴变换，关节边界取控制器 adam_sp_pro URDF 和 joints_info 的交集。按标定时头显水平朝向对齐前、左、上坐标，双握锁定手柄和腕中心。手柄相对旋转变换到躯干坐标后作用于起始腕姿态。
- 复用 adam-studio 的阻尼思路，位置与转角联合求解，正则项 0.00005，以 0.105 m 掌长加权姿态。肩偏航与肘屈曲作为软约束，在伸直处引导屈肘。目标按可达半径投影，关节饱和时重解。跟踪点是腕中心，未标定掌心 TCP。commanded_ik_error_mm 仅反映指令正解与目标之差。
- 沿用 adam_follow 的单次局部位移范围 0.18 m。腕中心不越过同侧肩安装平面（距中线 0.165094 m）。单次采样跳过一掌长或腕滚转单侧限位 0.907 rad、累计相对转角超过 90° 时要求重握。最大腕倍率 0.6 在 90° 时接近单轴活动范围，仍受逐轴限位约束。以上为工程约束，不能保证防碰撞。
- [#1001 的实测记录](https://github.com/4paradigm/phanthymotus-driver/pull/1001#issuecomment-7982819369)给出 306 个静止样本峰值 0.11042 rad/s、500 个 LowState 样本最大年龄 54.5 ms。采用静止门限 0.15 rad/s、反馈上限 150 ms，重复 tick 不刷新。已发过该 tick 时只维持上一成功姿态，记入 ik_stats.feedback_holds。新反馈通过偏差和时效检查后才可继续，不补步。PAC 以 2 Hz 轮询，最多接受两个轮询周期内的完整样本。现场仍需核验负载下的抖动和延迟。
- 单一 LowCmd 线程按名义 50 Hz 运行，实际频率受调度和 DDS 影响。每关节上限 0.5 rad/s，每次最多积分 20 ms。沿用已发目标相对实测角的最大允许偏差 0.15 rad。已发目标越限立即停发。新目标预计进一步扩大偏差时，从 0.09 rad 起降低该次双臂步长上限，预计超过 0.12 rad 则保持上一成功目标。连续同轴阻挡达到 300 ms 记为 tracking_stalled，开始受控卸力。减小偏差的反向步可通过。PICO 输入及写循环另设更短的 60 ms 时限，约三个输出周期、四个 72 Hz 输入周期。每帧最多推进一次。
- 2026-12-21 手部预接触测试在约 40% 和 43% 出现右手异常，故上限收至前一档 30%，默认禁用。5% 扳机死区和 30% 上限需现场空载复核，不能据此认定夹持力安全。

## 停止、故障与验收

- 接管前的输入超时会清除按键计时和接通资格，保留已建立的水平朝向。需收到新鲜的双握把松开帧才能重新双握。接管后（含松握保持）见上方输入中断规则。正常结束、失跟踪、连接或空间切换、其他无效输入、手部链路失效均清除基准。已接管时按原驱动在约 1.5 秒内把腰、颈、双臂 Kp 降至 0，保留腿部增益及 Kd。末帧写入成功才结束发送。退出没有自动回原点动作。
- 异步 IK 超过 20 ms 计入 over_budget。取解和写前均按该解的原始输入检查 60 ms 时限，新包不为旧解续期。求解未完成或单次结果过期时保持最近写成功的姿态，恢复有效解即可继续。不会补发中间目标。写线程自身的采样组包超预算仍拒发该次新运动包。
- 从首个未获服务的请求开始，持续没有有效解时，按允许偏差除以速度上限设定跟随中断窗口，当前为 300 ms。单个任务一直未返回记作 ik_worker_timeout，持续无可用结果记作 ik_no_valid_result。两者都会卸力，完成后需重新 X+A。该窗口是驱动工程估计，不改变单帧输入或反馈的有效期。详见[时序复盘](TELEOP_TIMING.md)。
- info.release_events 在卡片实例内保留最近 32 次卸力及停发记录。按 reason、limit 查看首次原因和判据，若卸力中再失败，查看 error 和 error_limit。input_age_ms 为记录时最新帧年龄，断流判据另见 limit.age_ms。last_ik_ns 是最近通过校验的求解完成时刻，last_written_ns 是触发前最近成功写入回执时刻。时间戳均用本机单调时钟。末帧写成功才回填 terminal_written 和 completed_ns。peak_arm_speed_rad_s 是卸力写入期间观测到的手臂最大绝对角速度，terminal_measured_q 是末帧采样的 14 轴实测值，均无法代表末帧后的运动。
- 反馈无效、急停或供电不确定、严重跟踪偏差、实际写入断档或 DDS 写失败时，停止输出并保留资源。**release_uncertain 为 true 时不得假设已经卸力。** 先按现场流程确保安全，排查 first_fault、reason 和 last_limit，重新确认悬挂静止、供电正常及独占。
- **单纯 write_loop_stalled 且尚未开始卸力时，首次显式 stop 就可能发送一帧真实 LowCmd。** 其他故障首次 stop 关闭输入并报告未确认，满足恢复条件后再次显式 stop 才尝试末帧。要求 LowState tick 前进、反馈新鲜、全身静止且状态有效、写入器匹配，使用当下 31 轴实测姿态和上半身零 Kp，不续发旧轨迹。条件不满足或写失败时仍保留控制权占用。
- 接管过的会话结束后，核对 terminal_written 为 true、lowcmd_active 和 release_uncertain 均为 false。Y+B 后 reserved 仍为 true，显式 stop 成功才归还软件资源。terminal_written 表示本地 SDK 接受了末帧，需另行确认硬件状态。重新 start 前保存 info，以免丢失诊断。
- info 的 writes、hand_writes 表示本地写成功。last_output 保存最后一次成功写出的 14 轴目标、对应实测值、时间、手部位置目标及暂停、重握、卸力标志。DDS 写成功不表示硬件到位，反馈中 physical_confirmed 保持 false。
- 待验收项包括镜像与画布发现、真实 ROS 频率和延迟、真实 31 轴静止与接管、双臂方向和腕姿态、握把重接、接通期间双扳机、Y+B、断流与恢复、正常卸力和控制权归还。故障及急停测试先制定现场保护和恢复流程。

## 离线复现

在仓库根目录执行。常规测试使用模拟时钟、输入及写入器，PICO 端使用仓库实际编解码代码。厂商模型对照仅在传入 ADAM_PRO_MJCF 并安装 MuJoCo 时运行，左右臂各随机取 100 组关节角比对位置、姿态和雅可比。

```bash
python3 -m pytest -q pndbotics/adam tests/test_adam_driver.py tests/test_teleop_contract.py tests/test_common_lifecycle.py tests/test_control_rotation.py
python3 -m pytest -q tests/test_dockerfile_copies.py -k adam
ADAM_PRO_MJCF="$HOME/Desktop/adam-studio/vendor/adam_pro/adam_pro.xml" python3 -m pytest -q pndbotics/adam/test_adam_teleop.py
```

## 导出故障前记录

操作结束、确认现场安全后，在 Adam 驱动所在主机调用一次原有 info，额外传入布尔参数 include_trace。下例只查询本地 MCP，将响应写到调用端文件。普通 info 和 ROS 状态消息不携带轨迹。

```sh
curl -fsS http://127.0.0.1:15722/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"teleop_control","arguments":{"action":"info","include_trace":true}}}' \
  | python3 -c 'import sys,json; print(json.load(sys.stdin)["result"]["content"][0]["text"])' > adam-teleop-fault.json
```

fault_traces 保留最近两次异常，每次最多 150 个采样周期（名义约 3 秒），通过 trace_ns 与 release_events 关联。记录在卡片进程内，stop 或再次接管不会改写原快照，重启前请导出。取样或写入前即失败时没有该次写入回执，以事件判据和最后可用样本为准。

- cycles 中 previous_q 为上一成功目标，measured_q 和 measured_dq 为本次反馈，ik_q 为本代有效候选，written_q 仅在写成功后填充。数组按 17–30 排列，右肩俯仰在数组下标 7。axis 和 held_axis 用全身零基编号。
- error_rad 比较 previous_q 对应的全身目标与当前反馈，held_error_rad 只看其余 17 轴。grips 为左右握把，engaged、paused、lead_hold、releasing 和 generation 用于区分保持原因。mode_pr、arm_modes 来自反馈，缺失时为空。
- received_ns、callback_ns、decoded_ns、admitted_ns 分别对应本机收帧、进入回调、完成校验、持锁接收。source_ns 是设备时间，只比较同源差值。feedback_ns 是最近 tick 变化的本机观测时间。write_ns 取成功 Write 调用前的最终检查点，interval_ms 为相邻成功包的写前检查间隔，dds_call_ns 记录进入本地 SDK 前的单调时刻，dds_duration_ns 为调用时长。不能从软件时间戳推断电机实际执行时刻。
- feedback_hold 表示反馈 tick 重复时保持上次目标。packed_error_rad 比较组装后的 31 轴 q 与待发目标。elbow_kp 是右肘写入增益。takeover_packet 与 previous_terminal 分别保留本次接管首包和上次已确认卸力末包的 q、kp、kd 与模式，缺失时为空。软件回执不代表电机执行确认。
- lowstate.attempts 保留故障前最多 128 次轮询。用 received_ns 减 start_ns 看读取耗时，end_ns 减 received_ns 看更新耗时，对照 lock_ns 与 cpu_ns。started_ns 非空表示冻结时有轮询尚未结束。error 区分空读、读取异常和缓存更新异常。elbow_q、elbow_dq、elbow_tau_est 对应右肘。publisher 是 DDS 发布端句柄。这里的 source_ns 对应 cycles.dds_source_ns，按同一发布端比较差分，不能与主机单调时钟直接相减。
- wake_late_ns 为写线程相对计划唤醒时刻的迟到量。writer_lock_ns、pack_ns、prewrite_lock_ns 分别为首个写锁等待、组包、写前复核锁等待。cycle_ns 和 cycle_cpu_ns 是从持锁开始采样到写前复核的墙钟与线程 CPU，已包含其中的组包及复核锁等待。write_loop_stalled 若在采样前触发，最近一行可能仍是上一成功周期，以 last_limit 为准。

# Adam Pro · Standing 画布实验

适用现场为 Jetson 10.10.20.126、NUC 10.10.20.127、PndControl V1.4.0、Traditional MPC Stand。这个实验会向厂商发送真实上身参考。新版尚未通过带运动的画布闭环验收。请使用独立测试画布，停止其他动作和自动化，保留可靠悬挂、防转保护、净空和现场急停监护。**开启厂商接收本身就可能摆臂和张手，发生在第一帧之前。双手须空，人员远离机器人。**

## 当前现场的增量更新

已有 release.261225.75fa120 镜像和接收者修复时，使用 [双轴部署及回滚说明](standing_deploy/dual/README.md)。在 Adam 驱动目录执行 `python3 standing_deploy/dual/build.py ~/Downloads/Adam-Dual` 可生成配套包。保留已有证书和网络配置。下文全量部署和回退只适用于从旧开发者驱动开始的安装。

## 全量部署

本包由 PR 的源代码和对应的 Adam CI 镜像版本生成。仅拉取通用驱动镜像会沿用默认配置，无法替代双机部署。Jetson 的 compose.yaml 在启动时设置 ADAM_HEAD_BACKEND=standing_mpc 并挂载本机证书。保留默认部署的原有行为，开发者模式仍需单独允许全身接管。

只在原画布和执行器全部停止、已退出遥操时切换驱动。实验镜像保留原卡名和地址，停用原臂、手、腰、头部直接控制及移动卡。需要这些功能时先回滚。无需修改厂商服务、DDS 或 Agent Core。

1. Mac 解压到私有目录。进入解压目录后执行下列命令。需要已有 SSH 主机记录和支持 -addext 的 OpenSSL 3。该命令校验文件、在 Mac 新建专用证书，并将两端程序及各自密钥分别复制到两台设备的 ~/adam-standing-canvas。没有自动部署或遥操操作。请勿分享运行过 prepare.sh 的目录或把密钥放进镜像。重新传输时沿用同一解压目录。

       bash prepare.sh

2. NUC 在已安装 ROS Humble、厂商 SDK、CycloneDDS、grpcio、protobuf 和有日志读取权限的原账号下执行。后台进程只在本机 Domain 0 使用 ROS 2，无需交互式终端。先确认没有重复运行，启动一次即可。重启电脑后需重新启动。

       cd ~/adam-standing-canvas
       nohup bash run.sh >server.log 2>&1 </dev/null & echo $! >server.pid
       tail server.log

   日志应出现 listening 和 46576。进程只接受来自 Jetson 的双向证书认证连接。启动脚本只为这个 NUC 进程选择已安装的 rmw_cyclonedds_cpp。画布、厂商进程和 SDK 网卡配置不变。勿把此端口转发到其他网络。NUC 的 eth0 用于被动 DDS，ROS_LOCALHOST_ONLY=1 仅在该进程中设置。

3. Jetson 在原 Adam 容器仍存在时拉取指定的 PR 镜像，再切换。需要可访问镜像仓库。此包针对已核对的 Pro 现场镜像和挂载。不要在其他机型直接使用。

       cd ~/adam-standing-canvas
       bash deploy.sh up
       docker logs --tail 60 embodied-pndbotics-adam

   部署脚本使用 CI 镜像内的 Pro 配置。原容器会被停止并以 embodied-pndbotics-adam-before-standing 保存，回滚不依赖已消失的临时 Compose 文件。实验容器不会在主机重启后自动恢复。检查 Standing profile、Domain 0 DDS 读取和原 MCP 注册。画布 ROS 2 仍用 Domain 42。刷新画布，重加存在旧缓存的卡片。

## 一次实验

1. 连接 Adam camera_head → VOP → Navi，Navi 的 head_cmd 只接 Adam head_servo，不接底盘。实例后端固定为 standing_mpc。无需勾选额外许可或在终端输入确认文字。后端须匹配驱动启动配置，无法在持有写入器的进程中热切换。该实例只允许一条输入。
2. 启动画布。用 head_servo 下拉框选 tracking_status 并点执行。查看 standing.phase。约 3 秒的发现完成后，waiting_retarget 表示已在监听新事件。此时没有运动发布者。不要在监听前开启厂商接收。
3. 每次重启画布，重新用 Navi 的 list_visible_objects 核对 VOP 的目标 key。执行 rotate_to，target 填该 key，actuator 选 head，continuous 设 true，search 显式设 false（留空可能触发搜索）。可在接入前准备 Navi，head_servo 会丢弃此前输入。
4. 由现场人员按已验证的厂商操作开启 Retarget 接收。等待 settling → ready，确认双臂、双手和站姿正常。确认监护到位后在 head_servo 手动选 follow 并执行一次。仅此步允许创建本机 /joint_states 发布者。对齐完成后进入 tracking。开始与恢复只放在画布动作枚举中，不列入当前 Agent Core 的模型工具。MCP 无法辨别直接 API 调用者的身份，请限制本机及画布访问。
5. 仅用固定目标、小偏移，画面中无人，核对 tracking_status 中的 profile 和 range_deg。兼容档保持在相对起点 0 至 +5° 的偏航区间。正向对应 Navi 的正 wz。超出范围不会继续转动。先核对实测变化方向、双腿平衡、其余关节和抖动，再考虑下一次实验。查看 standing.actual_deg、target_deg、writes、input_seq、fault。写入计数不能证明 MPC 采纳或电机已动。
6. pause、零速或视觉输入到期时冻结最后的参考角，仍持续发布保持参考。resume 后仅采纳新指令。目标丢失后不搜索，重新出现需要新鲜检测。结束时选 end_follow，确认 phase=finished，Navi 执行 stop_navigation，现场按厂商流程退出遥操，核对 retarget end、Stand 和实际站姿，再停止画布。结束不会自动转回起点或切换厂商模式。直接停止画布也会请求停发，仍需独立确认退出。
7. 若链路断开、反馈过期、急停或接收者消失，会停止本程序输出，不自动重拨或恢复旧目标。发生异常时由现场监护按厂商应急流程处置，不能依赖软件停发来保证机身静止。确认已退出接收、站姿正常并排除原因后，停止并重新启动测试画布，以新会话重新接入。

## 接入诊断

NUC 在静稳后用同一次 ROS 图查询检查 /joint_states 的订阅者。接收者尚未出现、名称或可靠性尚未解析时，在已有 3 秒接入窗口内继续观察，不延长窗口。等待中仍检查接收会话、反馈、急停和中止。仅接受唯一的 adam_joint_state_subscriber 且可靠性为 RELIABLE。其他发布者、多个接收者或明确不匹配的端点会阻止接入。进入 ready 后锁定端点，消失或更换即停止，不重新绑定。

日志里的 inspection 记录接入前 ROS 图，receiver_discovery 按变化记录节点名、命名空间、消息类型、可靠性和 GID。若一直未就绪，先查看这些记录及 output_stopped。看到 /robot_states 反馈或已知节点名本身不能证明接收已开启，也不能替代 follow。

## 记录与回滚

NUC 每次连接产生 ~/adam-standing-logs/standing-*.jsonl。可按时间对齐 sample 的 reference、existing_cmd 和 lowstate，单位 rad，publish_ns 为本地发送前后系统时间，source_ns 为 DDS 源时间。记录频率高，长时间试验前检查磁盘。output_stopped 先记录停发，result 按后续日志区分 user_stop、vendor_exit、receiver_lost、link_lost 和 control_fault。仍可能有 late_end。release_confirmed=null 表示程序无法独立证明交权。请保留异常前后的完整文件。

在 Mac 归档时执行以下命令。

    scp -r pnd-humanoid@10.10.20.127:adam-standing-logs ./
    ssh pnd-humanoid@10.10.20.126 'docker logs embodied-pndbotics-adam 2>&1' >jetson-standing.log

确认已停发、退出厂商接收且画布已停后，在 Jetson 执行回滚。

    cd ~/adam-standing-canvas
    bash deploy.sh rollback

在 NUC 确认进程名含 adam-standing.pyz 后停止本次后台进程。不要停止厂商进程。

    cd ~/adam-standing-canvas
    ps -fp "$(cat server.pid)"
    kill "$(cat server.pid)"

原容器启动后刷新画布，删除或停用实验连线。不要让旧画布自动重启跟随。

## 接入静稳判据（2026-12-28 修订）

真机进入遥操时，厂商会先调整肩肘到中性位，同时可能小幅调整腰和踝。旧版把 0.08594°（STILL × NOMINAL）的“单周期对齐预算”拿来限制整个切换期相对接入前 anchor 的累计变化，并把任何一次超过 STILL 的瞬时速度永久记为 failure，导致 1.084 s 的踝关节瞬时调整就中止接入。修订后：

- **切换期（尚未 lock）**：允许厂商自主调整上身与腿；不再用 anchor 的累计偏差判定。每个采样须满足全 31 轴 |dq| 与两路位置差分速度均 ≤ STILL=0.15 rad/s 才算静稳。超过 STILL 但 ≤ SWITCH_SPEED=1.0 rad/s 的瞬时调整不记为 failure，只清空静稳窗口，等它停下来再重新计满 QUIET=0.5 s。> SWITCH_SPEED 的单采样速度或连续 > STILL 超过 MOTION_LIMIT=1.0 s 仍立即 blocked_rate。肩/肘 6 轴在中性位 ±11°（原 1° + 10°）内，且静稳窗口成立，才进入 candidate。
- **lock 后**：以锁定时捕获的姿态为基线，19 个上身轴相对捕获姿态偏差超过 ALIGN=10.08594°（原 0.08594° + 10°，只作切换/接入后的姿态偏差容许范围）→ wait_offset。静稳窗口内部的姿态变化仍用独立的、原来的 **WINDOW_DRIFT = STILL × NOMINAL = 0.08594°**（窗口内 max-min），用于识别持续慢漂（例如颈部 4°/s）；两者不混用。等待 follow 期间出现可恢复的 wait_motion/wait_offset 不再 control_fault，仅回到 settling，窗口重新满足后再次 ready；grant 保留。
- **preflight** 只做硬件/通信/急停/状态码/限位等硬检查，不再对单帧 dq 施加 STILL 门槛（该判断统一由 Transition 的静稳窗口承担）。`track` 的 `stable` 与首次发布前检查同样改为等待 candidate。
- **首次发布参考**取同一拍实测 `aligned(state["q"])`，`Neck` 原点为实测角；回放中与同拍实测完全一致（0° 差）。
- 按现场要求，保护性角度阈值 +10°：NEUTRAL 1→11°，ALIGN（接入后姿态偏差）0.08594→10.08594°，LEAD 5→15°，TRACKING_ERROR 10→20°；静稳窗口内部 WINDOW_DRIFT 保持原 0.08594°，不回退为 10°。机械限位 ±60°、当前 dual_small 行程 ±5°、dual 行程以及速度/加速度上限未改。`motion.py` 的跟踪误差异常消息改为读取实际 `TRACKING_ERROR`（20°）并打印触发时的实际偏差。

离线回放 `~/Downloads/adam-ankle.jsonl.gz`（头部 pitch 40°、672×376，仅日志数据，非真机验证）：

- 修改前（32193f57）：1.084 s 读到 `dq.anklePitch_Left=-10.07°/s, dq.anklePitch_Right=-11.69°/s`，`retarget entry speed outside settle envelope`，未进入 candidate。
- 修改后（WINDOW_DRIFT 恢复 0.08594°）：1.084 s 记为 wait_motion；1.573 s 最后一次超 STILL；0.5 s 窗口在 **2.4317 s** 成立并 candidate → lock/capture 2.4319 s（3 s 截止内约剩 0.63 s），2.4645 s 首次发布；首个 reference 与同拍实测 19 轴差 0°。
- 持续 4°/s 颈部漂移（每拍 0.0698 rad/s，低于 STILL）不会进入 candidate；停止后在安静窗口结束后重新 candidate。
- 既往成功日志 `standing-1798425885506269500.jsonl`：candidate/capture 1.8205 s（与原版 1.821 s 相同），首次发布参考同样 0° 差。
- 既往 59.565 s 等待 follow 时踝 0.266→0.503 rad/s 的瞬时调整：旧 preflight 会中止；新判据下不超过 1.0 rad/s 上限、持续 < 1 s，可恢复。

## 实现和验证边界

- Jetson 复用原 motus.control/1、ControlSink、实例隔离、生命周期和限速。300 ms 从 Navi 收到检测起算，未覆盖相机及 VOP，capture_time_verified=false。现有现场 Navi 协商为 10 Hz、200 ms TTL。跨机使用单会话 TLS 1.3、序号、单调时钟对齐和最新值，约 50 Hz 心跳。截止时间不延长，500 ms 心跳失效时退出，检测到断开则立即停发。
- NUC 读取 Stand、PAC 和已有 DDS 状态。识别新 retarget start 后，允许实测肩肘向中性位调整；短暂超过静稳速度的调整只重置静稳窗口，不中止任务（详见下文“接入静稳判据”）。连续 500 ms 静稳后锁定，ROS 匹配后再核对新反馈。仅发送 19 项身体参考，非颈部 17 项不变，不填腿、高度或手指。两个主机均不创建 LowCmd 或 HandCmd 发布者。切换前后手指行为由厂商决定。
- NUC 以 100 Hz 生成参考。默认 legacy 的 Yaw 为接入后起点至 +5°，总角度仍受 ±55° 限制。Pitch 默认锁定，仅离线验证了双轴，单独完成现场验收前保持关闭。参考速率上限来自实测 5°、2 秒五次曲线的 4.6875°/s 峰值，起步限制加速度，反向按加速度减速，若上游限速仍给出旧符号则先归零。零速直接停止积分，位置保持连续。未做时延增益补偿。
- 真机记录 1798194542294629769 对应 standing-arm-settle。实测 4.5751°、回程残差 0.4704°、T50 约 168 ms。历史结果仅支持该次 Yaw 往返。170 ms 纯延迟敏感性回放在限速下出现约 0.797° 的参考差，无法预测真实闭环稳定性。新链路带载时序、闭环超调、Pitch、断流后的厂商保持和实际交权仍须现场核实。

## 双向控制与观测

dual_small 使用起点附近两轴 ±5°，dual 使用绝对 Yaw ±55°、Pitch ±45°。保持 [厂商颈部范围](https://wiki.pndbotics.com/robot/humanoid_robot/) 内的原驱动主动边界。完整档每轴 12°/s、45°/s² 为待实测的工程初值，低于原 0.5 rad/s 速率上限。按 168 ms 估计约 2° 延迟差，满速反向的理想刹车距离约 1.6°。这两项不替代实际闭环验证。临近边界按剩余距离减速，反馈提前量 15° 和异常跟踪差 20°（原 5°/10° 按现场要求 +10°）独立于行程设置。两轴均以零速立即保持，不向编码器位置回跳。

离线复现时，将仓库根和 Adam 目录加入 PYTHONPATH，执行 `python3 standing_deploy/replay.py 上周Yaw.jsonl 历史Navi.jsonl 本轮画布NUC.jsonl 输出目录`。历史输入回放不含视觉反馈。闭环模拟采用延迟和摩擦假设，不能替代 MPC 或真机验收。

## 从同一提交生成部署目录

在 pndbotics/adam 下执行以下命令，将最后一个参数替换为该提交的 Adam 构建版本。输出目录须不存在。始终使用同一提交的 NUC 应用和 Jetson 镜像。

    python3 standing_deploy/package.py ~/Downloads/Adam-Standing-Canvas-PR release.YYMMDD.hash

不要重新分发执行过 prepare.sh 的目录，里面有两端专用的私钥。

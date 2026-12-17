# A3 Ultra 双臂遥操部署与验证

A3 的[两张卡片](README.md#画布操作)使用 T3D0 双臂跟踪，每臂控制 7 个关节。[示教适配器](teaching.py)继承[公共工作台](../../common/skill_workbench/)的服务，复用动作包校验、草稿和技能存储。[A3 页面](skill_workbench/workbench.html)保留录制改名、覆盖和删除确认以及试运行倍速。已保存技能按名称选择，每次执行均需确认，预览时确定倍速，回放中保持不变。

## 发布与更新

- ADU 只更新 A3 镜像，保留 G1、PICO 和宿主 ROS 环境。HDU 的 [15743 转发自启服务](../../scripts/a3-pico-forward/README.md#hdu-开机自启) 独立维护，更新前先断开头显。仓库 `build.sh` 配置了 registry 时会推送镜像。
- `config.yaml` 默认只读 `preview`，保留输入、反馈和 FK/IK，不创建手臂命令发布者。仅在[已核验授权的实机部署](README.md#部署权限与现场验收)中显式配置 `A3_TELEOP_MODE=live`。镜像升级时保留该机专用配置，启动后先核对 Control 的模式。
- 实机启动和运行期间检查 MDU 服务、`GetAction`（MOTION / RUNNING）、三路急停和外部臂命令。不检查或启停 `humanoid_policy`。启动脚本按宿主消息定义生成并校验 `joint_msgs`，缓存默认在容器 `/tmp`。订阅失败报 `pnc_raw_monitor_unavailable`，预览和其他卡片仍可用。
- 同一驱动中的 `arm_control` 和 `teleop_control` 共用一个锁文件。按全局 `arm_output_lock`、卡片 `plugins.teleop_control.arm_output_lock`、环境变量 `A3_OUTPUT_LOCK_PATH` 的顺序取首个非空值，默认路径为 `/opt/phanthy-motus/data/a3-arm-output.lock`。此锁只约束使用该文件的写入方。
- **单关节指令限速** 两张卡共用[回放限速](README.md#调整回放倍速)。仅在实际倍率超过 1 倍时允许达到 2.0 rad/s。原速和慢速回放、实时跟随与录制仍限 0.5 rad/s。移至起点始终限 0.1 rad/s。调度仍为 100 Hz。发布前再次检查相邻位置指令的时间间隔和截止时间。
- Control 的 `play` 需要文件名和显式布尔值 `execute=true`。先用 `inspect` 和 `start_difference` 检查，确认移至起点和回放的完整路径。Control 和 Teaching 的[预设倍速](README.md#调整回放倍速)均为 0.5～2 倍，省略 `speed_scale` 时为 1 倍，回放中固定。移至起点、折返与停稳等待会影响总时长。

### 实时跟踪时限

实时跟踪的手柄输入、关节反馈和逆运动学求解时限均为 300 ms，首个目标最多等待 300 ms。每个目标取原始输入、原始反馈和求解任务各自截止时间中的最早值。求解完成、收到新反馈或开始录制都不会给旧目标重新计时。无新输入时，双臂可能在剩余有效期内继续向最后一个目标移动。

保持 100 Hz 调度。已经发令后，单次调度间隔超过 30 ms 会停发。桥接进程沿用原始指令截止时间。回放前的起点检查仍使用 200 ms 内的反馈，回放发令仍要求关节反馈小于 150 ms，停发确认仍使用 200 ms 内的低速观测。

12 月 16 日两次旧版 `executor_target_expired` 的输入帧龄分别约 167.0 和 162.7 ms。按相同时间戳复现，统一时限后分别余约 125.4 和 137.3 ms。

### motion_player 自动启停

先按[部署权限说明](README.md#部署权限与现场验收)核对 ADU 到 MDU 的受限授权。管理请求固定为 MDU 本机 `127.0.0.1:50080` 上的 `stop_app` 和 `start_app`，SSH、服务状态探测和 `GetAction` 使用同一 `rpc.mdu` 地址。宿主机必须已信任对应主机密钥。

实机桥接进程在独立线程上探测 MDU 的 56444 端口。每次探测超时 200 ms，结束后等待 200 ms，与耗时较长的 `GetAction` 轮询分开。只有明确拒绝连接才作为端口已关闭的证据。探测开始后满 500 ms 即失效，读取状态或更新急停反馈不会延长有效期。这个期限也约束已排队的指令。无法验证时停止发令，外部双臂指令仍需满足 1 秒静默检查。端口探测本身无法确认设备身份。

| 时机 | 服务行为 |
|---|---|
| 启动驱动、注册卡片、预览模式或同一会话重复 `start` | 不切换服务 |
| 已连线的 Control 首次有效 `live` 启动 | 若服务正在运行则自动关闭。若已关闭则直接继续启动 |
| 实机启动失败 | 仅尝试重新开启本次启动关闭的服务。原本已关闭的服务保持关闭 |
| 松握暂停、结束录制或回放完成 | 保持关闭，遥操会话继续 |
| Teaching 的「停止动作」 | 结束双臂控制，保持服务关闭。由 Control 停止时开启 |
| 成功启动的实机会话收到 `stop` | 确认双臂停稳并释放控制权后自动开启服务，**即使启动前服务已关闭** |

**未确认停臂时不会自动开启服务。** 若出现 `arm_stop_unconfirmed`，先在现场核实停稳情况。若停臂已确认但服务重开失败，检查 MDU 连通性与受限授权后，再次执行 Control 的 `stop` 即可重试开启。

现场 `stop_app` 曾用时约 4.1 至 5.2 秒，56444 端口可能提前关闭。关闭成功需要管理接口回执和端口关闭两项确认。开启时若回执丢失但端口已恢复监听，按已开启处理。管理请求最多等待 12 秒，含 SSH 连接的外层等待上限为 15 秒。

### 双臂断流和停稳回执

桥接进程收到 `arm_stop` 后，先在写入线程销毁当前 ROS 发布者，停止位置指令流，再等待停发后源时间戳向前推进的双臂反馈。需要同一代的 14 个关节速度连续低于 0.05 rad/s，且末次观测跨过 30 ms 窗口。最多等待 400 ms。未确认时报告 `arm_stop_unconfirmed`，下一轮只有在重新取得控制权后才能创建新发布者。

成功停发时，`last_stop.peak_reference_rad_s` 记录本次控制期间按发布前时间戳计算的最大单关节指令变化率，`peak_feedback_rad_s` 记录收到的有效双臂速度反馈峰值。缺少相应样本时返回 `null`。`max_joint_velocity_rad_s` 仍代表停发确认时末个反馈样本的最大关节速度。三者均以 rad/s 计。

若销毁发布者或等待反馈时抛出异常，桥接进程会用原请求的 `seq` 返回 `confirmed=false` 和 `arm_stop_failed` 原因，保留此前的写入错误。父进程仍保留输出锁。回执缺失时保留原有的通信故障和超时处理。

[AimDK 关节控制说明](https://open.agibot.com/docs/aimdk/a3-ultra/v3_3/dev_guide/07-01-motion_control)描述位置流和状态话题。断流回执的语义限于已停发和已观测到低速，不保证固件已清空目标或立即刹停。

## 双卡实机测试记录

### 2026 年 12 月 17 日 · A3 Ultra 正常回放

现场部署标识 `a3-016`（取自同机 ADU 容器命名），提交 `a66d6488`，实测镜像 [`release.261217.78ad891`](https://github.com/4paradigm/phanthymotus-driver/pull/815#issuecomment-7793551049)。现场操作员确认测试完成。下表按约 2.5 秒一次的 Control 查询记录，时间为首次采到终态的北京时间。动作 ID 仅列末 8 位。

| 时间 | 动作 ID 后缀 | 倍速 | 帧进度 | 停止回执中的最大关节速度 (rad/s) |
|---|---|---:|---:|---:|
| 14:36:46 | `ae7ded8b` | 1 | 2010/2010 | 0.02198 |
| 14:38:16 | `633d3807` | 2 | 2010/2010 | 0.03663 |
| 14:44:14 | `630418df` | 1 | 1529/1529 | 0.02198 |
| 14:45:59 | `a8debf6c` | 2 | 2010/2010 | 0.03663 |

四次均返回 `replay_completed`，停止回执为 `last_stop.confirmed=true`、`last_stop.write_error=null`，输出为 `output_active=false`。采样时 Control 会话仍在，`motion_player` 处于停止状态，`authority_released=null`。

手动遥操期间另有一次 `input_stale` 和两次 `target_unreachable_or_not_converged`。其中一次导致录制在 2010 帧结束，表中帧数按保存的轨迹计算。

### 2026 年 12 月 16 日 · 现场操作员确认的早期版本结果

- **跟踪与原速试运行**　[`release.261216.210fea7`](https://github.com/4paradigm/phanthymotus-driver/pull/815#issuecomment-7757048864) 的 300 ms 实时跟踪测试通过。运行容器内两项时限均核实为 300,000,000 ns。项目重新启动后，Teaching 一次 1 倍速试运行完成全部 2099 帧，录制时长约 21.03 秒。Control 和 Teaching 均报告完成，输出已释放。该镜像尚未包含 Control 直接回放的确认选项。
- **后续功能测试**　Teaching 2 倍速回放、启停智能控制时的 `motion_player` 自动交接以及 Control 直接回放的「确认执行」均通过实机测试，其他已测试卡片工作正常。现场反馈未逐项记录这些测试的镜像标签。

## 离线模拟数据

**停止异常回执修复的离线回归**　使用生产回放和总线代码、内存管道及模拟 ROS。正常结束返回 `replay_completed`。停稳回执已确认时，末帧过期返回 `arm_command_expired`，末帧发布失败返回 `arm_command_write_failed`。停止抛出异常时，父进程收到原序号的失败回执，回放返回 `arm_stop_unconfirmed` 并保留输出锁。末帧过期与停止异常同时发生时，回执还保留过期原因。

后续现场复测分别记录回放中指令过期和末帧写入失败时的设备、镜像、动作 ID、故障帧、回放结果、停止回执、现场停臂观察及 Control 停止后的交权与服务状态。

使用 A3 执行器、回放调度器与 T3D0 正运动学，输出写入内存。模型每 1 ms 按 `q += (ref - q) × (1 - exp(-1 ms / τ))` 更新，停发后保持末次参考。停发后 14 轴连续 30 步低于 0.05 rad/s 计为模拟停稳。下表取最大单关节角度变化和左右掌中较大的端点净位移。模型固定腰部，忽略负载、制动和摩擦，结果不限制实际停止距离。

**跟踪**　从最后一次输入计时。11.4 秒内共注入 101 个已求解目标，两肩角为 ±0.12 sin(iπ/10) rad。输入间隔按 90、100、110、100、170 ms 循环 20 轮。反馈每 8 ms 更新，100 Hz 调度观测的帧龄 0、2、4、6 ms 各 285 次。连续输入期过期 0 次，断流各触发 1 次到期，过期写入 0 次。松握在最后一次发令后立即注入。

| 事件 | τ (ms) | 末次写入 (ms) | 停发 (ms) | 模拟停稳 (ms) | 角度变化 (rad) | 掌部位移 (mm) |
|---|---:|---:|---:|---:|---:|---:|
| 松握 | 40 | 0 | 0 | 89 | 0.007835 | 3.229 |
| 输入中断 | 20 | 290 | 300 | 330 | 0.046346 | 19.097 |
| 输入中断 | 40 | 290 | 300 | 330 | 0.048753 | 20.089 |
| 输入中断 | 80 | 290 | 300 | 358 | 0.054256 | 22.355 |

**旧版 2.0 rad/s 上限的回放模拟**　101 个轨迹点，间隔 10 ms，左肩和右腕反向每步各 0.005 rad，快轨迹为 0.010 rad。τ 为 40 ms，每 5 ms 调度，实际写入间隔均为 10 ms。峰值按相邻参考点计算，误差取写入时最大单关节偏差。末次写入从回放开始计时，模拟停稳和掌部位移从末次写入计算。

| 轨迹 | 写入次数 | 末次写入 (ms) | 参考峰值 (rad/s) | 最大误差 (rad) | 模拟停稳 (ms) | 掌部位移 (mm) |
|---|---:|---:|---:|---:|---:|---:|
| 1 倍 | 101 | 1000 | 0.5 | 0.022604 | 127 | 8.925 |
| 2 倍 | 52 | 510 | 1.0 | 0.045208 | 145 | 14.121 |
| 2 倍，250 ms 中断 | 26 | 250 | 1.0 | 0.045121 | 155 | 18.206 |
| 快轨迹 2 倍 | 55 | 540 | 2.0 | 0.090416 | 142 | 13.313 |

四组最小掌心间距均为 434 mm，仅表示两个参考点的距离。快轨迹下模型的 1 ms 差分峰值为 2.232376 rad/s，反映阶梯参考下的模型响应。该表沿用此前的测试输入和结果。当前 2.0 rad/s 指令上限的离线边界用例见[回放调度测试](tests/test_teleop_tempo.py)和[桥接发布测试](tests/test_teleop_bridge_live.py)。

**服务交接**　使用模拟的管理接口、端口及进程回执。启动前、等待关闭、Control 就绪、Teaching 停止、等待重开和结束后各注入一帧 JPEG、一份 XYZ 点云及转换后的 Core 数据包。两条服务请求各一次。内存队列完成 18/18 次 ROS 消息往返，丢弃 0 条，统计范围为进程内路由和序列化。

## ARM64 镜像体积与运行依赖

### 双卡镜像的依赖核对

同一台 ARM64 构建机上，各版本共用 `ros-base` 的 15 个基础层（镜像 ID `82d45949e7c3`）。按 `docker image inspect` 的 `.Size` 统计，主分支 `dd162890` 为 1,362,422,191 字节，优化前 `5a252f4e` 为 1,610,354,527 字节，优化后为 1,546,394,366 字节。增量从 236.45 降为 175.45 MiB。此口径与仓库压缩传输量、单层大小不同。

- [锁文件](requirements-teleop.txt)固定 Pinocchio 3.4.0 及其依赖，共 14 个包。Python 扩展动态链接 Coal、OctoMap 和 Assimp。CPython 3.10 的 CMeel Boost 要求 NumPy ≥2.2 且 <2.4，A3 容器从 1.21.5 升至 2.2.6。宿主 Jazzy 的相机中继有独立环境。
- 在安装层移除 C++ 开发文件及非运行符号，合并内容相同的动态库，保留所有加载路径。比对 125 个库路径下 ELF 的可加载节，地址、长度、标记和内容一致。构建不预生成数值包字节码。更新依赖时重新构建，避免就地改写硬链接。
- 只安装哈希锁定的二进制数值包。`pip check` 和镜像自检覆盖依赖、ROS 序列化、点云、图像、模型摘要、FK、子进程 IK 和回收。基础镜像仍为浮动标签，复测需记录镜像 ID。

### T3D0 本体模型

[裁剪模型](resource/a3_ultra_t3d0_arms.urdf)来自 A3_ULTRA_T3D0（源 SHA256 `051ac9ffc2fb6c66197fe0c220e474ec73bb5d889e085eba453965c395b8a99d`）。三腰、双臂及两个固定掌部共 19 个关节，40 组样本的 FK 与完整模型一致。T3D0 掌部相对腕部偏移 48 mm 且不旋转，旧 T2D5 为 80 mm 并有安装旋转。换模型后重新 X+A 标定，不复用旧四元数。配对与 TLS 保留。

- `solve()` 是严格完整目标求解，保留 1 mm/1 mrad 残差门槛及 0.35 rad 种子变化上限。连续性约束现参与求解迭代，而非只在求解末尾检查；仅修改 A3 求解器，不修改共享 CLIK 或 G1。
- 数值子进程使用 `solve_reference()`，采用共同插值比例维持双臂请求的相对推进。预览每轮至多 2 mm / 0.02 rad，实机跟踪每轮至多 4 cm / 0.25 rad。若局部求解失败，最多再减小两次参考步长。明确超出模型可达球的目标仍会被拒绝。

`accepted=true` 仅表示当前中间参考通过校验。`error_reference=bounded_reference` 时，position_errors_m/orientation_errors_rad 对应中间参考；`ik_diagnostics.reference` 单独保留原始目标、参考目标、插值比例、原始目标残差及 requested_goal_reached。不能将中间参考的成功解释为完整动作目标已到达。

实机跟踪使用连续指令种子，平滑时间 120 ms，腰部平衡微动容差 0.15 rad。预览从新鲜反馈推进。几何步长不保证无碰撞。

## 本地不联网自检

配置好依赖后在仓库根目录运行下列命令。镜像检查使用独立入口，避免启动相机中继或驱动。

```bash
python3 -m agibot.A3.teleop_selfcheck
python3 -m unittest discover -s agibot/A3/tests -p 'test_teleop_*.py' -v
docker run --rm --network none --entrypoint /bin/bash <本项目镜像> -lc \
  'source /opt/ros/humble/setup.bash && source /tmp/a3_ws/install/setup.bash && python3 -m agibot.A3.teleop_selfcheck --image'
```

## 分段时延与首故障事件记录

卡片 `start` 启动独立协调器、域 42/232 桥接和数值子进程。MCP 主进程只代理生命周期和状态。桥接事件经独立 socket 传输，日志走标准流。进程组异常退出后不会重放目标，查明原因后重启卡片并重新标定。

- `info.timing_trace` 位于协调器内存，普通快照显示最近 48 条，首故障冻结最多 192 条。每类耗时的 p50/p95 取最近 256 个样本，count/mean/max 为累计值。重新标定前保存 `first_rejection`、`first_fault`、`metrics`、`last_installed_result` 和 `reference_executor.first_fault`。
- `source_to_session` 从驱动收包起算。`feedback_receive_to_fk_end` 含反馈排队，`numerical_call_wall` 含 IPC。对照 `ik_child_wall/cpu` 和 `result_wait_for_poll` 可区分求解慢和消费迟。`source_to_install` 记录安装延迟，`reference_frame_gap` 记录帧间隔。仅在同机单调时钟可比较时计算跨进程时间。参见[指标说明](https://github.com/4paradigm/phanthymotus-driver/blob/5a252f4e07e20baf01769ecedc86ae793f02a9f3/agibot/A3/PICO_PREVIEW.md#L199-L214)。

在 ADU 读取一次诊断快照，分享时排除配对凭据和登录信息。保留技能、证书、配对和数据卷。

```bash
curl -fsS --max-time 15 http://127.0.0.1:15719/mcp \
  -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"teleop_control","arguments":{"action":"info"}}}' \
  | python3 -c 'import json,sys; reply=json.load(sys.stdin); payload=json.loads(reply["result"]["content"][0]["text"]); print(json.dumps(payload,ensure_ascii=False,indent=2))'
```

# A3 Ultra 双臂遥操部署与验证

A3 的[两张卡片](README.md#画布操作)使用 T3D0 双臂跟踪，每臂控制 7 个关节。

### 共用示教工作台

[A3TeachingPlugin](teaching.py) 与 G1、Kuavo 共用 [TeachingPlugin](../../common/skill_workbench/service.py) 的草稿管理、技能保存和动作包导入导出流程，动作包由[公共模块](../../common/skill_workbench/package.py)校验。

三款驱动使用[同一页面](../../common/skill_workbench/workbench.html)。A3 在 `presentation` 中启用 `manage_recordings` 和 `trial_speed`，支持录制命名、同名覆盖确认、删除确认和试运行前设置倍速。保存后可查看完整录制文件名、返回轨迹页或直接录制下一个技能。[页面测试](tests/test_a3_workbench.js)分别核对三款驱动的操作和请求参数。

运行已保存技能时，在 Teaching 卡片按名称选择 `asset_id`。`preview` 只检查并返回有效期 60 秒的 `preview_id`，不会移动双臂。每次 `run` 都需使用同一技能、同一请求倍速和本次预览编号，并明确确认活动空间、移至起点和回放的完整路径及双臂接管。换技能或改倍速后须重新预览。A3 不提供持久免确认授权，详见[示教测试](tests/test_teaching.py)。

握把手势与 G1 有相似之处。[A3 会话](teleop_session.py)逐帧检查输入来源、连接代次和标定代次，使用本次控制意图丢弃迟到的求解结果。G1 的接管依赖其 SDK 租约与预览流程。两套驱动分别负责自己的控制权交接。

## 发布与更新

- ADU 只更新 A3 镜像，保留 G1、PICO 和宿主 ROS 环境。HDU 的 [15743 转发自启服务](../../scripts/a3-pico-forward/README.md#hdu-开机自启) 独立维护，更新前先断开头显。仓库 `build.sh` 配置了 registry 时会推送镜像。
- `config.yaml` 默认只读 `preview`，保留输入、反馈和 FK/IK，不创建手臂命令发布者。仅在[已核验授权的实机部署](README.md#部署权限与现场验收)中显式配置 `A3_TELEOP_MODE=live`。镜像升级时保留该机专用配置，启动后先核对 Control 的模式。
- 实机启动和运行期间检查 MDU 服务、`GetAction`（MOTION / RUNNING）、三路急停和外部臂命令。不检查或启停 `humanoid_policy`。启动脚本按宿主消息定义生成并校验 `joint_msgs`，缓存默认在容器 `/tmp`。订阅失败报 `pnc_raw_monitor_unavailable`，预览和其他卡片仍可用。
- 同一驱动中的 `arm_control` 和 `teleop_control` 共用一个锁文件。按全局 `arm_output_lock`、卡片 `plugins.teleop_control.arm_output_lock`、环境变量 `A3_OUTPUT_LOCK_PATH` 的顺序取首个非空值，默认路径为 `/opt/phanthy-motus/data/a3-arm-output.lock`。此锁只约束使用该文件的写入方。
- **单关节指令限速** 两张卡共用[回放限速](README.md#调整回放倍速)。仅在实际倍率超过 1 倍时允许达到 2.0 rad/s。原速和慢速回放、实时跟随与录制仍限 0.5 rad/s。移至起点始终限 0.1 rad/s。调度仍为 100 Hz。发布前再次检查相邻位置指令的时间间隔和截止时间。
- Control 的 `play` 需要文件名和显式布尔值 `execute=true`。先用 `inspect` 和 `start_difference` 检查，确认移至起点和回放的完整路径。Control 和 Teaching 的[预设倍速](README.md#调整回放倍速)均为 0.5～2 倍，省略 `speed_scale` 时为 1 倍，回放中固定。移至起点、折返与停稳等待会影响总时长。

### 实时跟踪时限

实时跟踪的手柄输入、关节反馈和逆运动学求解时限均为 300 ms，首个目标最多等待 300 ms。每个目标取原始输入、原始反馈和求解任务各自截止时间中的最早值。求解完成、收到新反馈或开始录制都不会给旧目标重新计时。无新输入时，双臂可能在剩余有效期内继续向最后一个目标移动。

实时跟随和录制保持 100 Hz 调度。已经发令后，单次调度间隔超过 30 ms 会停发。桥接进程沿用原始指令截止时间。

**试运行和回放**也按 100 Hz 调度。单次调度与排队共用 40 ms，从上一帧调度开始计时，首帧从自身调度开始计时。依据 [AimDK 手臂控制接口](https://open.agibot.com/docs/aimdk/a3-ultra/v3_3/dev_guide/07-01-motion_control)，桥接进程还会比较同一次回放中相邻两帧的发布前检查时间，间隔超过 30 ms 仍停发。两项取较早的截止时间，限速等待也计入。单步最多推进 20 ms 对应的关节位移，整段超时保持不变。

回放前的起点检查使用 200 ms 内的反馈，回放发令要求关节反馈小于 150 ms，停发确认使用 200 ms 内的低速观测。排查 `arm_command_expired` 时，`deadline_source=gap` 表示调度窗口到期，`publish_gap` 表示发布间隔先到期，后者另保留调度侧传入的 `requested_deadline_ns`。上述计时取自驱动，无法测得固件收包间隔。

桥接进程在下一帧完成限速检查前，持续回传上一帧已完成的等待时长。这样，反馈线程在等待期间采样时也能看到积压。无需等待的帧通过检查后，等待值回到零。若最早允许发布时间已到或超过截止时间，仍会拒发。此时在 `timing_trace.first_fault.events` 查找 `arm_command_rate_limit`，其中 `deadline_conflict` 表示时间窗不足，`early_wake` 表示等待返回时仍早于允许时间。对照 `submitted_ns`、`read_ns`、`earliest_ns`、`deadline_ns` 与 `previous_wait_ns` 可检查排队与限速等待。

12 月 16 日两次旧版 `executor_target_expired` 的输入帧龄分别约 167.0 和 162.7 ms。按相同时间戳复现，统一时限后分别余约 125.4 和 137.3 ms。

### motion_player 自动启停

先按[部署权限说明](README.md#部署权限与现场验收)核对 ADU 到 MDU 的受限授权。管理请求固定为 MDU 本机 `127.0.0.1:50080` 上的 `stop_app` 和 `start_app`，SSH、服务状态探测和 `GetAction` 使用同一 `rpc.mdu` 地址。宿主机必须已信任对应主机密钥。

TCP 拒绝连接只能说明当时没有可连接的监听者，不能证明进程已经退出或停止发布双臂指令。每次新建实机会话都向同一 MDU 发送固定的 `stop_app`。只有管理器回复 HTTP 200 且 JSON 中 `status=success`，随后 56444 明确拒绝连接，才启动协调进程。首次探测超时或不可达时直接拒绝交接。即使管理器因服务已停而拒绝请求，也不能以端口关闭代替回执。部署时需核实该管理器对已停服务的响应。

运行中独立探测 56444，每次超时 200 ms，结束后等待 200 ms。样本从探测开始计时，满 500 ms 失效，刷新急停反馈不能延长有效期。未知状态禁止发令。发现端口重新监听会撤销本次交接并停止会话，之后的拒连不能恢复旧回执。需结束项目并重新启动。桥接进程还订阅普通和 PNC 双臂指令，收到其他发令时会在通知协调进程前禁止写入，发布前再次检查排队指令。停臂确认时若最近 1 秒有外部发令，不确认交权。

停服回执只覆盖本次管理请求。现场未确认有可在现有 SSH 授权内持续查询的进程状态接口。端口和两路 ROS 监测仍受采样间隔和消息可见性限制，不能保证发现所有并发发布者。异常交接的离线用例见[管理回执](tests/test_teleop_motion_player.py)、[会话交接](tests/test_teleop_handoff.py)和[桥接发布](tests/test_teleop_bridge_live.py)。

| 时机 | 服务行为 |
|---|---|
| 启动驱动、注册卡片、预览模式或同一会话重复 `start` | 不切换服务 |
| 已连线的 Control 首次有效 `live` 启动 | 需要本次管理器停服回执和端口关闭两项确认 |
| 实机启动失败 | 仅对启动前观察到监听的服务安排恢复，初始已拒连时不因启动失败而开启服务 |
| 松握暂停、结束录制或回放完成 | 保持关闭，遥操会话继续 |
| Teaching 的「停止动作」 | 结束双臂控制，保持服务关闭。由 Control 停止时开启 |
| 成功启动的实机会话收到 `stop` | 确认双臂停稳并释放控制权后自动开启服务，**即使启动前服务已关闭** |

**未确认停臂时不会自动开启服务。** 若出现 `arm_stop_unconfirmed`，先在现场核实停稳情况。若停臂已确认但服务重开失败，检查 MDU 连通性与受限授权后，再次执行 Control 的 `stop` 即可重试开启。

现场 `stop_app` 曾用时约 4.1 至 5.2 秒，56444 端口可能提前关闭。关闭成功需要管理接口回执和端口关闭两项确认。开启时若回执丢失但端口已恢复监听，按已开启处理。管理请求最多等待 12 秒，含 SSH 连接的外层等待上限为 15 秒。

### 运动模式有效期

实机桥接进程按请求开始时间每 500 ms 最多发起一次 `GetAction`，等待期间不会发起下一次请求。沿用 A3 行走控制的 500 ms 周期及 400 ms 响应预算。从请求开始算，满 400 ms 的响应、请求异常、非 MOTION 或非 RUNNING 都会撤销模式许可。有效样本满 1 秒失效，其中含一个轮询周期、一次响应预算及 100 ms 调度余量。急停和 MDU 交接状态仍各自按 500 ms 检查。

控制进程取原指令、运动模式、交接状态及急停样本的最早截止时间。桥接进程在限速等待后复核运动模式、交接、急停和外部发令。急停被触发、数据不完整或解码失败时拒发，后续正常样本不能恢复急停前已经提交的指令。该时间预算只约束软件发令。

### 双臂断流和停稳回执

桥接进程收到 `arm_stop` 后，先在写入线程销毁当前 ROS 发布者，停止位置指令流，再等待停发后源时间戳向前推进的双臂反馈。需要同一代的 14 个关节速度连续低于 0.05 rad/s，且末次观测跨过 30 ms 窗口。最多等待 400 ms。未确认时报告 `arm_stop_unconfirmed`，下一轮只有在重新取得控制权后才能创建新发布者。

成功停发时，`last_stop.peak_reference_rad_s` 记录本次控制期间按发布前时间戳计算的最大单关节指令变化率，`peak_feedback_rad_s` 记录收到的有效双臂速度反馈峰值。缺少相应样本时返回 `null`。`max_joint_velocity_rad_s` 仍代表停发确认时末个反馈样本的最大关节速度。三者均以 rad/s 计。

若销毁发布者或等待反馈时抛出异常，桥接进程会用原请求的 `seq` 返回 `confirmed=false` 和 `arm_stop_failed` 原因，保留此前的写入错误。回执缺失时保留原有的通信故障和超时处理。

主驱动和协调进程通过继承的文件描述符共享同一个 `flock`。协调进程在发令前加锁，正常停稳交权后解锁，所以会话空闲时其他卡仍可使用双臂。停臂未确认或进程异常退出时，主驱动保留文件描述符，原有锁持续阻止 `arm_control` 写入。反复调用 `stop` 不能补发缺失的停稳证据。此保护依赖主驱动存活且写入方使用同一个锁文件，无法跨主驱动退出或约束外部发布者。

[AimDK 关节控制说明](https://open.agibot.com/docs/aimdk/a3-ultra/v3_3/dev_guide/07-01-motion_control)描述位置流和状态话题。断流回执的语义限于已停发和已观测到低速，不保证固件已清空目标或立即刹停。

## 双卡实机测试记录

### 2026 年 12 月 17 日 · 46369bba 回放超时

`a3-016` 使用 `release.261217.5a0d948`，两次试运行均因 `arm_command_expired` 停发。按桥接进程的单调时钟计算，21:10:31 和 21:12:40 两次检查分别距上次调度 30.396 和 32.530 ms，距上次发布前检查 15.905 和 22.483 ms。旧版仅按调度时刻设置 30 ms 间隔截止时间。两组相对时刻已用于[离线桥接回归](tests/test_teleop_bridge_live.py)。

### 2026 年 12 月 17 日 · f9a4840b 实时跟随录制

A3 Ultra `a3-016`，镜像 `release.261217.df19587`。北京时间 20:34:22 观察到 `motion_player` 已停止，20:34:27 控制就绪。20:35:57 跟随录制因 `arm_command_write_failed: arm_command_rate_limit` 停止。保存的 862 帧跨度 8.610 秒，861 个相邻间隔中有 653 个的最大单关节指令变化率接近 0.5 rad/s。录制按提交时间计数，不能从帧数确定桥接进程拒发的具体指令。

停发回执为 `peak_reference_rad_s=0.49763`、`confirmed=true`、`write_error=arm_command_write_failed`。当时 `output_active=false`，后续采样中 `output_released` 为空。该记录对应一次跟随故障，不能作为回放或完整交权的通过记录。该镜像的两种限速拒发共用一个错误码，无法从旧日志区分。

复测时在同一提交上记录机身标识、镜像、开始和结束时间。先核对交接就绪并复测长段录制，再由现场操作员确认每次动作路径与接管，分别执行实际 1 倍、2 倍回放。按动作 ID 核对 `replay_completed` 和 `last_stop`，指令峰值分别应不高于 0.5、2.0 rad/s，停止应有 `confirmed=true`、`write_error=null`。关闭智能控制后另核对 `output_released=true` 和服务恢复。实际倍率被下调时，按实际值记录。

### 2026 年 12 月 17 日 · fdae9a45 现场记录

A3 Ultra，部署标识 `a3-016`，镜像 `release.261217.fdae9a4`，镜像摘要前缀 `06f51b2ab591`。以下均为北京时间。ADU 每约 2.5 秒读取 Control 的 `info`，按动作 ID 后 8 位关联运行中的实际倍率和完成后的停止回执。峰值取自桥接进程逐帧累计的数据。表中时间为首次采到完成状态的时刻，三列速率单位均为 rad/s。

| 时间 | 动作 ID 后缀 | 实际倍率 | 帧数 | 指令变化率峰值 | 反馈速度采样峰值 | 停稳末帧速度 |
|---|---|---:|---|---:|---:|---:|
| 20:00:32 | `11d2aa99` | 1 | 1275/1275 | 1.44108 | 0.54945 | 0.03663 |
| 20:02:10 | `32b69ece` | 2 | 1275/1275 | 1.95065 | 1.16483 | 0.03663 |

两次结果均为 `replay_completed`，`last_stop.confirmed=true`、`write_error=null`、`output_active=false`。19:58:48 观察到 Control 就绪、`motion_player_stopped=true`，20:03:45 观察到 Control 空闲、协调进程退出、`output_released=true`、服务状态恢复为 `active`。这些是驱动状态和停止回执。现场没有注入外部臂指令或强制重启服务，异常场景由[模拟桥接测试](tests/test_teleop_bridge_live.py)覆盖。

**限速发现与修复**　1 倍回放的指令峰值高于 0.5。该镜像按调度间隔限步，但桥接进程统一使用 2.0 作为上限。排队后两帧间隔缩短可复现此现象。2 倍数据是这次轨迹上的一次观测，不能证明其他负载或轨迹的安全边界。修复后每帧随附起点、常速或加速对应的上限。桥接进程根据单关节最大位置差计算最早发布时间，无效上限或不足的剩余时间均拒发。限速等待超过 5 ms 时，调度器适当缩短后续单步位移，单步最多缩减 10%，不延长指令有效期。实际总时长取决于轨迹和调度。

**MDU 受限授权**　19:54:35 在 ADU 宿主以驱动同一 `agi` 身份、同一目标和 SSH 选项，增加诊断输出，发送白名单外无操作请求。以下为 ADU 端记录的脱敏 SSH 会话摘要，包含 MDU 返回的拒绝文本。没有请求启动或停止服务。

```text
authenticated with public key: True
server key options: command
debug1: Sending command: /usr/bin/true
motion_player: request denied
debug1: Exit status 1
```

该回执证明本次公钥认证成功后请求被拒。证据来自 SSH 会话，未读取 MDU 系统日志或授权文件。不同部署需按[现场授权要求](README.md#部署权限与现场验收)独立核验。

### 2026 年 12 月 17 日 · 93880fbe 实机验收

现场部署标识 `a3-016`（沿用同机 ADU 部署命名），A3 Ultra，提交 `93880fbe`，镜像 [`release.261217.93880fb`](https://github.com/4paradigm/phanthymotus-driver/pull/815#issuecomment-7802616011)。北京时间 18:29 部署后核对到 `live` 生效，26 个工具已注册，6 份录制和 4 个技能切换前后摘要一致。现场操作员随后确认该镜像全部需实机测试的项目均通过。未提供逐次动作日志和全程速度峰值。下表的四次回放属于更早的版本。

加速回放的 **2.0 rad/s 是单关节位置指令变化率上限**，取值依据是[离线模拟](#离线模拟数据)的快轨迹 2 倍工况。早期实测版本 `a66d6488` 已采用此上限。`93880fbe` 把中间版本的 4.0 降回 2.0，并在导入和桥接发布时检查。现场确认覆盖功能表现，不能据此推断实机达到 2.0 rad/s，也不能把停稳时的末帧速度当作全程峰值。

该次验收早于管理器回执、监听恢复撤销与外部发令拦截的引入。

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

**分阶段限速回归**　[桥接测试](tests/test_teleop_bridge_live.py)把第二帧到达间隔压缩到 3.5 ms，分别输入 0.001、0.005 和 0.020 rad 的位置差。在 0.1、0.5 和 2.0 三档均等到 10 ms 才发布。测试还覆盖限速等待期间的急停与解除、解码失败、模式过期，以及排队期间的交权撤销和指令到期。[回放测试](tests/test_teleop_tempo.py)覆盖实际倍率回落、跨阶段切换与连续 400 段满速轨迹。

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

**隔离构建**　基础镜像锁定为 `ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f`，与 `fdae9a45` 的前 15 层一致。构建先检查 CPython 3.10，按哈希锁安装到独立虚拟环境。第二阶段按解释器的 `sysconfig` 定位库目录，只在副本上裁剪，缺少 `strip` 时保留符号。仅对内容、权限和属主一致且无扩展属性的普通库文件做硬链接去重，并同步运行副本的 `RECORD`。最终镜像只复制处理后的环境。升级时从锁文件重建。

**本地 ARM64 验证**　候选镜像 ID 前缀 `3a90e1770412`，Docker `.Size` 为 1,543,841,185 字节，比 `fdae9a45` 少 2.61 MiB，较下文历史主线多 173.01 MiB。系统解释器使用 NumPy 1.21.5，遥操解释器使用 NumPy 2.2.6 和 Pinocchio 3.4.0。两套环境的深度图均通过 4 个尺寸各 2 种行布局的逐像素检查，反投影、点云和地图输出摘要一致。保留了 `fdae9a45` 的 125 个动态库路径，逐文件 SHA-256 一致。14 个包的 1,374 条带摘要记录全部匹配。单独的构建自检验证主驱动与协调进程实际解释器、ROS 序列化、双臂 FK 和 IK 子进程回收。

**历史镜像验证**　ARM64 镜像 `release.261217.93880fb`，本机镜像 ID `sha256:a9d72eb326b733c0e17dd9d1a925f3ea614904b33fa4eb93ad03b521725a6b86`。Docker `.Size` 为 1,546,573,454 字节，较下文历史主线记录增加 175.62 MiB。没有重建历史主线。以下测试均在断网、只读、无机器人设备的容器中完成。

- `pip check` 和 `teleop_selfcheck --image` 通过。6 组模拟覆盖深度图压缩与 ROS 序列化、深度反投影、点云变换、PNG 地图分层、双臂运动学及内存回放。100 组 14 轴目标全部通过 IK、关节消息往返和 FK 复算，最大位置误差 0.921 mm，最大姿态误差 0.978 mrad。上文四种回放条件的模拟指令峰值分别为 0.5、1.0、1.0、2.0 rad/s，时钟、反馈和停稳回执均由测试提供。
- 使用同一镜像、同一版驱动，分进程选择系统 NumPy 1.21.5 和默认 2.2.6。两组的点云、反投影和栅格地图输出摘要一致。4 种尺寸的连续深度帧均逐像素一致。另加 4 帧带行填充的 16UC1 数据，2.2.6 全部正确，1.21.5 在 `_encode_depth` 的非连续数组 `view(np.uint16)` 处失败，返回空图。本次隔离构建在主驱动和相机中继转换类型前都先将数组转为连续内存。
- 对照 wheel 的 `RECORD` 清单和已安装的 125 个动态库路径。原文件按 SHA256 去重合计 118,062,272 字节，裁剪后按 inode 去重合计 80,247,432 字节，相差 37,814,840 字节（36.06 MiB）。61 个不同的 ELF 文件均保留动态符号表。此处统计未压缩文件，未重建单独禁用 `strip` 的镜像。当前依赖路径绑定 CPython 3.10，基础镜像升级时需重新验证。

**历史对照**

同一台 ARM64 构建机上，各版本共用 `ros-base` 的 15 个基础层（镜像 ID `82d45949e7c3`）。按 `docker image inspect` 的 `.Size` 统计，主分支 `dd162890` 为 1,362,422,191 字节，优化前 `5a252f4e` 为 1,610,354,527 字节，优化后为 1,546,394,366 字节。增量从 236.45 降为 175.45 MiB。此口径与仓库压缩传输量、单层大小不同。

- [锁文件](requirements-teleop.txt)固定 Pinocchio 3.4.0 及其依赖，共 14 个包。Python 扩展动态链接 Coal、OctoMap 和 Assimp。CPython 3.10 的 CMeel Boost 要求 NumPy ≥2.2 且 <2.4，A3 容器从 1.21.5 升至 2.2.6。宿主 Jazzy 的相机中继有独立环境。
- 在安装层移除 C++ 开发文件及非运行符号，合并内容相同的动态库，保留所有加载路径。比对 125 个库路径下 ELF 的可加载节，地址、长度、标记和内容一致。构建不预生成数值包字节码。更新依赖时重新构建，避免就地改写硬链接。
- 只安装哈希锁定的二进制数值包。`pip check` 和镜像自检覆盖依赖、ROS 序列化、点云、图像、模型摘要、FK、子进程 IK 和回收。当时使用的基础镜像为浮动标签。

### T3D0 本体模型

[裁剪模型](resource/a3_ultra_t3d0_arms.urdf)来自 A3_ULTRA_T3D0（源 SHA256 `051ac9ffc2fb6c66197fe0c220e474ec73bb5d889e085eba453965c395b8a99d`）。三腰、双臂及两个固定掌部共 19 个关节，40 组样本的 FK 与完整模型一致。T3D0 掌部相对腕部偏移 48 mm 且不旋转，旧 T2D5 为 80 mm 并有安装旋转。换模型后重新 X+A 标定，不复用旧四元数。配对与 TLS 保留。

- `solve()` 是严格完整目标求解，保留 1 mm/1 mrad 残差门槛及 0.35 rad 种子变化上限。连续性约束现参与求解迭代，而非只在求解末尾检查；仅修改 A3 求解器，不修改共享 CLIK 或 G1。
- 数值子进程使用 `solve_reference()`，采用共同插值比例维持双臂请求的相对推进。预览每轮至多 2 mm / 0.02 rad，实机跟踪每轮至多 4 cm / 0.25 rad。若局部求解失败，最多再减小两次参考步长。明确超出模型可达球的目标仍会被拒绝。

`accepted=true` 仅表示当前中间参考通过校验。`error_reference=bounded_reference` 时，position_errors_m/orientation_errors_rad 对应中间参考；`ik_diagnostics.reference` 单独保留原始目标、参考目标、插值比例、原始目标残差及 requested_goal_reached。不能将中间参考的成功解释为完整动作目标已到达。

实机跟踪使用连续指令种子，平滑时间 120 ms，腰部平衡微动容差 0.15 rad。预览从新鲜反馈推进。几何步长不保证无碰撞。

## 本地不联网自检

配置好依赖后在仓库根目录运行下列命令。`A3_IMAGE` 填写本机已有的完整镜像名。镜像检查使用独立入口，避免启动相机中继或驱动。

```bash
python3 -m agibot.A3.teleop_selfcheck
python3 -m unittest discover -s agibot/A3/tests -p 'test_teleop_*.py' -v
docker run --rm --pull never --network none --entrypoint /bin/bash "${A3_IMAGE}" -c \
  'set -e
   source /opt/ros/humble/setup.bash
   source /tmp/a3_ws/install/setup.bash
   /usr/bin/python3 -m agibot.A3.teleop_selfcheck --driver
   /opt/a3-teleop/bin/python3 -m agibot.A3.teleop_selfcheck --image'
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

# A3 Ultra 双臂遥操部署与验证

A3 的[两张卡片](README.md#画布操作)使用 T3D0 双臂跟踪，每臂控制 7 个关节。

## 共用示教工作台

[A3TeachingPlugin](teaching.py) 与 G1、Kuavo 共用 [TeachingPlugin](../../common/skill_workbench/service.py) 的草稿管理、技能保存和动作包导入导出流程，动作包由[公共模块](../../common/skill_workbench/package.py)校验。

三款驱动使用[同一页面](../../common/skill_workbench/workbench.html)，让草稿、试运行和保存流程的修复在一处维护。为保留 G1 和 Kuavo 的原有交互，[公共工作台说明](../../common/skill_workbench/README.md)记录了适配器开关、默认值和倍速参数约定。两个可选功能默认关闭。A3 在 `presentation` 中启用 `manage_recordings` 和 `trial_speed`，支持录制命名、同名覆盖确认、删除确认和试运行前设置倍速。保存后可查看完整录制文件名、返回轨迹页或直接录制下一个技能。[页面测试](tests/test_a3_workbench.js)分别核对三款驱动的操作和请求参数。

运行已保存技能时，在 Teaching 卡片按名称选择 `asset_id`。`preview` 只检查并返回有效期 60 秒的 `preview_id`，不会移动双臂。每次 `run` 都需使用同一技能、同一请求倍速和本次预览编号，并明确确认活动空间、移至起点和回放的完整路径及双臂接管。换技能或改倍速后须重新预览。A3 不提供持久免确认授权，详见[示教测试](tests/test_teaching.py)。

握把手势与 G1 有相似之处。[A3 会话](teleop_session.py)逐帧检查输入来源、连接代次和标定代次，使用本次控制意图丢弃迟到的求解结果。G1 的接管依赖其 SDK 租约与预览流程。两套驱动分别负责自己的控制权交接。

## 发布与更新

- ADU 只更新 A3 镜像，保留 G1、PICO 和宿主 ROS 环境。HDU 的 [15743 转发自启服务](../../scripts/a3-pico-forward/README.md#hdu-开机自启) 独立维护，更新前先断开头显。仓库 `build.sh` 配置了 registry 时会推送镜像。
- [配置文件](config.yaml)的 `plugins.teleop_control.default_mode` 默认为 `preview`。只读模式保留输入、反馈和 FK/IK，不创建双臂命令发布者，不切换 `motion_player`。
- [部署配置](deploy/service.yml)透传 `A3_TELEOP_MODE`。创建驱动时先读取这个环境变量，缺省时采用配置文件。只有精确值 `live` 启用实机路径，空串和未知值均解析为 `preview`。模式在启动时确定，Control 和子进程共用同一结果。授权实机升级时在部署环境中显式保留 `A3_TELEOP_MODE=live`，容器重建后可从 Control 的 `info.mode` 核对。
- 实机启动和运行期间检查 MDU 服务、`GetAction`（MOTION / RUNNING）、三路急停和外部臂命令。不检查或启停 `humanoid_policy`。首次生成 `joint_msgs` 会在 ADU 上编译 ROS 接口，增加启动时间和 CPU 开销。默认缓存位于容器 `/tmp`，同一容器重启时核对源码指纹及导入结果。重建容器、接口变更或缓存失效后重新生成。订阅失败报 `pnc_raw_monitor_unavailable`，预览和其他卡片仍可用。
- 同一驱动中的 `arm_control` 和 `teleop_control` 共用一个锁文件。按全局 `arm_output_lock`、卡片 `plugins.teleop_control.arm_output_lock`、环境变量 `A3_OUTPUT_LOCK_PATH` 的顺序取首个非空值，默认路径为 `/opt/phanthy-motus/data/a3-arm-output.lock`。此锁只约束使用该文件的写入方。
- **轨迹规划** 两张卡共用关节角度校验和[轨迹速度设置](README.md#调整回放倍速)。指令调度仍为 100 Hz。旧录制和导入动作如果选择加速，执行速度可能高于旧版，请重新核对预览。
- Control 的 `play` 需要文件名和显式布尔值 `execute=true`。先用 `inspect` 和 `start_difference` 检查，确认移至起点和回放的完整路径。Control 和 Teaching 的[预设倍速](README.md#调整回放倍速)均为 0.5～2 倍，省略 `speed_scale` 时为 1 倍，回放中固定。移至起点、折返与停稳等待会影响总时长。

### 实时跟踪时限

实时跟踪的手柄输入、关节反馈和逆运动学求解时限均为 300 ms，首个目标最多等待 300 ms。每个目标取原始输入、原始反馈和求解任务各自截止时间中的最早值。求解完成、收到新反馈或开始录制都不会给旧目标重新计时。无新输入时，双臂可能在剩余有效期内继续向最后一个目标移动。

保持 100 Hz 调度。已经发令后，单次调度间隔超过 30 ms 会停发。桥接进程沿用原始指令截止时间。回放前的起点检查仍使用 200 ms 内的反馈，回放发令仍要求关节反馈小于 150 ms，停发确认仍使用 200 ms 内的低速观测。

### motion_player 自动启停

交接使用[部署时配置的 MDU](README.md#部署权限与现场验收)。驱动把 `rpc.mdu` 传给遥操协调器和实机桥接进程。SSH 在该 MDU 上请求本机 `127.0.0.1:50080` 的 `stop_app` 和 `start_app`。启停前后、接管前及运行中的状态探测均连接同一台 MDU 的 56444 端口，`GetAction` 使用 56322 端口。实机子进程缺少有效目标时拒绝启动。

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

若销毁发布者或等待反馈时抛出异常，桥接进程会用原请求的 `seq` 返回 `confirmed=false` 和 `arm_stop_failed` 原因，保留此前的写入错误。父进程仍保留输出锁。回执缺失时保留原有的通信故障和超时处理。

[AimDK 关节控制说明](https://open.agibot.com/docs/aimdk/a3-ultra/v3_3/dev_guide/07-01-motion_control)描述位置流和状态话题。断流回执的语义限于已停发和已观测到低速，不保证固件已清空目标或立即刹停。

## 双卡实机测试记录

### 2026 年 12 月 17 日 · 双臂回放验收

现场部署标识 `a3-016`（取自同机 ADU 容器命名），提交 `a66d6488`，实测镜像 [`release.261217.78ad891`](https://github.com/4paradigm/phanthymotus-driver/pull/815#issuecomment-7793551049)。现场操作员确认测试完成。下表按约 2.5 秒一次的 Control 查询记录，时间为首次采到终态的北京时间。动作 ID 仅列末 8 位。

| 时间 | 动作 ID 后缀 | 倍速 | 帧进度 | 停稳末帧的最大关节速度 (rad/s) |
|---|---|---:|---:|---:|
| 14:36:46 | `ae7ded8b` | 1 | 2010/2010 | 0.02198 |
| 14:38:16 | `633d3807` | 2 | 2010/2010 | 0.03663 |
| 14:44:14 | `630418df` | 1 | 1529/1529 | 0.02198 |
| 14:45:59 | `a8debf6c` | 2 | 2010/2010 | 0.03663 |

四次均返回 `replay_completed`，停止回执为 `last_stop.confirmed=true`、`last_stop.write_error=null`，输出为 `output_active=false`。采样时 Control 会话仍在，`motion_player` 处于停止状态，`authority_released=null`。

### 2026 年 12 月 18 日 · 双卡实机验收

现场操作员在 `a3-016` 上另行部署了 [`release.261218.9c7a715`](https://github.com/4paradigm/phanthymotus-driver/pull/815#issuecomment-7828349010)，对应提交 [`00497894`](https://github.com/4paradigm/phanthymotus-driver/commit/004978948ad02949f651af23920216c793db138a)。

| 卡片 | 验收内容 | 现场结果 |
| --- | --- | --- |
| Control | 使用 PICO 遥操，观察双臂跟随 | 通过 |
| Teaching | 录制示教动作，以 2 倍速回放 | 通过 |

同一提交的 [A3 镜像自动化测试](https://github.com/4paradigm/phanthymotus-driver/pull/815#issuecomment-7828473180)通过 656 项。[此前发布的两段视频](https://github.com/4paradigm/phanthymotus-driver/pull/815#issuecomment-7827843665)展示双臂动作，第二段为现场操作员确认的 2 倍回放。视频记录实际动作。下节的速度数据来自另一次独立采样。

### 加速回放的参数与测量

两张卡片使用同一个[回放规划器](teleop_replay.py)。录制轨迹每 10 ms 变化 0.010 rad，在 2 倍速下对应 2.0 rad/s 的参考斜率。规划器结合整段轨迹的最大单关节变化量计算可用倍速。`requested_speed_scale` 是请求值，`speed_scale` 是本次采用的值。

另一次有逐帧统计的 2 倍实测来自 `a3-016` 上的 [`fdae9a4`](https://github.com/4paradigm/phanthymotus-driver/blob/fdae9a45e545923a554e02d80b2c56fb083ddd77/agibot/A3/teleop_bridge.py)。该版本的[加速规划参数](https://github.com/4paradigm/phanthymotus-driver/blob/fdae9a45e545923a554e02d80b2c56fb083ddd77/agibot/A3/teleop_kinematics.py#L27)同为 2.0 rad/s。2026-12-17 20:02:10 采到动作 `32b69ece`（末八位）完成 1275/1275 帧，`confirmed=true`、`write_error=null`。

| 量 | 测量方式 | 该次 2 倍实测 (rad/s) |
| --- | --- | ---: |
| 发布前参考变化率峰值 | 桥接进程按相邻发布前时间和 14 轴参考位置差计算，取最大绝对值 | 1.95065 |
| 关节反馈采样峰值 | 取同一输出周期内各有效反馈帧中 14 轴 `velocity` 的最大绝对值 | 1.16483 |
| 停稳末帧速度 | 取停稳回执末帧的 14 轴最大绝对速度 | 0.03663 |

上述统计仅对应该次轨迹和该版桥接实现。`9c7a715` 的验收记录覆盖操作结果，未采集全程关节速度。规划速度、发布前的指令变化率、关节反馈和停稳末帧分别计量。

## 离线模拟数据

**停止异常回执修复的离线回归**　使用生产回放和总线代码、内存管道及模拟 ROS。正常结束返回 `replay_completed`。停稳回执已确认时，末帧过期返回 `arm_command_expired`，末帧发布失败返回 `arm_command_write_failed`。停止抛出异常时，父进程收到原序号的失败回执，回放返回 `arm_stop_unconfirmed` 并保留输出锁。末帧过期与停止异常同时发生时，回执还保留过期原因。

复位超时回归使用本地套接字模拟缓慢返回的 HTTP 响应头、响应体和分块数据。超时后检查通信线程退出、控制权仍受保护，重试成功后原动作仅收到一次取消回执。

使用 A3 执行器、回放调度器与 T3D0 正运动学，输出写入内存。模型每 1 ms 按 `q += (ref - q) × (1 - exp(-1 ms / τ))` 更新，停发后保持末次参考。停发后 14 轴连续 30 步低于 0.05 rad/s 计为模拟停稳。下表取最大单关节角度变化和左右掌中较大的端点净位移。模型固定腰部，忽略负载、制动和摩擦，结果不限制实际停止距离。

**跟踪**　从最后一次输入计时。11.4 秒内共注入 101 个已求解目标，两肩角为 ±0.12 sin(iπ/10) rad。输入间隔按 90、100、110、100、170 ms 循环 20 轮。反馈每 8 ms 更新，100 Hz 调度观测的帧龄 0、2、4、6 ms 各 285 次。连续输入期过期 0 次，断流各触发 1 次到期，过期写入 0 次。松握在最后一次发令后立即注入。

| 事件 | τ (ms) | 末次写入 (ms) | 停发 (ms) | 模拟停稳 (ms) | 角度变化 (rad) | 掌部位移 (mm) |
|---|---:|---:|---:|---:|---:|---:|
| 松握 | 40 | 0 | 0 | 89 | 0.007835 | 3.229 |
| 输入中断 | 20 | 290 | 300 | 330 | 0.046346 | 19.097 |
| 输入中断 | 40 | 290 | 300 | 330 | 0.048753 | 20.089 |
| 输入中断 | 80 | 290 | 300 | 358 | 0.054256 | 22.355 |

**回放**　101 个轨迹点，间隔 10 ms，左肩和右腕反向每步各 0.005 rad，快轨迹为 0.010 rad。τ 为 40 ms，每 5 ms 调度，实际写入间隔均为 10 ms。峰值按相邻参考点计算，误差取写入时最大单关节偏差。末次写入从回放开始计时，模拟停稳和掌部位移从末次写入计算。

| 轨迹 | 写入次数 | 末次写入 (ms) | 参考峰值 (rad/s) | 最大误差 (rad) | 模拟停稳 (ms) | 掌部位移 (mm) |
|---|---:|---:|---:|---:|---:|---:|
| 1 倍 | 101 | 1000 | 0.5 | 0.022604 | 127 | 8.925 |
| 2 倍 | 52 | 510 | 1.0 | 0.045208 | 145 | 14.121 |
| 2 倍，250 ms 中断 | 26 | 250 | 1.0 | 0.045121 | 155 | 18.206 |
| 快轨迹 2 倍 | 55 | 540 | 2.0 | 0.090416 | 142 | 13.313 |

四组最小掌心间距均为 434 mm，仅表示两个参考点的距离。快轨迹下模型的 1 ms 差分峰值为 2.232376 rad/s，反映阶梯参考下的模型响应。2.0 rad/s 是加速回放的规划参数，来自快轨迹每 10 ms 变化 0.010 rad 在 2 倍下的参考斜率。[离线用例](tests/test_teleop_replay.py)用 101 个轨迹点重算相邻参考峰值。这项测量只覆盖模拟输入，实测关节速度取决于轨迹、调度和负载。

**服务交接**　使用模拟的管理接口、端口及进程回执。启动前、等待关闭、Control 就绪、Teaching 停止、等待重开和结束后各注入一帧 JPEG、一份 XYZ 点云及转换后的 Core 数据包。两条服务请求各一次。内存队列完成 18/18 次 ROS 消息往返，丢弃 0 条，统计范围为进程内路由和序列化。

## ARM64 镜像体积与运行依赖

### 双卡镜像的依赖核对

采用 `docker image inspect` 的 `.Size` 比较同一 ARM64 基础环境下的镜像。`dd162890` 的基线为 1,362,422,191 字节，`00497894` 本地构建为 1,543,734,658 字节，增量约 172.91 MiB，主要来自 Pinocchio 及配套的数值库。该数值为本地镜像大小，不等于仓库压缩传输量。

- [锁文件](requirements-teleop.txt)固定 Pinocchio 3.4.0 及其依赖，共 14 个包。Python 扩展动态链接 Coal、OctoMap 和 Assimp。CPython 3.10 的 CMeel Boost 要求 NumPy ≥2.2 且 <2.4，A3 容器从 1.21.5 升至 2.2.6。宿主 Jazzy 的相机中继有独立环境。
- 驱动和各遥操子进程均使用同一套 NumPy 2.2.6。[构建过程](Dockerfile)将包安装到临时目录，按安装清单单独[生成运行副本](image/numerical_runtime.py)，省略 C++ 开发文件，保留包许可和动态库的加载路径。构建工具可用时将去除非运行符号的库输出到新文件，等内容且同权限的库在副本内共享存储。输出清单根据实际文件更新，原始安装目录保持不变。
- A3 固定 `ros-base` 摘要以匹配 ROS 与 CPython 3.10 的二进制接口。基础镜像更新时，比较新发布的 ARM64 摘要与 [Dockerfile](Dockerfile) 的 `ROS_BASE_IMAGE`，用新摘要构建候选镜像，记录数值包版本、ROS 序列化、图像、点云及地图测试和镜像自检结果，再更新摘要。切换 NumPy 主版本时复查按旧版 ABI 编译的扩展能否导入。
- 只安装哈希锁定的二进制数值包。`pip check` 和镜像自检覆盖依赖、ROS 序列化、点云、图像、模型摘要、FK、子进程 IK 和回收。基础镜像按摘要固定，复测需记录镜像 ID。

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

# A3 Ultra PICO 4 Ultra 双臂遥操部署与实测说明

## 范围与能力

`teleop_control` 支持两种运行模式，共用同一套隔离协调进程（`teleop_process.py`）、ROS 域隔离桥接（`teleop_bridge.py`）、T3D0 独立数值子进程（`teleop_worker.py`）和参考执行器（`teleop_executor.py`）：

- **`live` 模式（`config.yaml` 默认启用，用于真机 14 关节双臂遥操）**：
  - 开启「智能控制」时，已连线的 Control [自动关闭 `motion_player`](#motion_player-自动启停)。若无法确认 MDU `10.42.10.12:56444` 已停止监听，实机遥操不会启动。
  - 实时监测 MDU `GetAction`（`MOTION` / `RUNNING`，4 秒低频查询）、急停开关（三路硬件/无线/软件急停显式解码）及 `/motion/control/arm_joint_command` 外部写入流；任一条件不满足或检测到外部命令立即暂停。
  - 通过共享 `RobotReferenceBus` + `RosJointReferenceWriter` 以 100 Hz 发布完整 14 关节 `JointState`（velocity/effort 置零，严格 `gap_policy=halt`）。实时跟随的单关节指令限速为 `0.5 rad/s`，平滑时间为 `120 ms`。
  - 数值跟随使用连续指令种子与 `4 cm / 0.25 rad` 单步上限，避免小步长被静摩擦/重力下垂抵消；腰部平衡微动容差为 `0.15 rad`，超限时优雅暂停提示重标定。
  - 生产 Dockerfile 仅打包正式运行模块。[工程工具目录](engineering/) 中的现场探针、实验程序和离线时序工具均不进入镜像。该目录中的 `teleop_behavior.py` 包含可发令的台架实验，不能用于日常健康检查。
- **`preview` 模式（在驱动配置中设置 `default_mode: "preview"` 并重启驱动）**：
  - 只读接收 PICO 输入与关节反馈，离线计算 FK/IK；机器人域子进程不创建任何命令发布器，头显反馈为 `preview/hold`。

在 [#699](https://github.com/4paradigm/phanthymotus-driver/pull/699) 的基础上增加 [G1 风格画布和双臂轨迹录放](README.md#画布操作) 及 [PICO 转发](../../scripts/a3-pico-forward/README.md)。下列 #699 的实测记录不代表本次集成后已通过现场验证。

## 发布与更新

- **ADU** 只更新 A3 驱动镜像。双臂正逆运动学所需的数值依赖在精简后占约 295 MB，实测 `release.261215.6a7bcba` 镜像总大小为 1,732,836,859 字节。PICO 和 G1 镜像保持原样。
- **HDU** 由现场运维人员独立安装和更新[转发自启服务](../../scripts/a3-pico-forward/README.md#hdu-开机自启)。更新 A3 容器不会同步 HDU 文件。转发脚本或服务文件变更时，在头显断开后按安装说明更新这两个文件、重新加载 systemd 并重启对应实例，再验证配对页。
- **Control 直接回放**　`play` 填写 `filename` 后，核对移动至起点和回放两段路径，再勾选默认关闭的「确认执行」。每次请求都必须显式传入布尔值 `execute=true`。只读检查用 `inspect` 和 `start_difference`，无需勾选。
- **[回放倍速](README.md#调整回放倍速)** 仅在 Teaching 试运行或运行技能前设置，范围 0.5～2 倍，默认 1 倍。回放过程中倍速固定。
- **单关节指令限速** 仅在 Teaching 实际采用的倍率超过 1 倍时提高到 2.0 rad/s。原速和慢速回放、实时跟随与录制仍限 0.5 rad/s。移至起点始终限 0.1 rad/s。指令调度仍为 100 Hz。旧录制和导入动作如果选择加速，执行速度可能高于旧版，请重新核对预览。

加速回放仅经过离线验证。移至起点、逐拍限速、折返和停稳等待都会影响总时长，无法保证精确耗时。下文的历史实测数据不能证明加速回放中断时实机能立即停稳，仍需在受控现场验证[停稳回执与实际停稳情况](#双臂断流和停稳回执)。

实时跟踪的手柄输入、关节反馈和逆运动学求解时限均为 300 ms，首个目标最多等待 300 ms。每个目标取原始输入、原始反馈和求解任务各自截止时间中的最早值。求解完成、收到新反馈或开始录制都不会给旧目标重新计时。无新输入时，双臂可能在剩余有效期内继续向最后一个目标移动。

旧提交 `1ec50ae1` 的 `tests/test_teleop_motion.py` 第 581–585 行保留了 6 个连续序号的现场输入间隔，位姿为模拟值。头显采样间隔在 96.245～98.695 ms 之间，ADU 收包间隔依次为 92.534、102.890、96.876、101.438、92.945 和 98.033 ms。这组短样本不能表示长时间运行的尾部延迟。

12 月 16 日旧版两次 `executor_target_expired` 的输入帧龄分别约为 167.0 和 162.7 ms。按当时的时间戳离线复现，改用手柄输入已有的 300 ms 上限后，目标分别还剩约 125.4 和 137.3 ms。两次故障帧龄与前述收包间隔属于不同指标，不能据此确定 300 ms 是最优值。

同日，现场操作员在 A3 上确认 [`release.261216.210fea7`](https://github.com/4paradigm/phanthymotus-driver/pull/815#issuecomment-7757048864) 的 300 ms 跟踪功能测试通过。运行容器内两项时限均核实为 300,000,000 ns。项目重新启动后，Teaching 一次 1 倍速试运行的 2099 帧全部完成，录制时长约 21.03 秒，Control 和 Teaching 均报告完成，输出已释放。该镜像未包含本次新增的 Control 确认项。仍需单独记录连续输入间隔、反馈帧龄和过期次数，并核对输入中断、松握时的最后发令时间和实际停稳情况。

同一驱动中的 `arm_control` 和 `teleop_control` 共用一个锁文件。按全局 `arm_output_lock`、卡片 `plugins.teleop_control.arm_output_lock`、环境变量 `A3_OUTPUT_LOCK_PATH` 的顺序取首个非空值，默认路径为 `/opt/phanthy-motus/data/a3-arm-output.lock`。此锁只约束使用该文件的写入方。

保持 100 Hz 调度。已经发令后，单次调度间隔超过 30 ms 会停发。桥接进程沿用原始指令截止时间。回放前的起点检查仍使用 200 ms 内的反馈，回放发令仍要求关节反馈小于 150 ms，停发确认仍使用 200 ms 内的低速观测。

实机模式需监听常规臂命令和 PNC 原始臂命令。若镜像缺少 `joint_msgs`，启动脚本会在容器内从只读挂载的 `/opt/agibot/share/ros2_package/aima_protocol_ros2_package/share/joint_msgs/msg` 生成 Humble 接口并缓存。若订阅失败，实机启动返回 `pnc_raw_monitor_unavailable`，只读预览与其他卡片仍可使用。驱动不检查或启停 `humanoid_policy`。

现场固件的消息定义在运行时由宿主提供，镜像构建上下文中没有这份文件。新建容器时，如果没有可导入的 `JointCommand`，首次生成会增加启动耗时。同一容器重启时，[准备脚本](prepare_joint_msgs.sh) 会比对消息文件和生成规则的摘要，验证缓存可导入后直接复用。更换固件或重建容器后可能需要重新生成。

## 真机实测验证记录（A3_ULTRA_T3D0, ADU aarch64）

1. **受保护行为验证（2026-12-11）**：
   - 同姿态接管 + `HOLD` + `CUT`（`behavior-20261211T101141Z`）：持续 20.5 s、下发 1791 帧、`first_fault=null`、`max_gap=21.99 ms`（`over_30ms=0`）、`HOLD→CUT` 12 s 最大漂移 `0.00153 rad`、`CUT→+5s` 最大漂移 `0.01862 rad`（断流后原地保持，无下坠泄力）。
   - 单关节微幅跟随（`behavior-move-20261211T101353Z`）：跑满 30 s 预算、2627 帧、`first_fault=null`、`max_gap=21.43 ms`；`MOVE left_wrist_yaw_joint +0.015` 实测跟踪 `+0.01404 rad`（误差 `< 0.001 rad`）。
2. **PICO 4 Ultra 真机实时双臂遥操（2026-12-14，镜像 `release.261211.262b000`）**：
   - 完整跑通配对 → X+A 标定 → 双 Grip 接通 → 右臂独立向上抬升 **22 cm**（`base_R Z=-0.234 m` → 实测 `meas_R Z=-0.015 m`，左臂保持原位 `±1 cm`）。
   - 实测性能：882 次 IK 求解均值 **1.60 ms**（P95 **3.73 ms**，**0 次拒绝**），881 次安装端到端均值 **16.89 ms**（P95 **23.92 ms**），1360 帧 100 Hz 输出间隔均值 **10.007 ms**、最大 **24.67 ms**（**0 次 > 30 ms**）。

## ARM64 镜像体积与运行依赖

### 双卡镜像的依赖核对

对照 `release.261214.a7b5375`，基础镜像 `ros-base`（`sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f`）的 15 个文件系统层均匹配。基础镜像包含 NumPy，缺少 Pinocchio、Coal、CMeel 和 EigenPy。按 Linux ARM64 / CPython 3.10 上 `pin==3.4.0` 的安装元数据逐级解析默认依赖，含自身共 14 个包，恰好对应 `requirements-teleop.txt`。工作台复用 G1 的 Python 和 HTML 文件，无新增第三方依赖。

这些 wheel 自带 C++ 开发文件。双卡初版的 `cmeel.prefix/include` 有 16,819 个文件，约 162 MB。新构建在安装层内移除该目录，保留 Python 模块、动态库和包元数据，再执行 `pip check` 和镜像自检。

12 月 16 日在 ARM64 镜像 `release.261216.5b4c6bb` 中核对了运行时依赖。

- 基础镜像使用 NumPy 1.21.5，安装后优先加载 2.2.6。锁定的 `cmeel-boost` 在 Python 3.10 下要求 NumPy ≥2.2 且 <2.4。基础镜像与 A3 镜像均没有 `cv_bridge` 或 `cv2`。部署时 `A3_JAZZY_RELAY=1`，相机转换由宿主 Jazzy 的 Python 环境执行。
- 旧版 `release.261214.2301d54` 和本次镜像均通过 JointState、Image、CompressedImage、PointCloud2、CameraInfo、Imu、UInt8MultiArray 和 Odometry 的内存序列化往返及 XYZ 点云读写。构建自检覆盖关节消息、相机内参矩阵及图像、点云字节载荷。现场相机通流仍需单独验收。
- 14 个包的现存文件约占 294 MB 磁盘空间。直接读取 ELF 动态依赖表可见，Pinocchio 的 Python 扩展需要 Coal 和 OctoMap，Coal 还需要 Assimp。即使只导入 Pinocchio 也会加载这些库，当前求解器不能直接删除这些包。

### #699 原版镜像记录（ADU，精简前）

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
- 数值子进程使用 `solve_reference()`，采用共同插值比例维持双臂请求的相对推进。预览每轮至多 2 mm / 0.02 rad，实机跟踪每轮至多 4 cm / 0.25 rad。若局部求解失败，最多再减小两次参考步长。明确超出模型可达球的目标仍会被拒绝。

此方式参考 G1 区分“请求目标”与“可执行 IK 目标”、在求解/执行中控制连续性的分层；并非照搬 G1_23 五自由度权重或假手参数。A3 不在 Grip 接通时重新标定，不自动吸附操作者到另一个坐标基准。

`accepted=true` 仅表示当前中间参考通过校验。`error_reference=bounded_reference` 时，position_errors_m/orientation_errors_rad 对应中间参考；`ik_diagnostics.reference` 单独保留原始目标、参考目标、插值比例、原始目标残差及 requested_goal_reached。不能将中间参考的成功解释为完整动作目标已到达。

预览从新鲜实测姿态推进。实机跟踪在同一轮接通期间使用连续的指令种子。几何步长不保证无碰撞，接近模型可达球内的局部不可行姿态仍可能被拒绝。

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

## 现场运行与检查流程

部署位置为 ADU，不在 MDU 上安装或运行开发服务。不在机器人宿主机安装数值包或修改 ROS 域、系统配置。

1. 在画布连接 `teleop_device` 输出（`/teleop/command`）与 `teleop_control` 输入。配对沿用[现有 PICO 驱动](../../pico/4ultra/README.md)。头显通过 HDU 访问配对入口时，按 [HDU 开机自启说明](../../scripts/a3-pico-forward/README.md#hdu-开机自启) 设置转发。`config.yaml` 默认 `default_mode: "live"`，只读检查需在驱动配置中设置 `default_mode: "preview"`。
2. 确认机器人无人占用，运控处于 `MOTION/RUNNING`，再开启「智能控制」。画布通过连线传入 `input_topic` 并调用 Control 的 `start`。等待驱动确认 `motion_player` 已关闭且 Control 显示 `ready`。调用者不能覆盖运行模式或服务状态。
3. 启动后，`teleop_control` 在独立协调进程及隔离域 42/232 桥接进程中运行；启动及每 4 秒持续探测 MDU `:56444` 确认 `motion_player` 未监听，持续监测 `GetAction`（`MOTION`）、三路急停开关和 `/motion/control/arm_joint_command` 外部写入流。任一前提不满足或超时均自动暂停输出。
4. 松开握把，长按 X+A 1 秒标定。松键后握住两侧 Grip 开始跟随。松开任一握把暂停，双松后重握继续。长按 Y+B 1 秒结束本轮。
5. 若数值进程异常退出，重新调用画布已有的 `start`。这会重建已退出的求解进程，清除旧目标，等待重新握持。健康会话重复启动不会重建。桥接故障或外部命令侵入时，先查明原因再停止并重启卡片。
6. 示教请另加 `a3_teaching` 卡片，打开 A3 的[本地工作台](skill_workbench/)。工作台从 G1 复制后独立维护，A3 镜像只需要 A3 目录和 `common`。两张卡共用一个遥操会话。正常回放结束后，按第 4 步重新标定即可继续跟随，无需重新执行 `start`。参见[两张卡片的使用流程](README.md)。
7. 使用结束后关闭「智能控制」。等待 Control 的 `stop` 完成，确认双臂停稳且 `motion_player` 已开启，再交给其他人。

### motion_player 自动启停

部署前须核对 ADU 宿主 `agi` 账号到 MDU `agi@10.42.10.12` 的受限 SSH 密钥授权和主机密钥。沿用只允许执行 `motion_player` 启停请求的授权。驱动通过宿主的 PID 和网络环境核对 MDU 主机名，按 [AimDK v3.3 关节控制说明](https://open.agibot.com/docs/aimdk/a3-ultra/v3_3/dev_guide/07-01-motion_control) 访问 MDU 本机 `127.0.0.1:50080` 的 `stop_app` 和 `start_app`。驱动不会创建密钥或修改授权。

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

沿用 [#699 的 CUT 实测记录](https://github.com/4paradigm/phanthymotus-driver/pull/699) 中的停止位置流方式。桥接进程收到 `arm_stop` 后先在写入线程销毁当前 ROS 发布者，再等待停发后源时间戳向前推进的双臂反馈。需要同一代的 14 个关节速度连续低于 0.05 rad/s，且末次观测跨过 30 ms 窗口。原有 400 ms 等待时间不变。未确认时报告 `arm_stop_unconfirmed`，下一轮只有在重新取得控制权后才能创建新发布者。

[AimDK v3.3 §7.1.5](https://open.agibot.com/docs/aimdk/a3-ultra/v3_3/dev_guide/07-01-motion_control) 描述位置指令流和状态话题，未列出单独的主动停臂 RPC。上述回执只能说明命令流已切断且观测到低速。#699 的保持后断流数据无法证明运动中立即刹停，也不能证明固件已清空旧目标。本次只做离线验证，部署前仍需在受控现场独立核验运动中松握和回放中断的实际停稳情况。

## 记录和恢复

记录源提交、镜像、平台/Python/依赖版本、自检结果、卡片 info、关键错误日志、输入和反馈序号/年龄、停止后进程结果。共享测试结束后，按预先确认的方式恢复原部署，并由当班调试人员确认。

不要清除技能、配对凭据、证书或数据卷；不要将带凭据的 inspect 输出、配对信息或登录密码提交到仓库。

## 分段时延与首故障事件记录

### 专用协调进程

ROS桥接子进程的JSON事件现在使用独立继承的socket，不再复用stdout。serve入口在导入ROS前安装logsafe，并设RCUTILS_LOGGING_USE_STDOUT=0；stdout/stderr只作为普通日志，Python日志受原子行保护。JSON发送仍有专用锁与128KiB单包边界，不经过logsafe的日志截断。ROS或原生库即使写stdout，也无法写入协议socket；非法协议记录仍故障退出，不静默跳过或自动重启。数值子进程入口也安装logsafe，其JSON原本即使用独立socket。

`device.py` 现在注册 `TeleopProcessCard`，实现 `PREFIX` 和 `(plugin_config, namespace, executor)` 构造接口。通用 A3 主进程仅保留低频 MCP 生命周期/状态代理，不在其中加载运动学、接收 PICO 帧或计算 FK。标准参数被保存供框架识别；当前只支持固定的单设备预览协议，不新增可配置任意 topic 或硬件控制选项。

画布 start 才启动专用协调进程；此前的 TeleopPreviewCard 作为其内部运行时，承载会话、反馈/FK、IK结果消费、参考安装及调度线程。它再启动域42/232桥接和数值子进程。MCP父代理与协调器使用本地有界JSON socket，原始时效/代次门槛保持不变。info新增coordinator_pid，timing_trace全部来自协调进程，不混入通用驱动的时钟统计。

专用协调器及其后代属于独立进程组。`stop` 优先请求运行时清理。若恰逢实机首次加载或保存录制，且驱动能独占空闲的双臂输出锁，就分别在启动请求期限内或最多 5 秒内等待该操作结束，再取得停止回执。输出已被占用时不延长等待。协调器阻塞时会关闭 socket 并终止该进程组，无法确认交权时不重启 `motion_player`。

启动取消、协调器崩溃或 IPC 失败后均不自动重放目标。重新启动需建立新会话并重新标定。Core、PICO 服务和厂商进程不属于该进程组。进程隔离只消除通用驱动解释器内的 GIL 竞争，不能保证系统调度和 DDS 时延。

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
/usr/bin/arch -x86_64 .venv/bin/python agibot/A3/engineering/replay_teleop_timing.py
/usr/bin/arch -x86_64 .venv/bin/python agibot/A3/engineering/stress_teleop_worker.py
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

## 依赖说明与后续里程碑

- 双臂跟踪使用已锁定的二进制运行库。依赖来源与镜像精简方式见上文。
- `teleop_output.py` 与 `device.py` 中的既有 `arm_control` 共用同一跨进程数据卷文件锁（`/opt/phanthy-motus/data/a3-arm-output.lock`），防止本地多卡并发写臂；同时通过桥接持续监测 MDU `:56444`、`GetAction`、三路急停和外部 arm 命令流，并在停发前检查桥接健康状态与显式发送 `arm_stop`。
- `a3_teaching` 已支持工作台、保存技能和动作包导入导出。头显实时骨架可视化和末端目标提示留待后续开发。

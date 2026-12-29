# Panther Pro 右臂抓取闭环（本地交互任务）

> 状态：离线与反馈模拟测试已完成；**真机验证待完成**。
> 默认 `dry_run: true`，不会在导入、启动或测试时自动驱动任何电机。

本程序为 UniX AI Panther Pro（OmniPicker 平行夹爪）提供右臂单臂抓取闭环：
`target X Y Z` + `width W` 后，一条 `pick X Y Z W` 完成预抓取、按宽度预张开、
IK 沿抓取方向接近、闭合夹爪、真实反馈确认持物、抬升和抬升后复查。
视觉识别、大模型选点、双臂协同不在第一阶段范围内，目标坐标由已标定的人工输入给出。

## 1. 文件与职责

| 文件 | 职责 |
|---|---|
| `right_arm_model.py` | 右臂 URDF FK、8 自由度 DLS IK、`base_link→body_link` 升降变换、OmniPicker TCP 变换 |
| `arm_servo.py` | 16 轴 `motus.control/1` 卡片；新增进程内局部连续流，沿用 `ControlSink`、限位、看门狗、控制器切换和 50 Hz 输出 |
| `eef_grasp.py` | 宽度/力度档规划、预张开、夹持、持物判定、释放，以及 `motus.eef_profile/1` 声明 |
| `gripper_model.py` | 右 OmniPicker 宽度曲线、开度反馈、持物判定的纯函数 |
| `grasp_executor.py` | 任务编排、连续轨迹、阶段评估、动作历史、undo/home/place、stop/recover；对 MCP 暴露 `grasp` 卡 |
| `grasp_cli.py` | 可长期运行的交互式 CLI；只作为本机 MCP 客户端，不直接发布 ROS 命令 |
| `grasp_config.yaml` | 任务级运动、容差、工作空间、CLI 默认值；现场调优集中在这里 |
| `config.yaml` | actuator 卡片开关与夹爪标定；`plugins.grasp` 指向任务配置 |

`arm_servo`、`eef_grasp`、`grasp` 已注册到 `plugins.py`、`driver.yaml`，
并加入 `main.py` 的 `local_only_tools`（仅回环无 `Origin` 可调用）和 `Dockerfile`。
`grasp` 卡只有 `dry_run=false` 且 `confirm="LIVE"` 的显式 `mode` 请求才会启用真实控制。

## 2. 真机控制数据流

### 2.1 机械臂

```
grasp_cli
  └─ loopback MCP tools/call(grasp, action=...)
       └─ PantherGraspTaskPlugin
            ├─ RightArmModel: base_link 目标位姿 → 8-DOF IK（上一轨迹点热启动）
            ├─ 密集路点 → 时间参数化轨迹（速度/加速度上限，0.4 s 最短平滑段）
            ├─ 全路径预检查：URDF 限位、分支跳变、工作空间、躯干避让、桌面净空
            └─ ArmServoPlugin.start_local()/submit_local()
                 └─ ControlSink（joint limits / TTL / watchdog / 跟踪）
                      └─ 50 Hz Limiter
                           └─ PantherDevice._publish_arm_positions()
                                └─ /dual_arm_forward_position_controller/commands (Float64MultiArray)
                                     └─ 实际机械臂控制器 → 电机运动
                                          └─ /joint_states → 任务实时反馈
                                               └─ FK 实测 TCP/姿态 → 阶段结果
```

所有 16 个目标中，左臂 8 轴始终使用动作开始时的真实测量值保持，不填零；
右臂 8 轴为规划值。控制器切换、停流恢复由 `ArmServoPlugin` 自动完成，
用户不需要逐路点或逐关节确认，也不需要手动切换控制器。

### 2.2 夹爪

```
grasp 任务 → PantherEefGraspPlugin.prepare_grasp/grasp/check_grasp/release
  → PantherDevice.eef_grasp_command("right", position)
  → /right_gripper/gripper_command (unix_msgs/GripperCommand)
  → 右夹爪实际控制器
  → /right_gripper/joint_states
  → device.gripper_sample("right") → PantherEefGraspPlugin
  → 持物判定 / 抬升前检查 / 抬升后复查
```

夹爪卡声明 `motus.eef_profile/1`，`arm_servo` 声明 `motus.control/1`。
外部 ActuCore `armnavi/ik` 仍可使用这两个卡片；本任务通过进程内调用使用同一套
底层控制器和发布者，不创建另一路 ROS 接口。

## 3. 坐标、单位和 TCP

- CLI 的 `target X Y Z` 与 `pick X Y Z W` 默认单位是 **毫米**，参考系为
  **`base_link`**；内部统一弧度/米。`width W`、`lift MM` 也是毫米。
- 四元数输入/输出顺序统一为 **xyzw**。
- 目标坐标表示**已标定的抓取 TCP 中心**，不是仅物体表面点，也不是 `link_rf` 原点。
- `link_rf` 到抓取中心的固定变换来自 URDF 固定关节与现场已测指尖中点；
  `pocket_depth_m=0.03 m`（30 mm，位于指尖后方）目前只是 **估计值**，
  在 `eef_grasp` 配置中标为 `source: estimated`，真机使用前必须实测 TCP。
- `target` 可选带四元数：`target X Y Z QX QY QZ QW`。不指定姿态时，
  live 模式使用当前实测 TCP 姿态，dry-run 离线规划使用 `dry_run_seed` 的标称姿态；
  输出中会明确给出 `orientation_source`。不要假设默认姿态适用于所有抓取对象。
- 升降台偏移由 URDF `base_joint→body_joint` 链解析。若 live URDF 中该关节仍是
  移动副，`grasp.require_fresh_body_height_live=true` 要求
  `/lifting_controller/joint_states` 新鲜；否则拒绝基于错误的 `base_link`
  坐标做真实运动。若 live URDF 已把升降固定为 fixed，则直接使用 URDF 固定变换。

## 4. IK 与时间轨迹

- 复用 `teleop_kinematics.PantherArmKinematics` 的 8 自由度 FK/雅可比与阻尼最小二乘 IK；
  `RightArmModel` 增加 `base_link` 基座链和 TCP 变换。
- 初值为当前实测右臂关节；沿 Cartesian 直线/姿态最短弧以 3 mm 划分路点，
  后继路点以上一路点作为 IK 初值。每个路点都会检查求解残差和
  `max_ik_step_rad`，防止腕部翻转或 IK 分支跳变。
- 整段路径先全部求解和限位/工作空间检查，再以五次平滑时间参数化生成
  连续轨迹；速度/加速度超过配置时整体拉长时间，超过 `max_trajectory_s` 则拒绝，
  不会只截断轨迹前半段。
- 频率：任务控制环按 `motion.control_hz`（默认 50 Hz，以实测控制器跟踪为准）
  发送 setpoint；`arm_servo` 输出循环为 50 Hz，并继续经过原有速度/加速度
  `Limiter` 与 `ControlSink` 限位。最终频率需现场核对控制器。
- 阶段只要求任务需要的空间精度，不要求每个中间路点精确到位：
  `COMPLETED / PARTIAL / STALLED / FAULT / STOPPED` 是结果分类。
  默认完成容差见 `grasp_config.yaml` 的 `stage_tolerances`（预抓取 20 mm、
  接近 12 mm、抬升 15 mm；必须现场校准，不是已测量值）。
- 正常稳态误差不会在保持段被判成停滞：停滞判定只在**规划 setpoint 本身已开始
  有效运动**（相对轨迹起点超过 `stall_progress_rad`）且仍在要求运动时才启用。
  命令到达终点后的持续偏差属于稳态误差，按 `COMPLETED/PARTIAL` 分类。
- `pick` 的中间阶段允许有限度的 `PARTIAL`：预抓取/接近结果必须同时落在
  `partial_handoff` 配置的残差边界内（默认预抓取 50 mm / 0.20 rad，接近
  30 mm / 0.15 rad），超出边界仍中止；接近后的最终夹持是否成功始终由真实
  夹爪位置反馈决定。抬升只有在 `lift_partial_min_progress_ratio`（默认 0.75）
  以上的实测上升量且抬升后持物仍被确认时，才接受 `PARTIAL` 抬升结果。

## 5. OmniPicker 夹爪与持物判断

- 夹爪标定只使用右夹爪：`width_mm = offset + amplitude*cos(phase + rate*position)`，
  由已测右 OmniPicker 数据推导（PR #715）。左夹爪未标定，宽度动作会被拒绝。
- `width W` 是物体宽度。力度档是**夹紧余量**（squeeze depth），不是力控制：
  `gentle≈3 mm`、`medium≈5 mm`、`firm≈8 mm`；目标闭合宽度为
  `max(min_width, W - squeeze)`，预张开宽度为 `min(max_width, W + margin)`。
  OmniPicker 本身没有独立力传感器，不能把档位当作测得力。
- 持物证据**仅使用停止后的夹爪位置反馈**：
  `min(commanded, closed_position) - stopped_position >= holding_threshold`。
  未稳定为 `uncertain`，无新鲜反馈为 `no_feedback`，都不算持物成功，也不会进入抬升。
  `effort` 只作为诊断信息返回；**不参与持物判断**。PR #715 已实测记录：夹空与夹住时
  effort 都可能达到同一固定限值，不能当力传感器用。
- `settled` 本身不被当成“已执行结果”：预张开/释放必须真正到达目标位置容差
  `settle_position_tolerance`（默认 0.02 归一化位置）；闭合夹持必须在命令后测得
  从命令前开度向闭合方向的实际移动，静止的旧位置不会被当成持物证据。
  `check_grasp` 复用握持时的基线，同样要求闭合证据；夹爪卡死时 `release` 不会清除持物锁。
- 夹爪反馈新鲜度、稳定等待和超时可在 `config.yaml` 的 `plugins.eef_grasp` 中调。
  `check_grasp` 只读复查，不会自动张开夹爪。
- 持物锁：`held == true` 或 `held == null`（不确定）都会保持保护锁；
  `gripper` 普通卡片和 teleop 夹爪控制会被拒绝；只有显式 `release` 才会清除。
  该锁只在内存中保存，driver 重启后丢失。
- 释放不会由 `home/undo/place/recover` 自动触发；`place` 只沿记录的抬升路径下降，
  随后仍需显式 `release`。

## 6. 动作历史、undo、home、place 与 stop

- 每个动作记录：起始实测关节、实际已发送的 setpoint 列表、实际结束关节/末端、
  分类、空间/姿态误差、夹爪快照、持物状态和抬升高度。
- 动作被 stop/异常中断时，只保留已经实际发送的部分；未到达的路点不写入历史。
- `undo` 只撤销最近一条记录，要求当前实测末端与记录终点在
  `history_rebind_tol_rad` 内；不满足时拒绝重放并提示检查/恢复，不强行归位。
- 部分撤销/归位后，会按**实测当前关节位置**截断剩余历史，不会保留超过当前位置的
  未来路点；反向执行中若反馈丢失，先标记 `needs_resync` 并拒绝下一次回放，
  `recover` 读到新鲜反馈后再重新同步历史终点。
- `home` 在动作前校验整条逆向历史链：逐条检查当前姿态、夹爪持物情况、
  路径限位与工作空间；然后逐条逆序执行，每完成一条才从历史弹出。
- 没有任何历史时，`home` 返回 `NO_HISTORY`，不会声称已经在初始位；历史曾因
  `max_history_records` 被淘汰时返回 `home_history_unavailable`，要求重新规划或
  显式控制，不会返回虚假的 `COMPLETED`。
- `place` 只接受最近一条为 `lift` 的记录，沿其运动路径下降且不发送夹爪命令。
  下降完成后仍会复查持物；若下降过程中失持，返回 `grasp_lost` 且不把 `placed` 置为 true。
- 整个历史回放不发送任何夹爪开合指令；持物时保持夹爪闭合。普通可恢复异常后
  用 `recover` 重新读取反馈和控制器就绪状态，保留持物锁与历史，不要求重启。
- `stop` 在另一 HTTP/MCP 线程处理，设置独立停止事件；控制环每个 tick 检查它。
  这能停止继续下发目标并让 `arm_servo` 停流/恢复控制器；它**不替代硬件急停**。
- 夹爪等待使用停止事件的可中断等待；`stop` 检查先于每个夹爪命令发送。
- 抓取任务活动期间，外部 `arm_servo.start`、`eef_grasp` 的写动作以及
  `arm_control/teleop_control`/普通 `gripper` 都会被拒绝；任务自身通过内部
  入口使用同一底层控制器，避免并发抢占。

## 7. 真实安全保护与物理依据

| 保护 | 依据/位置 |
|---|---|
| 关节位置限位 | bundled URDF ∩ live `/robot_description` 限值（`ControlSink` + 整轨迹检查） |
| 速度/加速度限制 | `arm_servo` 既有 `Limiter` + task 时间参数化上限；需按现场实际跟踪调优 |
| 控制权互斥 | `arm_servo` / `arm_control` / `teleop_control` 既有仲裁；`grasp` 启动前检查占用 |
| TTL、watchdog、通信失效 | 复用 `common.control.ControlSink`；关节流丢失超 `feedback_loss_grace_s` 判 FAULT |
| 持续跟踪偏差 | 默认 >0.35 rad（约 20°）持续 0.8 s 才判 FAULT；少量稳态误差不会触发 |
| 停滞 | 剩余 >0.08 rad 且 2.0 s 无 >0.01 rad 进展才判 STALLED；阈值可现场调优 |
| 工作空间/桌面/躯干避让 | `grasp_config.yaml` 的配置盒、桌面净空、躯干圆柱；**不是完整网格碰撞检测** |
| 抬升前持物确认 | 必须 `eef.check_grasp` 返回 `confirmed_held=true`，否则不执行抬升 |
| 抬升后复查 | 抬升完成后再次 `check_grasp`，失败返回 `grasp_lost`，不自动张开 |
| 持物保护 | 持物/不确定期间拒绝普通夹爪、teleop 夹爪和 `prepare_grasp`；只有 `release` 显式释放 |
| 控制器恢复 | `ArmServoPlugin.stop_local()`/`stop()` 恢复切换前状态；失败返回 FAULT |
| 人工中止 | `stop` 事件每 50 Hz tick 检查；硬件急停仍是独立的物理保护 |

**未完成/未验证的安全边界**：仓库没有 Panther 碰撞网格模型；上述工作空间/桌面/躯干
参数只是保守默认值，`workspace.verified=false`，使用前必须以现场实测标定并评审。
没有腕部力/力矩传感器，也没有触觉/电流接触检测；夹爪持物只依赖位置反馈。

## 8. 启动与部署

镜像仍按现有 `unixai/panther` 构建流程构建，不需要新 pip/apt 依赖；
`Dockerfile` 已复制新模块与 `grasp_config.yaml`。

### 8.1 Dry-run（默认，安全）

```bash
# 在 driver 容器内（推荐，grasp 工具是 local_only）
docker exec -it embodied-unixai-panther python3 /work/grasp_cli.py --dry-run
```

也可以在运行中的容器里直接验证只读状态和规划：

```bash
docker exec -it embodied-unixai-panther python3 - <<'PY'
import json, urllib.request
def call(action, **args):
    body = json.dumps({"jsonrpc":"2.0","id":1,"method":"tools/call",
        "params":{"name":"grasp","arguments":{"action":action, **args}}}).encode()
    req = urllib.request.Request("http://127.0.0.1:15792/mcp", data=body,
        headers={"Content-Type":"application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.loads(r.read())["result"]["content"][0]["text"]
print(call("status"))
PY
```

### 8.2 Live（显式确认一次，真实运动）

```bash
docker exec -it embodied-unixai-panther python3 /work/grasp_cli.py --live
```

启动后会打印实时状态并要求输入一次 `LIVE`；确认一次后整个会话不再逐动作确认。
非交互/有人监护的脚本可显式使用 `--live --confirm-live`（仍只注入一次
`confirm="LIVE"`），但必须另行落实硬件急停和现场监护。
任务配置的最大关节速度/加速度必须至少比 `arm_servo` 的上限低 5%，否则 live 模式
会以 `speed_config_conflict` 拒绝启用，避免真实运动中途被伺服层拒绝指令。

> `grasp` 卡在 `local_only_tools` 中，只接受回环且无浏览器 `Origin` 的请求。
> 因此推荐 `docker exec` 进入 driver 容器运行 CLI；不要把 15792 暴露到外部网络。

## 9. 操作示例

```text
panther> status
panther> target 421.34 -356.70 690.43
panther> width 60
panther> preview
panther> pick 421.34 -356.70 690.43 60
panther> place
panther> release
panther> home
panther> exit
```

`preview` 只输出三段 IK/时间轨迹和夹爪规划；`pick` 内部自动完成：
预抓取运动 → 按宽度 `prepare_grasp` 预张开/提交 plan → 沿 TCP +Z 接近目标 →
闭合与真实夹爪反馈判断 → 确认持物后沿 `base_link +Z` 抬升（默认 100 mm）→
再次确认持物。任一关键阶段未确认就停止并要求处理，不会把指令写入成功当成完成。

也可逐步操作：`pregrasp` → `open` → `approach` → `grasp` → `lift 100` →
`place` → `release` → `home`；`check` 可只读复查持物，`undo` 可撤销最近一条
安全可逆的机械臂运动（不改变夹爪）。

`exit` 不会发送 home/release 等运动命令。若当前未持物且没有已提交的抓取计划，
CLI 会尝试把任务切回 dry-run；若夹爪持物/不确定或仍有已提交计划，则保留 live 状态
以免隐藏持物锁，此时必须先显式 `release` 才能重新进入 dry-run。

## 10. 异常恢复

1. 发现异常时 CLI 会打印 `state/code/error`，运动异常还包含
   `diagnostic.reason/measured/threshold/duration_s/control_owner/arm_state/gripper_state/held/suggested_command`。
2. 在交互会话中输入 `stop`（或 Ctrl+C，仍会请求 stop）；不要用手去掰夹爪/机械臂。
3. `status` 查看实测关节、TCP、控制器、夹爪反馈和持物锁；确认硬件急停/电源/机器人无碰撞。
4. 只读 `recover` 重新读取 `/joint_states`、URDF 限值、控制器/夹爪反馈，不自动清除持物锁或历史。
5. 持物时先处理现场风险：若物体已在安全放置高度，可 `place`（仅沿已记录 lift 路径下降），
   再显式 `release`；否则保持夹爪闭合，不要强制 `home`。如果之前的 CLI 会话退出时
   处于 live 持物状态，可重新运行 `--live` 并确认一次；重复进入已 live 模式是
   保持状态的无操作，不会清除持物锁，随后仍须显式 `release`。
6. 历史终点与当前姿态不一致时，`undo/home` 会拒绝并给出 `history_mismatch`；
   需要用现有 `arm_control`/teleop 安全地重新定位，或从安全状态重新规划抓取，
   不要把旧路径强行套到新姿态。
7. 如果只是普通抓取步骤失败，重新 `preview`、调整 `target/width` 后重新执行；
   不需要重启机器人、容器或驱动。只有硬件/通信/控制器故障或 `recover` 仍不通过时才排查底层。

## 11. 测试

在仓库根目录，Python 3.10+、numpy、PyYAML、pytest 可用时：

```bash
python -m pytest \
  unixai/panther/tests/test_right_arm_model.py \
  unixai/panther/tests/test_grasp_executor.py \
  unixai/panther/tests/test_grasp_cli.py \
  unixai/panther/tests/test_arm_servo.py \
  unixai/panther/tests/test_eef_grasp.py \
  unixai/panther/tests/test_grasp_integration.py \
  tests/test_control_sink.py tests/test_urdf_topic.py -q
```

已完成的离线/反馈模拟覆盖：

- URDF 路径与 XML 文本加载、body 升降偏移、TCP 与 `link_rf` 区分、xyzw 四元数、单位换算；
- FK/IK 一致性与不可达目标残差、整段轨迹的速度/加速度/时间单调性；
- dry-run preview/pick 不产生硬件命令且不声称成功；
- 模拟持物/夹空/抬升前反馈失效/抬升后滑落；夹爪 effort 不再单独确认持物；
- 少量稳态误差、反馈抖动、电机滞后与设置稳定窗口；反馈中断判 FAULT、控制权占用拒绝；
- 运动期间并发 stop、pick→place→release→home 全流程与 undo；失败后不自动松爪；
- CLI 解析、MCP client、一次性 live 模式和诊断文本。

**Windows 本机说明**：Panther 其他既有测试中有依赖仅 POSIX 的
`os.fchown`/`os.O_NOFOLLOW` 以及 SQLite 文件占用清理的用例，在 Windows 上会失败；
这是原有跨平台测试限制，与本次抓取代码无关。镜像中的 Ubuntu/ROS 2 环境不受影响。
本次新增与抓取相关测试必须全部通过。

## 12. 真机验证待完成清单

以下项目**尚未在真实机器人上完成**，不得用离线测试结果替代：

1. 核对当前 Panther Pro 型号、live `/robot_description`、升降台 `base_link→body_link`
   实际变换、左右臂关节名称/顺序和控制器实际激活状态。
2. 只读核对 ROS Domain 0/42、`/joint_states`、`/robot_description`、夹爪反馈
   `/right_gripper/joint_states`、`/controller_manager/list_controllers` 与实际控制权仲裁。
3. 标定 TCP pocket 深度（当前 30 mm 为估计）和指尖/工具安装方向；在真机验证 FK TCP
   与实测夹爪中心一致。
4. 复核右 OmniPicker 宽度曲线、`holding_threshold`、`closed_position`；准备轻质、不同宽度
   物体样本，记录真实夹空/夹住/滑落数据；现场调优后更新配置。
5. 标定桌面高度并更新 `workspace.table_z_m`；测量并确认工作空间盒、躯干圆柱位置和半径。
   完成前 `workspace.verified=false`，不能把配置盒当作完整碰撞验证。
6. 核对 `arm_servo` 的 `arm_speed`、加速度、watchdog/TTL、50 Hz 实际输出和控制器跟踪；
   先在有人监护、硬件急停就绪、低速空载、小范围条件下验证关节流与停止/恢复行为。
7. 按以下顺序完成真机运动验收：低速空载小范围运动 → 连续轨迹 → 预抓取 →
   空载夹爪开合 → 轻质测试物体抓取 → 小幅抬升检持物 → 完整抓取/放置 →
   历史路径归位 → 多次重复抓取与成功率记录。
8. 记录任何过载/碰撞/夹爪异常样本及恢复步骤；不要把本 README 的容差和默认值当作
   已通过硬件认证的阈值。
9. `partial_handoff`、`lift_partial_min_progress_ratio`、`settle_position_tolerance`
   是本次审查后为正常稳态误差设定的**可调起点**，尚未在真机上标定，不能当作已验收阈值。

## 13. 参考实现与审查来源

- PR #1102 `feat(panther): add arm_servo and eef_grasp for armnavi/ik manipulation`
  head `69760a055a1d10122b120298abe8a2f6c8b0bfa8`（未合并；本分支按需移植其
  `arm_servo`/`eef_grasp`/`gripper_model`、共享 URDF latch/ControlSink burst 窗口；
  未合并整个 PR，最新审查记录为空代码评审，仅见构建结果）。
- PR #1101 `add LLM-selected grasp planning loop` head
  `52a5c24c270135d37e69eb6f2bc70a74634e058c`（学习其 plan → prepare → grasp →
  check → release 分离和真实反馈处理；Panther 使用平行夹爪，不复用灵巧手参数/阈值）。
- PR #1013 `fd04bd9fe31fc5912e093bdf85dd5cc98486d7bd`（arm_servo 安全检查思路）。
- PR #715 `ce51458dfb026b29a1e06861bc9b7fe994dd30f1`（OmniPicker 宽度标定与
  effort 非判别性结论；未整 PR 合并）。
- PR #1029 merged closed-loop sample `ea5a29a3023e09fd9751eca0e8d0a8640d24ba4c`。
- PR #788 merged teleop/teaching sample `d4c90f1b6cb22dd939d72c895d3e510c022e9493`。
- 本分支基于官方 `main` @ `03a04a19a02e74bbbc6560c558274fb14a731976` 的独立开发分支
  `feat/panther-pro-ik-pick-20261229`。

> 说明：官方 PR #1102 的 `eef_grasp` 初稿曾用 effort 阈值补充持物判断；本实现依据
> PR #715 的实测结论和“不得虚构力传感器”的要求改为仅位置反馈判断，并明确了
> confidence/limitations 字段。

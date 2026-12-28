# Panther 抓取能力说明（arm_servo + eef_grasp）

> 状态：代码与离线单测已完成，未做真机验证；`arm_servo.dry_run` 与 `eef_grasp.dry_run` 默认均为 `true`。

## 1. 目标

为优理奇 UniX AI Panther 驱动（`unixai/panther`）提供 ActuCore `armnavi` + `ik` 所需的驱动侧抓取接口：

- `arm_servo`：16 轴纯双臂连续位置伺服，供 `ik` 下发关节流。
- `eef_grasp`：OmniPicker 夹爪的规划、预张开、抓取确认、复查与释放。
- 空间抵近、对准推进、抬升/后退继续由 ActuCore 通用 `armnavi` / `ik`（`phanthymotus#546` 契约）负责。

## 2. 基本信息

| 项目 | 内容 |
|---|---|
| 仓库 | `4paradigm/phanthymotus-driver` |
| 驱动目录 | `unixai/panther/` |
| 目标平台 | UniX AI Panther 移动双臂机器人（OmniPicker 平行夹爪） |
| 分支 | `feat/panther-grasp-action` |
| 基线 | `main` @ `536ed81e` |

## 3. 实现

### 3.1 共享控制层

- `common/control/urdf_topic.py`：`LatchedUrdfPublisher` / `qos_latched`，锁存发布 URDF。
- `common/control/sink.py`：默认关闭的 opt-in `burst_velocity_window`。
- 对应测试：`tests/test_control_sink.py`、`tests/test_urdf_topic.py`。

### 3.2 `arm_servo`（`unixai/panther/arm_servo.py`）

- `motus.control/1` / `joint_position` / `dof: 16`，关节名 `joint_la0..7`、`joint_ra0..7`。
- 只声明 `x-resource: ["arm_l", "arm_r"]`，不占用夹爪通道。
- descriptor 包含 `groups`（`arm_l`/`arm_r`，`tip_link` 为 `link_lf`/`link_rf`）和
  `urdf_topic: /<namespace>/panther/arm_servo/urdf`。
- domain 42 接收 `control/joint`（默认 `/actucore/ik/cmd`），经 `ControlSink`
  限位/新鲜度/TTL/看门狗/突发速度窗口检查后，以 50 Hz 限速限加速度跟踪并发布到
  `dual_arm_forward_position_controller`（domain 0）。
- 默认 `dry_run: true`，必须显式 MCP `start`；实测启动前校验实时 `/joint_states`、
  实时 `/robot_description` 限位与硬件就绪；`arm_control` / live `teleop_control`
  会先暂停 servo 并恢复控制器，之后可 `resume` 重新建立基线。
- 看门狗 / TTL 到期 / `stop` / 驱动关闭时保持当前位姿或恢复控制器。
- 未接入腕部力/力矩传感器（`force_torque: null`），驱动内无碰撞检测。

### 3.3 `eef_grasp`（`unixai/panther/eef_grasp.py`）

- 声明 `motus.eef_profile/1`（`panther_omnipicker`，`approach_mode: side`，
  TCP 偏移由实测指尖点与 `link_rf`/`link_lf` 固定变换推导，pocket 深度 30 mm
  为估计值，`source: "estimated"`）。
- 采用**开口宽度 + 力度档（夹紧余量）**：`gentle ≈ 3 mm`、`medium ≈ 5 mm`、
  `firm ≈ 8 mm` 比物体宽度窄。
- 动作链：`plan_grasp`（只读）→ `prepare_grasp`（提交 plan_id、预张开并等待稳定）
  → `armnavi.align_and_insert` → `grasp`/`hold`（闭合、等待反馈、返回
  `held/confirmed_held/outcome/align_and_insert`）→ `check_grasp`（只读复查）→ `release`。
- 兼容 `armnavi` 一键 pick 的旧 `grasp_type` 字段（接受并忽略），桥接
  `control/grasp`（`motus.grasp/1`，默认 `/actucore/armnavi/grasp_cmd`）与
  `state/grasp`（`/<namespace>/panther/eef_grasp/state`）；重复 `req_id` 重试复用缓存回执。
- 反馈判定：停住位置比指令短 ≥ `holding_threshold`，或停稳后受力 ≥ `contact_effort`
  （命令位置 ≤ `effort_position_limit`）判为夹住；无反馈/未稳定为
  `no_feedback`/`uncertain`，不算成功且保留夹爪保护锁。
- `dry_run: true` 默认不驱动夹爪、不确认夹住。当前只有右夹爪宽度标定；
  左夹爪执行宽度/抓取动作会明确报错，需先实测 `width_calibration.left`。
- 持物/不确定期间，普通 `gripper` 卡与 `teleop_control` 的夹爪控制会被拒绝，
  必须显式 `release`。持物锁仅内存保存，驱动重启后不保留。

### 3.4 接线与测试

- `device.py`：`arm_servo` 暂停/恢复仲裁、`_publish_arm_positions`、
  `eef_grasp_command`、`gripper_sample`、持物保护。
- `plugins.py`、`config.yaml`、`driver.yaml`、`Dockerfile`、`main.py`、`core_bridge.py`。
- 离线测试：`tests/test_arm_servo.py`、`test_eef_grasp.py`、`test_grasp_integration.py`。

## 4. 未验证项

- 真机标定与验证：TCP pocket 深度、左臂工具几何、左夹爪宽度曲线、实际抓取/滑脱样本。
- 视觉识别与抓取位姿估计由上游感知 / Agent Core 提供。

## 5. 真机启用前

- 保持 `dry_run: true` 验证画布连线与 `ik`/`armnavi` 协商。
- 实测左臂工具偏移、左夹爪宽度曲线，写入 `config.yaml`。
- 低速小物体试点并记录到 `VALIDATION.md`，确认可靠后再关闭 `dry_run`。

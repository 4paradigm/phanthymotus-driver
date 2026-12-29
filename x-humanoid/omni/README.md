# X-humanoid Omni (`x-humanoid/omni`)

Driver bundle for the X-humanoid **Omni** (天骄 / Omni-Ultra), a 21-DOF biped on a Jetson Thor.
MCP endpoint `http://127.0.0.1:15753/mcp` (loopback only — it moves the robot and has no auth).

## How it fits together

```
host (Ubuntu 24.04, ROS 2 Jazzy, domain 0)          this container (ros-base Humble)            Agent Core
  body_control.service  /body/status, /power/status ─┐                                          (domain 42)
  rl_control.service    /hric/motion/status          ├─ OmniTelemetryHub ─ state / loco_state ─▶ cards
  livox_mid360s.service /livox/lidar                 │                    lidar_cloud
                        /hric/robot/cmd_vel  ◀───────┴─ loco / switch_mode ◀──────────────────── tool calls
                        /hric/motion/set_motion_mode, /sbus_data/event
  systemd  ◀── D-Bus ── HostServiceSupervisor
```

- Dual-domain ROS, the MCP server and registration are `common/vendor_runtime.py`; `main.py`
  only lists the bundle members. Both domains inside this container run on the loopback FastDDS
  profile (`/opt/phanthy-motus/dds-local.xml`), so this container emits no LAN/multicast DDS
  traffic. (Note: Omni's pre-installed host units `body_control` and `rl_control` run under
  their own FastDDS defaults including SHM — restricting the host domain-0 stack to loopback
  requires host-side DDS configuration outside this container.)
- Vendor messages (`msgs/`) are compiled in the Dockerfile's builder stage.

| File | What it owns |
|---|---|
| `main.py` | which plugins exist, in start order |
| `omni_state.py` | `OmniTelemetryHub` (one subscriber per vendor topic, shared by every card), `StatePlugin`, `LocoStatePlugin`, `LidarPlugin` |
| `loco.py` | `loco` (velocity) and `switch_mode` (FSM transitions), all motion gates |
| `omni_preview.py` | Core 域的 Navi 速度预览和原厂腰部速度诊断 |
| `joints_spec.py` | joint table, FSM names, `walk_mode` / SBUS enums |
| `host_services.py` | starting and watching the host systemd units |
| `camera.py` | optional chest RealSense D455 bridge — **disabled, not yet run on a robot** |

## Cards

| Card | Type | Notes |
|---|---|---|
| `model` | resource | URDF (`resource/omni_model.urdf`) |
| `joints`, `imu`, `posture`, `battery`, `motors`, `power_board`, `remote_event` | sensor | from `/body/status`, `/power/status`, `/sbus_data/event` |
| `loco_state` | sensor | `motus.odom/1` + FSM state |
| `loco_servo` | actuator | 只读预览 Navi 指令与腰部反馈，不运动、不停车 |
| `lidar_cloud` | sensor | Livox Mid-360, `sensor/pointcloud`, rotated upright, ≤3000 points/frame |
| `loco` | actuator | `move` / `stop_move` / `get_motion_state`; `vyaw` in deg/s |
| `switch_mode` | actuator | FSM transitions, see below |
| `camera_rgb`, `camera_depth` | sensor | only when `plugins.camera.enabled: true` (build with `--build-arg INSTALL_CAMERA_DEPS=1`) |

`driver.yaml`'s `cards:` must match the default tools; a test enforces it.

## 用 Navi 检查底盘速度接线（只读）

预览默认可搜索，注册时不创建订阅。只有画布接线并启动预览后才订阅速度话题。
本卡没有运动发布器或制动通路。不要将预览描述中的限值用于实动。

1. 驱动启动时读取 `config.yaml`。随包配置和缺少 `plugins.loco_servo` 的旧挂载都默认注册。`plugins.loco_servo.enabled` 只接受布尔值 `true` 或 `false`。设为 `false` 后下次启动隐藏，误填字符串 `"true"`、数字 `1` 等类型时也会隐藏，启动日志会提示配置路径和原因。预览不需要开启 `loco`，也不切换模式、申请控制权或启动宿主服务。整个驱动原有的宿主服务管理和实动卡各自独立，见下文。
2. 在画布搜索天骄 Omni 的 `loco_servo`，只把 Navi 的第 0 路 `cmd`（`control/velocity`）接到本卡。不要接 `head_cmd` 或并接实动卡。要给 Navi 提供里程计，另将 `loco_state` 的 `state/odom` 连接到其里程计输入。先启动所需传感器，再启动接好线的预览和 Navi。
3. 在 `info` 核对 `state=ready`、话题、`dry_run=true` 与 `physical_output=false`。预览只在 Core 域订阅，检查来源、序号、有效期、观测时间与指令范围。收到有效帧后 `accepted` 增加，`preview` 按 `base_link` 的 `[vx, vy, vz, wx, wy, wz]` 顺序显示限步结果。预览策略见 `control_interface.limits`，不代表机体额定值。过期或重复的帧计入 `dropped`，不会覆盖仍有效的预览。拒绝帧时核对 `rejected` 和 `reason`。当前指令过期后再查应为全零。
4. `feedback` 来自现有的 `plugins.loco_state.status_topic` 缓存，默认 `/hric/motion/status`。读最新一帧 `MotionStatus.velocity` 的 `linear.x`、`linear.y` 和 `angular.z`，分别为腰部坐标系的前后与横向速度（m/s）和偏航速度（rad/s）。这与 `loco_state` 的窗口均值不同。腰部和 `base_link` 之间没有经验证的变换，不计算跟踪误差或推断停稳。
5. `feedback.age_s` 是单调时钟计量的接收时长，`sample_age_s` 按原厂时间戳和本机墙钟计算，要求两端时钟同步。两者均不得超过 `plugins.loco_state.stale_timeout_s`。只在缺项时使用默认的 0.5 秒，有限正数 `0.4` 和数字字符串 `"0.4"` 都表示 0.4 秒。预览收到样本但时限配置无效时报告 `state=invalid_timeout` 和 `max_age_s=null`，不作超限判断。`state` 还会区分未收到、过期、时间戳异常及运控错误。缺轴或无效值返回 `null`。有效单轴仍可单独核对，过期数值只供追溯。

   `frame=waist` 的依据是 [MotionStatus.msg](msgs/hric_msgs/msg/MotionStatus.msg) 对 `velocity` 的定义。`vendor_frame_id` 原样显示原厂消息头。未填时 `vendor_frame_status=unspecified`，按消息定义读取。非空标签均标为 `unverified`，即使字面是 `waist`，也要等真机样本核实其含义。此时仍显示三轴读数和时效，所有轴的 `over_limit` 均为 `null`。`available=true` 只表示三轴数据有效且新鲜，不能用作坐标系核实或停稳证明。

6. 仅在有腰部实测依据时，按轴在 `plugins.loco_servo.waist_limits` 下填写 `vx_m_s`、`vy_m_s`、`wz_rad_s` 的 `[下限, 上限]`（有限数值，范围含零），下次启动生效。核对 `feedback.axes` 的值、单位、限值及 `over_limit`。无阈值、阈值无效或该轴反馈不可信时，超限结论为 `null`。无效配置见 `invalid_limits`。其中 `waist_limits` 表示整项格式有误，`unknown_axis` 表示有未知轴名。按配置读取顺序从 1 数起，`feedback.unknown_axis_positions` 列出前 3 个未知轴名的位置，不回显未知键或值。不要直接套用 `loco.move` 的底盘限值或角度制 `vyaw`。
7. 在预览卡上用 `pause` 暂停、`resume` 等待新帧、`stop` 退订。换线前先停止预览。上述操作不会制动机器人。运动中断和全部中断时，预览卡的钩子只暂停预览，原有 `loco` 工具仍单独声明 `stop_move`。设置 `dry_run=false` 也不能启用实动。

## Motion model

The vendor FSM: `PASSIVE` (zero torque) → `FIXEDPOSE` (stiff, lying/supported) → `LOCOMODE`
(balancing, accepts velocity). Who may command it is a separate bit: **MANUAL** (hand RC) or
**AUTO** (host / us).

```
PASSIVE ─enter_fixed_pose*─▶ FIXEDPOSE ─enable_auto*─▶ FIXEDPOSE+AUTO ─enter_loco─▶ LOCOMODE+AUTO ─▶ loco.move
          (* = needs the operator password)
```

- `enter_fixed_pose`, `enable_auto`, `disable_auto`, `return_passive` are sent as **virtual RC
  button presses** on `/sbus_data/event`; `enter_loco` / `emergency_stop` use the
  `SetMotionMode` service. Velocity goes to `/hric/robot/cmd_vel` (`TwistStamped`) and is
  only accepted in AUTO.
- The password lives in the `switch_mode` card's ⚙ settings or `OMNI_MODE_SWITCH_PASSWORD`;
  unset means the protected transitions are refused.
- Every motion path refuses (fail-closed) on: e-stop pressed, stale telemetry (`status_stale_s`),
  wrong FSM / authority, robot not upright, and — in FIXEDPOSE — legs not tracking their
  targets (`max_fixed_pose_tracking_error_rad`, catches a robot that reports FIXEDPOSE but is limp).
- Stopping, in order of severity:
  - `loco.stop_move` — zero velocity, stays balanced. It is the `x-hooks` interrupt, so it
    bypasses the ACP barrier.
  - `switch_mode return_passive` — back to PASSIVE; the robot drops, recoverable.
  - `switch_mode emergency_stop` — `SetMotionMode(STOP)`, drops and latches until
    `rl_control` is restarted. It goes through the ACP barrier like any `switch_mode` call,
    so stop an in-flight move with `loco.stop_move` first.

Vendor facts the code depends on (all measured on `omni-87`; re-check after a vendor firmware
or `omni_rl_sdk` upgrade):

- `MotionStatus.is_console_control == True` means **AUTO**. The comment in the vendor `.msg`
  says the opposite and is wrong.
- `MotionStatus.walk_mode` stays 0 for every policy on this firmware, so the FSM state is
  inferred from `/body/cmd_ctrl` targets and stiffness (`OmniTelemetryHub.resolve_fsm_state`).
  If `/body/cmd_ctrl` is missing or stale the state is `unknown` and motion is refused.
- `PowerStatus.is_estop` / `is_remote_estop` are read as "pressed = True". Only the released
  state has been observed live; **a real press has not been captured yet** — do that before
  enabling `loco` on another unit.

## Host services

The robot stack is three host units. The container mounts the host system D-Bus
(`deploy/service.yml`) and `HostServiceSupervisor` manages them:

- **At start** it starts whatever is not running, in order (`body_control` → `livox` →
  `rl_control`), waiting for each one's telemetry. A unit whose telemetry already arrives
  (e.g. a manual `bash omni_run.sh` in tmux) is left alone.
- **Then every `check_interval_s`** it reports each unit's health to the hub — `ok`,
  `no_telemetry` (active but silent), `stopped`, `failed`, `unknown` — and `loco`'s status
  shows any unhealthy unit under `host_services_unhealthy`. A unit systemd reports **`failed`**
  is started again with exponential backoff; `rl_control` only after `body_control` is healthy.
- It never calls `StopUnit` or `RestartUnit`, never restarts a unit that is active but silent
  (the robot may be standing — a human decides), and never starts a unit that was stopped
  cleanly (`inactive`) after bootstrap. `rl_control` always boots into PASSIVE.
- `body_control` runs as root and creates its FastDDS shared-memory files 0644, which
  `rl_control` (user `nvidia`) cannot open — legs then ignore commands. With
  `host_services.shm_group_gid` set, each check grants group-rw (0660) to that gid on those
  files. That is why the container has `CHOWN`/`FOWNER` and `/dev/shm` mounted.

Turn all of it off with `OMNI_AUTO_START_HOST_SERVICES=0`; then the D-Bus mount, `/dev/shm`
mount, `CHOWN`/`FOWNER` and `apparmor:unconfined` can be dropped from `service.yml`.

## Hand RC reference

| Buttons | Effect |
|---|---|
| `D` | PASSIVE → FIXEDPOSE (support the robot) |
| `A` | FIXEDPOSE → LOCOMODE |
| `E`+`F`+`A` | grant AUTO (needed for the agent's `loco`) |
| `C` | damping stop → PASSIVE — first reaction to anything odd |
| `G` right + `C` | kill the host control program (emergency only) |
| `E` down + `A` | RUN_MODE — manual only, never exposed to the agent |

## Test

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest x-humanoid/omni/tests -q
./scripts/check_service_yml.py x-humanoid/omni
```

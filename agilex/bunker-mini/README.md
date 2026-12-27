# AgileX Bunker Mini v2

This driver uses the USB CAN adapter (`gs_usb`) on the Jetson host. The container
entrypoint first checks the attached adapter and the running host kernel. If the
module is absent, it builds it against the matching host headers, installs it
under `/lib/modules/<kernel>/extra`, runs `depmod`, and configures module loading
and a systemd unit for reboot persistence. Each container start reapplies the
500 kbit/s CAN link configuration, including after USB re-enumeration.

The service needs host networking, root for host setup, `SYS_MODULE`,
`NET_ADMIN`, `NET_RAW`, and the host module, headers, systemd, sysfs, and D-Bus
paths listed in `deploy/service.yml`. It does not use `privileged: true`. The
startup fails with a clear error if the adapter or host system D-Bus is
unavailable. Matching kernel headers are required only when `gs_usb` must be
built because the host does not already provide it. The container calls the
host systemd manager over the mounted system D-Bus socket with `busctl`; it does
not try to run `systemctl` against the container's non-systemd PID 1.

The bootstrap runs as host-root-equivalent trusted code. Before dropping
privileges, the image has `SYS_MODULE`, writable host module and persistence
directories, and unrestricted access to the host system D-Bus socket. A
compromised image or bootstrap command can load a malicious kernel module,
replace host startup files, or request arbitrary operations from host systemd.
This is a host compromise boundary, not a sandboxed or narrowly scoped setup
interface. Only deploy a reviewed, trusted image on a host whose operator
accepts that risk. `SETUID` and `SETGID` let the entrypoint switch to the
unprivileged runtime account, and `SETPCAP` lets `setpriv` remove the bootstrap
capabilities; they are discarded before the driver starts, but this does not
reduce the bootstrap-time trust requirement.
`/lib/modules` is writable for the module and
`depmod` index, `/etc/modules-load.d` and `/etc/systemd/system` persist reboot
configuration, and `/usr/local/sbin` stores the helper called by the host unit.
`/usr/src` and `/sys` are read-only inputs (kernel headers and USB/interface
discovery); the system D-Bus mount permits host systemd manager calls. Host
networking provides the local Agent Core/DDS endpoints. The container does not
use Docker `privileged` mode, but these mounts, capabilities, and D-Bus access
still allow host-level compromise during bootstrap.
After setup, the entrypoint runs the ROS driver as UID 65534 with only ambient
`NET_RAW`, which SocketCAN needs to open raw CAN sockets. The running driver has
no `SYS_MODULE` or `NET_ADMIN` capability and cannot write the root-owned host
directories or access the root-owned system D-Bus socket. The container image
includes a compiler and kernel build helpers because a missing host `gs_usb`
module must be built against that host's matching headers; `python-can` is the
runtime SocketCAN dependency. These packages increase image size, but removing
the build tools would break the requested automatic bootstrap on hosts without
the module.

The Dockerfile's apt additions each support this bootstrap/runtime:
`build-essential` compiles `gs_usb` only when the host lacks it; `kmod` provides
`modinfo`, `modprobe`, and `depmod`; `iproute2` provides `ip` for CAN link setup
and verification; `systemd` supplies `busctl` so the container can request the
host systemd unit over D-Bus (the container itself does not run systemd); and
`util-linux` supplies `setpriv` to drop to the unprivileged driver identity.
The build depends on the deployed host's matching kernel headers, so moving the
compiler into a separate Docker build stage would not build the host-compatible
module. `python3-pip` installs the pinned `python-can` and `PyYAML` dependencies.
The `ros-base` image contract does not guarantee these utilities, so the
component installs them explicitly. `--no-install-recommends` and apt-list
cleanup limit extra packages and metadata, but these tools do increase image
size.

The CAN decoder follows the Bunker Mini 2.0 protocol tables. `motor_state`
combines chassis feedback (`0x211`), measured linear speed and steering angle
(`0x221`), and both motor high/low telemetry frames (`0x252`-`0x253`,
`0x262`-`0x263`) into flat fields, with raw fault flags and lists of active faults instead of
individual false-valued flags. `battery` publishes BMS SOC, SOH, voltage,
current, temperature and alarm/warning flags (`0x361`-`0x362`), with chassis
voltage as a fallback. The `source` field distinguishes BMS data from chassis
voltage; unavailable battery measurements are omitted. `remote_controller` exposes switch positions, stick
values and frame counter (`0x241`). No IMU frame appears in the Bunker Mini
interfaces you provided, so this driver does not advertise an `imu` card.

`odom` publishes a single `state/odom` output in standard `motus.odom/1`
format, compatible with ActuCore navi. Steering angle and wheel counters
(`0x311`) are included in the same message under `vendor`. The manual
defines wheel counters in millimeters; they are not integrated into pose. The
motion feedback does not contain yaw rate, so `wz` remains `null` rather than
being estimated from undocumented geometry.

`base_drive` exposes only a bounded `move` action and takes no `input_topic`.
`vx` is m/s and `vyaw` is degrees/s; the limits default to 1.0 m/s and 60
degrees/s. If the frontend omits either velocity argument, it defaults to zero.
The driver converts yaw rate to rad/s for the CAN command. The move action
requests CAN mode internally and verifies the feedback before motion, so callers
do not need a separate `enable_can` action.
The physical remote can still take priority; set its control switch as
described in the product manual. Motion requires fresh normal state, no critical
fault flags, and remains within configured speed limits. Software movement
permission defaults to enabled and can be disabled with
`BUNKER_MOTION_ENABLED=0`.

## Navi 底盘伺服 `bunker_servo`

1. 在画布搜索 `bunker_servo`。将 `odom` 的 `state/odom` 接入 Navi，再将 Navi 的
   `control/velocity` 单独接到本卡。多路速度输入会在订阅和 CAN 操作前被拒绝。
   随包及旧挂载缺项均注册。默认部署读取镜像内的 `/work/agilex/bunker-mini/config.yaml`。
   若需关闭，设 `bunker_servo_enabled: false` 后重建镜像。已有外部配置时，也可以在部署配置中
   将完整 YAML 只读挂载至容器内，例如 `/etc/bunker/config.yaml`，并设置环境变量
   `CONFIG_PATH=/etc/bunker/config.yaml`。重新创建容器后核对工具列表。
   已挂载文件的内容更新在驱动重启时生效。保留 `BUNKER_MOTION_ENABLED=0` 的禁动限制。
2. 先查 `info.control_interface`。机身坐标的 `motus.control/1` 速度顺序为
   `[vx, vy, vz, wx, wy, wz]`，仅前进 `vx`（m/s）与偏航 `wz`（rad/s）可非零。
   直接移动卡 `base_drive.move.vyaw` 仍用度/秒。里程计只提供实测前向速度。
   实测偏航速度、车身包络与最小有效速度均未知，不能据此确认避障净距或实际停稳。
3. 取得现场运动授权且底盘已在 CAN 模式后才启动。伺服不会切换控制权。
   `running` 表示已订阅，后续有效帧会控制底盘。驱动按序号与优先级仲裁，
   默认只接受 `mcp__actucore__navi`。如需接入已核实的其他来源（包括简写 `navi`），
   须在 `config.yaml` 的 `bunker_servo_sources` 中列出其来源名，重启后核对
   `info.accepted_sources`。来源名仅用于路由，不代替设备授权。优先级较高的有效帧可接管。
   只接底盘速度口。驱动检查逐帧声明的 `format`、`resource` 和回显元数据。
   旧帧可能缺少端口标记，仍拒绝带 `head_cmd` 路径段的话题和以 `_head` 结尾的来源。
   若发布者改名且省略标记，仅凭六维速度无法分辨头部与底盘。顶层 `mode` 或 `dof` 冲突
   记入 `info.sink.counters.rejected`，嵌套描述冲突显示 `IncompatibleNaviFrame`。
   先拒绝坐标、单位冲突和原始越界，
   首帧从零限步，相邻帧的非零变化量上限为 0.1 m/s、0.2 rad/s。
   任一轴要求归零时该轴立即置零，另一轴仍限步。CAN 发送循环按 50 Hz 复查状态，
   目标有效期取指令剩余时间、观测剩余时间和 300 ms 中最短者。
   300 ms 沿用驱动看门狗的工程上限（10 Hz 下三期），通常 Navi 发 200 ms。
   500 ms 是原接口的观测时效上限。二者均为软件限制，未做制动距离标定。
   `stamp_ms` 与 `obs_stamp_ms` 都必填，缺失、未来或已过期的时间戳不能续发目标。
4. 用模拟 CAN 先核对前进、仅转向、全零、过期、断流和故障。观察 `info` 的
   `sink`、`last_error`、`last_fault` 和 `stop_failed`，结合实际反馈另行确认制动。
   `last_drop` 单独记录最近一次被丢弃的帧及原因，例如重复序号。它只保留历史原因，
   后续合法帧仍可接收。判断故障时须另看当前状态、错误和停车回执。
   `pause` 停止输入并保留订阅及序号，`resume` 不接受已处理过的序号。
   `pause` 和 `stop` 实际调用停车时，回执中 `zero_command_required` 表示是否需要发送零速，
   `zero_command_sent` 表示是否已发送。未启动或由其他移动任务占用时不干预，回执不含这两项。
   发送成功不代表已停稳。连续停车失败时，`last_error` 说明最近一次失败的原因。
   若上游 Navi 单独重启并从 1 重新编号，先确认底盘安全，再显式 `stop` 解除订阅，
   然后 `start` 新建连接。定时移动或相对移动抢占后，
   待动作完成、故障排除，再显式 `resume` 并发送新帧。若停车发送失败，须现场检查
   和确认安全，重发 `resume`、重新连线或改用定时与相对移动均不会解锁。

如果 `info.stop_failed` 为真，`bunker_servo`、`base_drive.move` 和相对移动都会拒绝新运动。
此后即使再次暂停或停止时订阅已处于 `idle`，返回值也会保留 `stop_failed` 和 `last_error`。
该锁只保存在当前驱动进程内，`stop` 不负责解锁。部署文件设置了 `restart: always`，
进程异常退出后的容器自动重启、手动重启或重建容器都会丢失这条故障记录。
即使重新启动后 `stop_failed` 为假，也不能据此确认上次停车成功。
出现发送故障或意外重启后，请暂停下发新动作，先请现场人员确认底盘已停稳，
核查总线、控制模式和实际反馈并排除故障。重启或恢复操作须另行获得授权。
若停车时底盘反馈过期或已切出 CAN 模式，驱动不争抢控制权。此时 `last_error` 报
`StopSkipped` 并保持锁定。定时动作的停车回执在 `result.stop`，与动作本身的终态分开。
定时动作因安全条件取消时也保留成功返回的停车回执。如果停车抛错，检查
`result.stop_failed`。伺服异常暂停后，先读 `info.last_fault` 核对异常类型和可公开的
底盘拒绝原因，再检查 `last_error` 与 `stop_failed`。未知异常的原因留空。
成功重新启动或恢复接收时清除 `last_fault`。底盘自身的通信保护无法证明车辆已经停稳。
短暂断流且停车发送成功时，新的有效帧会恢复输入，恢复事件见日志和 `info.last_activity`。
随包服务不覆盖镜像命令。默认 `CMD` 执行 `/deploy/entrypoint.sh`，先初始化宿主 CAN，
再加载 ROS 环境并通过 `setpriv` 降权启动驱动。显式设置 Compose `command` 或在
`docker run` 镜像名后指定命令会替换该默认命令，跳过这些步骤。生产服务不要覆盖命令。
离线测试只使用隔离环境和模拟总线，不运行初始化脚本，不带宿主挂载或初始化权限。
本次仅做离线模拟，真机未验证。获得现场授权并安排有人监护的验收前，不在机器人上启动此卡。

## Wheel odometry source (`odometry_source`)

`loco_relative_move` needs absolute left/right wheel travel. There are two
sources, selected by `odometry_source` in `config.yaml`:

- `can311` — the documented `0x311` left/right track counters.
- `pulse` (shipped setting) — the motor position counters in `0x252` / `0x253`.

**Use `pulse` on firmware that does not populate `0x311`.** On the unit tested
on 2026-12-02 the `0x311` payload stayed at a constant `left=1 mm,
right=0 mm` across the whole test: while the robot drove ~0.18 m and ~0.57 m
under CAN commands, and while it was driven with the handheld remote. A full
bus capture (3436 frames) contained 595 `0x311` frames with two distinct
payloads (`0/0` and `1/0`) and no other candidate odometry frame. The card
cannot work from that feed: every move would see zero travel.

The motor counters do track real motion. On the same bus the two sides
agreed to within 1% over a measured straight line, and a pivot turn moved
them in opposite senses as expected. Two things to know:

- The gearboxes are mirrored: driving forward *increases* the right counter
  and *decreases* the left one. `left_wheel_motor` (default 3) and
  `right_wheel_motor` (default 2) name which motor feeds which side;
  `left_wheel_mm` is built from the negated left counter so that forward is
  positive on both sides.
- The manual specifies pulse counts but does not give a conversion to metres.
  The shipped `wheel_pulses_per_meter: 213973.0` retains the conversion from
  the 2026-12-02 Mini 2.0 capture. `pulse` requires a positive finite scale.

Pulse odometry publishes a pair only after new high-speed frames arrive from
both motors and timestamps it with the older frame. A signed 32-bit wrap is
handled as a normal increment; an implausible delta invalidates the pair and
increments `wheel_pulse_rebases`. An active relative action treats a changed
reset count as an error, including during stop confirmation. A new standstill
window requires fresh frames from both motors after a reset. The CAN snapshot
includes `wheel_pulse_age_ms` per side and the raw `wheel_odometry_can311`.

## loco_relative_move (closed-loop relative move)

`loco_relative_move` drives a short relative goal using only absolute
left/right wheel travel (see `odometry_source` above). The goal is a point
`(x, y)` in the starting body frame plus a signed final heading `angle`.
The sequence is fixed: rotate in place to face the point, translate along the
straight line to it, settle, then rotate to `angle` measured from the
**initial** heading, not from the translation bearing. The translation phase
holds the heading and applies only a bounded cross-track correction (at most
20 degrees) to stay on the line; it never re-aims at the target. It is an
atomic motion card, not navigation: no map, no absolute coordinates, no
obstacle avoidance, and no sideways strafe. The target chassis is
**Bunker Mini 2.0** (24 V system).

The sign of `x` chooses the translation direction once, at the start: `x >= 0`
points the nose at the point and drives forward; `x < 0` points the **rear**
at the point and reverses, so the target is still reached with `x` metres of
travel. There is no in-flight reversal: overshoot is corrected by a short
opposite move inside the same phase.

Actions:

- `move(x, y, angle)`: `x` is metres forward and `y` metres left of the
  starting pose, so the only goal on the old forward axis is `y=0`. With
  `x<0` the chassis turns its **rear** toward `(x,y)` and reverses to the
  point; reverse travel is capped by `reverse_speed_m_s`. `angle` is a signed
  cumulative turn in degrees (positive left, negative right), including
  fractional angles and turns beyond 180 degrees, always relative to the
  initial heading. An old caller may still send `direction: left/right` with
  a nonnegative angle. All inputs must be finite; a goal whose ideal travel
  time already exceeds the motion budget is refused. `x=y=angle=0` is a no-op.
  `move` returns `{"state": "moving", "action_id": ...}` and reports the
  outcome through ACP with `tool: "loco_relative_move"` (timeout 300 s). The
  returned id is a marked string, so `common/vendor_runtime.py` calls
  `response_sent()` once the MCP reply carrying that id has been written; the
  ACP terminal waits for that, and an action that fails immediately cannot
  complete before Agent Core has registered it. On runtime versions without
  the mark/hook, the gate is skipped; a 5 s fallback still delivers the
  terminal if the reply never goes out.
- `stop_move` 取消并停车，中断钩子使用同一入口。按动作编号核对 ACP 终态。
  正常取消返回 `cancelled`。到达目标、取消或异常退出时若跳过零帧或发送失败，终态为
  `error`，同时查看 `result.stop_failed` 和 `result.stop_error`。已有的安全原因仍记在
  `safety_reason`。也可从相对移动卡的 `info.last_result` 查看。反馈确认停稳
  `stop_confirmed_by_feedback=true` 不能证明 CAN 已发零，后续再次停车不会解除发送故障锁。

The card reports `completed` only when all of these hold: position within
0.02 m, heading within 5 degrees, and standstill confirmed by fresh counters
(each track moves at most 10 mm in 0.5 s while new frames keep arriving).
Translate and rotate alternate. After turning, and again after stopping, the
card re-checks the position and corrects at most twice. If the goal is still
outside tolerance, the result is `error` with `safety_reason:
position_residual` and the measured residual; it never reports a false
`completed`. Overshoot is corrected with a short move opposite the requested
travel direction, capped at 0.08 m/s by default.

The controller aims at 2 cm / 1.5 degrees. For short nonzero targets, the
axis tolerance is also capped at half the requested magnitude so the starting
pose cannot count as completion. Near the goal it never commands less than the creep
speed (`min_speed_m_s`), so it does not sit in the drive dead band. If it cannot
reach the aim band within 1.5 s while already inside the acceptance band, it
holds there. `stop_lead_s` (default 0, off) predicts how far the base coasts
after the last command.
The result includes `position_error_m`, `angle_error_deg`, `phase`, `target`,
`iterations`, `stop_confirmed_by_feedback`, `safety_reason`,
`odom_source: wheel_odometry`, `geometry_source`, `calibrated`, `wheel_track_m` and
`distance_scale`.

Safety. The control loop runs at 20 Hz with a 0.3 s CAN lease. The card
stops the base and latches a fault on any of these: stale or missing
odometry, odometry counter jump/reset, position or heading jump, sustained
overspeed, CAN watchdog cancellation (`feedback_stale`, `chassis_fault`,
`estop`, `control_mode_lost`, `lease_expired`, `can_tx_error`), or a stop
that cannot be confirmed. `stop_move` can clear a relative tracking fault
after fresh standstill confirmation. A CAN stop failure blocks motion for the
life of the driver process. Precision and progress failures (`position_residual`, `stalled`
after 10 s without progress, `timeout` after 120 s) are reported but not
latched. `BUNKER_MOTION_ENABLED=0`, a missing CAN mode and stale chassis
state are all refused before any motion.

Arbitration. `x-resource: base` is only an Agent Core scheduling label;
it does not lock the base. Mutual exclusion comes from the driver's
active-move flag:

- A running `base_drive.move` makes `loco_relative_move.move` return busy,
  and the reverse also holds.
- `bunker_servo` is paused when a relative move starts, and it cannot start
  or resume while the move runs. Like `base_drive`, the card leaves the servo
  paused afterwards; resume it explicitly.
- Any stop (`stop_move`, `base_drive.stop`, lifecycle `stop`) halts the base,
  whichever source was driving.

Configuration is in the `loco_relative_move` block of `config.yaml`:

- `wheel_track_m: 0.47` is nominal track-center spacing derived from the
  [Bunker Mini 2.0 manual §1.2](https://kb.agilex.ai/s/agx-chassis-manual-cn-en/p/Y8C6aFpr9N):
  570 mm overall width minus 100 mm track width, assuming the outer edges of
  the tracks define the chassis width. `distance_scale` is `1.0`.
- `geometry_source: manual_nominal` allows motion without on-site calibration
  and leaves `calibrated: false` so the result identifies nominal geometry.
  Missing or invalid geometry is rejected. Existing configurations can still
  declare `calibrated: true` with a positive `wheel_track_m`.
- Unknown keys are rejected. `BUNKER_WHEEL_TRACK_M` and
  `BUNKER_DISTANCE_SCALE` are available for explicitly configured geometry.

Limitations:

- There is no IMU, so heading comes only from the track counters and drifts
  with track slip. The tilt checks never trigger. Reported residuals are
  odometry estimates, not independently measured physical error.
- Acceptance covers moves up to 2 m on flat indoor ground. 5 m, outdoor and
  low-friction runs are recorded only, not guaranteed.

Build from the repository driver build system so `common/` is included in the
Docker context. Run protocol tests with `pytest agilex/bunker-mini/tests` and the
service contract check with `python3 scripts/check_service_yml.py agilex/bunker-mini`.

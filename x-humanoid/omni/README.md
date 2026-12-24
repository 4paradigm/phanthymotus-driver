# X-humanoid Omni Driver (`x-humanoid/omni`)

Phanthy Motus hardware driver bundle for the **X-humanoid Omni** (天骄 / `omni-ultra`, 21-DOF bipedal humanoid on NVIDIA Jetson Thor AGX).

- MCP endpoint: `http://localhost:15753/mcp`
- Robot-side ROS 2 stack: Domain `0` (`127.0.0.1`, FastDDS)
- Agent Core ROS 2 bus: Domain `42` (`127.0.0.1`, FastDDS, `/opt/phanthy-motus/dds-local.xml`)

## Cards

All cards are defined in [driver.yaml](driver.yaml) and controlled via [config.yaml](config.yaml):

| Category | Cards | Notes |
|---|---|---|
| Motion & Mode | `loco`, `switch_mode` | Agent-ready bipedal velocity control (`vyaw` in deg/s, fail-closed e-stop/AUTO/LOCOMODE gates, `x-hooks` `on_interrupt_motion`/`on_interrupt_all` → `stop_move`), password-gated safe mode switch |
| Robot State | `model`, `joints`, `imu`, `posture`, `battery`, `motors`, `power_board`, `remote_event`, `loco_state` | 21-DOF URDF + `sensor/skeleton`, IMU/posture, battery (BMS SOC + 13S empirical voltage SOC fallback for non-BMS racing packs)/estop/power board, motor temperatures/faults, RC events, `motus.odom/1` (`state/odom`) |
| LiDAR | `lidar_cloud` | Livox Mid-360s point cloud (`[u32 point_step=12][u32 N][f32 xyz×N]`, matching `agent-core/web/js/renderers/pointcloud.js:5,163-167`): normalized upright/level using official `slam_omini_mid360/humanoid_slam.yaml` extrinsic (`yaw=180°, pitch=+22.5°`) + `pointcloud.js` wire preimage, `depth=1` BEST_EFFORT, single-slot latest-only latch, jitter-tolerant 10 Hz cadence, uniformly capped at `max_points=3000` (`<= 36 KB` single UDP datagram) |
| Optional Built-in Camera (`enabled: false` by default) | `camera_rgb`, `camera_depth` | Shipped disabled in `config.yaml` (hidden on Canvas) because racing-edition `omni-87` has no physical chest RealSense D455; on D455-equipped units rebuild with `--build-arg INSTALL_CAMERA_DEPS=1` (adds `opencv-python-headless` for raw RGB JPEG encoding; depth zlib resize is pure NumPy) and set `plugins.camera.enabled: true` to bridge host `realsense_camera.service` to `image/jpeg`, 640×480 `image/depth-zlib`, and `motus.camera/1` `camera_info` |

## Mode Switching & Safety Boundaries

Verified against Omni's onboard `rl_control` (`deploy_omni_sim_real/main.py` + `libcommunication.so` on `omni-87`):

1. **AUTO / MANUAL Authority (`is_console_control`)**:
   - **Important (vendor `.msg` comment is inverted!)**: `msgs/hric_msgs/msg/MotionStatus.msg:8` carries a stale vendor comment (`true:遥控器操纵 false:导航操控`), whereas disassembly of Omni's live `libcommunication.so` (`CommunicationNav::publishMotionStatus @ 0x13a520: cmp w22, #0x5; cset w1, eq`) and live `E+F+A` testing on `omni-87` (`20:07:22.206 → 20:07:22.209`) prove the actual runtime polarity is **`is_console_control == True` → AUTO (`NAV_CTRL`, host console control)** and **`False` → MANUAL (`REMOTE_CTRL`, handheld RC)**.
   - External `/hric/robot/cmd_vel` (`geometry_msgs/TwistStamped`) and `SetMotionMode(3)` are ONLY accepted in **AUTO**; virtual/physical RC `D` (`enter_fixed_pose`) is ONLY accepted in **MANUAL**.
2. **Password-Protected Virtual RC Mode Switches (`switch_mode`)**:
   - Sensitive transitions (`enter_fixed_pose`, `enable_auto`, `disable_auto`, `return_passive`) require an operator password configured in the dashboard `switch_mode` `⚙` tool-level settings (`configSchema.password`, `x-sensitive: true`, no default and never echoed in `tools/list`) or via `OMNI_MODE_SWITCH_PASSWORD`; unset fails closed.
   - **Password protection, rotation guard & threat model**: Dashboard `⚙` config saves and restart restores call `action="config"` without `_trace_id`, whereas Agent Core (`event/llm.py`) injects `_trace_id` on every LLM tool call (and `config` is omitted from `x-action-params`). In addition to rejecting any `_trace_id`/`mode`-carrying `config` call, `LocoPlugin.dispatch("config")` rejects empty/whitespace passwords, only allows bootstrapping while the password is empty (plus idempotent same-password replays), and requires matching `current_password` to rotate an already-configured password. Note on threat model: while the initial password is empty, any local process able to reach `127.0.0.1:15753` could call `action="config"` before the operator does; on shared/multi-tenant hosts, pre-provision `OMNI_MODE_SWITCH_PASSWORD` at deploy time instead of leaving it empty.
   - Standard flow: `PASSIVE (MANUAL)` —[`enter_fixed_pose`, password]→ `FIXEDPOSE (MANUAL)` —[`enable_auto`, password]→ `FIXEDPOSE (AUTO)` —[`enter_loco`]→ `LOCOMODE (AUTO)` → `loco.move`.
   - Every invalid transition is refused fail-closed with an explicit `error` and `next_action` guiding the caller to the exact prerequisite step.
   - Because `omni-87`'s `libcommunication.so` leaves `MotionStatus.walk_mode == 0` for all four policies, `OmniTelemetryHub.resolve_fsm_state()` combines live `/body/cmd_ctrl` target signatures with observed SBUS/service state transitions whenever `walk_mode == 0`, and **fails closed (`FSM_UNKNOWN`) whenever `/body/cmd_ctrl` goes missing or stale** (never falling back to an uncorroborated in-memory tracked state). Note that these `/body/cmd_ctrl` thresholds (`0.002` / `0.005` / `0.015 rad`, `kp > 1e-3`) are an **empirical calibration** measured on `omni-87` (1,956 `LOCOMODE` samples) rather than a formal vendor firmware contract; re-verify if upgrading `omni_rl_sdk` or joint zero offsets. If the driver container restarts while the robot is already balancing in `LOCOMODE`, `resolve_fsm_state()` conservatively reports `transitional` (fail-closed) until the operator confirms state or re-issues `switch_mode(mode="enter_loco")` / returns safely to `PASSIVE`.
3. **Safe Stopping vs. Recoverable `return_passive` vs. Irreversible `emergency_stop`**:
   - **`loco.stop_move`**: zero `TwistStamped(0, 0, 0)`, staying balanced in `LOCOMODE` (registered in `x-hooks: on_interrupt_motion` / `on_interrupt_all`, so it bypasses Agent Core's ACP barrier immediately).
   - **`switch_mode(mode="return_passive", password=...)`** (RC `C`): recoverable return to `PASSIVE` damping protection and `MANUAL` authority (drops balance — requires human/gantry support; does NOT latch `env_stopped=True`).
   - **`switch_mode(mode="emergency_stop")`** (`SetMotionMode(1)`): **driver-side password-free, unconditional** one-way damping latch (`env_stopped=True`); drops balance immediately and requires restarting `rl_control.service` to recover. NEVER called by routine stop/interrupt hooks. Note that because `switch_mode` deliberately omits `x-resource` (matching `unitree/g1` & `unitree/r1`) so whole-body FSM transitions stay exclusive against other actuators, an LLM-originated `switch_mode(mode="emergency_stop")` passes through Agent Core's ACP barrier (waits behind pending timed `loco.move`); to stop an in-flight motion immediately, call `loco(action="stop_move")` first or use physical RC `C` / the physical e-stop button.
   - `RUN_MODE` (8–10.5 m/s) is intentionally not exposed to the Agent.

## One-Click Host Service Bootstrap & RC Cheat Sheet

- **Zero-SSH Bootstrap (`host_services.py` + `deploy/service.yml`)**:
  - `deploy/service.yml` mounts `/run/dbus/system_bus_socket` (with `security_opt: apparmor:unconfined` required on Ubuntu 24.04 Jetson Thor so `dbus-send` is not blocked by `docker-default` AppArmor) so the container can idempotently `StartUnit` Omni's pre-installed host services (`body_control.service`, `rl_control.service`, `livox_mid360s.service`) at startup (`OMNI_AUTO_START_HOST_SERVICES=1`).
  - Checks live ROS 2 telemetry and systemd `ActiveState` first so manually launched `bash omni_run.sh` tmux sessions or an already-standing robot are never disturbed; container stop never calls `StopUnit`.
  - `rl_control` boots strictly into `PASSIVE` (zero torque). Set `OMNI_AUTO_START_HOST_SERVICES=0` to disable; if managing host services manually via SSH (`bash omni_run.sh`), you may also drop the `/run/dbus/system_bus_socket` mount, `/dev/shm:rw` mount, and `CHOWN`/`FOWNER` capabilities from `deploy/service.yml`.
- **Physical RC Transmitter Reference** (from Omni operation card):
  - `D` (toggles E/F/G/H centered): `PASSIVE → FIXEDPOSE` (support robot ~2 s)
  - `A` (E centered): `FIXEDPOSE → LOCOMODE` (or settle `RUN_MODE → LOCOMODE`)
  - `E+F+A`: grant **AUTO** authority (required for Agent `loco` / `enter_loco`)
  - `C`: emergency damping stop → `PASSIVE` (first reaction on any anomaly)
  - `G right + C`: force-exit host control program (emergency only)
  - `E down + A`: `RUN_MODE` (manual operator only; never exposed to Agent)

## Testing & On-Robot Verification (`omni-87`)

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest x-humanoid/omni/tests -q
./scripts/check_service_yml.py x-humanoid/omni
```

### Real-Machine Motion & Telemetry Record (`omni-87`, `2026-12-22 20:11–20:17 CST`)

Recorded on `omni-87` (Jetson Thor AGX, image `x-humanoid/omni:release.261222.69eb88b`, host rosbag `rosbag2_2026_12_22-19_57_33`, `rl_control.service` & `phanthy-motus-agent-core-1` logs):

- **Image size**: default multi-stage runtime image installs only `dbus` plus compiled vendor ROS messages (no `opencv-python-headless` / `libglib2.0-0` / `pip numpy` override unless built with `--build-arg INSTALL_CAMERA_DEPS=1`), keeping overhead over `ros-base:latest` (`1.11 GB`) minimal (~10–15 MB vs earlier `1.37 GB` single-stage).
- **E-stop firmware polarity verification (`libpower_board.so` ARM64 disassembly + 270,295 rosbag frames on `omni-87`)**: `body_control.service` runs `body.launch.py` with `enable_key_status_competitive="1"` and `msg_kind="xhumanoid_msgs"`. Disassembly of `/home/nvidia/ros2ws/install/power_board/lib/libpower_board.so` (`PowerBoardHardwareInterface::update_key_status_competitive @ 0xc4f2d4..0xc4f348`) with exact compiled C++ `PowerStatus` offsets confirms `is_estop.data (+1292) = ((frame[5] & 0x01) == 0x01)`, `is_remote_estop.data (+1293) = ((frame[5] & 0x02) == 0x02)`, `is_power_on.data (+1294) = ((frame[30] & 0x01) == 0x01)` (cross-checked with `update_power_board_key_status @ 0xc50f30..0xc51020`, logging `"power board: estop is    on: 1 !!!"` when `frame[5] == 1`), while `estop_sta (+1274)` is a separate raw pin bit (`frame[42] & 0x01`). Scanning all 270,295 `/power/status` frames across 34 historical rosbags confirms released state `(is_estop=False, is_remote_estop=False, estop_sta=0, is_power_on=True)`. Physical button press during live powered operation remains an optional site verification item.
- **`enter_fixed_pose` (`D` pulse, `20:11:25.278`)**: `cmd_ctrl` ramped from `key|cmd-def|=0.6274 rad` to `0.0000 rad` at `20:11:27.79` (~2.3–2.5 s; calibrated `fixed_pose_ramp_s: 2.5` + `fixed_pose_settle_s: 2.0`). Actuated steady-state leg tracking error measured **`0.0791 rad`** (lying) and **`0.0661–0.1354 rad`** (upright) at `7.5–10.0 A / 10.7–14.3 Nm`, cleanly separated from previously observed severed-SHM limp error (`0.60–0.65 rad` at `<= 0.04 A / <= 0.10 Nm`) and `PASSIVE` idle (`0.3–1.1 A / 0.6–2.6 Nm`), calibrating `max_fixed_pose_tracking_error_rad: 0.25`.
- **`enable_auto` (`E+F+A` pulse, `20:11:45.320`)**: transitioned `MANUAL → AUTO`.
- **`enter_loco` (`SetMotionMode(3)`, `20:12:21.224`)**: `rl_control.service` accepted `walk_mode_request=3` (`success=true, error_code=0`), ACP `omni_fsm_99f56e0e` completed at `20:12:22.401`. Across 1,956 quiet-standing `LOCOMODE` samples (`20:14:00–20:17:15`), `key|cmd-def|` stayed in **`[0.0283, 0.1046] rad`** and `key|cmd-q|` stayed in **`[0.0203, 0.0947] rad`**, calibrating the `0.015 rad` `LOCOMODE` divergence threshold (`>= 10x` separation from `PASSIVE` `<= 0.0004 rad`).
- **`loco.move` (4 timed moves, all completed with `POST /api/acp/complete 200 OK`)**:
  - `20:13:03.96 → 20:13:05.04` (`omni_move_2b6b3504`): `vyaw=+45 deg/s, duration=1.0 s` → yaw `+11.6° → +35.6°` (**+24.0° CCW**, peak `+37.4°/s`, `31.4 A / 48.7 Nm`).
  - `20:13:12.98 → 20:13:14.05` (`omni_move_3940f793`): `vyaw=-45 deg/s, duration=1.0 s` → yaw `+35.8° → +13.3°` (**-22.5° CW**, `24.8 A / 38.4 Nm`).
  - `20:13:33.86 → 20:13:35.96` (`omni_move_ff3f58ed`): `vyaw=-45 deg/s, duration=2.0 s` → yaw `+13.3° → -56.8°` (**-70.1° CW**, peak `-46.2°/s`, `37.6 A / 58.2 Nm`).
  - `20:13:49.22 → 20:13:51.32` (`omni_move_03ae7473`): `vx=+0.1 m/s, duration=2.0 s` → forward stepping (`26.6 A / 41.2 Nm`) followed by clean zero-velocity balanced stand.
- **`return_passive` (`C` pulse, `20:17:16.946`)**: immediately dropped balance back to `PASSIVE` (`|cmd-q|=0.0004 rad`, `Imax=0.4 A`).
- **Hardened `deploy/service.yml` live verification (`omni-87`, `2026-12-25`)**: ran container with the exact hardened flags (`--network=host --cap-drop=ALL --cap-add=CHOWN --cap-add=FOWNER --security-opt=no-new-privileges:true --security-opt=apparmor:unconfined -v /run/dbus/system_bus_socket:/run/dbus/system_bus_socket -v /dev/shm:/dev/shm:rw`) on Ubuntu 24.04 Jetson Thor — confirmed `dbus-send` queries `ActiveState=active` on all 3 allowlisted units (`body_control.service`, `livox_mid360s.service`, `rl_control.service`) without AppArmor denials, and `fchown(-1, 1000)` + `fchmod(0o660)` succeeds on a root-owned `0600` `/dev/shm` probe file. Live inter-arrival jitter measured on `omni-87`: `/power/status` `max=52.15 ms` (`p50=50.63 ms`), `/hric/motion/status` `max=5.45 ms`, `/body/status` `max=2.90 ms`, calibrating tightened `status_stale_s: 0.5` (~9.6× `/power/status` max jitter, matching vendor `cmd_vel_timeout`) and `leg_telemetry_stale_s: 0.2`.
- **Remaining optional verification**: live physical/remote e-stop button press capture during powered operation (firmware bit polarity `is_estop=True` on `frame[5] & 0x01 == 1` is already verified by `libpower_board.so` disassembly and 270,295 released rosbag frames).

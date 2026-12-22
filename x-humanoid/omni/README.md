# X-humanoid Omni Driver (`x-humanoid/omni`)

Phanthy Motus hardware driver bundle for the **X-humanoid Omni** (天骄 / `omni-ultra`, 21-DOF bipedal humanoid on NVIDIA Jetson Thor AGX).

- MCP endpoint: `http://localhost:15752/mcp`
- Robot-side ROS 2 stack: Domain `0` (`127.0.0.1`, FastDDS)
- Agent Core ROS 2 bus: Domain `42` (`127.0.0.1`, FastDDS, `/opt/phanthy-motus/dds-local.xml`)

## Cards

All cards are defined in [driver.yaml](driver.yaml) and controlled via [config.yaml](config.yaml):

| Category | Cards | Notes |
|---|---|---|
| Motion & Mode | `loco`, `switch_mode`, `loco_servo`, `smart_motion` | Agent-ready bipedal velocity control (`vyaw` in deg/s, fail-closed e-stop/AUTO/LOCOMODE gates), safe mode switch, `motus.control/1` twist servo (`dry_run: true` default), unified safe interrupt |
| Light & Audio | `light`, `speaker` | Power-board semantic LED (`/power/ctrl` + `x-hooks`), ALSA `audio/pcm-16k` playback |
| Robot State | `model`, `joints`, `imu`, `posture`, `battery`, `motors`, `power_board`, `remote_event`, `loco_state` | 21-DOF URDF + `sensor/skeleton`, IMU/posture, battery (BMS SOC + 13S empirical voltage SOC fallback for non-BMS racing packs)/estop/power board, motor temperatures/faults, RC events, `motus.odom/1` (`state/odom`) |
| Built-in Camera | `camera_rgb`, `camera_depth` | Bridges host `realsense_camera.service` (`/camera/camera/*`) to `image/jpeg`, 640×480 `image/depth-zlib`, and `motus.camera/1` `camera_info`; degrades gracefully (`available: false`) when no RealSense is attached |
| LiDAR & External Peripherals | `lidar_cloud`, `ext_mic`, `ext_camera` | Livox Mid-360s point cloud passthrough; multiInstance `ext_mic` & `ext_camera` with selectable device interface, resolution/pixel_format/fps settings, per-instance `config` caching, and `x-options-action: detect` hot-plug refresh |

## Mode Switching & Safety Boundaries

Verified against Omni's onboard `rl_control` (`deploy_omni_sim_real/main.py` + `libcommunication.so` on `omni-87`):

1. **AUTO / MANUAL Authority (`is_console_control`)**:
   - **Important (vendor `.msg` comment is inverted!)**: `msgs/hric_msgs/msg/MotionStatus.msg:8` carries a stale vendor comment (`true:遥控器操纵 false:导航操控`), whereas disassembly of Omni's live `libcommunication.so` (`CommunicationNav::publishMotionStatus @ 0x13a520: cmp w22, #0x5; cset w1, eq`) and live `E+F+A` testing on `omni-87` (`20:07:22.206 → 20:07:22.209`) prove the actual runtime polarity is **`is_console_control == True` → AUTO (`NAV_CTRL`, host console control)** and **`False` → MANUAL (`REMOTE_CTRL`, handheld RC)**.
   - External `/hric/robot/cmd_vel` (`geometry_msgs/TwistStamped`) and `SetMotionMode(3)` are ONLY accepted in **AUTO**; virtual/physical RC `D` (`enter_fixed_pose`) is ONLY accepted in **MANUAL**.
2. **Password-Protected Virtual RC Mode Switches (`switch_mode`)**:
   - Sensitive transitions (`enter_fixed_pose`, `enable_auto`, `disable_auto`, `return_passive`) require an operator password configured in the dashboard `switch_mode` `⚙` tool-level settings (`configSchema.password`, `x-sensitive: true`, no default and never echoed in `tools/list`) or via `OMNI_MODE_SWITCH_PASSWORD`; unset fails closed.
   - **Password protection & rotation guard**: Dashboard `⚙` config saves and restart restores call `action="config"` without `_trace_id`, whereas Agent Core (`event/llm.py`) injects `_trace_id` on every LLM tool call (and `config` is omitted from `x-action-params`). In addition to rejecting any `_trace_id`/`mode`-carrying `config` call, `LocoPlugin.dispatch("config")` only allows bootstrapping while the password is empty (plus idempotent same-password replays) and requires matching `current_password` to rotate an already-configured password, so protection does not rely solely on `_trace_id`.
   - Standard flow: `PASSIVE (MANUAL)` —[`enter_fixed_pose`, password]→ `FIXEDPOSE (MANUAL)` —[`enable_auto`, password]→ `FIXEDPOSE (AUTO)` —[`enter_loco`]→ `LOCOMODE (AUTO)` → `loco.move`.
   - Every invalid transition is refused fail-closed with an explicit `error` and `next_action` guiding the caller to the exact prerequisite step.
   - Because `omni-87`'s `libcommunication.so` leaves `MotionStatus.walk_mode == 0` for all four policies, `OmniTelemetryHub.resolve_fsm_state()` combines live `/body/cmd_ctrl` target signatures with observed SBUS/service state transitions whenever `walk_mode == 0`. If the driver container restarts while the robot is already balancing in `LOCOMODE`, `resolve_fsm_state()` conservatively reports `transitional` (fail-closed) until the operator confirms state or re-issues `switch_mode(mode="enter_loco")` / returns safely to `PASSIVE`.
3. **Safe Stopping vs. Recoverable `return_passive` vs. Irreversible `emergency_stop`**:
   - **`loco.stop_move`** / **`smart_motion.interrupt_motion`**: zero `TwistStamped(0, 0, 0)`, stays balanced in `LOCOMODE` (`smart_motion.interrupt_motion` is registered in `x-hooks: on_interrupt_motion` and therefore bypasses Agent Core's ACP barrier immediately).
   - **`switch_mode(mode="return_passive", password=...)`** (RC `C`): recoverable return to `PASSIVE` damping protection and `MANUAL` authority (drops balance — requires human/gantry support; does NOT latch `env_stopped=True`).
   - **`switch_mode(mode="emergency_stop")`** (`SetMotionMode(1)`): **driver-side password-free, unconditional** one-way damping latch (`env_stopped=True`); drops balance immediately and requires restarting `rl_control.service` to recover. NEVER called by routine stop/interrupt hooks. Note that because `switch_mode` deliberately omits `x-resource` (matching `unitree/g1` & `unitree/r1`) so whole-body FSM transitions stay exclusive against other actuators, an LLM-originated `switch_mode(mode="emergency_stop")` passes through Agent Core's ACP barrier (waits behind pending timed `loco.move`/`speak`); to stop an in-flight motion immediately, call `smart_motion(action="interrupt_motion")` first or use physical RC `C` / the physical e-stop button.
   - `RUN_MODE` (8–10.5 m/s) is intentionally not exposed to the Agent.

## One-Click Host Service Bootstrap & RC Cheat Sheet

- **Zero-SSH Bootstrap (`host_services.py` + `deploy/service.yml`)**:
  - `deploy/service.yml` mounts `/run/dbus/system_bus_socket` so the container can idempotently `StartUnit` Omni's pre-installed host services (`body_control.service`, `rl_control.service`, `livox_mid360s.service`) at startup (`OMNI_AUTO_START_HOST_SERVICES=1`).
  - Checks live ROS 2 telemetry and systemd `ActiveState` first so manually launched `bash omni_run.sh` tmux sessions or an already-standing robot are never disturbed; container stop never calls `StopUnit`.
  - `rl_control` boots strictly into `PASSIVE` (zero torque). Set `OMNI_AUTO_START_HOST_SERVICES=0` to disable; if managing host services manually via SSH (`bash omni_run.sh`), you may also drop the `/run/dbus/system_bus_socket` mount, `/dev/shm:rw` mount, and `CHOWN`/`FOWNER` capabilities from `deploy/service.yml`.
- **Physical RC Transmitter Reference** (from Omni operation card):
  - `D` (toggles E/F/G/H centered): `PASSIVE → FIXEDPOSE` (support robot ~2 s)
  - `A` (E centered): `FIXEDPOSE → LOCOMODE` (or settle `RUN_MODE → LOCOMODE`)
  - `E+F+A`: grant **AUTO** authority (required for Agent `loco` / `loco_servo` / `enter_loco`)
  - `C`: emergency damping stop → `PASSIVE` (first reaction on any anomaly)
  - `G right + C`: force-exit host control program (emergency only)
  - `E down + A`: `RUN_MODE` (manual operator only; never exposed to Agent)

## Testing

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest x-humanoid/omni/tests -q
./scripts/check_service_yml.py x-humanoid/omni
```

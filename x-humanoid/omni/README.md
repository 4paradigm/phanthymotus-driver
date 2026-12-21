# X-humanoid Omni Driver (`x-humanoid/omni`)

Phanthy Motus hardware driver bundle for the **X-humanoid Omni** (天骄 / `omni-ultra`, 21-DOF bipedal humanoid on NVIDIA Jetson Thor AGX).

- MCP endpoint: `http://localhost:15752/mcp`
- Robot-side ROS 2 stack: Domain `0` (`127.0.0.1`, FastDDS)
- Agent Core ROS 2 bus: Domain `42` (`127.0.0.1`, FastDDS, `/opt/phanthy-motus/dds-local.xml`)

## Cards

All cards are defined in [driver.yaml](driver.yaml) and controlled via [config.yaml](config.yaml):

| Category | Cards | Notes |
|---|---|---|
| Motion & Mode | `loco`, `switch_mode`, `loco_servo`, `smart_motion` | Agent-ready bipedal velocity control (`vyaw` in deg/s, `dry_run: true` default until hardware verification), safe mode switch, `motus.control/1` twist servo (`dry_run: true` default), unified safe interrupt |
| Light & Audio | `light`, `speaker` | Power-board semantic LED (`/power/ctrl` + `x-hooks`), ALSA `audio/pcm-16k` playback |
| Robot State | `model`, `joints`, `imu`, `posture`, `battery`, `motors`, `power_board`, `remote_event`, `loco_state` | 21-DOF URDF + `sensor/skeleton`, IMU/posture, battery/estop/power board, motor temperatures/faults, RC events, `motus.odom/1` (`state/odom`) |
| Built-in Camera | `camera_rgb`, `camera_depth` | Bridges host `realsense_camera.service` (`/camera/camera/*`) to `image/jpeg`, 640×480 `image/depth-zlib`, and `motus.camera/1` `camera_info`; degrades gracefully (`available: false`) when no RealSense is attached |
| LiDAR & External Peripherals | `lidar_cloud`, `ext_mic`, `ext_camera` | Livox Mid-360s point cloud passthrough; multiInstance `ext_mic` & `ext_camera` with selectable device interface, resolution/pixel_format/fps settings, per-instance `config` caching, and `x-options-action: detect` hot-plug refresh |

## Mode Switching & Safety Boundaries

Verified against Omni's onboard `rl_control` (`deploy_omni_sim_real/main.py`):

1. **AUTO / MANUAL Authority**:
   - External `/hric/robot/cmd_vel` and `SetMotionMode(3)` are ONLY accepted when `rl_control` is in **AUTO** mode (`is_console_control == false`, toggled on the physical RC transmitter with **`E+F+A`**).
   - Pressing RC **`C`** immediately returns authority to **MANUAL** and enters `PASSIVE`.
   - `loco`, `loco_servo`, and `switch_mode(enter_loco)` explicitly check `AUTO`, `/hric/motion/status` freshness, and estop state; they fail loudly when prerequisites are not met.
2. **Safe Stopping vs. Irreversible Emergency Stop**:
   - **`loco.stop_move`** and **`smart_motion.interrupt_motion`** send zero velocity `Twist(0, 0, 0)` so the robot stops walking while staying balanced in `LOCOMODE`.
   - **`switch_mode(mode="emergency_stop")`** calls `SetMotionMode(1)` (`STOP`), which sets a **one-way damping latch** (`env_stopped=True`) in `rl_control`: balance is disabled immediately (robot may fall) and `rl_control` must be restarted to recover. It is accepted unconditionally in any state, and is NEVER called by routine stop or interrupt hooks.
3. **Allowed Mode Transitions**:
   - `PASSIVE → FIXEDPOSE` requires physical operator confirmation via RC **`D`** (all toggles E/F/G/H centered; support the robot for ~2 s; never press `D` directly from `LOCOMODE`/`RUN_MODE` — press `C` first).
   - `switch_mode(mode="enter_loco")` only permits transitioning from `FIXEDPOSE` (or `RUN_MODE`) into `LOCOMODE` when in `AUTO`, upright (within `max_enter_loco_tilt_deg`), and not estopped. It runs asynchronously with single-flight locking (`_fsm_busy`), holds zero velocity for `enter_loco_settle_s` (default `1.0 s`) after entering `LOCOMODE`, and notifies via ACP callback.
   - `loco.move` applies a soft-start linear velocity ramp (`move_ramp_s`, default `0.4 s`) to avoid sudden full-stick impulses; `stop_move` still zeroes immediately.
   - `RUN_MODE` (high-speed running, 8–10.5 m/s) and raw `PASSIVE`/`damp`/`zero_torque` are intentionally not exposed to the Agent.

## One-Click Host Service Bootstrap & RC Cheat Sheet

- **Zero-SSH Bootstrap (`host_services.py` + `deploy/service.yml`)**:
  - `deploy/service.yml` mounts `/run/dbus/system_bus_socket` so the container can idempotently `StartUnit` Omni's pre-installed host services (`body_control.service`, `rl_control.service`, `livox_mid360s.service`) at startup (`OMNI_AUTO_START_HOST_SERVICES=1`).
  - Checks live ROS 2 telemetry and systemd `ActiveState` first so manually launched `bash omni_run.sh` tmux sessions or an already-standing robot are never disturbed; container stop never calls `StopUnit`.
  - `rl_control` boots strictly into `PASSIVE` (zero torque). Set `OMNI_AUTO_START_HOST_SERVICES=0` to disable.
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

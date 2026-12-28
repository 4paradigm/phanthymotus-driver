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
| `joints_spec.py` | joint table, FSM names, `walk_mode` / SBUS enums |
| `host_services.py` | starting and watching the host systemd units |
| `camera.py` | optional chest RealSense D455 bridge — **disabled, not yet run on a robot** |

## Cards

| Card | Type | Notes |
|---|---|---|
| `model` | resource | URDF (`resource/omni_model.urdf`) |
| `joints`, `imu`, `posture`, `battery`, `motors`, `power_board`, `remote_event` | sensor | from `/body/status`, `/power/status`, `/sbus_data/event` |
| `loco_state` | sensor | `motus.odom/1` + FSM state |
| `lidar_cloud` | sensor | Livox Mid-360, `sensor/pointcloud`, rotated upright, ≤3000 points/frame |
| `loco` | actuator | `move` / `stop_move` / `get_motion_state`; `vyaw` in deg/s |
| `switch_mode` | actuator | FSM transitions, see below |
| `camera_rgb`, `camera_depth` | sensor | only when `plugins.camera.enabled: true` (build with `--build-arg INSTALL_CAMERA_DEPS=1`) |

`driver.yaml`'s `cards:` must match the default tools; a test enforces it.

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

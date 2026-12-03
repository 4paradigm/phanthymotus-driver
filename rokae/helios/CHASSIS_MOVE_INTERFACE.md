# Helios chassis movement (`base_drive`)

## Source

Vendor VMR AMR SDK 2.1.51 (`VMR_AMR_SDK_arm_SDK-2.1.51_e22f4_py312`), module `nav`, example `examples/python/move_speed.py`:

- `nav.set_third_speed_ctrl()` binds SDK speed control; `nav.close_third_speed_ctrl()` releases it.
- `nav.send_third_expected_speed(Twist)`: `linear.x/y` in m/s, `angular.z` in rad/s, to be sent above 20 Hz. The example states that the robot stops automatically when speed commands stop arriving.
- RPC client `py_client_common.init_client` to the chassis controller. The SDK README documents port 9000; `move_speed.py` defaults to 9003. Both answer on 192.168.0.100. This driver uses 9003 as in the speed example (`chassis_sdk_port`).
- `exception.exception_state` publishes the whole-vehicle exception level (0 normal, 1 stop, 2 emergency stop) when it changes.

## Design

- All directions accept an explicit finite `duration_s` between 0.05 and 3572 seconds. `info.limits.max_duration_s` is 3572. For example, `vyaw=10, duration_s=36` is accepted. The maximum reserves 10 s for acquisition, 5 s for steering, 3 s for the watchdog and 10 s for ACP delivery within Core's 3600 s barrier budget. The response includes `expected_duration_s` with the first three margins; the schema declares a 10 s grace and a 3600 s static fallback for Core versions using only `x-completion.timeout`. The worker deadline and driver watchdog track the requested duration. A browser disconnect does not cancel the worker's timed command.

- Card contract follows `agilex/bunker-mini` `base_drive`: bounded `move`, `stop`, ACP completion, `x-resource: base`. `vyaw` is degrees/s on the card and converted to rad/s for the SDK.
- The vendor Python extension is ABI-specific and is loaded only in `chassis_sdk_worker.py`, started on the first `move` (not at Driver start). The worker owns the 50 Hz loop and the per-move deadline, and on every exit path sends zero five times and releases speed control. stdin EOF stops it. Commands go to the worker on stdin and events come back on a dedicated pipe (`event_fd`), not stdout: the vendor's native code writes diagnostics such as `Operation aborted` straight to fd 1, sometimes without a newline, which would corrupt a protocol line; stdout is left to the container log.
- The Driver keeps one active move; a second `move` is refused until `stop`. Acquiring SDK speed control is retried up to 3 times (each bounded by the 3 s RPC timeout): after a restart the first `set_third_speed_ctrl` timed out while the chassis woke its idle motors. The worker reports `move_acquired`, and the watchdog then kills the worker if completion is not reported within duration + 3 s; before that it allows a further 10 s for acquisition. An exception in the move thread is still reported as a failed move.
- Movement is **off by default**. A deployment opts in with `HELIOS_CHASSIS_MOTION_ENABLED=1` (or `chassis_motion_enabled: true`); until then `move` is refused and `info` shows `motion_enabled: false`. With the bot's quick-test script the variable is passed through `sudo`, which `docker compose` interpolates into the service fragment:

  ```bash
  curl -fsSL https://motus.phanthy.com/run-pr-image.sh | sudo HELIOS_CHASSIS_MOTION_ENABLED=1 bash -s -- <image>
  ```

  For a web-console deployment, set `HELIOS_CHASSIS_MOTION_ENABLED=1` in the host's `/opt/phanthy-motus/.env`.
- A move fails closed. It is refused when movement is disabled, the SDK is not mounted, the worker cannot connect, the SDK has no exception device, no exception report has arrived since the worker started (the SDK offers only the `exception_state` subscription, no synchronous getter; a move waits up to 3 s for the first report), or the reported level is not normal. The worker applies the same check on its side, and a non-normal level during a move stops it.
- The worker installs `common.logsafe` before importing the vendor SDK, so its output follows the same line-atomic logging contract as the Driver (a separate interpreter does not inherit the Driver's wrapper).
- Limits: `chassis_max_linear_m_s` and `chassis_max_angular_deg_s` default to the code caps of 3.0 m/s and 180°/s, so the card does not hide the chassis's own physical speed limit (measured by commanding increasing speeds); they can only be lowered in `config.yaml`. Motion itself still needs `HELIOS_CHASSIS_MOTION_ENABLED=1`. Lateral `vy` (swerve base) is off by default; a deployment opts in with `HELIOS_CHASSIS_ALLOW_LATERAL=1` (or `chassis_allow_lateral: true`), passed the same way as `HELIOS_CHASSIS_MOTION_ENABLED`; only then does the card show `vy`.

## Distribution (same as the other Helios SDK cards)

- The vendor SDK and its Python runtime are not committed and not in the image. They are installed on the robot and mounted read-only by `deploy/service.yml`, with the same variables and defaults as the Helios spatial-map card (#614):
  - `${HELIOS_VMR_SDK_DIR:-/home/admin/helios-dev/native-odom-runtime/vmr-sdk}` → `/opt/vmr-sdk` (needs `lib/` with the vendor's cp312 aarch64 `nav`, `py_client_common`, `exception` and `odometry` modules plus their `libclient_*.so`);
  - `${HELIOS_SDK_PYTHON_DIR:-/home/admin/helios-dev/native-odom-runtime/sdk-python}` → `/opt/sdk-python` (needs `bin/python3.12`).
  If they are installed elsewhere, set both variables in the host Compose `.env` and redeploy.
- The chassis vendor (ROKAE) confirmed on 2026-11-27 that the chassis SDK may be redistributed; it is still kept on the robot so all Helios cards (odometry, spatial map, base_drive) share one installation and one version, and so the vendor's iNex SDK, which must not be redistributed, can follow the same pattern later.
- Without the mounts the image starts normally, the card registers, `info` reports `sdk_available: false`, and `move` fails with a clear error; joints, battery and other cards are unaffected.

## Python 3.12 for the SDK worker

The vendor package 2.1.51 ships CPython 3.12 extension modules only; ROS Humble is CPython 3.10. The extensions need only glibc ≥ 2.17 and GLIBCXX ≥ 3.4.22 (Ubuntu 22.04 provides 2.35 / 3.4.30) and do not link libpython. The SDK therefore runs in `chassis_sdk_worker.py` under the mounted CPython 3.12 (`chassis_sdk_python: /opt/sdk-python/bin/python3.12`); the robot's installation is `python-build-standalone` CPython 3.12.16 aarch64. The worker's `PYTHONPATH` is limited to the SDK `lib/` and this repository so ROS's 3.10 packages never load into it.

Verified on the robot on 2026-11-23 (files in /tmp, removed afterwards; no speed control enabled): the cp312 modules import under that interpreter, `init_client` succeeds on 192.168.0.100 ports 9000 and 9003, `has_nav_dev`, `has_exception_dev`, `has_odom_dev`, `has_location_dev` and `has_audio_dev` are true, and `odom_state` delivered 80 samples in 2 s (~40 Hz). `close_client` prints repeated "Operation aborted" lines, which are harmless.

## Odometry feedback

The worker subscribes to `odometry.odom_state` (x/y m, theta rad, vx/vy m/s, w rad/s) and forwards it to the Driver at ~2 Hz; `info` shows it with its age. Each move result carries the measured displacement in the start pose's body frame (`forward_m`, `left_m`, `distance_m`, `yaw_deg`), taken 0.3 s after zero speed, so a commanded move can be checked against what the base actually did. It also carries the largest measured speeds during the move (`peak_vx_m_s`, `peak_vy_m_s`, `peak_yaw_deg_s`, signed): when a higher command no longer raises the peak, the chassis has reached its physical limit. Over a short move the distance is less than speed × duration because of acceleration and deceleration.

## Steerable wheels and move timing

The FH-6-140-X-DP base has steerable wheels. When the direction changes (for example forward after a lateral move) it first turns the wheels and only then drives; on the robot a 1 s forward move right after lateral moves only straightened the wheels, and the next one moved about 5 cm. `duration_s` therefore counts from the moment odometry shows the base has actually covered 1 cm along the commanded direction (or turned 1.5°), waiting at most 5 s for that. The first move after the base has been idle also has to wake and enable the motors (it rests with exception `2/7`); on the robot that first move, with a 2 s wait, moved only 1 mm. Speed is not used for this: while the wheels turn, odometry reports short speed spikes (0.016–0.037 m/s for a 0.05 m/s command, recorded on the robot) with only 2–5 mm of real displacement; with no fresh odometry it counts from the first command. The move result reports the wait as `start_delay_s`, and the watchdog allows for it.

## Waking a resting base

After the base has been idle it rests with motors disabled (`2/7`). Waking it, the motor module reports `2/7` → `2/1` (motors not enabled) → `2/2` (brake), and the brake briefly raises the vehicle exception level to 1 before everything clears (recorded on the robot; names from the chassis warning table). Only before the base has started moving, and only when the active exceptions are these motor states (plus the scheduler heartbeat `116/1`), that level 1 is tolerated for at most 2 s. Any other code, level 2, a longer brake, or any non-zero level once moving still stops the move.

Each move result includes `diagnostics` (`acquire_s`, `start_reason`: `distance` / `rotation` / `stale_odometry` / `grace` / `no_odometry`, `commands_sent`, `streamed_s`), and `info.last_move` repeats the latest result. `chassis_exception_history` records only changes, so a short-lived level is not pushed out by repeated identical reports.

## Chassis prerequisites

The vendor controller accepts SDK speed only in **auto mode on a loaded map with the robot localised**. Observed on the robot (2026-11-23/24):

- Auto mode, not localised: the chassis reports exception level 1 (`311/1` localisation timeout, `4/1` relocalisation failed, `2/2` brake) and brakes; `base_drive` refuses the move and reports the exception list.
- Vendor manual mode: `118/1` "manual control"; the SDK speed is accepted but ignored.
- After building a map in the vendor UI, applying it and relocalising (`loc_status` 4, weight 1.00), moves work. Idle motors (`2/7` "chassis resting") are re-enabled by the chassis automatically when a move starts.

The SDK documentation does not mention these conditions; they are vendor controller behaviour.

## Robot test (2026-11-24, local preview image, supervised on site)

Chassis on map `helioslab`, localised, auto mode, charger unplugged, area cleared, emergency stop at hand. Each move was 1 s; odometry is the move result's measured displacement:

| Command | Repeats | Measured (total) |
|---|---|---|
| `vx = 0.05` | 3 | forward 15.1 cm, lateral -0.1 cm, yaw -0.1° |
| `vx = -0.05` | 3 | backward 14.5 cm, lateral 0.0 cm, yaw -0.1° |
| `vyaw = +10` | 3 | yaw +26.0° (counter-clockwise, seen as left), translation 0.1 cm |
| `vyaw = -10` | 3 | yaw -27.3° (clockwise), translation 0.1 cm |
| `vy = 0.05` (lateral enabled) | — | moves sideways as commanded |
| `stop_move` during a rotation | — | base stops immediately |

Positive `vyaw` is counter-clockwise (left). Shortfall against the commanded angle is acceleration and deceleration within a 1 s move. The exception list was empty after every move.

This was a locally built preview image, not the bot image; the bot-image test follows the PR process.

## Still open

- The controller's own command timeout and whether obstacle avoidance applies during SDK speed control are not documented by the vendor.
- Charging interlock: the card does not yet refuse moves while charging; a reliable charging signal still has to be identified.
- Whether `exception_state` always delivers the current level on subscription. On the robot it arrived right after the worker started; if it ever does not, moves are refused until the next report.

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
- The Driver keeps one active move; a second `move` is refused until `stop`. Acquiring SDK speed control is retried up to 3 times (each bounded by the 3 s RPC timeout): after a restart the first `set_third_speed_ctrl` timed out while the chassis woke its idle motors. The worker reports `move_acquired`, and the watchdog then kills the worker if completion is not reported within steering grace + duration + 3 s; before that it allows a further 10 s for acquisition. An exception in the move thread is still reported as a failed move.
- Movement is **off by default**. A deployment opts in with `HELIOS_CHASSIS_MOTION_ENABLED=1` (or `chassis_motion_enabled: true`); until then `move` is refused and `info` shows `motion_enabled: false`. With the bot's quick-test script the variable is passed through `sudo`, which `docker compose` interpolates into the service fragment:

  ```bash
  curl -fsSL https://motus.phanthy.com/run-pr-image.sh | sudo HELIOS_CHASSIS_MOTION_ENABLED=1 bash -s -- <image>
  ```

  For a web-console deployment, set `HELIOS_CHASSIS_MOTION_ENABLED=1` in the host's `/opt/phanthy-motus/.env`.
- A move fails closed. It is refused when movement is disabled, the image SDK is unavailable, the worker cannot connect, the SDK has no exception device, no exception report has arrived since the worker started (the SDK offers only the `exception_state` subscription, no synchronous getter; a move waits up to 3 s for the first report), or the reported level is not normal. The worker applies the same check on its side, and a non-normal level during a move stops it.
- The worker installs `common.logsafe` before importing the vendor SDK, so its output follows the same line-atomic logging contract as the Driver (a separate interpreter does not inherit the Driver's wrapper).
- Limits: `chassis_max_linear_m_s` and `chassis_max_angular_deg_s` default to the code caps of 3.0 m/s and 180°/s, so the card does not hide the chassis's own physical speed limit (measured by commanding increasing speeds); they can only be lowered in `config.yaml`. Motion itself still needs `HELIOS_CHASSIS_MOTION_ENABLED=1`. Lateral `vy` (swerve base) is off by default; a deployment opts in with `HELIOS_CHASSIS_ALLOW_LATERAL=1` (or `chassis_allow_lateral: true`), passed the same way as `HELIOS_CHASSIS_MOTION_ENABLED`; only then does the card show `vy`.

## Distribution

The image downloads [VMR AMR SDK 2.1.51](https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/rokae/VMR_AMR_SDK_arm_SDK-2.1.51_e22f4_py312_20261027084829.zip) at build time and verifies SHA256 `1f0f875c91455ce6bd274060cf2e435cfec94aabeb7019546290c54235f13784` before extraction. Only `base_sdk/lib/` is installed in `/opt/vmr-sdk/lib/`; examples, backend and documentation are excluded. Archives are removed in the same build layer. Vendor binaries remain outside Git.

The worker uses bundled python-build-standalone CPython 3.12.16 aarch64 (`20261110`, `install_only_stripped`) in `/opt/sdk-python`. Downloads use [npmmirror](https://registry.npmmirror.com/-/binary/python-build-standalone/20261110/cpython-3.12.16%2B20261110-aarch64-unknown-linux-gnu-install_only_stripped.tar.gz), with a [GitHub fallback](https://github.com/astral-sh/python-build-standalone/releases/download/20261110/cpython-3.12.16%2B20261110-aarch64-unknown-linux-gnu-install_only_stripped.tar.gz), and verify SHA256 `b6a41defec4975d94b4ff1950236e7383e5c02ba40ea48c9ec33c66087a35aab`.

Downloads have socket and attempt timeouts, retries and progress output. The build checks the Python version and imports `nav`, `py_client_common`, `odometry` and `exception` with the SDK library paths set. Missing runtime files report an image rebuild error. The existing GStreamer and Orbbec layers are unchanged; the new layer follows them.

Verified archive contents add **137,028,618 bytes (130.68 MiB) of regular-file content**: 55,880,284 bytes of SDK libraries and 81,148,334 bytes of Python runtime. This is not a measured Docker image or compressed-layer delta: local Docker socket access was denied, so the ARM64 image build, imports and actual image size await bot validation. The larger image removes manual SDK installation on each robot and pins the same runtime bytes by hash.

`deploy/service.yml` no longer mounts the host SDK/Python directories. Configuration paths remain `/opt/vmr-sdk` and `/opt/sdk-python/bin/python3.12`. The spatial-map card (#614) can independently keep its read-only host mounts; these deployment choices do not conflict. Motion and lateral opt-ins are unchanged. iNex SDK is not downloaded or included by this image.

## Python 3.12 for the SDK worker

The vendor package 2.1.51 ships CPython 3.12 extension modules only; ROS Humble is CPython 3.10. The extensions need only glibc ≥ 2.17 and GLIBCXX ≥ 3.4.22 (Ubuntu 22.04 provides 2.35 / 3.4.30) and do not link libpython. The SDK therefore runs in `chassis_sdk_worker.py` under the bundled CPython 3.12 (`chassis_sdk_python: /opt/sdk-python/bin/python3.12`); the bundled runtime is `python-build-standalone` CPython 3.12.16 aarch64. The worker's `PYTHONPATH` is limited to the SDK `lib/` and this repository so ROS's 3.10 packages never load into it.

Verified on the robot on 2026-11-23 (files in /tmp, removed afterwards; no speed control enabled): the cp312 modules import under that interpreter, `init_client` succeeds on 192.168.0.100 ports 9000 and 9003, `has_nav_dev`, `has_exception_dev`, `has_odom_dev`, `has_location_dev` and `has_audio_dev` are true, and `odom_state` delivered 80 samples in 2 s (~40 Hz). `close_client` prints repeated "Operation aborted" lines, which are harmless.

## Odometry feedback

The worker subscribes to `odometry.odom_state` (x/y m, theta rad, vx/vy m/s, w rad/s) and forwards it to the Driver at ~2 Hz; `info` shows it with its age. Each move result carries the measured displacement in the start pose's body frame (`forward_m`, `left_m`, `distance_m`, `yaw_deg`), sampled after bounded settling (see Endpoint correction), so a commanded move can be checked against what the base actually did. It also carries the largest measured speeds during the move (`peak_vx_m_s`, `peak_vy_m_s`, `peak_yaw_deg_s`, signed): when a higher command no longer raises the peak, the chassis has reached its physical limit. Over a short move the distance is less than speed × duration because of acceleration and deceleration.

## Endpoint correction

`move` keeps its parameters, units, defaults and speed commands. At acquisition, before the first nonzero speed command, the worker captures the origin and sets `target = {forward_m: vx*T, left_m: vy*T, yaw_deg: vyaw*T}` in that initial body frame. Progress includes motion before the existing 1 cm / 1.5 degree startup threshold; the duration clock still starts at that threshold, or after the existing 5 s grace.

At 50 Hz, fresh odometry supplies displacement and measured velocity projected into the initial frame. For each nonzero target axis the predicted signed stopping displacement is progress plus `v*abs(v)/(2*a)` along the requested direction. The minimum ratio across those axes must reach 1 before sending zero. Opposite velocity contributes negative coast. This does not reduce or otherwise reshape the requested speed. Continuous yaw is unwrapped across consecutive samples, so turns beyond 180 degrees and multiple turns are measured correctly.

If the nominal endpoint has not been predicted by time T, the same command may continue for at most `min(0.25*T, 1.0)` seconds. This extension uses the existing 3 s watchdog margin: at most 1 s extension + approximately 0.1 s for five zero commands + at most 1.5 s of settling observation, leaving approximately 0.4 s for scheduling and event delivery at the default 50 Hz. It adds no new timeout budget. The watchdog remains authoritative if an SDK call stalls. `expected_duration_s = T + 10 + 5 + 3`, the 3572 s duration limit and Core's 3600 s completion timeout / 10 s grace remain unchanged.

If odometry is missing, older than 0.5 s, lacks velocity, or has a gap that invalidates yaw unwrapping, correction is disabled for that move. The original startup and timed-stop behavior is used without extension. A fresh pose can still report displacement when only velocity is unavailable; a stale pose or yaw gap produces no displacement/error estimate. No odometry recovery is used to resume correction mid-command.

Combined translation and rotation follow a curved path at constant body-frame speed. The initial-frame component targets `vx*T`, `vy*T` and `vyaw*T` are not necessarily jointly reachable. The minimum-axis rule can overshoot one axis while waiting for another; the time cap bounds this attempt. `target_reached` means a predicted stopping point, not a guarantee of physical pose accuracy. Wheel odometry bias, slip and an inaccurate braking model still require external measurement. Precise relative positioning is outside this card's contract.

### Results and calibration

The immediate running response adds `target`. Terminal ACP results and `info.last_move` add:

- `target`: `forward_m`, `left_m`, `yaw_deg`.
- `stop_reason`: `target_reached`, `time_limit`, `no_odometry`, `cancelled`, `chassis_exception` or `error`; driver watchdog failures retain their terminal status as fallback reason.
- `error`: measured minus target with the same three fields, or null when measurement is unavailable. On failed actions, the existing textual `error` remains compatible; the displacement residual is then in `tracking_error`.
- `diagnostics.extension_s`, `extension_limit_s`, `settled`, `zero_velocity` (`forward_m_s`, `left_m_s`, `yaw_deg_s`) and `coast` (`forward_m`, `left_m`, `yaw_deg`). Existing odometry, signed peak speeds, startup delay and streaming diagnostics remain.

Zero commands and control release precede settling observation. The worker observes for at most 1.5 s, requiring new odometry samples spanning at least 0.1 s with translation speed below 0.005 m/s and angular speed below 0.5 degrees/s. Re-reading one quiet sample cannot confirm settling. If `settled` is false, reported displacement and coast are provisional; a fast move can still be coasting after observation ends. Do not use such a result to calibrate braking or as proof of standstill.

Defaults in `config.yaml` are `chassis_linear_decel_m_s2: 0.5` and `chassis_angular_decel_deg_s2: 60.0`; both must be finite and positive. These are estimates, not calibrated robot values. With an operator supervising on site, use the canvas to run separate `vx=0.5, vy=0, vyaw=0, duration_s=3` and `vx=0, vy=0, vyaw=30, duration_s=3` trials. For fresh, settled, same-direction results with measurable coast, compute `a = abs(zero_velocity)^2 / (2*abs(coast))`: m/s squared divided by metres for linear deceleration, degrees/s squared divided by degrees for angular deceleration. Repeat three times, compare with tape/protractor measurements, and document the samples before changing configuration. Reject tiny/noisy coast or unsettled results. A persistent mismatch between physical and wheel-odometry angles cannot be fixed by this braking estimate alone.

Local simulation uses first-order velocity response, configurable gain and constant zero-command braking. This validates correction logic, not physical accuracy. Bot-image deployment and supervised external measurement remain required.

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

## Stop acknowledgement and timeout

For an active move, `stop_move` / `stop` returns `stop_requested: true`, `stopped: false`, `state: stopping`; this is a request acknowledgement, not proof of standstill. Normal `move_done(cancelled)` completes cancellation. If it is missing for 2 s (including a vendor SDK send that blocks), the driver kills the worker and waits for process exit before clearing the active action. The terminal result is `error` with `stop_reason: stop_timeout`; it does not claim physical standstill. The vendor's missing-command timeout then applies. An old stop timer checks the action ID and cannot terminate a later action's worker. Old worker EOF notifications also carry their original action ID; an exit before move_started is handled by the watchdog. With no active move, the response remains idle/stopped.

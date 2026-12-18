# Helios timed chassis movement (`base_drive`)

## Contract

Same card contract as `agilex/bunker-mini` `base_drive`: `move` drives at a constant body twist for `duration_s` and stops; `stop_move` stops; `x-resource: base`; ACP completion for `move` and `stop_move`; `on_interrupt_motion` / `on_interrupt_all` call `stop_move`. `info` reports the limits, the motion switches, the coast calibration (deceleration and response delay), an unconfirmed-stop fault if any, and the last move's result.

| Parameter | Unit | Notes |
|---|---|---|
| `vx` | m/s | forward positive, `|vx| ≤ chassis_max_linear_m_s` (default 3.0, may only be lowered) |
| `vy` | m/s | left positive; shown and accepted only with `HELIOS_CHASSIS_ALLOW_LATERAL=1` |
| `vyaw` | °/s | counter-clockwise positive, `≤ chassis_max_angular_deg_s` (default 180) |
| `duration_s` | s | 0.05 to 3525 |

Movement is off by default: `HELIOS_CHASSIS_MOTION_ENABLED=1` (or `chassis_motion_enabled: true`) enables it; an empty variable falls back to `config.yaml`. With the bot's quick-test script the variables are passed through `sudo`:

```bash
curl -fsSL https://motus.phanthy.com/run-pr-image.sh | sudo HELIOS_CHASSIS_MOTION_ENABLED=1 HELIOS_CHASSIS_ALLOW_LATERAL=1 bash -s -- <image>
```

The `move` reply carries `action_id`, `expected_duration_s` (the worker budget plus 10 s; Core uses it as the dynamic completion wait) and `nominal_velocity_target` (speed × duration per axis). The static `x-completion.timeout` is 3600 s; the duration limit keeps the worker budget (40 s overhead + duration + 5 s extension) and stop grace inside it.

## Execution

Each move runs `base_drive_worker.py` under the SDK's CPython 3.12 (`/opt/sdk-python`, VMR runtime `/opt/vmr-sdk`, both from the image as for `loco_state` and `loco_relative_move`). The worker uses `relative_move_worker.serve`, shared with `loco_relative_move`:

- connect, subscribe to the chassis exception state, odometry and localization; wait up to 3 s for healthy localization before using odometry;
- the wake rules: the motor wake/brake codes (2/1, 2/2, 2/7, 116/1) and the notices present at the last level-0 sample are tolerated for 2 s after the first command, up to 4 s until the base moves; the card hands the resting notices of one move to the next, so a move sent right after a stop is not refused;
- `set_third_speed_ctrl` retried every 0.5 s for up to 8 s;
- zero speed and release on every exit; if the SDK rejects them, a still base (≤ 5 mm / 0.5° for 1 s) confirms the stop;
- the result on a dedicated pipe, stdout left to the container log with `[base_drive pid=…]` lines; the worker exits right after writing it.

The card (`HeliosChassisMove`, a subclass of `HeliosRelativeMove`) owns the worker lifecycle: asynchronous `stop_move` confirmed by the worker, an unconfirmed-stop latch cleared only by a confirmed `stop_move` recovery, completions posted after the reply that carries the `action_id`. `base_drive` and `loco_relative_move` are linked in `main.py`: while one has a worker running or stopping, the other refuses `move`.

## Endpoint correction

The move streams one constant twist at 50 Hz; it does not steer towards a pose. Its nominal endpoint is where that twist ends after `duration_s` in the starting body frame: speed × duration for a straight move, the end of the corresponding arc when translating and turning (`target`).

**Progress axis.** The axis with more tolerance units to cover (3 cm for distance, 1.5° for yaw) decides the endpoint: yaw progress for turns and arcs, distance along the target direction for straight moves (`progress_axis`).

**Pose source.** Laser localization when healthy (status 0, confidence ≥ 0.5), otherwise wheel odometry. On the robot odometry reported 91° for a turn measured near 100° and missed the heading drift of a 1 m translation, so localization is preferred. If the active source drops out, the move continues on the other one from the last pose the active source delivered (`pose_source` becomes e.g. `localization+odometry`); with no fresh source the move ends on time only (`time_only`, no extension). Pose jumps latch the source as unusable for the move: more than 20 cm or 10° between samples, widened by 0.3 s of travel at the commanded speed (at 10 Hz a 180°/s turn steps ~18° per localization sample; with the fixed 10° limit fast turns lost localization mid-move on the robot).

**Current progress and speed.** Localization arrives at 10 Hz and late, and a speed differenced from it is noisy (a 10°/s turn read 20°/s peaks on the robot). The worker therefore keeps a 40 Hz odometry track along the progress axis: the current progress is the last localization pose plus the odometry travelled since that pose was taken, matched by the samples' source stamps (`alignment: stamp`; by arrival time if the stamps do not overlap), and `localization_lag_s` reports the measured lag. Odometry is scaled to localization once the move has covered 10 cm / 5° (`odometry_scale`, bounded 0.8–1.25; turns in place read about 11 % short). Speed and acceleration come from a quadratic least-squares fit over the last 0.3 s of odometry (`speed_source: odometry`). Without odometry the speed falls back to localization samples over ≥ 0.2 s, carried forward at 0.4 m/s² / 45°/s² while below 90 % of the command.

**Stopping point.** After zero speed the base keeps going for a response delay `τ` (still accelerating, at the measured rate up to the command, if it was), then brakes at `a`: `coast = τ · (v + v_end) / 2 + v_end² / (2a)`. The speed is zeroed once progress plus one loop period of travel plus the coast reaches the nominal endpoint (`target_reached`). On the robot (2026-12-14) the former `v² / (2a)` model overshot 1 m/s × 1 s by 17 cm in both directions and missed 90°/s × 1 s turns by up to 10°: the coast grew with speed roughly linearly (0.8–0.9 s × v straight, 0.6–0.7 s × v turning), which a single deceleration cannot describe.

**Coast calibration.** Defaults fitted to those moves: `chassis_linear_delay_s: 0.4`, `chassis_linear_decel_m_s2: 0.8`, `chassis_angular_delay_s: 0.3`, `chassis_angular_decel_deg_s2: 150`. After a completed move the worker holds zero speed until the pose is still (≤ 3 mm / 0.3° for 0.4 s, at most 6 s) and measures the coast from the zero point. If the speed was ≥ 0.05 m/s / 3°/s, the coast ≥ 5 mm / 0.3° and a single pose source was used, it returns `coast_sample`: `decel` from the slope of the odometry speed between 75 % and 25 % of its peak after zero (`decel_from: trace`; the current value if the trace is too short, `model`), and `delay_s` solved so that the model reproduces the measured coast (0–1.5 s). The card takes the first sample per axis as is and then averages with weight 0.5, bounded to 0.1–3 m/s², 5–360°/s² and 0–1.5 s, and passes the current values to the next worker. `info.deceleration` shows the current and default values and the sample counts; `chassis_decel_learning: false` disables learning. The calibration is kept in memory and resets when the driver restarts; copy settled values from `info.deceleration` into `config.yaml` to keep them.

**Time limit.** The duration counts from the base's first measured motion (1 cm or 1.5°; the steerable wheels turn and idle motors wake first, 2.1–2.7 s on the robot), or after 5 s at most (`start_delay_s`, `start_reason`). If the endpoint is not reached by then, the command continues for `max(0.25 × duration, 1 s + speed / acceleration)`, at most 5 s (`extension_limit_s`), then stops with `time_limit`. The old `min(0.25 × duration, 1 s)` could not cover the acceleration of a 1 m/s × 1 s move.

## Result

Terminal ACP results and `info.last_move` include `stop_reason` (`target_reached`, `time_limit`, `time_only`, `cancelled`, `chassis_exception …`, `feedback…`, `speed control not acquired`, `stop_unconfirmed`), `pose_source`, `progress_axis`, `target`, `moved` and `error` (`forward_m`, `left_m`, `yaw_deg` in the starting body frame, from the pose source), `start_delay_s`, `start_reason`, `extension_s`, `extension_limit_s`, `settled`, `zero_progress`, `zero_speed`, `coast`, `decel_used`, `delay_used_s`, `coast_sample`, `speed_source`, `odometry_scale`, `alignment`, `localization_lag_s`, `peak_linear_m_s`, `peak_yaw_deg_s`, `commands_sent`, `max_command_gap_s` and `stop_confirmed`. `error` is measured by the pose source; an external tape / protractor measurement is still the acceptance reference.

## Chassis prerequisites

The vendor controller accepts SDK speed only in auto mode. Vendor manual mode (`118/1`) ignores or refuses SDK speed. Without localization the base still moves on odometry, but turns are then measured by wheel odometry. Observed on the robot (2026-11-23/24): idle motors (`2/7` chassis resting) are re-enabled by the chassis when a move starts; after a stop the brake (`2/2`) holds level 1 for several seconds.

## Still open

- The controller's own command timeout and whether obstacle avoidance applies during SDK speed control are not documented by the vendor (`122/2`, dynamic obstacle slow-down, was seen once and stops the move).
- Charging interlock: the card does not refuse moves while charging.
- The chassis acceleration used for extrapolation (0.4 m/s², 45°/s²) comes from the closed-loop card's tuning; turns at 60°/s and above should be measured on the robot.

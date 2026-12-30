# Helios timed chassis movement (`base_drive`)

## Contract

Same card contract as `agilex/bunker-mini` `base_drive`: `move` drives at a constant body twist for `duration_s` and stops; `stop_move` stops; `x-resource: base`; ACP completion for `move` and `stop_move`; `on_interrupt_motion` / `on_interrupt_all` call `stop_move`. `info` reports the limits, the motion switches, the calibration in use, an unconfirmed-stop fault if any, and the last move's result.

| Parameter | Unit | Notes |
|---|---|---|
| `vx` | m/s | forward positive; `vx` and `vy` together stay within `chassis_max_linear_m_s` (1.5, the fastest speed tested on the robot; may only be lowered) |
| `vy` | m/s | left positive; shown and accepted only with `HELIOS_CHASSIS_ALLOW_LATERAL=1` |
| `vyaw` | °/s | counter-clockwise positive, `≤ chassis_max_angular_deg_s` (180, tested; may only be lowered) |
| `duration_s` | s | 0.05 to `chassis_max_duration_s` (default 12, the longest move tested on the robot; `config.yaml` can raise it to at most 3525); a move so small that its calibrated command time is below 0.02 s is refused |

Movement is off by default: `HELIOS_CHASSIS_MOTION_ENABLED=1` (or `chassis_motion_enabled: true`) enables it; an empty variable falls back to `config.yaml`, and any other value than `1` (also `true`) keeps it off. With the bot's quick-test script the variables are passed through `sudo`:

```bash
curl -fsSL https://motus.phanthy.com/run-pr-image.sh | sudo HELIOS_CHASSIS_MOTION_ENABLED=1 HELIOS_CHASSIS_ALLOW_LATERAL=1 bash -s -- <image>
```

The `move` reply carries `action_id`, `applied_duration_s` (the calibrated command time) and `expected_duration_s` (the worker budget plus 10 s; Core uses it as the dynamic completion wait). The static `x-completion.timeout` is `chassis_max_duration_s` + 75 s (87 s by default): the worker overhead (40 s), 15 s by which the applied duration may exceed the requested one, and the stop grace. Core caps every wait at 3600 s, which gives the 3525 s.

## Execution

Each move runs `base_drive_worker.py` under the SDK's CPython 3.12 (`/opt/sdk-python`, VMR runtime `/opt/vmr-sdk`, both from the image as for `loco_state` and `loco_relative_move`). The worker uses `relative_move_worker.serve`, shared with `loco_relative_move`:

- connect, subscribe to the chassis exception state, odometry and localization; wait up to 3 s for healthy localization before using odometry;
- the wake rules: the motor wake/brake codes (2/1, 2/2, 2/7, 116/1) and the notices present at the last level-0 sample are tolerated for 2 s after the first command, up to 4 s until the base moves; the card hands the resting notices of one move to the next, so a move sent right after a stop is not refused;
- `set_third_speed_ctrl` retried every 0.5 s for up to 8 s;
- zero speed and release on every exit; if the SDK rejects them, a still base (≤ 5 mm / 0.5° for 1 s) confirms the stop;
- the result on a dedicated pipe, stdout left to the container log with `[base_drive pid=…]` lines; the worker exits right after writing it.

The card (`HeliosChassisMove`, a subclass of `HeliosRelativeMove`) owns the worker lifecycle: asynchronous `stop_move` confirmed by the worker (its reply carries an `expected_duration_s` of 45 s, so a stop does not get the longest move's static timeout), an unconfirmed-stop latch cleared only by a confirmed `stop_move` recovery, completions posted after the reply that carries the `action_id`. `base_drive` and `loco_relative_move` are linked in `main.py`: while one has a worker running or stopping, or could not confirm its last stop, the other refuses `move`. An unconfirmed stop is cleared by `stop_move` of the card that reported it.

## Open loop with calibration

`move` targets speed × `duration_s` (`target`; for a combined move, the end of the arc). It streams one constant twist at 50 Hz for a time fixed before the move and then zeroes. Feedback never ends or steers the move. This is the approach of the Q1 `loco` card, which measures the error per direction and changes the publish time; Q1 does so at one speed per direction (0.20 m/s, 45°/s). Helios accepts any speed, and accelerates slowly enough (1 m/s takes about 3 s) that the right time depends on speed and distance, so the calibration has two layers.

**Base model.** From standstill the base ramps at `accel` to `scale` × the commanded speed `u`, follows the zero command `lag_s` late and brakes at `decel`. For a travel `S` the command time from the first motion is

- `sqrt(2S / (accel · (1 + accel/decel))) − lag_s` if the base never reaches `u`,
- `S/u + u/(2·accel) − u/(2·decel) − lag_s` otherwise.

| Direction | `scale` | `accel` | `decel` | `lag_s` |
|---|---|---|---|---|
| `forward`, `backward`, `left`, `right` | 1.0 | 0.29 m/s² | 0.44 m/s² | 0.10 |
| `turn_left`, `turn_right` | 1.09 | 56°/s² | 110°/s² | 0.165 |

The straight values are fitted, together with the start detection below, to 41 robot moves of 2026-12-21 and 2026-12-22 (`release.261222.7f2f2f6`, `77b88b2`, `3362ad1`, `831cecd`): 0.2 to 3 m/s commanded, 1 to 7 m long, up to 1.5 m/s reached. 39 of them end within 4.5 % of the model and no `error` entry is needed. The previous 1.35 m/s² and 0.42 s came from moves of about 1 m only, which never got faster than 0.6 m/s; with them, moves of 3 to 6 m ended 10 to 19 % too far.

**Stopping distance.** After the zero command the base rolled 0.4 m from 0.6 m/s, 1.1 m from 1 m/s, 1.4 m from 1.1 m/s and 2.3 m (3 s) from 1.5 m/s. This also applies to `stop_move`.

**Long moves.** Driven on the robot so far: 12 s for a turn (90°/s, 1080°), 5 s and 7.1 m for a straight move. A straight move of 12 s (18 m at 1.5 m/s) has not been driven, and nothing longer than 12 s has. What ends a longer move early: `stop_move` and the interrupt hooks, a chassis exception of level 1 or higher, and the worker budget (the move plus 40 s). What does not: the pose is never used to stop it, the chassis's own obstacle slow-down (`122/2`, level 0) only slows the base, and there is no charging interlock. The heading is not corrected either: over 3 m it changed by up to 5° and the base drifted up to 20 cm sideways, and both grow with the distance. So raise `chassis_max_duration_s` only for a clear path that is supervised for the whole move, after driving a move of that length once; for a distance use `loco_relative_move` or navigation.

The turning values were refitted to 25 turns of 2026-12-22 (`release.261222.3362ad1`). Their reference is wheel odometry × 1.081: over four 90° turns the three gyros in the chassis agree within 1.5° per turn and the wheels read 0.922 to 0.927 of them (0.921 to 0.939 over all 14 turns with a gyro recording), while localization drifted by up to 3° per turn and jumped by 3.7° at rest. Left and right need the same values; the separate ones of the previous revision had followed the scatter.

End points of the robot moves, recomputed for the command times of this calibration (straight: localization; turns of 2026-12-22: wheel odometry × 1.081):

| Move | Runs | End point |
|---|---|---|
| 0.2 m/s × 5 s forward, backward | 5 | 101–103 cm |
| 0.5 m/s × 2 s forward, backward | 2 | 100 cm |
| 1 m/s × 1 s forward, backward, right | 19 | 96–103 cm, one 109 cm, mean 100 cm |
| 1 m/s × 1 s left | 7 | 90–104 cm, mean 99 cm |
| 1 m/s × 3 s forward, 4 s backward | 2 | 2.98 m, 3.97 m |
| 1.5 m/s × 2 s, 2 m/s × 1.5 s both ways, 3 m/s × 1 s forward | 5 | 2.96–3.07 m |
| 1.5 m/s × 4 s backward | 1 | 5.87 m |
| 30°/s × 3 s both ways, 6 s left | 3 | 90, 90, 180° |
| 90°/s × 1 s both ways | 12 | 86–94°, mean 90° |
| 90°/s × 4 s left | 2 | 361, 361° |
| 180°/s × 1 s left, right | 5 | 174–179°, 182° |
| 180°/s × 2 s both ways | 3 | 361–364° |

These runs are also the ones the calibration was fitted to, so new runs will scatter a little more. The same 90 or 180°/s command ends 2 to 3° apart (standard deviation), and most of the turn is then ramp and coast: a start dated 0.1 s wrong costs 3° at 30°/s, 13° at 90°/s and 25° at 180°/s. Open loop cannot remove that: turn at 30°/s, where six repeats stayed within 1.1°, or use `loco_relative_move` where the angle matters. Two further left moves braked at once after the zero command, rolled back 8 cm and ended at 59 and 74 cm; they are left out of the fit. Two backward moves of 2026-12-22 braked the same way and ended at 65 and 75 cm while the chassis reported `122/2` (see Still open). Not covered: sideways other than 1 m/s × 1 s (taken from forward and backward).

The base has not been driven faster than 1.5 m/s, which it reached as commanded; its physical limit is not below that and not known. A short move at a higher commanded speed does not get there either: 3 m/s × 1 s peaks at about 1 m/s. The limit is therefore 1.5 m/s and `chassis_max_linear_m_s` can only lower it: beyond that the command time would be extrapolated from the same ramp, and the stopping distance has not been measured. Raising it takes new measurements and a change of `MAX_LINEAR_M_S`.

**Measured error.** `error: [[speed, error], ...]` per direction holds what was measured on the floor at a commanded speed: measured minus requested travel, in m or degrees, positive when the base went too far. It is taken off the travel before the time is computed: interpolated between speeds, proportional to the speed below the first point, constant above the last, and never more than half the travel. If a repeat still shows an error, add it to the entry.

**Where to set it.** `chassis_calibration` in `config.yaml`, or `HELIOS_BASE_DRIVE_CALIBRATION` with the same mapping as JSON, which wins; both override single values. An invalid variable does not stop the driver: this card then refuses `move` and reports it in `info` as `calibration_error`. An invalid `config.yaml` still fails startup. For example, 8 cm too far at 1 m/s forward and 4° short at 90°/s left:

```bash
HELIOS_BASE_DRIVE_CALIBRATION='{"forward":{"error":[[1.0,0.08]]},"turn_left":{"error":[[90,-4]]}}'
```

**Combined moves.** The axis with more tolerance units to cover (3 cm, 1.5°) selects the direction, and its command time applies to the whole twist. The other axis is not compensated.

**When the clock starts.** The base wakes its motors and steers its wheels first (up to 2.7 s on the robot) and discards the command meanwhile. The clock starts when the base starts to follow the command. That moment is read back from the ramp: once the base has moved 30 cm or 30° (less for short or slow moves), every odometry step so far (1 cm, about 1.7°) is dated back to standstill with the calibrated ramp, and the median is the start. Steps followed by a pause of 0.4 s, or going backwards, are the wheels steering and are dropped. Earlier versions used a fixed 1.5° threshold, then a speed threshold; the traces show that the latter dated the start 0 to 0.4 s late, differently each time, which caused most of the scatter between runs. Dating from the first 10 cm, where the wheels still steer, made moves of a base that was still awake 7 cm shorter than those after a rest. Wheel odometry is used here (40 Hz, quiet at rest), localization if there is none. If no motion is seen within 5 s the clock starts anyway (`grace`); without any feedback it starts at once (`no_feedback`).

**Accuracy.** An open-loop move cannot correct a base that behaves differently from run to run. Predicting each recorded move from all the others misses by up to 3 cm and 4° (left moves up to 9 cm, 180°/s more). 10 % less acceleration (battery, floor, load) shortens 1 m/s × 1 s by about 14 cm and 90°/s × 1 s by about 12°. Slower moves are much less sensitive: 0.2 m/s × 5 s changes by 1 cm. Use `loco_relative_move` when the endpoint matters.

### Calibration procedure

Someone must watch the base, with room to overshoot. For each direction and speed that will be used:

1. Run `move` three times, for example 1 m/s × 1 s, 0.5 m/s × 2 s or 90°/s × 1 s, and wait until the base is still.
2. Measure the travel with a tape (or the turn with a protractor) from the same mark on the body. `error` in the result is the same quantity measured by localization.
3. If the three runs agree, enter the mean error at that speed; if they scatter, the scatter is the limit of the open loop.
4. If long moves are off in proportion to their duration, set `scale` to the steady speed over the commanded speed instead.
5. Repeat once with the new values.

## Result

Terminal ACP results and `info.last_move` include:

- `stop_reason`: `time_elapsed`, `cancelled`, `chassis_exception …`, `timeout`, `speed_command_failed`, `speed control not acquired`, `stop_unconfirmed`;
- `requested_duration_s`, `applied_duration_s` (from the first motion), `published_duration_s` (including the wake-up), `start_delay_s`, `start_reason` (`moving`, `grace`, `no_feedback`), `calibration` (the direction used);
- `target`, `moved` and `error` (`forward_m`, `left_m`, `yaw_deg` in the starting body frame) with `pose_source`: localization when healthy, otherwise wheel odometry, which reads turns in place 7 to 11 % short;
- the container log has `trace <source> time:progress …` lines per pose source and move (20 Hz at most, first and last 8 s; seconds since the first command, metres or degrees along the move), written after the base has been released, and `trace exceptions time:level:codes …` with every change of the chassis exceptions; a long trace continues on further lines with the same start, because the log cuts a record at about 4 KB;
- `settled` (still within 3 mm / 0.3° for 0.4 s, at most 9 s) and `settle_end` (`still`, `timeout`, `stopped`, `speed_command_failed`, `no_pose`, or null for a move that ended early and did not settle): unless it is `still`, `moved` was taken before the base stood still;
- `expected_peak_speed`, `peak_speed` and `coast` along the move (m, m/s or degrees, degrees/s), `commands_sent`, `max_command_gap_s`, `stop_confirmed`.

A tape measurement remains the acceptance reference for travel; judge angles by localization or an instrument, not by eye.

## Chassis prerequisites

The vendor controller accepts SDK speed only in auto mode. Vendor manual mode (`118/1`) ignores or refuses SDK speed. Without localization the base still moves on odometry, but turns are then measured by wheel odometry. Observed on the robot (2026-11-23/24): idle motors (`2/7` chassis resting) are re-enabled by the chassis when a move starts; after a stop the brake (`2/2`) holds level 1 for several seconds.

## Still open

- The controller's own command timeout is not documented by the vendor. Its obstacle protection does apply during SDK speed control: `122/2` (dynamic obstacle slow-down) at exception level 0 does not end the move, but the base brakes early, rolls back up to 10 cm and ends short; the card reports the shortfall in `error`.
- Charging interlock: the card does not refuse moves while charging.
- The calibration defaults still have to be checked on the robot for every direction.

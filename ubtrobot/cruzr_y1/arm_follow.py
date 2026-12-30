"""Hand guiding of a Y1 arm that stays under position control.

The arm is never let go of. While a hand pushes it, the joint targets move a
little the way it is pushed; when the hand lets go they stay where they are.

What the hand does is read from the joints themselves: the torque observer of
the motion system says what each joint should need to hold the arm
(`predicted_torque`), the joint states say what it does need (`effort`). A push
towards positive angles takes load off the motor, so the push is
-(effort - predicted), less what that is at rest. Measured on the left arm on
2026-12-28 with the arm held: rest noise below 0.01 Nm, pushes 1 to 10 Nm, and
about 0.1 Nm left after letting go. The five joints from shoulder to elbow
followed a hand on the robot on 2026-12-28. The wrist roll and pitch followed on
2026-12-29; the right arm also followed with the same values in all-joint tests
on 2026-12-29. These remain estimated settings, not factory limits.

While the arm is at rest, its rest load is slowly relearned, so a change in
gravity or friction after a move does not use up the push threshold.

This file only does the arithmetic. It talks to nothing, and whoever sends its
targets must stop sending when `fault` is set.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields, replace

# Estimated, to be tuned on the robot. Order: shoulder pitch, roll, yaw, elbow
# roll, yaw, wrist roll, pitch. The wrist joints were tried on 2026-12-29: both
# followed the hand, and with the wrist rolled 0.5 deg a static residual of up
# to 0.4 Nm was seen, so their threshold stays at 0.5.
PUSH_NM = (1.2, 1.2, 0.5, 0.8, 0.4, 0.5, 0.5)
# deg/s for each Nm beyond the threshold, towards positive and negative angles. Tuned after
# an operator tried each joint alone at 6 deg/s on 2026-12-28: raising the arm outwards
# (shoulder roll, negative) took twice the push of lowering it, and the two twisting joints,
# where the hand has little leverage, felt heavy at 6 Nm and sat at top speed 9 tenths of the time.
# The wrist joints also felt heavy at gain 2 on 2026-12-29.
GAIN_UP = (2.5, 2.5, 4.0, 3.0, 4.0, 8.0, 8.0)
GAIN_DOWN = (2.5, 3.5, 4.0, 3.0, 4.0, 8.0, 8.0)
# deg/s. In simulation the twisting joints swing by 1 to 4 deg in a firm grip at gain 6, or at 4 with 15 deg/s.
# The wrist joints were tried at 6 deg/s on 2026-12-29.
MAX_SPEED = (10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 8.0)


@dataclass(frozen=True)
class Settings:
    push_nm: tuple = PUSH_NM
    gain_up: tuple = GAIN_UP
    gain_down: tuple = GAIN_DOWN
    max_speed: tuple = MAX_SPEED
    accel: float = 60.0           # deg/s2, speeding up
    decel: float = 150.0          # deg/s2, once the hand lets go
    leash: float = 2.0            # deg a target may lead the measured joint; the factory refuses jumps of 5
    max_lag: float = 3.5          # deg between target and joint before the arm counts as not following
    limit_margin: float = 3.0     # deg kept from the joint limits
    # Measured on the left arm on 2026-12-30 over 119.5 s / 5977 cycles: the operator reached
    # 44.1 Nm on the shoulder roll and 28.6 Nm on the shoulder pitch. Keeping the hold at 50 Nm
    # (measured peak plus 13%) above that peak, and resuming below 20 Nm, holds only a jam or a bad
    # estimate. Once over 50 the target stops; it stays held while force remains in 20..50 and
    # resumes only below 20.
    hold_push_nm: float = 50.0
    resume_push_nm: float = 20.0
    max_gap_s: float = 0.1        # between joint readings
    # The guard bounds how old the factory torque prediction may be. The observed stalls were
    # 0.896 s in the three threshold sessions, 1.02 s when the old 1.0 s guard fired, and 1.394 s
    # in a later completed session; 1.5 s covers the measured 1.394 s stall and is tighter than
    # the earlier 2.0 s. While an answer is up to 1.5 s old, max_moved_since_prediction bounds the
    # joint travel since that prediction (4.5 deg for the first five joints, 3.0 deg for the
    # wrists; the observed movement was 3.84 deg). A prediction older than 1.5 s stops the follow.
    # The movement guard was measured across 119.5 s and 184 s sessions; 3.0 deg caused 99 waiting
    # cycles on the second run, while 4.5 deg leaves a margin.
    max_moved_since_prediction: tuple = (4.5, 4.5, 4.5, 4.5, 4.5, 3.0, 3.0)
    max_prediction_age_s: float = 1.5
    # A firm grip turns the loop into a swing: on the robot the shoulder and elbow shook at 4 Hz
    # while the forearm was being twisted. Each time a push reverses soon after it last did, that
    # joint is made less responsive; it recovers once the pushes stop reversing.
    reversal_nm: float = 0.8
    reversal_s: float = 0.5
    calm_factor: float = 0.5
    calm_least: float = 0.05
    calm_recovery_s: float = 3.0
    rest_samples: int = 25
    rest_spread_nm: float = 0.3   # the arm must be left alone while its rest is taken
    # Seconds to relearn the rest load while the arm is not being moved. A slow
    # residual load after a move (up to 0.4 Nm on the wrist roll) would otherwise
    # sit against the push threshold; 0 turns this off.
    retare_s: float = 10.0
    # A small residual push at a low target speed is a stale rest bias, not a
    # hand. Relearn it while moving so a raised arm cannot keep driving itself.
    retare_push_nm: float = 5.0
    retare_speed_deg_s: float = 5.0
    retare_pose_deg: float = 10.0
    retare_moving_s: float = 2.0


# The fields an operator may tune from follow_settings.json while keeping the
# measured safety stops (max_gap, hold/resume jam, prediction bounds) fixed.
TUNING_FIELDS = (
    'push_nm', 'gain_up', 'gain_down', 'max_speed', 'accel', 'decel', 'leash',
    'max_lag', 'limit_margin', 'reversal_nm', 'reversal_s', 'calm_factor',
    'calm_least', 'calm_recovery_s', 'rest_samples', 'rest_spread_nm',
)


def apply_settings_overrides(base, overrides):
    """Return a Settings with the named tuning fields replaced, rejecting anything else."""
    if not isinstance(overrides, dict):
        raise ValueError('follow_settings_must_be_an_object')
    names = {field.name for field in fields(base)}
    values = {}
    for name, value in overrides.items():
        if name not in TUNING_FIELDS or name not in names:
            raise ValueError('follow_setting_not_tunable:' + str(name))
        default = getattr(base, name)
        if isinstance(default, tuple):
            if not isinstance(value, (list, tuple)) or len(value) != len(default):
                raise ValueError('follow_setting_needs_%d_values:%s' % (len(default), name))
            converted = []
            for item in value:
                if type(item) not in (int, float) or not math.isfinite(item) or item < 0:
                    raise ValueError('follow_setting_must_be_nonnegative_numbers:' + name)
                converted.append(float(item))
            values[name] = tuple(converted)
        elif name == 'rest_samples':
            if type(value) is not int or value < 1:
                raise ValueError('follow_setting_must_be_a_positive_integer:' + name)
            values[name] = value
        elif name in ('calm_factor', 'calm_least'):
            if type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= 1:
                raise ValueError('follow_setting_must_be_between_0_and_1:' + name)
            values[name] = float(value)
        else:
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError('follow_setting_must_be_a_nonnegative_number:' + name)
            values[name] = float(value)
    return replace(base, **values)


class BiasTable:
    """Interpolate measured rest-load offsets by shoulder pitch."""

    def __init__(self, rows):
        parsed = []
        for row in rows:
            pitch = float(row['pitch_deg'])
            values = [float(value) for value in row['bias_nm']]
            if len(values) != 7 or not all(math.isfinite(value) for value in values):
                raise ValueError('invalid_bias_row')
            parsed.append((pitch, values))
        if not parsed:
            raise ValueError('empty_bias_table')
        self.rows = sorted(parsed)

    def at(self, pitch_deg):
        pitch = float(pitch_deg)
        if pitch <= self.rows[0][0]:
            return list(self.rows[0][1])
        if pitch >= self.rows[-1][0]:
            return list(self.rows[-1][1])
        for (p0, b0), (p1, b1) in zip(self.rows, self.rows[1:]):
            if p0 <= pitch <= p1:
                if p1 == p0:
                    return list(b0)
                share = (pitch - p0) / (p1 - p0)
                return [a + (b - a) * share for a, b in zip(b0, b1)]
        return list(self.rows[-1][1])


class ArmFollower:
    """Targets for one arm. `limits` are (low, high) in degrees; `allowed(now, next)` vets each step."""

    def __init__(self, limits, allowed=lambda now, then: True, settings=Settings(), bias_table=None):
        self.limits, self.allowed, self.set = limits, allowed, settings
        self.count = len(limits)
        self.rest, self.bias = [], None
        self.target = None
        self.speed = [0.0] * self.count
        self.push = [0.0] * self.count
        self.calm = [1.0] * self.count
        self.side = [0] * self.count
        self.turned = [-math.inf] * self.count
        self.stamp = self.predicted_at = self.angles_then = None
        self.rest_angles = None
        self.bias_table = bias_table
        self.bias_offset = None
        self.blocked = self.waiting = self.overpushed = False
        self.fault = None
        self.telemetry = {
            'max_push_nm': [0.0] * self.count,
            'max_prediction_age_s': 0.0,
            'max_moved_since_prediction_deg': [0.0] * self.count,
            'overpushed_cycles': 0,
            'waiting_cycles': 0,
        }

    def step(self, stamp, angles, effort, predicted, predicted_stamp):
        """Take one joint reading; return the targets to send, or None while there is nothing to send."""
        if self.fault:
            return None
        s = self.set
        values = (stamp, predicted_stamp, *angles, *effort, *predicted)
        if any(len(v) != self.count for v in (angles, effort, predicted)) or not all(map(math.isfinite, values)):
            return self._stop('invalid_feedback')
        if stamp == self.stamp:
            # The bridge now and then delivers a frame twice. A stream of nothing else
            # does not advance the stamp: the sender must time that by its own clock.
            return list(self.target) if self.target else None
        if self.stamp is not None and not 0 < stamp - self.stamp <= s.max_gap_s:
            return self._stop('joint_feedback_gap')
        age = abs(stamp - predicted_stamp)
        self.telemetry['max_prediction_age_s'] = max(
            self.telemetry['max_prediction_age_s'], age)
        if age > s.max_prediction_age_s:
            return self._stop('torque_prediction_stale')
        dt = 0.0 if self.stamp is None else stamp - self.stamp
        self.stamp = stamp
        load = [p - e for e, p in zip(effort, predicted)]
        if self.bias is None:
            return self._take_rest(load, angles)
        if self.bias_table is not None and self.bias_offset is not None:
            measured = self.bias_table.at(angles[0])
            self.bias = [value + offset for value, offset in zip(measured, self.bias_offset)]
        self.push = [value - rest for value, rest in zip(load, self.bias)]
        for i, value in enumerate(self.push):
            self.telemetry['max_push_nm'][i] = max(
                self.telemetry['max_push_nm'][i], abs(value))
        if any(abs(t - a) > s.max_lag for t, a in zip(self.target, angles)):
            return self._stop('arm_does_not_follow')
        hardest = max(map(abs, self.push))
        self.overpushed = hardest > (s.resume_push_nm if self.overpushed else s.hold_push_nm)
        if self.overpushed:
            self.telemetry['overpushed_cycles'] += 1
        if predicted_stamp != self.predicted_at:
            self.predicted_at, self.angles_then = predicted_stamp, list(angles)
        moved_since = [abs(a - b) for a, b in zip(angles, self.angles_then)]
        for i, value in enumerate(moved_since):
            self.telemetry['max_moved_since_prediction_deg'][i] = max(
                self.telemetry['max_moved_since_prediction_deg'][i], value)
        self.waiting = any(value > limit for value, limit in zip(
            moved_since, s.max_moved_since_prediction))
        if self.waiting:
            self.telemetry['waiting_cycles'] += 1
        if self.waiting or self.overpushed:
            self.speed = [0.0] * self.count
            return list(self.target)
        then = []
        for i, push in enumerate(self.push):
            self.calm[i] = min(1.0, self.calm[i] * math.exp(dt / s.calm_recovery_s))
            side = (push > s.reversal_nm) - (push < -s.reversal_nm)
            if side and side != self.side[i]:
                if self.side[i] and stamp - self.turned[i] < s.reversal_s:
                    self.calm[i] = max(s.calm_least, self.calm[i] * s.calm_factor)
                self.side[i], self.turned[i] = side, stamp
            over = max(0.0, abs(push) - s.push_nm[i])
            wanted = math.copysign(min(s.max_speed[i], over * (s.gain_up if push > 0 else s.gain_down)[i] * self.calm[i]), push) if over else 0.0
            speeding_up = abs(wanted) > abs(self.speed[i]) and wanted * self.speed[i] >= 0
            change = (s.accel if speeding_up else s.decel) * dt
            self.speed[i] += max(-change, min(change, wanted - self.speed[i]))
            aim = self.target[i] + self.speed[i] * dt
            if self.speed[i]:
                aim = max(angles[i] - s.leash, min(angles[i] + s.leash, aim))
                low, high = self.limits[i][0] + s.limit_margin, self.limits[i][1] - s.limit_margin
                # Outside the margin the way back in stays open, the way out does not.
                aim = max(min(low, self.target[i]), min(max(high, self.target[i]), aim))
            then.append(aim)
        self.blocked = then != self.target and not self.allowed(list(self.target), then)
        if self.blocked:
            self.speed = [0.0] * self.count
        else:
            self.target = then
        rest = not any(self.speed)
        moved_from_rest = max((abs(a - b) for a, b in zip(self.target, self.rest_angles)), default=0.0)
        slow_light = (max(map(abs, self.speed)) < s.retare_speed_deg_s
                      and max(map(abs, self.push)) < s.retare_push_nm
                      and moved_from_rest > s.retare_pose_deg)
        if self.bias_table is None and not self.blocked and s.retare_s > 0 and (rest or slow_light):
            # Keep a slow residual from eating the threshold; a push that is
            # moving the arm quickly is not touched.
            share = min(1.0, dt / (s.retare_s if rest else s.retare_moving_s))
            self.bias = [bias + push * share for bias, push in zip(self.bias, self.push)]
        return list(self.target)

    def _take_rest(self, load, angles):
        self.rest.append(load)
        if len(self.rest) < self.set.rest_samples:
            return None
        columns = list(zip(*self.rest))
        if any(max(c) - min(c) > self.set.rest_spread_nm for c in columns):
            return self._stop('arm_not_at_rest')
        self.bias = [sum(c) / len(c) for c in columns]
        if self.bias_table is not None:
            measured = self.bias_table.at(angles[0])
            self.bias_offset = [value - bias for value, bias in zip(measured, self.bias)]
            self.bias = list(measured)
        self.target = list(angles)
        self.rest_angles = list(angles)
        return list(self.target)

    def _stop(self, reason):
        self.fault = reason
        self.speed = [0.0] * self.count
        return None

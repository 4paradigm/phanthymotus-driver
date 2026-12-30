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
from dataclasses import dataclass

# Estimated, to be tuned on the robot. Order: shoulder pitch, roll, yaw, elbow
# roll, yaw, wrist roll, pitch. The wrist joints were tried on 2026-12-29: both
# followed the hand, and with the wrist rolled 0.5 deg a static residual of up
# to 0.4 Nm was seen, so their threshold stays at 0.5.
PUSH_NM = (1.2, 1.2, 0.5, 0.8, 0.4, 0.5, 0.5)
# Joint names in the order used by the follower's per-joint settings, so a
# single-joint follow can name the one it opens.
FOLLOW_JOINTS = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw',
                 'elbow_roll', 'elbow_yaw', 'wrist_roll', 'wrist_pitch')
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
    # A heavy hand is followed at top speed like any other. Pushes of up to 35 Nm were seen from an
    # operator; holding still at 20 until below 3 left the elbow standing for 13 s of a 90 s trial.
    # Only what is hardly a hand any more, a jam or a bad estimate, holds the arm.
    hold_push_nm: float = 50.0
    resume_push_nm: float = 20.0
    max_gap_s: float = 0.1        # between joint readings
    # The observer answers every 0.1 s but now and then stalls for over a second. Its last answer
    # still serves while the arm has hardly moved since.
    # The shoulder pitch needs a little more slack before a late torque
    # prediction holds it: a hard push there can cover 3 deg before the next
    # observer answer and was felt as a stall. The other joints keep 3 deg.
    max_moved_since_prediction: tuple = (5.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0)
    max_prediction_age_s: float = 2.0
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


class ArmFollower:
    """Targets for one arm. `limits` are (low, high) in degrees; `allowed(now, next)` vets each step."""

    def __init__(self, limits, allowed=lambda now, then: True, settings=Settings()):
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
        if not self.blocked and not any(self.speed) and s.retare_s > 0:
            # Keep a slow residual from eating the threshold; a push that is
            # moving the arm is not touched because its speed is not zero.
            share = min(1.0, dt / s.retare_s)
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
        self.target = list(angles)
        return list(self.target)

    def _stop(self, reason):
        self.fault = reason
        self.speed = [0.0] * self.count
        return None

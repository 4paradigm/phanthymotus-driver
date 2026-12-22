"""Wall-clock retiming for Q1 recorded trajectories (derived from G1).

The clock is deliberately independent of either driver's motion API.  Callers
validate a recording and decide when to publish its samples; this module only
tracks how far along that recording's relative timeline playback has reached.

Ownership & known drift vs ``unitree/g1/playback_speed.py``:
- Owned by ``primebot/q1`` in this PR to avoid modifying the untested
  ``unitree/g1`` driver.
- ``REPLAY_BUDGET_S = 300`` here vs G1's ``PLAY_BUDGET = 550``.
- ``ReplayTempo.__init__`` accepts an optional ``initial_position_ns=0``
  parameter (G1 hard-codes ``-50_000_000`` ns).
Future consolidation into ``common/`` can parameterize both differences.
"""
import math
import threading


REPLAY_BUDGET_S = 300  # Includes alignment. Leave margin before the 345 s card deadline.
SPEED_PRESETS = {'0.5x': .5, '0.75x': .75, '1x': 1., '1.05x': 1.05,
                 '1.1x': 1.1, '1.25x': 1.25, '1.5x': 1.5, '2x': 2.}


def validate_speed_scale(value):
    if type(value) not in (int, float) or not ReplayTempo.MIN_SCALE <= value <= ReplayTempo.MAX_SCALE:
        raise ValueError('invalid_speed_scale')
    return value


class ReplayTempo:
    MIN_SCALE = .5
    MAX_SCALE = 2.
    RAMP_RATE = 2.0  # Change in speed multiplier per wall-clock second.

    def __init__(self, now_ns, max_scale, *, min_scale=MIN_SCALE, initial_scale=1.,
                 initial_position_ns=0):
        self.min_scale = min_scale
        self.max_scale = min(self.MAX_SCALE, max_scale)
        # Position and speed changes are sampled together so a concurrent speed
        # update can never make position jump between two ticks or status reads.
        self._lock = threading.Lock()
        self._anchor_ns = now_ns
        self._position_ns = initial_position_ns
        self._scale = self._target_scale = max(self.min_scale, min(initial_scale, self.max_scale))

    def _sample(self, now_ns):
        seconds = (max(now_ns, self._anchor_ns) - self._anchor_ns) / 1e9
        delta = self._target_scale - self._scale
        ramp_seconds = min(seconds, abs(delta) / self.RAMP_RATE)
        rate = math.copysign(self.RAMP_RATE, delta)
        scale = self._scale + rate * ramp_seconds
        advance = (self._scale + scale) * .5 * ramp_seconds + self._target_scale * (seconds - ramp_seconds)
        return self._position_ns + advance * 1e9, scale

    def position(self, now_ns):
        with self._lock:
            return self._sample(now_ns)[0]

    def seconds_until(self, position_ns, now_ns):
        with self._lock:
            position, scale = self._sample(now_ns)
            remaining = (position_ns - position) / 1e9
            if remaining <= 0:
                return 0.
            delta = self._target_scale - scale
            ramp_time = abs(delta) / self.RAMP_RATE
            ramp_distance = ramp_time * (scale + self._target_scale) * .5
            if remaining > ramp_distance:
                return ramp_time + (remaining - ramp_distance) / self._target_scale
            rate = math.copysign(self.RAMP_RATE, delta)
            final_scale = math.sqrt(scale**2 + 2 * rate * remaining)
            return 2 * remaining / (scale + final_scale)

    def set_speed(self, requested, clock):
        with self._lock:
            now_ns = clock()
            self._position_ns, self._scale = self._sample(now_ns)
            self._anchor_ns = now_ns
            self._target_scale = max(self.min_scale, min(requested, self.max_scale))
            return self._status(self._scale)

    def status(self, now_ns):
        with self._lock:
            return self._status(self._sample(now_ns)[1])

    def _status(self, current):
        return {'speed_scale': self._target_scale, 'current_speed_scale': current,
                'min_speed_scale': self.min_scale, 'max_speed_scale': self.max_scale}

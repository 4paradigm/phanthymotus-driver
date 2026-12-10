"""Continuous time scaling for a validated, active G1 trajectory."""

import math
import threading


# One teaching run has this long to finish before Core's ACP barrier gives up;
# `G1TeachingAdapter.completion_timeout` is this value. Moving to the recording's
# start point and handing authority back sit outside the retimed part, so only
# PLAY_BUDGET is available to the trajectory itself — which is what bounds how
# far a replay may be slowed down. Keep the two derived from each other: a
# smaller timeout with a stale budget would let a slow replay be cut off while
# the arms are still moving, reported as a completion timeout.
COMPLETION_TIMEOUT = 750
PHASE_RESERVE = 200
PLAY_BUDGET = COMPLETION_TIMEOUT - PHASE_RESERVE

SPEED_PRESETS = {'0.5x': .5, '0.75x': .75, '1x': 1., '1.05x': 1.05,
                 '1.1x': 1.1, '1.25x': 1.25, '1.5x': 1.5, '2x': 2.}


def validate_speed_scale(value):
    if type(value) not in (int, float) or not ReplayTempo.MIN_SCALE <= value <= ReplayTempo.MAX_SCALE:
        raise ValueError('invalid_speed_scale')
    return value


def recording_speed_bounds(recording, joint_velocity):
    """Certify a continuous recording for retiming without changing its path."""
    frames = recording['frames']
    if len(frames) < 2 or any(frame['kind'] != 'target' for frame in frames):
        return None
    peak = 0.
    for previous, current in zip(frames, frames[1:]):
        elapsed = (current['t_ns'] - previous['t_ns']) / 1e9
        # read_recording enforces strictly increasing stamps; this helper is
        # also callable directly, and retiming a frame pair with no interval
        # between them is not something to divide by.
        if elapsed <= 0:
            return None
        delta = max(abs(b - a) for a, b in zip(previous['target_q'], current['target_q']))
        peak = max(peak, delta / elapsed)
        if peak > joint_velocity:
            return None
    # Slow playback only as far as the retimed part still fits the budget.
    duration = recording['duration_ns'] / 1e9
    minimum = min(1., max(ReplayTempo.MIN_SCALE, duration / PLAY_BUDGET))
    maximum = joint_velocity / peak if peak else ReplayTempo.MAX_SCALE
    return minimum, maximum


class ReplayTempo:
    MIN_SCALE = .5
    MAX_SCALE = 2.
    RAMP_RATE = 2.0  # Change in speed multiplier per wall-clock second.

    def __init__(self, now_ns, max_scale, *, min_scale=MIN_SCALE, initial_scale=1.):
        self.min_scale = min_scale
        self.max_scale = min(self.MAX_SCALE, max_scale)
        self._lock = threading.Lock()
        self._anchor_ns = now_ns
        self._position_ns = -50_000_000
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


class PlaybackSpeedCard:
    PREFIX = 'motion_speed_control'

    def __init__(self, control):
        self.trajectory = control.trajectory

    def get_tool(self):
        return {'name': self.PREFIX, 'title': 'Motion Speed Control', 'type': 'actuator', 'multiInstance': False,
                'description': '实时调整 G1 正在进行的双臂动作速度，在限速范围内支持 0.5 到 2 倍速。',
                'inputSchema': {'type': 'object', 'required': ['action'],
                    # This card changes the owning replay's clock. It does not
                    # acquire arm control; TrajectoryControl checks the active run.
                    'x-resource': 'g1_replay_tempo',
                    'properties': {'action': {'type': 'string', 'enum': ['preset', 'set_speed', 'info']},
                                   'preset': {'type': 'string', 'enum': list(SPEED_PRESETS), 'default': '1x'},
                                   'speed_scale': {'type': 'number', 'minimum': ReplayTempo.MIN_SCALE,
                                                   'maximum': ReplayTempo.MAX_SCALE}},
                    'x-action-params': {'preset': {'params': ['preset'], 'required': ['preset']},
                                        'set_speed': {'params': ['speed_scale'], 'required': ['speed_scale']},
                                        'info': {'params': []}}}}

    def start(self):
        return {'state': 'ready'}

    def stop(self):
        return {'state': 'idle'}

    def dispatch(self, action, args):
        if action == 'start':
            return self.start()
        if action == 'stop':
            return self.stop()
        if action == 'info':
            return {'state': 'ready', **self.trajectory.speed_status()}
        if action in ('preset', 'set_speed'):
            try:
                if action == 'preset':
                    preset = args.get('preset')
                    if not isinstance(preset, str) or preset not in SPEED_PRESETS:
                        raise ValueError('invalid_speed_preset')
                    return self.trajectory.set_speed(SPEED_PRESETS[preset])
                return self.trajectory.set_speed(args.get('speed_scale'))
            except ValueError as exc:
                return {'state': 'error', 'code': str(exc), 'error': str(exc)}
        return {'error': f'unknown action: {action}'}

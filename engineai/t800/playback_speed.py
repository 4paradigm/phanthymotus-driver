"""Clock and actuator for the active T800 upper-body replay (no ROS)."""

import math
import threading

COMPLETION_TIMEOUT = 3600
PHASE_RESERVE = 200  # Mode switch, reset, fixed entry blend and release.
PLAY_BUDGET = COMPLETION_TIMEOUT - PHASE_RESERVE

SPEED_PRESETS = {
    "0.5x": 0.5, "0.75x": 0.75, "1x": 1.0, "1.05x": 1.05,
    "1.1x": 1.1, "1.25x": 1.25, "1.5x": 1.5, "2x": 2.0,
}


def validate_speed_scale(value):
    if type(value) not in (int, float) or not ReplayTempo.MIN_SCALE <= value <= ReplayTempo.MAX_SCALE:
        raise ValueError("invalid_speed_scale")
    return float(value)


class ReplayTempo:
    MIN_SCALE = 0.5
    MAX_SCALE = 2.0
    RAMP_RATE = 2.0

    def __init__(self, now_ns, max_scale=MAX_SCALE, *, min_scale=MIN_SCALE, initial_scale=1.0):
        self.min_scale = max(self.MIN_SCALE, min_scale)
        self.max_scale = min(self.MAX_SCALE, max_scale)
        self._lock = threading.Lock()
        self._anchor_ns = now_ns
        self._position_ns = 0
        self._requested = validate_speed_scale(initial_scale)
        self._scale = self._target = max(self.min_scale, min(initial_scale, self.max_scale))

    def _sample(self, now_ns):
        seconds = max(0, now_ns - self._anchor_ns) / 1e9
        delta = self._target - self._scale
        ramp = min(seconds, abs(delta) / self.RAMP_RATE)
        scale = self._scale + math.copysign(self.RAMP_RATE, delta) * ramp
        # Integrate the ramp and any time spent at the target since this anchor.
        advance = (self._scale + scale) * 0.5 * ramp + self._target * (seconds - ramp)
        return self._position_ns + advance * 1e9, scale

    def sample(self, now_ns):
        with self._lock:
            return self._sample(now_ns)

    def position(self, now_ns):
        return self.sample(now_ns)[0]

    def set_speed(self, requested, clock):
        requested = validate_speed_scale(requested)
        with self._lock:
            now_ns = clock()
            self._position_ns, self._scale = self._sample(now_ns)
            self._anchor_ns = now_ns
            self._requested = requested
            self._target = max(self.min_scale, min(requested, self.max_scale))
            return self._status(self._scale)

    def status(self, now_ns):
        with self._lock:
            return self._status(self._sample(now_ns)[1])

    def _status(self, current):
        return {
            "requested_speed_scale": self._requested,
            "speed_scale": self._target,
            "current_speed_scale": current,
            "min_speed_scale": self.min_scale,
            "max_speed_scale": self.max_scale,
            "clamped": self._requested != self._target,
        }


def speed_error(code):
    return {"state": "error", "code": code, "error": code}


class PlaybackSpeedCard:
    PREFIX = "motion_speed_control"

    def __init__(self, recorder):
        self._recorder = recorder

    def get_tool(self):
        return {
            "name": self.PREFIX,
            "title": "Motion Speed Control",
            "type": "actuator",
            "multiInstance": False,
            "description": "在 T800 motion_recorder 上肢回放主体阶段平滑调速，实际倍率受轨迹限速约束。",
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "x-resource": "t800_replay_tempo",
                "properties": {
                    "action": {"type": "string", "enum": ["preset", "set_speed", "info"]},
                    "preset": {"type": "string", "enum": list(SPEED_PRESETS)},
                    "speed_scale": {"type": "number", "minimum": ReplayTempo.MIN_SCALE,
                                    "maximum": ReplayTempo.MAX_SCALE},
                },
                "x-action-params": {
                    "preset": {"params": ["preset"], "required": ["preset"]},
                    "set_speed": {"params": ["speed_scale"], "required": ["speed_scale"]},
                    "info": {"params": []},
                },
            },
        }

    def start(self):
        return {"state": "ready"}

    def stop(self):
        return {"state": "idle"}

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "info":
            return {"state": "ready", **self._recorder.playback_speed_status()}
        if action == "preset":
            preset = args.get("preset")
            if not isinstance(preset, str) or preset not in SPEED_PRESETS:
                return speed_error("invalid_speed_preset")
            return self._recorder.set_playback_speed(SPEED_PRESETS[preset])
        if action == "set_speed":
            return self._recorder.set_playback_speed(args.get("speed_scale"))
        return speed_error("unknown_action")

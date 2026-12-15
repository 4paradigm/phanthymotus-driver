"""Optional speed controls for the active A3 arm replay, independent of arm ownership."""

from .teleop_replay import MAX_SPEED_SCALE, MIN_SPEED_SCALE


SPEED_PRESETS = {"0.5x": .5, "0.75x": .75, "1x": 1., "1.05x": 1.05,
                 "1.1x": 1.1, "1.25x": 1.25, "1.5x": 1.5, "2x": 2.}


class PlaybackSpeedCard:
    PREFIX = "motion_speed_control"

    def __init__(self, control):
        self.control = control

    def get_tool(self):
        return {
            "name": self.PREFIX, "type": "actuator", "title": "Motion Speed Control", "multiInstance": False,
            "description": "调整 A3 正在回放的双臂轨迹，范围 0.5～2 倍。不会启动回放或改变手柄跟踪速度。",
            "inputSchema": {
                "type": "object", "required": ["action"],
                # The ongoing teaching/Control action already holds the arms.
                "x-resource": "a3_replay_tempo",
                "properties": {
                    "action": {"type": "string", "enum": ["preset", "set_speed", "info"]},
                    "preset": {"type": "string", "enum": list(SPEED_PRESETS), "default": "1x"},
                    "speed_scale": {"type": "number", "title": "回放倍速",
                                    "minimum": MIN_SPEED_SCALE, "maximum": MAX_SPEED_SCALE},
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
            return {"state": "ready", **self.control.dispatch("speed_info", {})}
        if action == "preset":
            name = args.get("preset")
            if not isinstance(name, str) or name not in SPEED_PRESETS:
                return {"state": "error", "error": "invalid_speed_preset"}
            speed = SPEED_PRESETS[name]
        elif action == "set_speed":
            speed = args.get("speed_scale")
        else:
            return {"state": "error", "error": "unknown_speed_action"}
        return self.control.dispatch("set_speed", {"speed_scale": speed})

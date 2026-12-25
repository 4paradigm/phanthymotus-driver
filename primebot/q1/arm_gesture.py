"""Play a named Q1 local replay clip at a fixed requested rate."""
from common.vendor_runtime import action_schema, tool
from preset_postures import BODY
from replay_controller import REPLAY_TIMEOUT_S
from upper_replay import MAX_SCALE, MIN_SCALE, valid_clip_name, validate_speed_scale


LABELS = {"welcome": "Welcome", "raise": "Raise", "salute": "Salute", "wave1": "Wave"}


class ArmGestureCard:
    PREFIX = "arm_gesture"

    def __init__(self, recording, link):
        self.link = link
        self.recording = recording

    def get_tool(self):
        controls = ["speed_scale", "cycles", "confirm"]
        actions = {
            "play": (["clip_name", *controls], "Select a saved Action Recording clip."),
            "play_file": (["file_name", *controls], "Enter the local clip name or JSON filename directly."),
            "list_replays": ([], "List saved clips and their uniform speed limits."),
            "cancel": ([], "Stop this gesture without changing motion mode."),
            "info": ([], "Read shared replay state and gesture ownership."),
            "status": ([], "Check playback progress and tracking diagnostics."),
            "start": ([], "Enable this card."),
            "stop": ([], "Stop this card's gesture."),
        }
        # DriverBundle asks for this schema on every dispatch, including stops.
        # Use the immutable snapshot from the child. Never perform a blocking RPC here.
        names = self.link.replay_names
        choice = {"type": "string", "title": "Gesture", "minLength": 1, "maxLength": 32,
                  "description": "Save a named clip on Action Recording to add it here."}
        if names:
            choice["enum"] = list(names)
            choice["oneOf"] = [
                {"const": name, "title": f"{LABELS[name]} ({name}.json)" if name in LABELS else name + ".json"}
                for name in names
            ]
        schema = action_schema(actions, {
            "clip_name": choice,
            "file_name": {"type": "string", "title": "Replay file", "minLength": 1, "maxLength": 37,
                          "description": "Enter a clip name, e.g. welcome or welcome.json. No paths."},
            "speed_scale": {"type": "number", "title": "Playback speed", "default": 1.0,
                            "minimum": MIN_SCALE, "maximum": MAX_SCALE,
                            "description": "Fixed at launch. Joint limits may lower the whole clip rate."},
            "cycles": {"type": "integer", "title": "Repetitions", "default": 1, "minimum": 1, "maximum": 5},
            "confirm": {"type": "boolean", "title": "Confirm motion", "enum": [False, True]},
        })
        launches = ["play", "play_file"]
        for action in launches:
            schema["x-action-params"][action]["required"] = [actions[action][0][0], "confirm"]
        schema.update({
            "x-resource": BODY, "x-is-dangerous": True,
            "x-completion": {"actions": launches, "timeout": REPLAY_TIMEOUT_S + 15},
            "x-hooks": {"on_interrupt_motion": {"action": "cancel"}, "on_interrupt_all": {"action": "cancel"}},
            "x-stop": {"failed_states": ["unknown", "rejected"], "pending_flags": {"body_control_reserved": True}},
            "allOf": [
                {"if": {"properties": {"action": {"enum": launches}}},
                 "then": {"required": ["confirm"], "properties": {"confirm": {"const": True}}}},
                {"if": {"properties": {"action": {"const": "play"}}}, "then": {"required": ["clip_name"]}},
                {"if": {"properties": {"action": {"const": "play_file"}}}, "then": {"required": ["file_name"]}},
            ],
        })
        return {**tool(self.PREFIX, "actuator",
                       "Play local Action Recording clips at a fixed speed in BIPED_CUSTOM_UPPER.", schema),
                "title": "Arm Gesture"}

    def start(self):
        return {"state": "ready"}

    def stop(self):
        return self.recording.stop_gesture()

    # DriverBundle broadcasts response_sent to every card. Action Recording
    # is the single owner of the completion watcher for both launch paths.
    @staticmethod
    def _reject(error):
        return {"state": "rejected", "accepted": False, "error": error, "execution_confirmed": False}

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action in ("cancel", "stop"):
            return self.stop()
        if action in ("info", "status", self.PREFIX):
            return self.recording.gesture_status()
        if action == "list_replays":
            return self.recording.dispatch("list_replays", {})
        if action not in ("play", "play_file"):
            return self._reject("unknown_action")
        if not isinstance(args, dict) or args.get("confirm") is not True:
            return self._reject("confirmed_recording_required")
        clip = args.get("clip_name" if action == "play" else "file_name")
        if isinstance(clip, str):
            clip = clip.removesuffix(".json")
        if not valid_clip_name(clip):
            return self._reject("invalid_clip_name")
        try:
            rate = validate_speed_scale(args.get("speed_scale", 1.))
        except ValueError as exc:
            return self._reject(str(exc))
        cycles = args.get("cycles", 1)
        if type(cycles) is not int or not 1 <= cycles <= 5:
            return self._reject("invalid_cycles")
        return self.recording.play_gesture(clip, rate, cycles, args["confirm"])

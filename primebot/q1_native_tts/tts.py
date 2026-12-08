"""G1-compatible entry points for the Q1 manufacturer's native speech service."""
from __future__ import annotations

from tts_transport import TtsTransport


class NativeTtsCard:
    PREFIX = "tts"

    def __init__(self, robot_domain: int, transport=None, *, enable_notifications: bool = True):
        if type(enable_notifications) is not bool:
            raise ValueError("enable_notifications must be a boolean")
        self.transport = transport if transport is not None else TtsTransport(robot_domain)
        self.enable_notifications = enable_notifications

    def get_tool(self):
        definition = {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": "Q1 native text-to-speech and speaker volume. A successful speak "
                           "means the vendor accepted the request, not that playback finished.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["speak", "get_volume", "set_volume"]},
                    "text": {"type": "string", "description": "Non-empty text to speak"},
                    "voice": {"type": "integer", "enum": [0], "default": 0,
                              "description": "0 uses the Q1 native voice; other IDs are unsupported"},
                    "volume": {"type": "integer", "minimum": 0, "maximum": 100,
                               "description": "Speaker volume 0-100"},
                },
                "required": ["action"],
                "x-resource": "mouth",
                "x-action-params": {
                    "speak": {"params": ["text", "voice"], "description": "Speak using the Q1 native service"},
                    "get_volume": {"params": [], "description": "Read speaker volume"},
                    "set_volume": {"params": ["volume"], "description": "Set speaker volume (0-100)"},
                },
                "x-hooks": {"on_notify": {"action": "speak"}},
            },
        }
        if not self.enable_notifications:
            definition["inputSchema"].pop("x-hooks", None)
        return definition

    def start(self):
        # Loading a card must not play audio, set volume or create a ROS participant.
        self.transport.resume()

    def stop(self):
        self.transport.close()

    def dispatch(self, action, args):
        if action == "start":
            self.start()
            return {"state": "ready"}
        if action == "stop":
            self.stop()
            return {"state": "idle", "playback_cancelled": False,
                    "message": "Client stopped; already accepted vendor speech may still play"}
        if action == "info":
            return {"state": "idle" if self.transport.closed else "ready",
                    "completion_level": "vendor_acceptance", "playback_completion_supported": False}
        if action == "speak":
            text = args.get("text", "")
            if not isinstance(text, str) or not text.strip():
                raise ValueError("text must be a non-empty string")
            voice = args.get("voice", 0)
            if type(voice) is str and voice == "0":
                voice = 0  # Canvas enum controls may serialize their value as a string.
            if type(voice) is not int or voice != 0:
                raise ValueError("Q1 supports only voice=0 (native voice)")
            return self.transport.call(action, {"text": text, "voice": voice})
        if action == "get_volume":
            return self.transport.call(action, {})
        if action == "set_volume":
            volume = args.get("volume")
            if type(volume) is not int or not 0 <= volume <= 100:
                raise ValueError("volume must be an integer between 0 and 100")
            return self.transport.call(action, {"volume": volume})
        return None

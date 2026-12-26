"""Q1 built-in screen expressions; replies confirm admission only."""
import os
import threading

EMOTIONS = {
    "calm": 3001, "cool": 3002, "happy": 3003, "curious": 3004, "confused": 3005,
    "playful": 3006, "admire": 3007, "cute": 3008, "sleepy": 3009, "blink": 3010,
    "close_eyes": 3011, "look_around": 3012, "curious_alt": 3013, "depressed": 3014,
    "shy": 3015, "angry": 3016, "speechless": 3017, "sad": 3018, "shocked": 3019,
    "open_eyes": 3020, "disconnected": 3021, "blank": 3022, "mute": 3023,
    "thinking": 3025, "listening": 3026, "speaking": 3027, "low_battery": 3028,
    "critical_battery": 3029, "charging": 3030, "scanning": 3035,
    "camera_recording": 3036, "qq_music": 3045, "ximalaya": 3046,
}
SERVICE = os.environ.get("Q1_EXPRESSION_SERVICE", "/aimdk_5Fmsgs/srv/PlayEmotion")
CALL_TIMEOUT = 6.0
REPLY_TIMEOUT = 15.0
WARMING = "表情服务仍在后台连接，请稍等几秒再试"

def playback_spec(action, args):
    if action not in ("play", "reset"):
        raise ValueError("未知表情动作")
    emotion = "calm" if action == "reset" else args.get("emotion")
    if not isinstance(emotion, str) or emotion not in EMOTIONS:
        raise ValueError("请选择有效的内置表情")
    return {"type": "emotion", "emotion_ids": [EMOTIONS[emotion]], "file_paths": [],
            "priority": 0, "loop_count": 1, "emotion": emotion}

def interpret_response(code, status, message, spec):
    accepted = code == 0 and status == 1
    return {"state": "accepted" if accepted else "rejected", "accepted": accepted,
            "playback_completed": None, "request_sent": True,
            "emotion": spec["emotion"], "emotion_id": spec["emotion_ids"][0],
            "response_code": code, "response_status": status,
            "message": message or ("服务已接受播放请求；未确认屏幕播放完成" if accepted else "表情请求被拒绝")}

class ExpressionCard:
    """Expose the built-in catalog on the bundle's single screen transport."""

    PREFIX = "expression"

    def __init__(self, screen):
        self.screen = screen
        self.closed = threading.Event()

    def get_tool(self):
        from common.vendor_runtime import action_schema, tool
        # No x-completion: PlayEmotion exposes no animation-finished event, so
        # the call stays synchronous and reports request admission only.
        return tool(self.PREFIX, "actuator",
                    "Q1 内置屏幕表情。播放一次或恢复平静，不驱动身体，不自动播放。",
                    action_schema({"info": ([], "查询表情服务及支持列表，不改变屏幕"),
                                   "play": (["emotion"], "播放所选内置表情一次"),
                                   "reset": ([], "播放平静表情一次，不是硬件复位")},
                                  {"emotion": {"type": "string", "enum": list(EMOTIONS),
                                               "description": "内置表情名称；状态类表情仅改变显示，不启动对应功能"}}))

    def start(self):
        self.screen.start()

    def stop(self):
        # Bundle shutdown also runs when only expression is loaded. Canvas
        # stop goes through dispatch() and leaves the shared worker running.
        self.closed.set()
        self.screen.stop()

    def dispatch(self, action, args):
        if action in ("start", "stop"):
            return {"state": "ready" if action == "start" else "idle",
                    "request_sent": False,
                    "message": "画布生命周期不播放、不清空表情；需要恢复平静时选择 reset"}
        if action not in ("info", "play", "reset"):
            return None
        if self.closed.is_set():
            return {"state": "error", "request_sent": False, "message": "表情驱动已关闭"}
        result = self.screen.submit(action, args, self.PREFIX)
        if action == "info":
            return {**result, "emotions": dict(EMOTIONS)}
        return result

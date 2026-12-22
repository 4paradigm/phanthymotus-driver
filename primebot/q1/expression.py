"""Shared Q1 screen playback service; replies confirm admission only."""
import multiprocessing
import os
from contextlib import ExitStack
import threading
import time
from pathlib import PurePosixPath
from urllib.parse import urlsplit

if __package__:
    from .speech_face import SpeakingArbiter
else:
    from speech_face import SpeakingArbiter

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
STOP_REPLY_TIMEOUT = 1.0
WARMING = "表情服务仍在后台连接，请稍等几秒再试"

def loop_count(value):
    if type(value) is not int or not 0 <= value <= 2147483647:
        raise ValueError("loop_count 必须为 0 至 2147483647 的整数，0 表示循环播放")
    return value

def playback_spec(action, args):
    if action in ("show_image", "play_video"):
        path = args.get("path")
        if not isinstance(path, str) or not path or len(path) > 4096 or any(ord(c) < 32 for c in path):
            raise ValueError("请输入有效的媒体路径或图片 URL")
        url = urlsplit(path)
        image = action == "show_image"
        if image and url.scheme in ("http", "https") and url.hostname and url.username is None:
            if any(c.isspace() for c in path) or (url.port is not None and url.port == 0):
                raise ValueError("请输入有效 HTTP(S) 图片 URL")
        elif not url.scheme and PurePosixPath(path).is_absolute():
            extensions = {".jpg", ".png", ".webp", ".bmp"} if image else {".mp4"}
            if PurePosixPath(path).suffix.lower() not in extensions:
                raise ValueError("图片支持 JPG/PNG/WEBP/BMP，视频支持 MP4")
        else:
            raise ValueError("请使用 Q1 本机绝对路径，图片也支持 HTTP(S) URL")
        loops = 1 if image else loop_count(args.get("loop_count", 1))
        return {"type": "image" if image else "file", "emotion_ids": [], "file_paths": [path],
                "priority": 0, "loop_count": loops}
    if action not in ("play", "reset", "play_effect"):
        raise ValueError("未知表情动作")
    emotion = "calm" if action == "reset" else args.get("emotion")
    if not isinstance(emotion, str) or emotion not in EMOTIONS:
        raise ValueError("请选择有效的内置表情")
    loops = loop_count(args.get("loop_count", 0)) if action == "play_effect" else 1
    return {"type": "emotion", "emotion_ids": [EMOTIONS[emotion]], "file_paths": [],
            "priority": 0, "loop_count": loops, "emotion": emotion}

def speaking_requests(config):
    """Compile the optional A3-style speech binding to validated Q1 requests."""
    config = {} if config is None else config
    if not isinstance(config, dict):
        raise ValueError("expression 配置必须为字典")
    effects = config.get("effects", {})
    if not isinstance(effects, dict):
        raise ValueError("expression.effects 必须为字典")
    effect = effects.get("on_speaking", {})
    if not isinstance(effect, dict):
        raise ValueError("expression.effects.on_speaking 必须为字典")
    emotion, path = effect.get("emotion", ""), effect.get("e_path", "")
    env_emotion = os.environ.get("Q1_SPEAKING_EMOTION", "")
    env_path = os.environ.get("Q1_SPEAKING_E_PATH", "")
    if env_emotion or env_path:
        emotion, path = env_emotion, env_path
    if not isinstance(emotion, str) or not isinstance(path, str) or (emotion and path):
        raise ValueError("on_speaking 的 emotion 和 e_path 须为字符串，且只能选择一种")
    if not emotion and not path:
        return None
    env_repeat = os.environ.get("Q1_SPEAKING_REPEAT")
    repeat = loop_count(int(env_repeat) if env_repeat else effect.get("repeat", 0))
    if repeat != 0:
        raise ValueError("说话表情 repeat 必须为 0（持续循环至语音结束）")
    speaking = ("play_video", {"path": path, "loop_count": repeat}) if path else (
        "play_effect", {"emotion": emotion, "loop_count": repeat})
    idle_path, idle_hold = config.get("idle_e_path", ""), config.get("idle_hold", False)
    idle_path = os.environ.get("Q1_SPEAKING_IDLE_E_PATH") or idle_path
    env_idle_hold = os.environ.get("Q1_SPEAKING_IDLE_HOLD")
    if env_idle_hold:
        if env_idle_hold.lower() not in ("true", "false"):
            raise ValueError("Q1_SPEAKING_IDLE_HOLD 须为 true 或 false")
        idle_hold = env_idle_hold.lower() == "true"
    if not isinstance(idle_path, str) or type(idle_hold) is not bool or (idle_hold and not idle_path):
        raise ValueError("idle_e_path 须为字符串，idle_hold 须为布尔值且开启时需要 idle_e_path")
    idle = ("play_video", {"path": idle_path, "loop_count": 0 if idle_hold else 1}) if idle_path else ("reset", {})
    playback_spec(*speaking)
    playback_spec(*idle)
    return speaking, idle

def interpret_response(code, status, message, spec, *, reason=None):
    accepted = code == 0 and status == 1
    result = {"state": "accepted" if accepted else "rejected", "accepted": accepted,
              "playback_completed": None, "request_sent": True,
              "response_code": code, "response_status": status,
              "response_reason": reason,
              "message": message or ("服务已接受播放请求；未确认屏幕播放完成" if accepted else "屏幕请求被拒绝")}
    if spec["type"] == "emotion":
        result.update(emotion=spec["emotion"], emotion_id=spec["emotion_ids"][0])
    else:
        result.update(media_type=spec["type"], loop_count=spec["loop_count"])
    return result

def expression_worker(domain, channel, stopping):
    from common import logsafe
    logsafe.install(check_fd=False)
    import rclpy
    if __package__:
        from .sdk_network import configure_robot_dds
    else:
        from sdk_network import configure_robot_dds
    from aimdk_msgs.srv import PlayEmotion

    node = None
    stack = ExitStack()
    try:
        stack.enter_context(configure_robot_dds())
        rclpy.init(domain_id=domain)
        node = rclpy.create_node("q1_expression_warm", start_parameter_services=False)
        client = node.create_client(PlayEmotion, SERVICE)
        while not stopping.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
            if not channel.poll():
                continue
            command = channel.recv()
            action = command.get("action")
            sent = False
            try:
                spec = command.get("spec")
                if action == "info":
                    ready = client.service_is_ready()
                    result = {"state": "ready" if ready else "warming",
                              "service_ready": ready, "service": SERVICE,
                              "request_sent": False, "message": "查询服务，不改变屏幕",
                              "emotions": EMOTIONS}
                elif not client.service_is_ready():
                    result = {"state": "unavailable", "accepted": False, "request_sent": False,
                              "service_ready": False, "message": WARMING}
                else:
                    request = PlayEmotion.Request()
                    request.header.header.stamp = node.get_clock().now().to_msg()
                    for name in ("type", "emotion_ids", "file_paths", "priority", "loop_count"):
                        setattr(request, name, spec[name])
                    sent = None  # Middleware may fail after attempting to send.
                    future = client.call_async(request)
                    sent = True
                    deadline = time.monotonic() + CALL_TIMEOUT
                    while not future.done() and time.monotonic() < deadline and not stopping.is_set():
                        rclpy.spin_once(node, timeout_sec=.05)
                    if not future.done():
                        future.cancel()
                        client.remove_pending_request(future)
                        result = {"state": "unknown", "request_sent": True, "accepted": None,
                                  "message": "表情请求已发送但响应超时，播放结果未知；不自动重试"}
                    else:
                        response = future.result()
                        if response is None:
                            raise RuntimeError("表情服务返回空响应，播放结果未知")
                        common = response.header
                        result = interpret_response(common.header.code, common.status.value,
                                                    common.message, spec, reason=common.status.reason)
            except Exception as exc:
                result = {"state": "error" if sent is False else "unknown", "request_sent": sent,
                          "accepted": False if sent is False else None,
                          "message": str(exc)}
            if action != "info":
                result.setdefault("playback_completed", None)
            result["id"] = command.get("id")
            try:
                channel.send(result)
            except (BrokenPipeError, OSError):
                break
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
        stack.close()
        channel.close()

class ExpressionCard:
    PREFIX = "expression"

    def __init__(self, robot_domain, config=None):
        ctx = multiprocessing.get_context("spawn")
        self.channel, child = ctx.Pipe()
        self.child = child
        self.stopping = ctx.Event()
        self.worker = ctx.Process(target=expression_worker,
                                  args=(robot_domain, child, self.stopping))
        self.lock = threading.Lock()
        self.closed = threading.Event()
        self.counter = 0
        self.last_request = None
        self.speech_effect = None
        self.speech_error = None
        try:
            requests = speaking_requests(config)
        except ValueError as exc:
            self.speech_error = str(exc)
        else:
            if requests is not None:
                self.speech_effect = SpeakingArbiter(self.lock, self.closed, self._hook_request, *requests)

    def get_tool(self):
        from common.vendor_runtime import action_schema, tool
        # No x-completion: PlayEmotion exposes no animation-finished event, so
        # the call stays synchronous and reports request admission only.
        schema = action_schema({"info": ([], "查询表情服务及支持列表，不改变屏幕"),
                                "play": (["emotion"], "播放所选内置表情一次"),
                                "reset": ([], "播放平静表情一次")},
                               {"emotion": {"type": "string", "enum": list(EMOTIONS),
                                            "description": "内置表情名称；状态类表情仅改变显示，不启动对应功能"}})
        description = "Q1 内置屏幕表情。播放一次或恢复平静，不驱动身体。"
        if self.speech_effect is not None:
            schema["x-hooks"] = {hook: {"action": "effect", "params": {"hook_id": hook}}
                                 for hook in SpeakingArbiter.HOOKS}
            # An unknown release may leave the speech loop active. Core only
            # polls while pending, and info cannot confirm playback later.
            schema["x-stop"] = {"pending_states": ["stopping"], "pending_flags": {"speech_stop_pending": True},
                                "failed_states": ["unknown", "rejected"]}
            description += "已启用说话状态表情联动。"
        return tool(self.PREFIX, "actuator", description, schema)

    def start(self):
        self.worker.start()
        self.child.close()

    def stop(self):
        if self.speech_effect is not None:
            # As on A3, try to release our loop before tearing down the link.
            # Do not wait for another screen operation or the usual reply timeout.
            try:
                self.speech_effect.stop_canvas(blocking=False, close=True,
                                               reply_timeout=STOP_REPLY_TIMEOUT)
            except Exception as exc:
                print(f"[expression] speech release during shutdown failed: {type(exc).__name__}", flush=True)
        self.closed.set()
        self.stopping.set()
        if self.worker.pid:
            self.worker.join(timeout=3)
            if self.worker.is_alive():
                self.worker.terminate()
                self.worker.join(timeout=1)
        self.channel.close()
        self.child.close()

    def _request(self, action, args, *, reply_timeout=None):
        """Send one worker request while the caller owns the shared screen lock."""
        if self.closed.is_set() or not self.worker.is_alive():
            return {"state": "error", "request_sent": False, "accepted": False,
                    "playback_completed": None,
                    "message": "表情驱动未启动或已关闭"}
        deadline = None if reply_timeout is None else time.monotonic() + reply_timeout
        self.counter += 1
        request_id = self.counter
        try:
            # Only send the validated SDK fields. Core can supply other hidden canvas
            # fields (including a previous image_base64 value) alongside this action.
            spec = playback_spec(action, args) if action != "info" else None
            self.channel.send({"id": request_id, "action": action, "spec": spec})
        except (BrokenPipeError, OSError) as exc:
            return {"state": "error", "request_sent": False, "accepted": False,
                    "request_id": request_id, "playback_completed": None,
                    "message": f"表情进程通道不可用：{exc}"}
        if deadline is None:
            deadline = time.monotonic() + REPLY_TIMEOUT
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            try:
                has_reply = self.channel.poll(min(.05, remaining))
            except (OSError, EOFError):
                break
            if not has_reply:
                continue
            try:
                reply = self.channel.recv()
            except (EOFError, OSError):
                break
            if isinstance(reply, dict) and reply.get("id") == request_id:
                reply.pop("id", None)
                reply["request_id"] = request_id
                return reply
        return {"state": "unknown", "request_sent": None, "accepted": None,
                "request_id": request_id, "playback_completed": None,
                "message": "表情进程未在预期时间内响应；未确认是否已发送"}

    def dispatch(self, action, args):
        if action in ("start", "stop"):
            if self.speech_effect is not None:
                if action == "stop":
                    return self.speech_effect.stop_canvas(blocking=False, reply_timeout=STOP_REPLY_TIMEOUT)
                pending = self.speech_effect.clear_completed_stop()
                if pending is not None:
                    return pending
            return {"state": "ready" if action == "start" else "idle",
                    "request_sent": False,
                    "message": "画布生命周期不播放、不清空表情；需要恢复平静时选择 reset"}
        if action == "effect":
            if self.speech_effect is None:
                return {"state": "skipped", "request_sent": False}
            return self.speech_effect.on_hook(args.get("hook_id"), args)
        if action not in ("info", "play", "reset"):
            return None
        return self.submit(action, args, "expression")

    def _hook_request(self, action, args, *, hook, reply_timeout=None):
        # SpeakingArbiter holds the same lock as both manual screen cards.
        if reply_timeout is None:
            result = self._request(action, args)
        else:
            result = self._request(action, args, reply_timeout=reply_timeout)
        self.last_request = {"card": "expression", "action": hook, **result}
        return result

    def submit(self, action, args, origin, requested_action=None, prepare=None):
        """Serialize both screen cards on the same worker and remember the last request."""
        spec = None
        if action != "info" and prepare is None:
            spec = playback_spec(action, args)
        if self.closed.is_set():
            return {"state": "error", "request_sent": False, "accepted": False,
                    "playback_completed": None, "message": "表情驱动已关闭"}
        stop_query = action == "info" and origin == "expression" and self.speech_effect is not None
        if stop_query:
            stop_info = self.speech_effect.stop_status()
            if stop_info is not None and stop_info["speech_stop_pending"]:
                return {**stop_info, "busy": True, "request_sent": False, "last_request": self.last_request}
        if not self.lock.acquire(blocking=False):
            if stop_query:
                stop_info = self.speech_effect.stop_status()
                if stop_info is not None:
                    return {**stop_info, "busy": True, "request_sent": False, "last_request": self.last_request}
            return {"state": "busy", "busy": True, "request_sent": False, "accepted": False,
                    "playback_completed": None, "message": "正在处理另一个屏幕请求"}
        try:
            if prepare is not None:
                try:
                    args = prepare()
                    spec = playback_spec(action, args)
                except (OSError, ValueError, RuntimeError) as exc:
                    # The caller owns the lock here. An info query must not show
                    # a previous success as the result of a failed transfer.
                    failure = {"state": "error", "message": str(exc), "accepted": False,
                               "request_sent": False, "playback_completed": None}
                    self.last_request = {"card": origin, "action": requested_action or action, **failure}
                    return failure
            stop_info = self.speech_effect.stop_status() if stop_query else None
            if stop_info is not None:
                result = {**stop_info, "request_sent": False}
            elif prepare is not None and action == "play_video":
                # Leave room in Core's 20 s workbench call for the 10 s preparation budget.
                result = self._request(action, args, reply_timeout=CALL_TIMEOUT + 2)
            else:
                result = self._request(action, args)
            if action != "info":
                self.last_request = {"card": origin, "action": requested_action or action, **result}
                if self.speech_effect is not None:
                    self.speech_effect.note_manual(action, spec["loop_count"], result)
            else:
                speech_info = self.speech_effect.info() if self.speech_effect is not None else {"enabled": False}
                if self.speech_error is not None:
                    speech_info["config_error"] = self.speech_error
                result = {**result, "speech_effect": speech_info,
                          "busy": bool(result.get("speech_stop_pending")),
                          "last_request": self.last_request, "playback_completed": None}
            return result
        finally:
            self.lock.release()

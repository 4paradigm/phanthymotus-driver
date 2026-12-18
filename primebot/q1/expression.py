"""Shared Q1 screen playback service; replies confirm admission only."""
import multiprocessing
import os
from contextlib import ExitStack
import threading
import time
from pathlib import PurePosixPath
from urllib.parse import urlsplit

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
        loops = 1 if image else args.get("loop_count", 1)
        if type(loops) is not int or not 0 <= loops <= 2147483647:
            raise ValueError("loop_count 必须为 0 至 2147483647 的整数，0 表示循环播放")
        return {"type": "image" if image else "file", "emotion_ids": [], "file_paths": [path],
                "priority": 0, "loop_count": loops}
    if action not in ("play", "reset"):
        raise ValueError("未知表情动作")
    emotion = "calm" if action == "reset" else args.get("emotion")
    if not isinstance(emotion, str) or emotion not in EMOTIONS:
        raise ValueError("请选择有效的内置表情")
    return {"type": "emotion", "emotion_ids": [EMOTIONS[emotion]], "file_paths": [],
            "priority": 0, "loop_count": 1, "emotion": emotion}

def interpret_response(code, status, message, spec):
    accepted = code == 0 and status == 1
    result = {"state": "accepted" if accepted else "rejected", "accepted": accepted,
              "playback_completed": None, "request_sent": True,
              "response_code": code, "response_status": status,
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
                                                    common.message, spec)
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

    def __init__(self, robot_domain):
        ctx = multiprocessing.get_context("spawn")
        self.channel, child = ctx.Pipe()
        self.child = child
        self.stopping = ctx.Event()
        self.worker = ctx.Process(target=expression_worker,
                                  args=(robot_domain, child, self.stopping))
        self.lock = threading.Lock()
        self.io_lock = threading.Lock()
        self.closed = threading.Event()
        self.counter = 0
        self.last_request = None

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
        self.worker.start()
        self.child.close()

    def stop(self):
        self.closed.set()
        self.stopping.set()
        if self.worker.pid:
            self.worker.join(timeout=3)
            if self.worker.is_alive():
                self.worker.terminate()
                self.worker.join(timeout=1)
        self.channel.close()
        self.child.close()

    def _request(self, action, args):
        if self.closed.is_set() or not self.worker.is_alive():
            return {"state": "error", "request_sent": False, "accepted": False,
                    "playback_completed": None,
                    "message": "表情驱动未启动或已关闭"}
        self.counter += 1
        request_id = self.counter
        with self.io_lock:
            try:
                # Only send the validated SDK fields. Core can supply other hidden canvas
                # fields (including a previous image_base64 value) alongside this action.
                spec = playback_spec(action, args) if action != "info" else None
                self.channel.send({"id": request_id, "action": action, "spec": spec})
            except (BrokenPipeError, OSError) as exc:
                return {"state": "error", "request_sent": False, "accepted": False,
                        "request_id": request_id, "playback_completed": None,
                        "message": f"表情进程通道不可用：{exc}"}
            deadline = time.monotonic() + REPLY_TIMEOUT
            while time.monotonic() < deadline:
                try:
                    has_reply = self.channel.poll(.05)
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
            return {"state": "ready" if action == "start" else "idle",
                    "request_sent": False,
                    "message": "画布生命周期不播放、不清空表情；需要恢复平静时选择 reset"}
        if action not in ("info", "play", "reset"):
            return None
        return self.submit(action, args, "expression")

    def submit(self, action, args, origin, requested_action=None, prepare=None):
        """Serialize both screen cards on the same worker and remember the last request."""
        if action != "info" and prepare is None:
            playback_spec(action, args)
        if self.closed.is_set():
            return {"state": "error", "request_sent": False, "accepted": False,
                    "playback_completed": None, "message": "表情驱动已关闭"}
        if not self.lock.acquire(blocking=False):
            return {"state": "busy", "busy": True, "request_sent": False, "accepted": False,
                    "playback_completed": None, "message": "正在处理另一个屏幕请求"}
        try:
            if prepare is not None:
                args = prepare()
                playback_spec(action, args)
            result = self._request(action, args)
            if action != "info":
                self.last_request = {"card": origin, "action": requested_action or action, **result}
            elif origin == "screen_media":
                result = {**result, "busy": False, "last_request": self.last_request,
                          "playback_completed": None}
            return result
        finally:
            self.lock.release()

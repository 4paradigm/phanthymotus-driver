"""Q1 built-in facial expressions with a warm, long-lived ROS client.

The worker process is started once by the card lifecycle and keeps one DDS
participant and one PlayEmotion client alive. Discovery therefore happens in
the background instead of inside the user's click: only the service call
itself runs after the first warm-up.
"""
import json
import multiprocessing
import os
import ssl
import threading
import time
import urllib.request
import uuid

EMOTIONS = {
    "平静": 3001, "耍酷": 3002, "开心": 3003, "好奇": 3004, "困惑": 3005,
    "调皮": 3006, "崇拜": 3007, "撒娇": 3008, "困倦": 3009, "眨眼": 3010,
    "闭眼": 3011, "左右环顾": 3012, "好奇-2": 3013, "沮丧": 3014, "害羞": 3015,
    "生气": 3016, "无语": 3017, "难过": 3018, "震惊": 3019, "睁眼": 3020,
    "断网": 3021, "空表情": 3022, "静音": 3023, "思考": 3025, "聆听": 3026,
    "说话": 3027, "低电量": 3028, "极低电量": 3029, "充电中": 3030,
    "识别扫描": 3035, "拍照录像": 3036, "QQ音乐听歌": 3045, "喜马拉雅听书": 3046,
}
SERVICE = "/aimdk_5Fmsgs/srv/PlayEmotion"
CALL_TIMEOUT = 6.0
REPLY_TIMEOUT = 15.0
WARMING = "表情服务仍在后台连接，请稍等几秒再试"
COMPLETION_TIMEOUT = 20


def completion_payload(action_id, result):
    """Agent Core ACP payload for one finished display request."""
    ok = isinstance(result, dict) and result.get("state") == "accepted"
    return {"action_id": action_id,
            "status": "completed" if ok else "error",
            "result": result, "tool": "expression", "ts": time.time()}


def post_completion(payload):
    base = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    context = ssl._create_unverified_context()
    request = urllib.request.Request(base + "/api/acp/complete",
                                     json.dumps(payload, ensure_ascii=False).encode(),
                                     {"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(request, context=context, timeout=3) as response:
        if response.status >= 400:
            raise RuntimeError("ACP callback rejected: " + str(response.status))


def notify_completion(payload, attempts=3):
    """Post the terminal result; never retries the display request itself."""
    for attempt in range(attempts):
        try:
            post_completion(payload)
            return None
        except Exception as exc:  # noqa: BLE001 - reported to the caller
            error = f"{type(exc).__name__}: {exc}"
            if attempt < attempts - 1:
                time.sleep(.5)
    print(f"[expression] ACP completion failed for {payload.get('action_id')}: {error}", flush=True)
    return error



def playback_spec(action, args):
    if action not in ("play", "reset"):
        raise ValueError("未知表情动作")
    emotion = "平静" if action == "reset" else args.get("emotion")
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


def expression_worker(domain, channel, stopping):
    from common import logsafe
    logsafe.install(check_fd=False)
    import rclpy
    from robot import configure_robot_dds
    from aimdk_msgs.srv import PlayEmotion

    node = None
    try:
        configure_robot_dds()
        rclpy.init(domain_id=domain)
        node = rclpy.create_node("q1_expression_warm", start_parameter_services=False)
        client = node.create_client(PlayEmotion, SERVICE)
        while not stopping.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
            if not channel.poll():
                continue
            command = channel.recv()
            action = command.get("action")
            try:
                spec = playback_spec(action, command.get("args") or {}) if action != "info" else None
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
                    future = client.call_async(request)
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
                result = {"state": "error", "request_sent": False, "accepted": False,
                          "message": str(exc)}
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
        channel.close()


class ExpressionCard:
    def __init__(self, namespace, ros, robot_domain):
        ctx = multiprocessing.get_context("spawn")
        self.channel, child = ctx.Pipe()
        self.child = child
        self.stopping = ctx.Event()
        self.worker = ctx.Process(target=expression_worker,
                                  args=(robot_domain, child, self.stopping))
        self.lock = threading.Lock()
        self.closed = threading.Event()
        self.counter = 0
        self.io_lock = threading.Lock()
        self.pending = None
        self.thread = None
        self.latest = {"state": "idle", "request_sent": False, "message": "等待查询或播放"}

    def get_tool(self):
        from common.vendor_runtime import action_schema, tool
        schema = action_schema({"info": ([], "查询表情服务及支持列表，不改变屏幕"),
                                "play": (["emotion"], "播放所选内置表情一次"),
                                "reset": ([], "播放平静表情一次，不是硬件复位")},
                               {"emotion": {"type": "string", "enum": list(EMOTIONS),
                                            "description": "内置表情名称；状态类表情仅改变显示，不启动对应功能"}})
        # play/reset are asynchronous: the reply carries action_id and the final
        # result arrives through /api/acp/complete.
        schema["x-completion"] = {"actions": ["play", "reset"], "timeout": COMPLETION_TIMEOUT}
        return tool("expression", "actuator",
                    "Q1 内置屏幕表情。播放一次或恢复平静，不驱动身体，不自动播放。", schema)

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
        """Send one command to the warm worker; only the request body is slow."""
        if self.closed.is_set() or not self.worker.is_alive():
            return {"state": "error", "request_sent": False, "accepted": False,
                    "message": "表情驱动未启动或已关闭"}
        self.counter += 1
        request_id = self.counter
        with self.io_lock:
            try:
                self.channel.send({"id": request_id, "action": action, "args": dict(args)})
            except (BrokenPipeError, OSError) as exc:
                return {"state": "error", "request_sent": False, "accepted": False,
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
                    self.latest = reply
                    return reply
        return {"state": "error", "request_sent": False, "accepted": False,
                "message": "表情进程未在预期时间内响应；未确认是否已发送"}

    def _playback(self, action_id, action, args):
        try:
            result = self._request(action, args)
        except Exception as exc:  # noqa: BLE001 - always settle the action
            result = {"state": "error", "request_sent": False, "accepted": False,
                      "message": str(exc)}
        self.latest = result
        notify_completion(completion_payload(action_id, result))
        self.pending = None

    def dispatch(self, action, args):
        if action in ("start", "stop"):
            # The framework has no lifecycle default: a started actuator must
            # report ready, even though starting never plays an emotion.
            return {"state": "ready" if action == "start" else "idle",
                    "request_sent": False,
                    "message": "画布生命周期不播放、不清空表情；需要恢复平静时选择 reset"}
        if action not in ("info", "play", "reset"):
            return None
        spec = None if action == "info" else playback_spec(action, args)
        if self.closed.is_set():
            return {"state": "error", "request_sent": False, "message": "表情驱动已关闭"}
        if not self.lock.acquire(blocking=False):
            return {"state": "busy", "request_sent": False, "message": "正在处理另一个表情请求"}
        try:
            if action == "info":
                if self.pending:
                    return {"state": "busy", "request_sent": False, "message": "表情任务执行中",
                            "action_id": self.pending}
                return self._request("info", {})
            if self.pending:
                return {"state": "busy", "request_sent": False, "message": "表情任务执行中",
                        "action_id": self.pending}
            action_id = uuid.uuid4().hex
            self.pending = action_id
            self.thread = threading.Thread(target=self._playback,
                                           args=(action_id, action, args), daemon=True)
            self.thread.start()
            return {"status": "executing", "action_id": action_id, "state": "running",
                    "emotion": spec["emotion"], "emotion_id": spec["emotion_ids"][0],
                    "request_sent": False,
                    "message": "已排队播放；完成结果通过 ACP 回调返回"}
        finally:
            self.lock.release()

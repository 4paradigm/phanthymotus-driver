"""Native Q1 speech: one card, using the existing vendor-link node and process."""
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool

SERVICES = {"speak": "PlayTts", "get_volume": "GetVolume", "set_volume": "SetVolume"}


def failure(code, message, uncertain=False, **extra):
    return {"ret": 1, "error": code, "message": message,
            "execution_uncertain": uncertain, **extra}


def validate(action, args):
    if action == "speak":
        text = args.get("text")
        if not isinstance(text, str) or not text.strip() or len(text) > 4096:
            raise ValueError("text must contain 1–4096 characters, including non-whitespace")
        if type(args.get("interrupt", False)) is not bool:
            raise ValueError("interrupt must be a boolean")
        return {"text": text, "interrupt": args.get("interrupt", False)}
    if action == "set_volume":
        volume = args.get("volume")
        if type(volume) is not int or not 0 <= volume <= 100:
            raise ValueError("volume must be an integer between 0 and 100")
        return {"volume": volume}
    if action != "get_volume":
        raise ValueError("unknown TTS action")
    return {}


class NativeTtsCard:
    PREFIX = "tts"

    def __init__(self, link):
        self.link, self._lock = link, threading.Lock()
        self._cancelled = threading.Event()

    def get_tool(self):
        schema = action_schema({
            "speak": (["text", "interrupt"], "播报文字；interrupt=true 时打断同优先级播报，否则排队。"),
            "get_volume": ([], "读取扬声器音量。"),
            "set_volume": (["volume"], "设置扬声器音量，范围 0–100。"),
        }, {
            "text": {"type": "string", "minLength": 1, "maxLength": 4096},
            "interrupt": {"type": "boolean", "default": False,
                          "description": "新播报打断同优先级旧播报；不是无新文字的停止指令。"},
            "volume": {"type": "integer", "minimum": 0, "maximum": 100},
        })
        schema.update({"x-resource": "mouth", "x-hooks": {"on_notify": {"action": "speak"}}})
        return tool(self.PREFIX, "actuator", "Q1 原生语音与音量；成功仅代表厂家受理，不代表播报结束。", schema)

    def start(self):
        with self._lock:
            if self._cancelled.is_set():
                self._cancelled = threading.Event()
        self.link.start()

    def stop(self):
        with self._lock:
            self._cancelled.set()

    def dispatch(self, action, args):
        if action in ("start", "stop"):
            getattr(self, action)()
            return ({"state": "ready"} if action == "start" else
                    {"state": "idle", "message": "已停止本地接收；厂家已受理的播报可能继续。"})
        if not isinstance(action, str) or action not in SERVICES:
            return None
        if not isinstance(args, dict):
            raise ValueError("arguments must be an object")
        payload = validate(action, args)
        with self._lock:
            cancelled = self._cancelled
        if cancelled.is_set():
            return failure("stopped", "Start this card before calling it")
        result = self.link.request("tts", (action, payload), 13, cancelled=cancelled)
        if "ret" in result:
            return result
        return failure(result["state"], result["message"], result["state"] == "unknown")


class TtsSession:
    """Child-side nonblocking RPCs. Only the vendor-link thread touches ROS clients."""

    def __init__(self, node, send, kinds=None):
        if kinds is None:
            from aimdk_msgs import srv
            kinds = {a: getattr(srv, name) for a, name in SERVICES.items()}
        self.node, self.send, self.kinds = node, send, kinds
        self.clients = {a: node.create_client(kinds[a], "/aimdk_5Fmsgs/srv/" + name)
                        for a, name in SERVICES.items()}
        self.pending = {}

    def handle(self, rid, payload, deadline):
        action, args = payload
        args = validate(action, args)
        self.pending[rid] = {"action": action, "args": args, "future": None,
                             "deadline": deadline, "until": min(deadline, time.monotonic() + 5)}

    def finish(self, rid, result):
        item = self.pending.pop(rid)
        future = item["future"]
        if future is not None and not future.done():
            try:
                future.cancel()
                self.clients[item["action"]].remove_pending_request(future)
            except Exception as exc:
                result = failure("cleanup_error", f"Local future cleanup failed: {exc}; do not retry", True)
        self.send(("reply", rid, result))

    def cancel(self, rid):
        if rid in self.pending:
            self.finish(rid, failure("cancelled", "Local wait cancelled; accepted audio may continue",
                                     self.pending[rid]["future"] is not None))

    def tick(self):
        for rid, item in list(self.pending.items()):
            action, args, future = item["action"], item["args"], item["future"]
            if time.monotonic() >= item["until"]:
                self.finish(rid, failure("response_timeout" if future is not None else "service_unavailable",
                                         "Q1 service deadline expired; request will not be retried", future is not None))
                continue
            try:
                if future is None:
                    client = self.clients[action]
                    if not client.service_is_ready():
                        continue
                    request = self.kinds[action].Request()
                    stamp = self.node.get_clock().now().to_msg()
                    if action == "speak":
                        request.header.header.stamp, req = stamp, request.tts_req
                        req.text, req.priority_level.value, req.priority_weight = args["text"], 6, 0
                        req.domain, req.trace_id = "motus_q1_native_tts", "q1-tts-" + uuid4().hex
                        req.is_interrupted = args["interrupt"]
                    else:
                        request.request.header.stamp = stamp
                        if action == "set_volume":
                            request.audio_volume = args["volume"]
                    # A call_async exception can occur after a send: never retry it.
                    item["attempted"] = True
                    item["future"] = client.call_async(request)
                    item["until"] = min(item["deadline"], time.monotonic() + 8)
                elif future.done():
                    self.finish(rid, self.result(action, args, future.result()))
            except Exception as exc:
                if rid in self.pending:
                    self.finish(rid, failure("sdk_error", f"{type(exc).__name__}: {exc}",
                                             item.get("attempted", False)))

    @staticmethod
    def result(action, args, response):
        if response is None:
            return failure("empty_response", "Q1 returned no response; do not retry", True)
        if action == "speak":
            result, header = response.tts_resp, response.header
            if not result.is_success:
                return failure("vendor_rejected", result.error_message or header.message, accepted=False)
            if header.status.value not in (0, 1) or header.header.code != 0:
                return failure("inconsistent_vendor_response", "Inconsistent speech status; do not retry", True)
            return {"ret": 0, "text": args["text"], "accepted": True,
                    "completion_level": "vendor_acceptance", "trace_id": result.trace_id}
        header, volume = response.response, response.audio_volume
        if header.status.value != 1 or header.header.code != 0:
            return failure("vendor_error", header.message or "Q1 volume service failed", action == "set_volume")
        if not 0 <= volume <= 100 or (action == "set_volume" and volume != args["volume"]):
            return failure("volume_not_applied", "Q1 reported an unexpected volume", action == "set_volume",
                           volume=volume)
        return {"ret": 0, "volume": volume}

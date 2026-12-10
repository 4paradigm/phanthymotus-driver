"""Native Q1 speech: one card, using the existing vendor-link node and process."""
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from acp import LocoAction

SERVICES = {"speak": "PlayTts", "get_volume": "GetVolume", "set_volume": "SetVolume",
            "interrupt": "StopTtsTraceId"}
DOMAIN = "motus_q1_native_tts"
PLAYBACK_TIMEOUT = 120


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
    if action not in ("get_volume", "interrupt"):
        raise ValueError("unknown TTS action")
    return {}


class SpeechAction(str):
    response_mark = "q1_tts_accepted"

    def __new__(cls, trace, receiver):
        value = super().__new__(cls, trace)
        value.report = LocoAction(trace, receiver, "tts", "speak")
        return value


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
            "interrupt": ([], "按 trace 停止本卡播报，不停止其他音频。"),
        }, {
            "text": {"type": "string", "minLength": 1, "maxLength": 4096},
            "interrupt": {"type": "boolean", "default": False,
                          "description": "新播报打断同优先级旧播报；不是无新文字的停止指令。"},
            "volume": {"type": "integer", "minimum": 0, "maximum": 100},
        })
        schema.update({"x-resource": "mouth", "x-completion": {"actions": ["speak"], "timeout": 140},
                       "x-hooks": {"on_notify": {"action": "speak"},
                                   "on_interrupt_speak": {"action": "interrupt"},
                                   "on_interrupt_all": {"action": "interrupt"}}})
        return tool(self.PREFIX, "actuator", "Q1 原生语音与音量；厂家真实播报状态驱动 ACP 完成。", schema)

    def response_sent(self, action_id):
        if isinstance(action_id, SpeechAction):
            action_id.report.notify_completion()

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
        if cancelled.is_set() and action != "interrupt":
            return failure("stopped", "Start this card before calling it")
        receiver = writer = None
        if action == "speak":
            receiver, writer = self.link.mp.Pipe(duplex=False)
            payload.update(_trace="q1-tts-" + uuid4().hex, _completion=writer)
        try:
            result = self.link.request("tts", (action, payload), 13,
                                       cancelled=None if action == "interrupt" else cancelled)
        except Exception:
            if receiver is not None:
                receiver.close()
            raise
        finally:
            if writer is not None:
                writer.close()
        if receiver is not None:
            if result.get("ret") == 0 or result.get("execution_uncertain") or result.get("state") == "unknown":
                result.update(action_id=SpeechAction(payload["_trace"], receiver),
                              state="accepted" if result.get("ret") == 0 else "unknown")
            else:
                receiver.close()
        if "ret" in result:
            return result
        return {**failure(result["state"], result["message"], result["state"] == "unknown"),
                **({"action_id": result["action_id"]} if "action_id" in result else {})}


class TtsSession:
    """Child-side nonblocking RPCs. Only the vendor-link thread touches ROS clients."""

    def __init__(self, node, send, kinds=None, status_type=None):
        if kinds is None:
            from aimdk_msgs import srv
            from aimdk_msgs.msg import TtsStatus
            kinds = {a: getattr(srv, name) for a, name in SERVICES.items()}
            status_type = TtsStatus
        self.node, self.send, self.kinds = node, send, kinds
        self.clients = {a: node.create_client(kinds[a], "/aimdk_5Fmsgs/srv/" + name)
                        for a, name in SERVICES.items()}
        self.pending, self.playing = {}, {}
        if status_type is not None:
            from rclpy.qos import qos_profile_sensor_data
            node.create_subscription(status_type, "/interaction/tts_status", self.observe, qos_profile_sensor_data)

    def ended(self, trace, state, message=""):
        item = self.playing.pop(trace, None)
        if item is not None:
            with item[0] as writer:
                try:
                    writer.send({"state": state, "trace_id": trace, "message": message,
                                 "execution_confirmed": state in ("completed", "stopped")})
                except (BrokenPipeError, OSError):
                    pass

    def observe(self, msg):
        if msg.domain == DOMAIN and msg.trace_id in self.playing:
            state = {3: "completed", 4: "stopped", 5: "failed"}.get(msg.tts_status.value)
            if state:
                self.ended(msg.trace_id, state, msg.error_message)

    def close(self):
        for trace in list(self.playing):
            self.ended(trace, "failed", "厂家连接关闭，无法确认播报结束")

    def handle(self, rid, payload, deadline):
        action, args = payload
        completion, trace = args.get("_completion"), args.get("_trace")
        args = validate(action, args)
        if action == "interrupt":
            for pending_id, item in list(self.pending.items()):
                if item["action"] == "speak" and item["future"] is None:
                    self.finish(pending_id, failure("cancelled", "未发送的播报已取消"))
            targets = list(self.playing)
            if not targets:
                self.send(("reply", rid, {"ret": 0, "state": "idle"}))
                return
            # One bounded caller, one stop RPC at a time, only our own traces.
            args["targets"] = targets
        if completion is not None:
            if len(self.playing) >= 16:
                with completion:
                    completion.send({"state": "failed", "message": "播报任务过多，未发送"})
                self.send(("reply", rid, failure("busy", "播报任务过多，未发送")))
                return
            self.playing[trace] = (completion, time.monotonic() + PLAYBACK_TIMEOUT)
            args["trace"] = trace
        self.pending[rid] = {"action": action, "args": args, "future": None,
                             "deadline": deadline, "until": min(deadline, time.monotonic() + 5)}

    def finish(self, rid, result):
        item = self.pending.pop(rid)
        if item["action"] == "speak" and result.get("ret") and not result.get("execution_uncertain"):
            self.ended(item["args"].get("trace"), "failed", result.get("message", "未发送"))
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
        for trace, (_, deadline) in list(self.playing.items()):
            if time.monotonic() >= deadline:
                self.ended(trace, "failed", "未收到可验证的播报结束状态；不报告完成")
        for rid, item in list(self.pending.items()):
            action, args, future = item["action"], item["args"], item["future"]
            if time.monotonic() >= item["until"]:
                self.finish(rid, failure("response_timeout" if future is not None else "service_unavailable",
                                         "Q1 service deadline expired; request will not be retried", future is not None))
                continue
            try:
                if future is None:
                    client = self.clients[action]
                    if (not client.service_is_ready() or
                            (action == "speak" and not self.node.count_publishers("/interaction/tts_status"))):
                        continue
                    request = self.kinds[action].Request()
                    stamp = self.node.get_clock().now().to_msg()
                    if action == "speak":
                        request.header.header.stamp, req = stamp, request.tts_req
                        req.text, req.priority_level.value, req.priority_weight = args["text"], 6, 0
                        req.domain, req.trace_id = DOMAIN, args.get("trace", "q1-tts-" + uuid4().hex)
                        req.is_interrupted = args["interrupt"]
                    elif action == "interrupt":
                        request.header.header.stamp = stamp
                        request.trace_id = args["targets"][0]
                    else:
                        request.request.header.stamp = stamp
                        if action == "set_volume":
                            request.audio_volume = args["volume"]
                    # A call_async exception can occur after a send: never retry it.
                    item["attempted"] = True
                    item["future"] = client.call_async(request)
                    item["until"] = min(item["deadline"], time.monotonic() + 8)
                elif future.done():
                    result = self.result(action, args, future.result())
                    if action == "interrupt" and result["ret"] == 0:
                        args["targets"].pop(0)
                        if args["targets"]:
                            item.update(future=None, until=min(item["deadline"], time.monotonic() + 5))
                            continue
                    self.finish(rid, result)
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
            if args.get("trace") and result.trace_id != args["trace"]:
                return failure("trace_mismatch", "厂家回执 trace 不匹配，等待真实终态", True)
            return {"ret": 0, "text": args["text"], "accepted": True,
                    "completion_level": "vendor_acceptance", "trace_id": result.trace_id}
        if action == "interrupt":
            header = response.header
            return ({"ret": 0, "state": "stop_requested"}
                    if header.header.code == 0 and header.status.value in (0, 1) else
                    failure("vendor_rejected", header.message, accepted=False))
        header, volume = response.response, response.audio_volume
        if header.status.value != 1 or header.header.code != 0:
            return failure("vendor_error", header.message or "Q1 volume service failed", action == "set_volume")
        if not 0 <= volume <= 100 or (action == "set_volume" and volume != args["volume"]):
            return failure("volume_not_applied", "Q1 reported an unexpected volume", action == "set_volume",
                           volume=volume)
        return {"ret": 0, "volume": volume}

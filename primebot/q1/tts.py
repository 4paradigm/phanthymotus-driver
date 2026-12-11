"""Q1 native TTS on the existing vendor link; completion requires a real terminal event."""
import threading
import time
from contextlib import ExitStack, suppress
from uuid import uuid4
from acp import LocoAction
from common.vendor_runtime import action_schema, tool

SERVICES = {"speak": "PlayTts", "get_volume": "GetVolume", "set_volume": "SetVolume",
            "interrupt": "StopTtsTraceId"}
DOMAIN, PLAYBACK_TIMEOUT = "motus_q1_native_tts", 120


def failure(code, message, uncertain=False, **extra):
    return {"ret": 1, "error": code, "message": message, "execution_uncertain": uncertain, **extra}


class NativeTtsCard:
    PREFIX = "tts"

    def __init__(self, link):
        self.link, self._lock, self._cancelled = link, threading.Lock(), threading.Event()

    def get_tool(self):
        schema = action_schema({
            "speak": (["text", "interrupt"], "播报；interrupt=true 抢占同优先级旧播报。"),
            "get_volume": ([], "读取音量。"), "set_volume": (["volume"], "设置音量。"),
            "interrupt": (["trace_id"], "停止本卡指定句子。"),
            "interrupt_all": ([], "停止本卡全部播报。"),
        }, {"text": {"type": "string", "minLength": 1, "maxLength": 4096},
            "interrupt": {"type": "boolean", "default": False},
            "trace_id": {"type": "string", "minLength": 1, "maxLength": 128},
            "volume": {"type": "integer", "minimum": 0, "maximum": 100}})
        schema.update({"x-resource": "mouth", "x-completion": {"actions": ["speak"], "timeout": 140},
                       "x-hooks": {name: {"action": action} for name, action in
                                   (("on_notify", "speak"), ("on_interrupt_speak", "interrupt_all"),
                                    ("on_interrupt_all", "interrupt_all"))},
                       "allOf": [{"if": {"properties": {"action": {"const": "interrupt"}},
                                          "required": ["action"]}, "then": {"required": ["trace_id"]}}]})
        return tool("tts", "actuator", "Q1 原生语音、音量与按句打断；真实终态完成 ACP。", schema)

    def response_sent(self, action_id):
        if isinstance(action_id, LocoAction) and action_id.completion[2] == self.PREFIX:
            action_id.notify_completion()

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
            return {"state": "ready" if action == "start" else "idle"}
        if not isinstance(action, str) or action not in (*SERVICES, "interrupt_all"):
            return None
        if not isinstance(args, dict):
            raise ValueError("arguments must be an object")
        text, volume = args.get("text"), args.get("volume")
        if action == "speak" and (not isinstance(text, str) or not text.strip() or len(text) > 4096):
            raise ValueError("text must contain 1–4096 characters, including non-whitespace")
        if action == "speak" and type(args.get("interrupt", False)) is not bool:
            raise ValueError("interrupt must be boolean")
        if action == "set_volume" and (type(volume) is not int or not 0 <= volume <= 100):
            raise ValueError("volume must be an integer between 0 and 100")
        trace = args.get("trace_id")
        if action == "interrupt" and (not isinstance(trace, str) or not trace.strip() or len(trace) > 128):
            raise ValueError("trace_id must be a non-empty string of at most 128 characters")
        payload = ({"text": text, "interrupt": args.get("interrupt", False)} if action == "speak"
                   else {"volume": volume} if action == "set_volume" else {"trace_id": trace} if action == "interrupt" else {})
        with self._lock:
            cancelled = self._cancelled if action not in ("interrupt", "interrupt_all") else None
        if cancelled is not None and cancelled.is_set():
            return failure("stopped", "Start this card before calling it")
        with ExitStack() as cleanup:
            receiver = None
            if action == "speak":
                receiver, writer = self.link.mp.Pipe(duplex=False)
                cleanup.callback(receiver.close)
                cleanup.callback(writer.close)
                payload.update(_trace="q1-tts-" + uuid4().hex, _completion=writer)
            result = self.link.request("tts", (action, payload), 13, cancelled=cancelled)
            if "ret" not in result:
                result = failure(result["state"], result["message"], result["state"] == "unknown")
            if receiver is not None and (result["ret"] == 0 or result.get("execution_uncertain")):
                result["action_id"] = LocoAction(payload["_trace"], receiver, self.PREFIX, "speak")
                writer.close()
                cleanup.pop_all()  # Transfer receiver ownership to the existing ACP reporter.
            return result


class TtsSession:

    def __init__(self, node, send):
        from aimdk_msgs import srv
        from aimdk_msgs.msg import TtsStatus
        from rclpy.qos import qos_profile_sensor_data
        self.node, self.send, self.pending, self.playing = node, send, {}, {}
        self.clients = {a: node.create_client(getattr(srv, s), "/aimdk_5Fmsgs/srv/" + s) for a, s in SERVICES.items()}
        node.create_subscription(TtsStatus, "/interaction/tts_status", self.observe, qos_profile_sensor_data)

    def ended(self, trace, state, message=""):
        item = self.playing.pop(trace, None)
        if item is not None:
            with item[0] as writer, suppress(BrokenPipeError, OSError):
                writer.send({"state": state, "trace_id": trace, "message": message,
                             "execution_confirmed": state in ("completed", "stopped")})

    def observe(self, msg):
        state = {3: "completed", 4: "stopped", 5: "failed"}.get(msg.tts_status.value)
        if msg.domain == DOMAIN and state:
            self.ended(msg.trace_id, state, msg.error_message)

    def close(self):
        for trace in list(self.playing):
            self.ended(trace, "failed", "厂家连接关闭，无法确认播报结束")

    def handle(self, rid, payload, deadline):
        action, args = payload
        args = dict(args)  # IPC is private; public arguments were validated by the card.
        if action in ("interrupt", "interrupt_all"):
            targets = list(self.playing) if action == "interrupt_all" else [args["trace_id"]]
            if any(trace not in self.playing for trace in targets):
                self.send(("reply", rid, failure("unknown_trace", "指定 trace 不属于本卡当前播报")))
                return
            for key, item in list(self.pending.items()):
                if item["action"] == "speak" and item["future"] is None and item["args"].get("trace") in targets:
                    self.finish(key, failure("cancelled", "未发送的播报已取消"))
            action, args["targets"] = "interrupt", [trace for trace in targets if trace in self.playing]
            if not args["targets"]:
                self.send(("reply", rid, {"ret": 0, "state": "idle"}))
                return
        trace, completion = args.pop("_trace", None), args.pop("_completion", None)
        if completion is not None:
            self.playing[trace] = (completion, time.monotonic() + PLAYBACK_TIMEOUT)
            args["trace"] = trace
        self.pending[rid] = {"action": action, "args": args, "future": None,
                             "deadline": deadline, "until": min(deadline, time.monotonic() + 5)}
        if completion is not None and len(self.playing) > 16:
            self.finish(rid, failure("busy", "播报任务过多，未发送"))

    def finish(self, rid, result):
        item = self.pending.pop(rid)
        if item["action"] == "speak" and result.get("ret") and not result.get("execution_uncertain"):
            self.ended(item["args"].get("trace"), "failed", result.get("message", "未发送"))
        future = item["future"]
        if future is not None and not future.done():
            with suppress(Exception):  # Cleanup failure must not lose the original uncertain reply.
                future.cancel()
                self.clients[item["action"]].remove_pending_request(future)
        self.send(("reply", rid, result))

    def cancel(self, rid):
        if rid in self.pending:
            self.finish(rid, failure("cancelled", "本地等待取消，不保证已受理播报停止",
                                     self.pending[rid]["future"] is not None))

    def tick(self):
        now = time.monotonic()
        for trace, (_, deadline) in list(self.playing.items()):
            if now >= deadline:
                self.ended(trace, "failed", "未收到真实终态，不报告完成")
        for rid, item in list(self.pending.items()):
            action, args, future = item["action"], item["args"], item["future"]
            if now >= item["until"]:
                self.finish(rid, failure("response_timeout" if future else "service_unavailable",
                                         "厂家服务超时，不自动重试", future is not None))
                continue
            try:
                if future is None:
                    client = self.clients[action]
                    if not client.service_is_ready() or (action == "speak" and not self.node.count_publishers("/interaction/tts_status")):
                        continue
                    request = client.srv_type.Request()
                    header = request.header if action in ("speak", "interrupt") else request.request
                    header.header.stamp = self.node.get_clock().now().to_msg()
                    if action == "speak":
                        req = request.tts_req
                        req.text, req.priority_level.value, req.priority_weight = args["text"], 6, 0
                        req.domain, req.trace_id = DOMAIN, args.get("trace", "q1-tts-" + uuid4().hex)
                        req.is_interrupted = args.get("interrupt", False)
                    elif action == "interrupt":
                        request.trace_id = args["targets"][0]
                    elif action == "set_volume":
                        request.audio_volume = args["volume"]
                    item["attempted"] = True  # A send exception can still mean vendor acceptance.
                    item["future"], item["until"] = client.call_async(request), min(item["deadline"], now + 8)
                elif future.done():
                    result = self.result(action, args, future.result())
                    if action == "interrupt" and result["ret"] == 0:
                        args["targets"].pop(0)
                        if args["targets"]:
                            item.update(future=None, until=min(item["deadline"], now + 5))
                            continue
                    self.finish(rid, result)
            except Exception as exc:
                if rid in self.pending:
                    self.finish(rid, failure("sdk_error", str(exc), item.get("attempted", False)))

    @staticmethod
    def result(action, args, response):
        if response is None:
            return failure("empty_response", "厂家无回包，不自动重试", True)
        header = response.header if action in ("speak", "interrupt") else response.response
        valid = header.header.code == 0 and header.status.value in ((0, 1) if action in ("speak", "interrupt") else (1,))
        if action == "speak" and not response.tts_resp.is_success:
            return failure("vendor_rejected", response.tts_resp.error_message or header.message, accepted=False)
        if not valid:
            return failure("vendor_error", header.message, action in ("speak", "set_volume"))
        if action == "speak":
            result = response.tts_resp
            if args.get("trace") and result.trace_id != args["trace"]:
                return failure("trace_mismatch", header.message, True)
            return {"ret": 0, "text": args["text"], "accepted": True,
                    "completion_level": "vendor_acceptance", "trace_id": result.trace_id}
        if action == "interrupt":
            return {"ret": 0, "state": "stop_requested"}
        volume = response.audio_volume
        if not 0 <= volume <= 100 or (action == "set_volume" and volume != args["volume"]):
            return failure("volume_not_applied", "厂家音量回读不符", action == "set_volume", volume=volume)
        return {"ret": 0, "volume": volume}

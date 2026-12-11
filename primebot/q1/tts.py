"""Q1 native TTS and volume, served by the existing vendor link.

``NativeTtsCard`` runs in the driver process and validates calls; ``TtsSession``
runs in the vendor-link child, next to the motion session, and owns the ROS
clients. The AudioSDK outcome service confirms playback completion or interruption
for each trace. The firmware status topic supplies trace-matched failures.
"""
import json
import threading
import time
from contextlib import ExitStack, suppress
from uuid import uuid4

from acp import PipeAction
from common.vendor_runtime import action_schema, tool
from tts_bootstrap import OutcomeBootstrap

SERVICES = {"speak": "PlayTts", "get_volume": "GetVolume", "set_volume": "SetVolume",
            "interrupt": "StopTtsTraceId"}
DOMAIN = "motus_q1_native_tts"
PLAYBACK_TIMEOUT_S = 120      # no terminal event by then: report an error, never success
REQUEST_TIMEOUT_S = 13
BOOTSTRAP_WAIT_S = 24
SPEAK_REQUEST_TIMEOUT_S = 37
MAX_PLAYING = 16
PRIORITY_LEVEL = 6
# ERROR and NOT_INQUE are failures when the firmware echoes our domain and trace.
# The raw topic collapses successful playback and interruption into STOP.
FAILURE_STATES = (5, 7)
STOPPING = ("interrupt", "interrupt_all")
COMPLETION_TOPIC = "/motus/q1/tts_outcomes"
COMPLETION_STALE_S = 2


def failure(code, message, uncertain=False, **extra):
    return {"ret": 1, "error": code, "message": message, "execution_uncertain": uncertain, **extra}


class SpeechAction(PipeAction):
    """A sentence accepted by the firmware, awaiting its terminal status."""


def _payload(action, args):
    """Validate the public arguments of *action*; return the IPC payload."""
    if not isinstance(args, dict):
        raise ValueError("arguments must be an object")
    if action == "speak":
        text, interrupt = args.get("text"), args.get("interrupt", False)
        if not isinstance(text, str) or not text.strip() or len(text) > 4096:
            raise ValueError("text must contain 1–4096 characters, including non-whitespace")
        if type(interrupt) is not bool:
            raise ValueError("interrupt must be boolean")
        return {"text": text, "interrupt": interrupt}
    if action == "set_volume":
        volume = args.get("volume")
        if type(volume) is not int or not 0 <= volume <= 100:
            raise ValueError("volume must be an integer between 0 and 100")
        return {"volume": volume}
    if action == "interrupt":
        trace = args.get("trace_id")
        if not isinstance(trace, str) or not trace.strip() or len(trace) > 128:
            raise ValueError("trace_id must be a non-empty string of at most 128 characters")
        return {"trace_id": trace}
    return {}


class NativeTtsCard:
    PREFIX = "tts"

    def __init__(self, link):
        self.link, self._lock, self._cancelled = link, threading.Lock(), threading.Event()

    def get_tool(self):
        schema = action_schema({
            "speak": (["text", "interrupt"], "播报；interrupt=true 抢占同优先级旧播报。"),
            "get_volume": ([], "读取音量。"),
            "set_volume": (["volume"], "设置音量。"),
            "interrupt": (["trace_id"], "停止本卡发出的指定句子。"),
            "interrupt_all": ([], "停止本卡发出的全部播报。"),
        }, {"text": {"type": "string", "minLength": 1, "maxLength": 4096},
            "interrupt": {"type": "boolean", "default": False},
            "trace_id": {"type": "string", "minLength": 1, "maxLength": 128},
            "volume": {"type": "integer", "minimum": 0, "maximum": 100}})
        schema.update({
            "x-resource": "mouth",
            "x-completion": {"actions": ["speak"], "timeout": PLAYBACK_TIMEOUT_S + 20},
            "x-hooks": {"on_notify": {"action": "speak"},
                        "on_interrupt_speak": {"action": "interrupt_all"},
                        "on_interrupt_all": {"action": "interrupt_all"}},
            "allOf": [{"if": {"properties": {"action": {"const": "interrupt"}}, "required": ["action"]},
                       "then": {"required": ["trace_id"]}}],
        })
        return tool("tts", "actuator", "Q1 原生语音播报、音量与按句打断；播完才报告完成。", schema)

    def response_sent(self, action_id):
        if isinstance(action_id, SpeechAction):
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
        if action not in (*SERVICES, "interrupt_all"):
            return None
        payload = _payload(action, args)
        # A stopped card refuses new speech but can still silence what it said.
        with self._lock:
            cancelled = None if action in STOPPING else self._cancelled
        if cancelled is not None and cancelled.is_set():
            return failure("stopped", "Start this card before calling it")
        if action != "speak":
            return self._request(action, payload, cancelled)
        with ExitStack() as cleanup:
            receiver, writer = self.link.mp.Pipe(duplex=False)
            cleanup.callback(receiver.close)
            cleanup.callback(writer.close)
            trace = "q1-tts-" + uuid4().hex
            result = self._request(action, {**payload, "_trace": trace, "_completion": writer}, cancelled)
            if result["ret"] == 0 or result.get("execution_uncertain"):
                # The child holds its own copy of the writer; ours must close so
                # the reader sees EOF if the child dies.
                writer.close()
                cleanup.pop_all()
                result["action_id"] = SpeechAction(trace, receiver, self.PREFIX, "speak")
            return result

    def _request(self, action, payload, cancelled):
        timeout = SPEAK_REQUEST_TIMEOUT_S if action == "speak" else REQUEST_TIMEOUT_S
        result = self.link.request("tts", (action, payload), timeout, cancelled=cancelled)
        if "ret" in result:
            return result
        return failure(result["state"], result["message"], result["state"] == "unknown")


class TtsSession:
    """Child-side speech requests; ticked from the vendor link's ROS timer."""

    def __init__(self, node, send):
        from aimdk_msgs import srv
        from aimdk_msgs.msg import TtsStatus
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        self.node, self.send = node, send
        self.pending = {}   # rid -> {"action", "args", "future", "deadline", "until"}
        self.playing = {}   # trace -> (completion writer, expiry)
        self.clients = {action: node.create_client(getattr(srv, name), "/aimdk_5Fmsgs/srv/" + name)
                        for action, name in SERVICES.items()}
        self.outcomes_seen = float("-inf")
        self.bootstrap = OutcomeBootstrap()
        node.create_subscription(String, COMPLETION_TOPIC, self.observe_outcomes, 1)
        node.create_subscription(TtsStatus, "/interaction/tts_status", self.observe, qos_profile_sensor_data)

    # -- playback --------------------------------------------------------------

    def ended(self, trace, state, message=""):
        item = self.playing.pop(trace, None)
        if item is not None:
            with item[0] as writer, suppress(BrokenPipeError, OSError):
                writer.send({"state": state, "trace_id": trace, "message": message,
                             "execution_confirmed": state in ("completed", "stopped")})

    def observe(self, msg):
        if msg.domain == DOMAIN and msg.tts_status.value in FAILURE_STATES:
            self.ended(msg.trace_id, "failed", msg.error_message)

    def observe_outcomes(self, msg):
        try:
            outcomes = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(outcomes, dict) or self.node.count_publishers(COMPLETION_TOPIC) != 1:
            return
        self.outcomes_seen = time.monotonic()
        for trace in self.playing.keys() & outcomes.keys():
            state = outcomes[trace]
            if state in ("completed", "stopped"):
                self.ended(trace, state)

    def outcomes_ready(self, now):
        return (now - self.outcomes_seen <= COMPLETION_STALE_S and
                self.node.count_publishers(COMPLETION_TOPIC) == 1)

    def _can_speak(self, now, start=False):
        ready = self.outcomes_ready(now)
        heartbeat = self.outcomes_seen if ready else float("-inf")
        # An installer must never restart the bridge while it owes a terminal result.
        may_repair = start and all(expiry == float("inf") for _, expiry in self.playing.values())
        return self.bootstrap.prepare(now, heartbeat, may_repair) and ready

    def close(self):
        for trace in list(self.playing):
            self.ended(trace, "failed", "厂家连接关闭，无法确认播报结束")

    # -- requests --------------------------------------------------------------

    def handle(self, rid, payload, deadline):
        action, args = payload
        args = dict(args)   # IPC is private; the card validated the public arguments.
        if action in STOPPING:
            targets = list(self.playing) if action == "interrupt_all" else [args["trace_id"]]
            if any(trace not in self.playing for trace in targets):
                self.send(("reply", rid, failure("unknown_trace", "指定 trace 不属于本卡当前播报")))
                return
            # A sentence that has not reached the firmware yet is simply dropped.
            for key, item in list(self.pending.items()):
                if item["action"] == "speak" and item["future"] is None and item["args"].get("trace") in targets:
                    self.finish(key, failure("cancelled", "未发送的播报已取消"))
            action, args["targets"] = "interrupt", [trace for trace in targets if trace in self.playing]
            if not args["targets"]:
                self.send(("reply", rid, {"ret": 0, "state": "idle"}))
                return
        trace, completion = args.pop("_trace", None), args.pop("_completion", None)
        if completion is not None:
            self.playing[trace] = (completion, float("inf"))
            args["trace"] = trace
        wait = BOOTSTRAP_WAIT_S if action == "speak" and self.bootstrap.enabled else 5
        self.pending[rid] = {"action": action, "args": args, "future": None,
                             "deadline": deadline, "until": min(deadline, time.monotonic() + wait)}
        if completion is not None and len(self.playing) > MAX_PLAYING:
            self.finish(rid, failure("busy", "播报任务过多，未发送"))

    def finish(self, rid, result):
        item = self.pending.pop(rid)
        if item["action"] == "speak" and result.get("ret") and not result.get("execution_uncertain"):
            self.ended(item["args"].get("trace"), "failed", result.get("message", "未发送"))
        future = item["future"]
        if future is not None and not future.done():
            with suppress(Exception):   # cleanup must not lose the original reply
                future.cancel()
                self.clients[item["action"]].remove_pending_request(future)
        self.send(("reply", rid, result))

    def cancel(self, rid):
        if rid in self.pending:
            self.finish(rid, failure("cancelled", "本地等待取消，不保证已受理播报停止",
                                     self.pending[rid]["future"] is not None))

    def tick(self):
        now = time.monotonic()
        for trace, (_, expiry) in list(self.playing.items()):
            if now >= expiry:
                self.ended(trace, "failed", "未收到真实终态，不报告完成")
        for rid, item in list(self.pending.items()):
            if now >= item["until"]:
                sent = item["future"] is not None
                if not sent and item["action"] == "speak" and not self._can_speak(now):
                    result = failure("completion_unavailable", "Q1 原生播报终态服务未就绪，本次未发送")
                else:
                    result = failure("response_timeout" if sent else "service_unavailable",
                                     "厂家服务超时，不自动重试", sent)
                self.finish(rid, result)
                continue
            try:
                if item["future"] is None:
                    self._call(item, now)
                elif item["future"].done():
                    self._answered(rid, item, now)
            except Exception as exc:
                if rid in self.pending:
                    self.finish(rid, failure("sdk_error", str(exc), item.get("attempted", False)))

    def _call(self, item, now):
        action, args = item["action"], item["args"]
        client = self.clients[action]
        if not client.service_is_ready():
            return
        if action == "speak" and not self._can_speak(now, start=True):
            return
        request = client.srv_type.Request()
        header = request.header if action in ("speak", "interrupt") else request.request
        header.header.stamp = self.node.get_clock().now().to_msg()
        if action == "speak":
            req = request.tts_req
            req.text, req.priority_level.value, req.priority_weight = args["text"], PRIORITY_LEVEL, 0
            req.domain, req.trace_id = DOMAIN, args.get("trace") or "q1-tts-" + uuid4().hex
            req.is_interrupted = args.get("interrupt", False)
            if req.trace_id in self.playing:
                writer, _ = self.playing[req.trace_id]
                self.playing[req.trace_id] = (writer, now + PLAYBACK_TIMEOUT_S)
        elif action == "interrupt":
            request.trace_id = args["targets"][0]
        elif action == "set_volume":
            request.audio_volume = args["volume"]
        item["attempted"] = True   # a send exception can still mean the vendor accepted it
        item["future"], item["until"] = client.call_async(request), min(item["deadline"], now + 8)

    def _answered(self, rid, item, now):
        result = self.result(item["action"], item["args"], item["future"].result())
        targets = item["args"].get("targets")
        if item["action"] == "interrupt" and result["ret"] == 0:
            targets.pop(0)
            if targets:   # the firmware stops one trace per call
                item.update(future=None, until=min(item["deadline"], now + 5))
                return
        self.finish(rid, result)

    @staticmethod
    def result(action, args, response):
        if response is None:
            return failure("empty_response", "厂家无回包，不自动重试", True)
        header = response.header if action in ("speak", "interrupt") else response.response
        valid = header.header.code == 0 and header.status.value in (
            (0, 1) if action in ("speak", "interrupt") else (1,))
        if action == "speak" and not response.tts_resp.is_success:
            return failure("vendor_rejected", response.tts_resp.error_message or header.message, accepted=False)
        if not valid:
            return failure("vendor_error", header.message, action in ("speak", "set_volume"))
        if action == "speak":
            trace = response.tts_resp.trace_id
            if args.get("trace") and trace != args["trace"]:
                return failure("trace_mismatch", header.message, True)
            return {"ret": 0, "text": args["text"], "accepted": True,
                    "completion_level": "vendor_acceptance", "trace_id": trace}
        if action == "interrupt":
            return {"ret": 0, "state": "stop_requested"}
        volume = response.audio_volume
        if not 0 <= volume <= 100 or (action == "set_volume" and volume != args["volume"]):
            return failure("volume_not_applied", "厂家音量回读不符", action == "set_volume", volume=volume)
        return {"ret": 0, "volume": volume}

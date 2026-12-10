"""Q1 native TTS card matching the G1 actuator contract."""
import threading
import uuid

SERVICES = {"speak": "PlayTts", "get_volume": "GetVolume", "set_volume": "SetVolume"}


def failure(code, message, action, **extra):
    return {"ret": 1, "error": code, "message": message,
            "execution_uncertain": action in ("speak", "set_volume"), **extra}


class NativeTtsCard:
    PREFIX = "tts"

    def __init__(self, ros2):
        self.ros2, self._lock, self.node = ros2, threading.Lock(), None

    def get_tool(self):
        return {"name": "tts", "type": "actuator", "multiInstance": False,
                "description": "Q1 native TTS and speaker volume; speech reports vendor acceptance, not playback completion.",
                "inputSchema": {"type": "object", "required": ["action"], "x-resource": "mouth",
                    "properties": {"action": {"type": "string", "enum": list(SERVICES),
                                                "description": "Action to perform"},
                                   "text": {"type": "string", "description": "Text to speak"},
                                   "voice": {"type": ["integer", "string"],
                                             "description": "G1 compatibility only; Q1 has no voice selector"},
                                   "volume": {"type": "integer", "description": "Volume 0-100",
                                              "minimum": 0, "maximum": 100}},
                    "x-action-params": {"speak": {"params": ["text", "voice"], "description": "Speak text"},
                        "get_volume": {"params": [], "description": "Read speaker volume"},
                        "set_volume": {"params": ["volume"], "description": "Set speaker volume 0-100"}},
                    "x-hooks": {"on_notify": {"action": "speak"}}}}

    def start(self):
        with self._lock:
            if self.node:
                return
            from aimdk_msgs import srv
            node = None
            try:
                node = self.ros2.rclpy.create_node("q1_native_tts", context=self.ros2.ctx_robot,
                                                   start_parameter_services=False)
                kinds = {action: getattr(srv, name) for action, name in SERVICES.items()}
                clients = {a: node.create_client(kinds[a], "/aimdk_5Fmsgs/srv/" + s) for a, s in SERVICES.items()}
                self.ros2.executor_robot.add_node(node)
                self._kinds, self.node, self._clients = kinds, node, clients
            except Exception:
                if node:
                    node.destroy_node()
                raise

    def stop(self):
        with self._lock:
            if self.node:
                self.ros2.executor_robot.remove_node(self.node)
                self.node.destroy_node()
                self.node = None

    def dispatch(self, action, args):
        if action == "start":
            self.start()
            return {"state": "ready"}
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action not in SERVICES:
            return None
        if action == "speak" and (not isinstance(args.get("text"), str) or not args["text"].strip()):
            raise ValueError("text must be a non-empty string")
        volume = args.get("volume")
        if action == "set_volume" and (type(volume) is not int or not 0 <= volume <= 100):
            raise ValueError("volume must be an integer between 0 and 100")
        try:
            return self._call(action, args)
        except Exception as exc:
            return failure("sdk_error", type(exc).__name__ + ": " + str(exc), action)

    def _call(self, action, args):
        with self._lock:
            if not self.node:
                return failure("stopped", "Start this card before calling it", action, execution_uncertain=False)
            client = self._clients[action]
            if not client.wait_for_service(timeout_sec=5):
                return failure("service_unavailable", "Q1 vendor service was not discovered", action,
                               execution_uncertain=False)
            request, stamp = self._kinds[action].Request(), self.node.get_clock().now().to_msg()
            if action == "speak":
                request.header.header.stamp, req = stamp, request.tts_req
                req.text, req.priority_level.value, req.priority_weight = args["text"], 6, 0
                req.domain, req.trace_id, req.is_interrupted = "motus_q1_native_tts", "q1-tts-" + uuid.uuid4().hex, False
            else:
                request.request.header.stamp = stamp
                if action == "set_volume":
                    request.audio_volume = args["volume"]
            future = client.call_async(request)
            done = threading.Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(8):
                future.cancel()
                return failure("response_timeout", "Q1 request timed out; it will not be retried", action)
            response = future.result()
            if response is None:
                return failure("empty_response", "Q1 returned no response; request will not be retried", action)
            if action == "speak":
                result, header = response.tts_resp, response.header
                if not result.is_success:
                    return failure("vendor_rejected", result.error_message or header.message or "Q1 rejected speech",
                                   action, execution_uncertain=False, accepted=False)
                if header.status.value not in (0, 1) or header.header.code != 0:
                    return failure("inconsistent_vendor_response", "Q1 speech status is inconsistent; do not retry", action)
                return {"ret": 0, "text": args["text"], "accepted": True, "completion_level": "vendor_acceptance"}
            result = response.response
            if result.status.value != 1 or result.header.code != 0:
                return failure("vendor_error", result.message or "Q1 volume service failed", action)
            volume = response.audio_volume
            if not 0 <= volume <= 100 or (action == "set_volume" and volume != args["volume"]):
                return failure("volume_not_applied", "Q1 reported an unexpected volume", action, volume=volume)
            return {"ret": 0, "volume": volume}

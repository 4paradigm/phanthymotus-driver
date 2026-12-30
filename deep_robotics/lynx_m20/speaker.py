"""Opt-in HIKMICRO playback from the isolated Core audio subscription."""

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.audio_common import AudioActions, public_error, FORMAT, MESSAGE_TYPE

# The older Core file player uses a different label for the same byte layout.
_PCM_FORMATS = frozenset((FORMAT, "pcm_16k_16bit_mono"))
# perception/plugins/tts.py::_publish_eof ends an utterance, not the subscription.
AUDIO_EOF_MAGIC = b"\x01\x00\xff\xff" * 2


class HikvisionSpeakerPlugin(AudioActions):
    PREFIX = "speaker"

    def __init__(self, nodes, audio):
        super().__init__(audio, "tx")
        self.nodes = nodes
        self._volume = 100
        self._output = self._new_output() if audio is not None else None
        self.subscription = self.topic = None
        self.dropped = self._generation = self._bridge_drop_start = 0

    def _new_output(self):
        from deep_robotics.lynx_m20.hikvision_playback import Playback
        return Playback(lambda: self._volume)

    def get_tool(self):
        schema = action_schema({
            "start": (["input_topic"], "Start playback on the connected topic. Without a connection, report status."),
            "stop": ([], "Stop playback"),
            "info": ([], "Playback status"),
            "set_volume": (["volume"], "Set the speaker card playback volume."),
            "get_volume": ([], "View the current playback volume."),
        }, {
            "input_topic": {"type": "string"},
            "volume": {"type": "integer", "title": "Volume (%)", "minimum": 0, "maximum": 100,
                       "description": "Software gain. 0 mutes playback. 100 preserves the source level."},
        })
        schema["x-resource"] = ["mouth", "two_way_audio"]
        # Topic change (~86 s) plus two full close/restore/readback attempts.
        schema["x-completion"] = {"actions": ["start", "stop"], "timeout": 120}
        schema["properties"]["action"]["oneOf"] = [
            {"const": name, "title": "Status" if name == "info" else name.replace("_", " ").title()}
            for name in schema["properties"]["action"]["enum"]
        ]
        return tool(self.PREFIX, "actuator", "Plays connected audio with software volume control.",
                    schema, topic_in=[{"format": FORMAT, "message_type": MESSAGE_TYPE}])

    def _bridge_fault(self):
        fault = getattr(getattr(self.nodes, "core", None), "audio_subscription_fault", None)
        status = fault() if callable(fault) else False
        return status if type(status) is bool else False

    def _start_action(self, args, cancelled):
        result = self._open(args.get("input_topic"), cancelled)
        if result.get("state") in ("starting", "running", "reconnecting"):
            return {**result, "playback_state": result["state"], "state": "ready"}
        return result

    def dispatch(self, action, args):
        # Core starts unwired Canvas cards without a topic. Leave any existing
        # playback untouched. Explicit invalid topics still fail validation.
        if action == "start" and "input_topic" not in args:
            return super().dispatch("info", args)
        if self.config_error or action not in ("get_volume", "set_volume"):
            return super().dispatch(action, args)
        if action == "set_volume":
            value = args.get("volume")
            if type(value) is not int or not 0 <= value <= 100:
                return {"state": "error", "error": "volume must be an integer from 0 to 100"}
            self._volume = value
        return {"state": "ready", "volume": self._volume}

    def _bridge_drops(self):
        count = getattr(getattr(self.nodes, "core", None), "audio_in_dropped", None)
        if not callable(count):
            return 0
        value = count()
        return int(value) if isinstance(value, (int, float)) else 0

    def _info(self):
        result = self.audio.info("tx")
        return {**result, **self._output.info(), "input_topic": self.topic, "frames_written": result["frames"],
                "volume": self._volume,
                "chunks_rejected": self.dropped,
                "bridge_queue_dropped": max(0, self._bridge_drops() - self._bridge_drop_start),
                "last_error": self.error or result["last_error"],
                "restart_required": self._bridge_fault(),
                "topic_in": [{"topic": self.topic, "format": FORMAT, "message_type": MESSAGE_TYPE}]
                if self.topic else []}

    def _open(self, topic, cancelled=None):
        from deep_robotics.lynx_m20.domain_bridge import valid_audio_topic

        if not valid_audio_topic(topic):
            return {"state": "error", "error": "valid absolute input_topic required"}
        current = self._info()
        if current["state"] in ("starting", "running", "reconnecting") and self.topic == topic:
            return current
        stopped = self.stop(cancel_pending=False)
        if stopped["state"] == "error":
            return stopped
        if self._bridge_fault():
            return {**self._info(), "state": "error", "error": "restart required"}
        self.topic, self.dropped, self.error = topic, 0, None
        self._bridge_drop_start = self._bridge_drops()
        generation = self._generation
        output = self._output = self._new_output()

        def receive(msg):
            if generation != self._generation:
                return
            data = bytes(msg.data)
            if msg.format not in _PCM_FORMATS or not data or len(data) % 2 or len(data) > 6400:
                self.dropped += 1
                return
            if msg.format == FORMAT and data == AUDIO_EOF_MAGIC:
                return
            output.offer(data)

        def failed():
            with self.lock:
                if generation == self._generation:
                    self._unsubscribe()

        try:
            from audio_msgs.msg import AudioChunk
            # Make the bounded playback queue available before DDS can deliver
            # the upstream's initial TTS burst inside subscription setup.
            state = self.audio.start("tx", output.run, cancelled=cancelled, on_failure=failed)["state"]
            if state not in ("starting", "running", "reconnecting") or (cancelled and cancelled.is_set()):
                return self.stop(cancel_pending=False)
            self.subscription = self.nodes.core.create_subscription(AudioChunk, topic, receive, 10)
            return self._info()
        except Exception as exc:
            self.stop(cancel_pending=False)
            self.error = ("core_audio_subscription_unconfirmed_restart_required"
                          if self._bridge_fault() else public_error(exc))
            return {**self._info(), "state": "error"}

    def stop(self, *, cancel_pending=True):
        if cancel_pending:
            self._shutdown()
        if self.config_error:
            return {"state": "idle"}
        with self.lock:
            # AudioSession either cancels before joining (no failure hook)
            # or detaches the failed worker before it can wait for this lock.
            self._generation += 1
            result = self.audio.stop("tx")
            if not self._unsubscribe():
                return {**self._info(), "state": "error"}
            return {**self._info(), "state": result["state"], "last_error": result.get("last_error") or self.error}

    def _unsubscribe(self):
        self.topic = None
        if self.subscription is None:
            return True
        try:
            if self.nodes.core.destroy_subscription(self.subscription) is False:
                raise RuntimeError("subscription release not confirmed")
            return True
        except Exception:
            self.error = "core_subscription_cleanup_unconfirmed"
            return False
        finally:
            self.subscription = None

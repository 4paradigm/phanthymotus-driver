"""Opt-in HIKMICRO playback from the isolated Core audio subscription."""

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.audio_common import ACTIVE, FORMAT, AudioActions, public_error

# The older Core file player uses a different label for the same byte layout.
_PCM_FORMATS = frozenset((FORMAT, "pcm_16k_16bit_mono"))
_UNCONFIRMED = "core_subscription_cleanup_unconfirmed"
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
        self.dropped = self._bridge_drop_start = 0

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
        schema["x-completion"] = {"actions": ["start", "stop"], "timeout": 120}
        return tool(self.PREFIX, "actuator", "Plays connected audio with software volume control.",
                    schema, topic_in=[{"format": FORMAT}])

    def _bridge_fault(self):
        fault = getattr(self.nodes.core, "audio_subscription_fault", None)
        return self.error == _UNCONFIRMED or (callable(fault) and fault() is True)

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
        count = getattr(self.nodes.core, "audio_in_dropped", None)
        value = count() if callable(count) else 0
        return value if isinstance(value, int) else 0

    def _info(self, result=None, *, starting=False):
        result = result or self.audio.info("tx")
        restart = self._bridge_fault()
        if restart:
            result["state"] = "error"
        elif starting and result["state"] in ACTIVE:
            result.update(playback_state=result["state"], state="ready")
        return {**result, **self._output.info(), "input_topic": self.topic, "frames_written": result["frames"],
                "volume": self._volume, "chunks_rejected": self.dropped,
                "bridge_queue_dropped": max(0, self._bridge_drops() - self._bridge_drop_start),
                "restart_required": restart, "last_error": self.error or result["last_error"],
                "topic_in": [{"topic": self.topic, "format": FORMAT}] if self.topic else []}

    def _start_action(self, args, cancelled):
        from deep_robotics.lynx_m20.domain_bridge import valid_audio_topic

        topic = args.get("input_topic")
        if not valid_audio_topic(topic):
            return {"state": "error", "error": "valid absolute input_topic required"}
        current = self._info(starting=True)
        if self.topic == topic and current["state"] == "ready":
            return current
        stopped = self._stop()
        if stopped["state"] == "error":
            return stopped
        self.topic, self.dropped, self.error = topic, 0, None
        self._bridge_drop_start = self._bridge_drops()
        output = self._output = self._new_output()

        def receive(msg):
            if self._output is not output or self.topic is None:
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
                if self._output is output:
                    self._unsubscribe()

        try:
            from audio_msgs.msg import AudioChunk
            # Make the bounded playback queue available before DDS can deliver
            # the upstream's initial TTS burst inside subscription setup.
            state = self.audio.start("tx", output.run, cancelled=cancelled, on_failure=failed)["state"]
            if state not in ACTIVE or cancelled.is_set():
                return self._stop()
            self.subscription = self.nodes.core.create_subscription(AudioChunk, topic, receive, 10)
            return self._info(starting=True)
        except Exception as exc:
            self._stop()
            self.error = ("core_audio_subscription_unconfirmed_restart_required"
                          if self._bridge_fault() else public_error(exc))
            return {**self._info(), "state": "error"}

    def _stop(self):
        self.topic = None
        result = self.audio.stop("tx")
        self._unsubscribe()
        return self._info(result)

    def _unsubscribe(self):
        self.topic = None
        token, self.subscription = self.subscription, None
        if token is None:
            return
        try:
            removed = self.nodes.core.destroy_subscription(token)
        except Exception:
            removed = False
        if removed is not True:
            self.error = _UNCONFIRMED

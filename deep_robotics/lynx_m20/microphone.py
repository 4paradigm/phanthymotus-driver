"""Opt-in HIKMICRO capture for the ordered Core PCM lane."""

import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.audio_common import AudioActions, public_error, FORMAT, FRAME_BYTES, MESSAGE_TYPE

CAPTURE_BYTES = 2 * FRAME_BYTES  # 640 samples, above the Core ASR minimum of 512.


class HikvisionMicrophonePlugin(AudioActions):
    PREFIX = "microphone"

    def __init__(self, nodes, namespace, cfg, audio):
        super().__init__(cfg, audio)
        self.nodes = nodes
        self.topic = f"/{namespace}/lynx_m20/microphone"
        self.publisher = None
        self._partial = bytearray()
        self.partial_frames_dropped = self.capture_chunks = 0

    def prepare_core(self):
        if self.config_error or self.publisher is not None:
            return
        from audio_msgs.msg import AudioChunk
        self.publisher = self.nodes.core.create_publisher(AudioChunk, self.topic, 32, ordered_audio=True)

    def get_tool(self):
        schema = action_schema({
            "start": ([], "Start capture"),
            "stop": ([], "Stop capture"),
            "info": ([], "Capture status"),
        }, {})
        schema["x-completion"] = {"actions": ["start", "stop"], "timeout": 90}
        return tool(self.PREFIX, "sensor", "Opt-in HIKMICRO microphone. Start to publish Core PCM.",
                    schema, topic_out=[{"topic": self.topic, "format": FORMAT, "message_type": MESSAGE_TYPE}])

    def _set_publishing(self, active):
        if self.publisher is not None and self.publisher.set_active(active) is False:
            self.error = "core_publication_unconfirmed"
            return False
        return True

    def _start_action(self, args, cancelled):
        return self._open(cancelled)

    def _info(self):
        result = self.audio.info("rx")
        return {**result, "capture_timestamp_trusted": False,
                "chunk_bytes": CAPTURE_BYTES, "chunk_ms": 40,
                "capture_chunks": self.capture_chunks,
                "partial_frames_dropped": self.partial_frames_dropped,
                "bridge_queue_dropped": getattr(self.publisher, "dropped", lambda: 0)(),
                "bridge_max_queue_wait_ms": getattr(self.publisher, "max_wait_ms", lambda: 0)(),
                "last_error": self.error or result["last_error"],
                "topic_out": self.get_tool()["topic_out"]}

    def _open(self, cancelled=None):
        # Direct use outside the driver factory must also opt in to capture.
        if self.cfg.get("enabled") is not True:
            return {"state": "error", "error": "microphone disabled; explicit authorization required"}
        current = self._info()
        if current["state"] in ("starting", "running", "reconnecting"):
            return {**current, "capture_state": current["state"], "state": "running"}
        self.error = None
        try:
            from audio_msgs.msg import AudioChunk
            if self.publisher is None:
                return {"state": "error", "error": "capture publisher not initialized"}
            if current["state"] == "error":
                self._set_publishing(False)
            self._partial = pending = bytearray()
            self.partial_frames_dropped = self.capture_chunks = 0
            first_at = None
            last_received = None
            def publish(data):
                nonlocal first_at, last_received
                received = time.monotonic()
                # A reconnect can leave one 20 ms wire frame in this accumulator.
                if last_received is not None and received - last_received > .2:
                    self.partial_frames_dropped += len(pending) // FRAME_BYTES
                    pending.clear()
                    first_at = None
                last_received = received
                if not pending:
                    first_at = time.time_ns()
                pending.extend(data)
                if len(pending) < CAPTURE_BYTES:
                    return
                msg = AudioChunk()
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(first_at, 1_000_000_000)
                msg.format, msg.data = FORMAT, bytes(pending)
                pending.clear()
                self.publisher.publish(msg)
                self.capture_chunks += 1

            def failed():
                with self.lock:
                    if self._partial is pending:
                        self._set_publishing(False)
                        self.partial_frames_dropped += len(pending) // FRAME_BYTES
                        pending.clear()

            if not self._set_publishing(True):
                return {**self._info(), "state": "error"}
            state = self.audio.start("rx", publish, cancelled=cancelled, on_failure=failed)["state"]
            if state not in ("starting", "running", "reconnecting"):
                self._set_publishing(False)
                return self._info()
            return {"state": "running", "capture_state": state,
                    "topic_out": self.get_tool()["topic_out"]}
        except Exception as exc:
            self._set_publishing(False)
            self.error = public_error(exc)
            return {**self._info(), "state": "error"}

    def stop(self, *, cancel_pending=True):
        if cancel_pending:
            with self._start_intent_lock:
                self._start_cancel.set()
        if self.config_error:
            return {"state": "idle"}
        with self.lock:
            try:
                confirmed = self._set_publishing(False)
            finally:
                result = self.audio.stop("rx")
            self.partial_frames_dropped += len(self._partial) // FRAME_BYTES
            self._partial.clear()
            if not confirmed:
                return {**self._info(), "state": "error"}
            if self.error == "core_publication_unconfirmed":
                self.error = None
            return {**self._info(), **result}

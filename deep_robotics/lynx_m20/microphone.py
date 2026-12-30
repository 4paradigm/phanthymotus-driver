"""Opt-in HIKMICRO capture for the ordered Core PCM lane."""

from functools import partial
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.audio_common import ACTIVE, FORMAT, FRAME_BYTES, AudioActions, public_error

FIRST_CHUNK_TIMEOUT = 10  # Estimate: one Digest exchange plus a short reconnect allowance.
CAPTURE_BYTES = 2 * FRAME_BYTES  # 640 samples, above the Core ASR minimum of 512.


class HikvisionMicrophonePlugin(AudioActions):
    PREFIX = "microphone"

    def __init__(self, nodes, namespace, audio):
        super().__init__(audio, "rx")
        self.nodes = nodes
        self._output = {"topic": f"/{namespace}/lynx_m20/microphone", "format": FORMAT}
        self.publisher = None
        self._partial = bytearray()
        # First-chunk waits must not block status queries.
        self._counts_lock = threading.Lock()
        self.partial_frames_dropped = self.capture_chunks = 0

    def prepare_core(self):
        if self.config_error or self.publisher is not None:
            return
        from audio_msgs.msg import AudioChunk
        self.publisher = self.nodes.core.create_publisher(AudioChunk, self._output["topic"], 32, ordered_audio=True)

    def get_tool(self):
        schema = action_schema({
            "start": ([], "Start capture"),
            "stop": ([], "Stop capture"),
            "info": ([], "Capture status"),
        }, {})
        schema["x-resource"] = "two_way_audio"
        schema["x-completion"] = {"actions": ["start", "stop"], "timeout": 90}
        return tool(self.PREFIX, "sensor", "Opt-in HIKMICRO microphone. Start to publish Core PCM.",
                    schema, topic_out=[self._output.copy()])

    def _set_publishing(self, active):
        if self.publisher is not None and self.publisher.set_active(active) is False:
            self.error = "core_publication_unconfirmed"
            return False
        return True

    def _info(self, result=None):
        result = result or self.audio.info("rx")
        with self._counts_lock:
            captured, dropped = self.capture_chunks, self.partial_frames_dropped
        if result["state"] == "running" and not captured:
            result["state"] = "starting"
        if self.error and result["state"] == "idle":
            result["state"] = "error"
        publisher = self.publisher
        return {**result, "capture_timestamp_trusted": False,
                "chunk_bytes": CAPTURE_BYTES, "chunk_ms": 40,
                "capture_chunks": captured, "partial_frames_dropped": dropped,
                "bridge_queue_dropped": publisher.dropped() if publisher is not None else 0,
                "bridge_queue_expired": publisher.expired() if publisher is not None else 0,
                "bridge_max_queue_wait_ms": publisher.max_wait_ms() if publisher is not None else 0,
                "bridge_max_lock_wait_ms": publisher.max_lock_wait_ms() if publisher is not None else 0,
                "last_error": result["last_error"] or self.error,
                "topic_out": [self._output.copy()]}

    def _drop_partial(self, pending):
        with self._counts_lock:
            self.partial_frames_dropped += len(pending) // FRAME_BYTES
        pending.clear()

    def _start_action(self, _args, cancelled):
        current = self._info()
        if current["state"] in ACTIVE:
            return current
        if current.get("closing") or current["state"] == "stopping":
            return {**current, "state": "error", "error": "audio channel closing"}
        self.error = None
        try:
            from audio_msgs.msg import AudioChunk
            from deep_robotics.lynx_m20.hikvision_capture import capture
            if self.publisher is None:
                return {"state": "error", "error": "capture publisher not initialized"}
            if current["state"] == "error" and not self._set_publishing(False):
                return {**self._info(), "state": "error"}
            self._partial = pending = bytearray()
            with self._counts_lock:
                self.partial_frames_dropped = self.capture_chunks = 0
            last_received = None

            def publish(data):
                nonlocal last_received
                received = time.monotonic()
                # A reconnect can leave one 20 ms wire frame in this accumulator.
                if pending and received - last_received > .2:
                    self._drop_partial(pending)
                last_received = received
                pending.extend(data)
                if len(pending) < CAPTURE_BYTES:
                    return
                # ISAPI supplies no capture time. Leave the stamp zero so ASR treats it as untrusted.
                msg = AudioChunk()
                msg.format, msg.data = FORMAT, bytes(pending)
                pending.clear()
                if self.publisher.publish(msg) is not False:
                    with self._counts_lock:
                        self.capture_chunks += 1

            def failed():
                with self.lock:
                    if self._partial is pending:
                        self._set_publishing(False)
                        self._drop_partial(pending)

            if not self._set_publishing(True):
                return {**self._info(), "state": "error"}
            self.audio.start("rx", partial(capture, publish), cancelled=cancelled, on_failure=failed)
            deadline = time.monotonic() + FIRST_CHUNK_TIMEOUT
            while True:
                result = self._info()
                if result["state"] == "running":  # _info also checks delivery of the first chunk.
                    return {"state": "running", "topic_out": result["topic_out"]}
                if result["state"] not in ACTIVE:
                    if not self._set_publishing(False) or result["state"] == "stopping" or result["session_error"]:
                        return {**self._info(), "state": "error"}
                    return result
                if cancelled.wait(.02):
                    # Driver stop already cancelled the worker and will join it after we release the card lock.
                    if self.audio.driver_stopped.is_set():
                        return {"state": "error", "error": "Driver is stopping"}
                    return self._stop()
                if time.monotonic() >= deadline:
                    stopped = self._stop()
                    self.error = stopped.get("last_error") or "first audio chunk timed out"
                    return {**stopped, "state": "error", "last_error": self.error}
        except Exception as exc:
            self._set_publishing(False)
            self.error = public_error(exc)
            return {**self._info(), "state": "error"}

    def _stop(self):
        try:
            confirmed = self._set_publishing(False)
        finally:
            result = self.audio.stop("rx")
        # A timed-out worker can still hold its accumulator. Detach it
        # without clearing a live buffer or counting an unconfirmed drop.
        if result.get("last_error") != "worker_stop_timeout":
            self._drop_partial(self._partial)
        self._partial = bytearray()
        if confirmed and result["state"] == "idle":
            self.error = None
        return self._info(result)

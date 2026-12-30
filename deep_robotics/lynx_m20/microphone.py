"""Opt-in HIKMICRO capture for the ordered Core PCM lane."""

from functools import partial
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.audio_common import AudioActions, public_error, FORMAT, FRAME_BYTES, MESSAGE_TYPE

FIRST_CHUNK_TIMEOUT = 10  # Estimate: one Digest exchange plus a short reconnect allowance.
CAPTURE_BYTES = 2 * FRAME_BYTES  # 640 samples, above the Core ASR minimum of 512.


class HikvisionMicrophonePlugin(AudioActions):
    PREFIX = "microphone"

    def __init__(self, nodes, namespace, audio):
        super().__init__(audio, "rx")
        self.nodes = nodes
        self._output = {"topic": f"/{namespace}/lynx_m20/microphone",
                        "format": FORMAT, "message_type": MESSAGE_TYPE}
        self.publisher = None
        self._partial = bytearray()
        # Start waits for the worker while holding the lifecycle lock. Keep
        # status snapshots independent of that lock and of blocking I/O.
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
        # Core registers pending sensor IDs for conflicting actuators, but
        # sensors do not wait on that barrier. AudioSession owns the channel.
        schema["x-resource"] = "two_way_audio"
        schema["x-completion"] = {"actions": ["start", "stop"], "timeout": 90}
        return tool(self.PREFIX, "sensor", "Opt-in HIKMICRO microphone. Start to publish Core PCM.",
                    schema, topic_out=[self._output.copy()])

    def _set_publishing(self, active):
        if self.publisher is not None and self.publisher.set_active(active) is False:
            self.error = "core_publication_unconfirmed"
            return False
        return True

    def _start_action(self, args, cancelled):
        return self._open(cancelled)

    def _info(self):
        result = self.audio.info("rx")
        with self._counts_lock:
            captured, dropped = self.capture_chunks, self.partial_frames_dropped
        if result["state"] == "running" and not captured:
            result["state"] = "starting"
        publisher = self.publisher
        return {**result, "capture_timestamp_trusted": False,
                "chunk_bytes": CAPTURE_BYTES, "chunk_ms": 40,
                "capture_chunks": captured, "partial_frames_dropped": dropped,
                "bridge_queue_dropped": publisher.dropped() if publisher is not None else 0,
                "bridge_queue_expired": publisher.expired() if publisher is not None else 0,
                "bridge_max_queue_wait_ms": publisher.max_wait_ms() if publisher is not None else 0,
                "last_error": self.error or result["last_error"],
                "topic_out": [self._output.copy()]}

    def _drop_partial(self, pending):
        with self._counts_lock:
            self.partial_frames_dropped += len(pending) // FRAME_BYTES
        pending.clear()

    def _open(self, cancelled):
        current = self._info()
        if current["state"] in ("starting", "running", "reconnecting"):
            return current
        if current.get("closing") or current["state"] == "stopping":
            return {**current, "state": "error", "error": "audio channel closing"}
        self.error = None
        try:
            from audio_msgs.msg import AudioChunk
            from deep_robotics.lynx_m20.hikvision_capture import capture
            if self.publisher is None:
                return {"state": "error", "error": "capture publisher not initialized"}
            if current["state"] == "error":
                self._set_publishing(False)
            self._partial = pending = bytearray()
            with self._counts_lock:
                self.partial_frames_dropped = self.capture_chunks = 0
            first_at = None
            last_received = None
            def publish(data):
                nonlocal first_at, last_received
                received = time.monotonic()
                # A reconnect can leave one 20 ms wire frame in this accumulator.
                if last_received is not None and received - last_received > .2:
                    self._drop_partial(pending)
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
            transfer = partial(capture, publish)
            state = self.audio.start("rx", transfer, cancelled=cancelled, on_failure=failed)["state"]
            deadline = time.monotonic() + FIRST_CHUNK_TIMEOUT
            while state in ("starting", "running", "reconnecting"):
                with self._counts_lock:
                    if state == "running" and self.capture_chunks:
                        return {"state": "running", "topic_out": [self._output.copy()]}
                # A wire frame is 20 ms. Stop must interrupt even a silent input.
                if cancelled.wait(.02):
                    return self.stop(cancel_pending=False)
                if time.monotonic() >= deadline:
                    stopped = self.stop(cancel_pending=False)
                    self.error = stopped.get("last_error") or "first audio chunk timed out"
                    return {**stopped, "state": "error", "last_error": self.error}
                state = self.audio.info("rx")["state"]
            self._set_publishing(False)
            result = self._info()
            if result["state"] == "stopping" or result.get("session_error"):
                result["state"] = "error"
            return result
        except Exception as exc:
            self._set_publishing(False)
            self.error = public_error(exc)
            return {**self._info(), "state": "error"}

    def stop(self, *, cancel_pending=True):
        if cancel_pending:
            self._shutdown()
        if self.config_error:
            return {"state": "idle"}
        with self.lock:
            # AudioSession removes a failed worker before its card callback.
            # If stop finds it instead, cancellation suppresses that callback.
            try:
                confirmed = self._set_publishing(False)
            finally:
                result = self.audio.stop("rx")
            # A timed-out worker can still hold its accumulator. Detach it
            # without clearing a live buffer or counting an unconfirmed drop.
            if result.get("last_error") != "worker_stop_timeout":
                self._drop_partial(self._partial)
            self._partial = bytearray()
            if not confirmed:
                return {**self._info(), "state": "error"}
            if result["state"] == "idle":
                self.error = None
            return {**self._info(), **result}

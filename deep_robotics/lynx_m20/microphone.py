"""Opt-in microphone capture for a verified local ALSA device."""
import subprocess
import threading
import time
from common.vendor_runtime import tool, action_schema
from audio_common import FORMAT, MESSAGE_TYPE, FRAME_BYTES, CAPTURE_BYTES, command, close_process

class MicrophonePlugin:
    def __init__(self, nodes, namespace, cfg):
        self.nodes, self.cfg = nodes, cfg
        self.topic = f"/{namespace}/lynx_m20/microphone"
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.process = self.worker = self.publisher = None
        self.frames = 0
        self.last_frame_at = None
        self.error = None
        self.config_error = cfg.get("_config_error")
        self._start_intent_lock = threading.Lock()
        self._start_cancel = threading.Event()

    def prepare_core(self):
        # Register a publisher lane before the isolated DDS bridge is started.
        # No microphone capture or network device access happens here.
        if self.cfg.get("enabled") is True and self.publisher is None:
            from audio_msgs.msg import AudioChunk
            self.publisher = self.nodes.core.create_publisher(AudioChunk, self.topic, 32)

    def get_tool(self):
        return tool("microphone", "sensor", "Optional configured ALSA microphone; capture starts only on explicit start.", action_schema({"start":([], "Start capture"),"stop":([], "Stop capture"),"info":([], "Capture status")},{}), topic_out=[{"topic":self.topic,"format":FORMAT,"message_type":MESSAGE_TYPE}])

    def _set_publishing(self, active):
        set_active = getattr(self.publisher, "set_active", None)
        if set_active is not None:
            set_active(active)

    def start(self):
        pass

    def _info(self):
        running = self.worker is not None and self.worker.is_alive() and self.process is not None and self.process.poll() is None and not self.cancel.is_set()
        state = "error" if self.config_error else ("running" if running else "idle")
        return {"state":state, "frames":self.frames,
                "last_frame_at":self.last_frame_at, "capture_timestamp_trusted":False,
                "last_error":self.error or self.config_error, "topic_out":self.get_tool()["topic_out"]}

    def _capture(self, process):
        from audio_msgs.msg import AudioChunk
        buffer = bytearray()
        try:
            while not self.cancel.is_set():
                chunk = process.stdout.read(CAPTURE_BYTES-len(buffer))
                if not chunk:
                    if not self.cancel.is_set(): self.error = "capture ended"
                    break
                buffer.extend(chunk)
                if len(buffer) != CAPTURE_BYTES: continue
                if self.cancel.is_set(): break
                msg = AudioChunk()
                now = time.time_ns()
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 1_000_000_000)
                msg.format, msg.data = FORMAT, bytes(buffer)
                self.publisher.publish(msg)
                self.frames += 1
                self.last_frame_at = now / 1e9
                buffer.clear()
        except (OSError, ValueError, RuntimeError):
            if not self.cancel.is_set(): self.error = "capture failed"
        finally:
            if process.poll() is None and not self.cancel.is_set():
                process.terminate()

    def _open(self, cancelled=None):
        with self.lock:
            if self.config_error:
                return {"state":"error", "error":self.config_error}
            if self._info()["state"] == "running": return self._info()
            if self.cfg.get("enabled") is not True:
                return {"state":"error","error":"microphone disabled; verify hardware and configure local ALSA device"}
            self.stop(cancel_pending=False)
            try:
                argv = command("arecord", self.cfg.get("device"))
                from audio_msgs.msg import AudioChunk
                if self.publisher is None:
                    self.publisher = self.nodes.core.create_publisher(AudioChunk, self.topic, 32)
                process = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
            except (OSError, ValueError, ImportError) as exc:
                return {"state":"error", "error":str(exc)}
            self.process = process
            self._set_publishing(True)
            self.cancel.clear()
            self.frames, self.last_frame_at, self.error = 0, None, None
            self.worker = threading.Thread(target=self._capture,args=(process,),daemon=True)
            self.worker.start()
            return self._info()

    def stop(self, *, cancel_pending=True):
        if cancel_pending:
            with self._start_intent_lock:
                self._start_cancel.set()
        with self.lock:
            self.cancel.set()
            self._set_publishing(False)
            close_process(self.process)
            if self.worker:
                self.worker.join(2)
                if self.worker.is_alive(): raise RuntimeError("capture worker has not stopped")
            self.worker = self.process = None
            return self._info()

    def dispatch(self, action, args):
        cancelled = None
        with self._start_intent_lock:
            if action == "stop":
                self._start_cancel.set()
            elif action == "start":
                self._start_cancel.set()
                self._start_cancel = cancelled = threading.Event()
        with self.lock:
            if cancelled is not None and cancelled.is_set():
                return self._info()

            if action == "start": return self._open(cancelled)
            if action == "stop": return self.stop()
            if action in ("info","microphone"): return self._info()
        return None


class HikvisionMicrophonePlugin(MicrophonePlugin):
    """Existing microphone Card contract with the shared HIKMICRO backend."""

    def __init__(self, nodes, namespace, cfg, audio):
        super().__init__(nodes, namespace, cfg)
        self.audio = audio
        self._partial = bytearray()
        self.partial_frames_dropped = self.capture_chunks = 0

    def get_tool(self):
        result = super().get_tool()
        result["description"] = "Opt-in HIKMICRO microphone; publishes Core PCM only after explicit capture start."
        return result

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
        if self.cfg.get("enabled") is not True:
            return {"state": "error", "error": "microphone disabled; explicit authorization required"}
        current = self._info()
        if current["state"] in ("starting", "running", "reconnecting"):
            return {**current, "capture_state": current["state"], "state": "running"}
        self.error = None
        try:
            from audio_msgs.msg import AudioChunk
            if self.publisher is None:
                self.publisher = self.nodes.core.create_publisher(AudioChunk, self.topic, 32)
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
            self._set_publishing(True)
            state = self.audio.start("rx", publish, cancelled=cancelled)["state"]
            if state not in ("starting", "running", "reconnecting"):
                self._set_publishing(False)
                return self._info()
            return {"state": "running", "capture_state": state,
                    "topic_out": self.get_tool()["topic_out"]}
        except Exception as exc:
            self._set_publishing(False)
            self.error = type(exc).__name__
            return {**self._info(), "state": "error"}

    def stop(self, *, cancel_pending=True):
        if cancel_pending:
            with self._start_intent_lock:
                self._start_cancel.set()
        with self.lock:
            self._set_publishing(False)
            result = self.audio.stop("rx")
            self.partial_frames_dropped += len(self._partial) // FRAME_BYTES
            self._partial.clear()
            return {**self._info(), "state": result["state"]}


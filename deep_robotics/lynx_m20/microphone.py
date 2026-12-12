"""Opt-in microphone capture for a verified local ALSA device."""
import subprocess
import threading
import time
from common.vendor_runtime import tool, action_schema
from audio_common import FORMAT, MESSAGE_TYPE, FRAME_BYTES, command, close_process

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

    def prepare_core(self):
        # Register a publisher lane before the isolated DDS bridge is started.
        # No microphone capture or network device access happens here.
        if self.cfg.get("enabled") is True and self.publisher is None:
            from audio_msgs.msg import AudioChunk
            self.publisher = self.nodes.core.create_publisher(AudioChunk, self.topic, 4)

    def get_tool(self):
        return tool("microphone", "sensor", "Optional configured ALSA microphone; capture starts only on explicit start.", action_schema({"start":([], "Start capture"),"stop":([], "Stop capture"),"info":([], "Capture status")},{}), topic_out=[{"topic":self.topic,"format":FORMAT,"message_type":MESSAGE_TYPE}])

    def start(self):
        pass

    def _info(self):
        running = self.worker is not None and self.worker.is_alive() and self.process is not None and self.process.poll() is None and not self.cancel.is_set()
        return {"state":"running" if running else "idle", "frames":self.frames,
                "last_frame_at":self.last_frame_at, "capture_timestamp_trusted":False,
                "last_error":self.error, "topic_out":self.get_tool()["topic_out"]}

    def _capture(self, process):
        from audio_msgs.msg import AudioChunk
        buffer = bytearray()
        try:
            while not self.cancel.is_set():
                chunk = process.stdout.read(FRAME_BYTES-len(buffer))
                if not chunk:
                    if not self.cancel.is_set(): self.error = "capture ended"
                    break
                buffer.extend(chunk)
                if len(buffer) != FRAME_BYTES: continue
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

    def _open(self):
        with self.lock:
            if self._info()["state"] == "running": return self._info()
            if self.cfg.get("enabled") is not True:
                return {"state":"error","error":"microphone disabled; verify hardware and configure local ALSA device"}
            self.stop()
            try:
                argv = command("arecord", self.cfg.get("device"))
                from audio_msgs.msg import AudioChunk
                if self.publisher is None:
                    self.publisher = self.nodes.core.create_publisher(AudioChunk, self.topic, 4)
                process = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
            except (OSError, ValueError, ImportError) as exc:
                return {"state":"error", "error":str(exc)}
            self.process = process
            self.cancel.clear()
            self.frames, self.last_frame_at, self.error = 0, None, None
            self.worker = threading.Thread(target=self._capture,args=(process,),daemon=True)
            self.worker.start()
            return self._info()

    def stop(self):
        with self.lock:
            self.cancel.set()
            close_process(self.process)
            if self.worker:
                self.worker.join(2)
                if self.worker.is_alive(): raise RuntimeError("capture worker has not stopped")
            self.worker = self.process = None
            return self._info()

    def dispatch(self, action, args):
        with self.lock:
            if action == "start": return self._open()
            if action == "stop": return self.stop()
            if action in ("info","microphone"): return self._info()
        return None


class HikvisionMicrophonePlugin(MicrophonePlugin):
    """Existing microphone Card contract with the shared HIKMICRO backend."""

    def __init__(self, nodes, namespace, cfg, audio):
        super().__init__(nodes, namespace, cfg)
        self.audio = audio

    def get_tool(self):
        result = super().get_tool()
        result["description"] = "Opt-in HIKMICRO microphone; publishes Core PCM only after explicit capture start."
        return result

    def _info(self):
        result = self.audio.info("rx")
        return {**result, "capture_timestamp_trusted": False,
                "last_error": self.error or result["last_error"],
                "topic_out": self.get_tool()["topic_out"]}

    def _open(self):
        if self.cfg.get("enabled") is not True:
            return {"state": "error", "error": "microphone disabled; explicit authorization required"}
        if self._info()["state"] in ("starting", "running"):
            return self._info()
        self.error = None
        try:
            from audio_msgs.msg import AudioChunk
            if self.publisher is None:
                self.publisher = self.nodes.core.create_publisher(AudioChunk, self.topic, 4)
            def publish(data):
                msg = AudioChunk()
                now = time.time_ns()
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 1_000_000_000)
                msg.format, msg.data = FORMAT, data
                self.publisher.publish(msg)
            self.audio.start("rx", publish)
            return self._info()
        except Exception as exc:
            self.error = type(exc).__name__
            return {**self._info(), "state": "error"}

    def stop(self):
        with self.lock:
            result = self.audio.stop("rx")
            return {**self._info(), "state": result["state"]}

"""Opt-in speaker playback using the existing Core PCM audio contract."""
import queue
import re
import subprocess
import threading
from common.vendor_runtime import tool, action_schema
from audio_common import FORMAT, MESSAGE_TYPE, EOF, command, close_process

# Older Core file playback labels the same mono 16 kHz signed LE PCM differently.
_PCM_FORMATS = frozenset((FORMAT, "pcm_16k_16bit_mono"))


class SpeakerPlugin:
    PREFIX = "speaker"

    def __init__(self, nodes, cfg):
        self.nodes, self.cfg = nodes, cfg
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.process = self.worker = self.subscription = self.topic = None
        self.frames = self.dropped = 0
        self.error = None
        self.config_error = cfg.get("_config_error")
        self._start_intent_lock = threading.Lock()
        self._start_cancel = threading.Event()

    def get_tool(self):
        result = tool("speaker","actuator","Optional configured ALSA speaker; plays mono 16 kHz PCM from a connected audio card.", action_schema({"start":(["input_topic"],"Start playback"),"stop":([],"Stop playback"),"info":([],"Playback status")},{"input_topic":{"type":"string"}}), topic_in=[{"format":FORMAT,"message_type":MESSAGE_TYPE}])
        result["inputSchema"]["x-resource"] = "mouth"
        return result

    def start(self):
        pass

    def _bridge_fault(self):
        fault = getattr(getattr(self.nodes, "core", None), "audio_subscription_fault", None)
        status = fault() if callable(fault) else False
        return status if type(status) is bool else False

    def _info(self):
        running = self.worker is not None and self.worker.is_alive() and self.process is not None and self.process.poll() is None and not self.cancel.is_set()
        bridge_fault = self._bridge_fault()
        state = "error" if self.config_error else ("running" if running else "idle")
        return {"state":state,"input_topic":self.topic,
                "frames_written":self.frames,"frames_dropped":self.dropped,"last_error":self.error or self.config_error,
                "bridge_subscription_fault":bridge_fault,
                "restart_required":bridge_fault,
                "topic_in":[{"topic":self.topic,"format":FORMAT,"message_type":MESSAGE_TYPE}]
                if self.topic else []}

    def _play(self, process, pending):
        try:
            while not self.cancel.is_set() and process.poll() is None:
                try: data = pending.get(timeout=0.1)
                except queue.Empty: continue
                if self.cancel.is_set(): break
                view = memoryview(data)
                while view and not self.cancel.is_set():
                    n = process.stdin.write(view)
                    if not n: raise OSError("audio write failed")
                    view = view[n:]
                if not self.cancel.is_set(): self.frames += 1
            if not self.cancel.is_set(): self.error = "playback ended"
        except (OSError, ValueError):
            if not self.cancel.is_set(): self.error = "playback failed"
        finally:
            if process.poll() is None and not self.cancel.is_set():
                process.terminate()

    def _open(self, topic, cancelled=None):
        with self.lock:
            if self.config_error:
                return {"state":"error", "error":self.config_error}
            if self.cfg.get("enabled") is not True:
                return {"state":"error","error":"speaker disabled; verify hardware and configure local ALSA device"}
            if not isinstance(topic,str) or not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+",topic) or "//" in topic or topic.endswith("/"):
                return {"state":"error","error":"valid absolute input_topic required"}
            if self._info()["state"] == "running" and self.topic == topic: return self._info()
            self.stop(cancel_pending=False)
            if cancelled is not None and cancelled.is_set():
                return self._info()
            try:
                argv = command("aplay", self.cfg.get("device"))
                from audio_msgs.msg import AudioChunk
                process = subprocess.Popen(argv,stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,bufsize=0)
            except (OSError, ValueError, ImportError) as exc:
                return {"state":"error","error":str(exc)}
            pending = queue.Queue(maxsize=32)
            self.cancel.clear()
            self.frames, self.dropped, self.error = 0, 0, None
            def receive(msg):
                if self.cancel.is_set() or self.process is not process: return
                data = bytes(msg.data)
                if msg.format not in _PCM_FORMATS or not data or len(data)%2 or len(data)>6400:
                    self.dropped += 1
                    return
                if data == EOF:
                    return
                try: pending.put_nowait(data)
                except queue.Full: self.dropped += 1
            self.process, self.topic = process, topic
            try:
                self.subscription = self.nodes.core.create_subscription(AudioChunk,topic,receive,10)
            except Exception:
                close_process(process)
                self.process = self.topic = None
                self.cancel.set()
                self.error = "core_audio_subscription_failed"
                return {**self._info(), "state":"error"}
            self.worker = threading.Thread(target=self._play,args=(process,pending),daemon=True)
            self.worker.start()
            return self._info()

    def stop(self, *, cancel_pending=True):
        if cancel_pending:
            with self._start_intent_lock:
                self._start_cancel.set()
        with self.lock:
            self.cancel.set()
            subscription_error = None
            if self.subscription is not None:
                try:
                    if self.nodes.core.destroy_subscription(self.subscription) is False:
                        raise RuntimeError("subscription release not confirmed")
                except Exception:
                    subscription_error = "core_subscription_cleanup_unconfirmed"
                finally:
                    self.subscription = None
            close_process(self.process)
            if self.worker:
                self.worker.join(2)
                if self.worker.is_alive(): raise RuntimeError("playback worker has not stopped")
            self.worker = self.process = self.topic = None
            if subscription_error:
                self.error = subscription_error
                return {**self._info(), "state": "error"}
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

            if action == "start":
                result = self._open(args.get("input_topic"), cancelled)
                if result.get("state") in ("starting", "running", "reconnecting"):
                    return {**result, "playback_state": result["state"], "state": "ready"}
                return result
            if action == "stop": return self.stop()
            if action == "info": return self._info()
        return None


class HikvisionSpeakerPlugin(SpeakerPlugin):
    """Existing speaker Card contract with the shared HIKMICRO backend."""

    def __init__(self, nodes, cfg, audio):
        super().__init__(nodes, cfg)
        self.audio = audio
        self._generation = 0
        self._bridge_drop_start = 0

    def get_tool(self):
        result = super().get_tool()
        result["description"] = "播放已连接的音频，可调节扬声器卡片的播放音量。"
        schema = result["inputSchema"]
        schema["description"] = "设置 0–100% 音量。0% 静音，100% 保持原始播放音量。"
        action = schema["properties"]["action"]
        action["enum"].extend(("set_volume", "get_volume"))
        action["oneOf"] = [
            {"const": name, "title": title} for name, title in (
                ("start", "启动"), ("stop", "停止"), ("info", "状态"),
                ("set_volume", "设置音量"), ("get_volume", "读取音量"),
            )
        ]
        schema["properties"]["volume"] = {
            "type": "integer", "title": "音量（%）", "minimum": 0, "maximum": 100,
            "description": "输入 0 到 100 的整数，点击「执行」。播放中也可调整。",
        }
        schema["x-action-params"].update(
            set_volume={"params": ["volume"], "description": "设定扬声器卡片的播放音量。"},
            get_volume={"params": [], "description": "查看当前播放音量。"},
        )
        return result

    def dispatch(self, action, args):
        if action == "get_volume":
            return {"volume": self.audio.get_volume()}
        if action == "set_volume":
            if self.cfg.get("enabled") is not True:
                return {"state": "error", "error": "扬声器未启用"}
            try:
                return {"state": "set", "volume": self.audio.set_volume(args.get("volume"))}
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
        return super().dispatch(action, args)

    def _bridge_drops(self):
        count = getattr(self.nodes.core, "audio_in_dropped", None)
        if not callable(count):
            return 0
        value = count()
        return int(value) if isinstance(value, (int, float)) else 0

    def _info(self):
        result = self.audio.info("tx")
        bridge_fault = self._bridge_fault()
        return {**result, "input_topic": self.topic, "frames_written": result["frames"],
                "volume": self.audio.get_volume(),
                "chunks_rejected": self.dropped + result.get("chunks_rejected", 0),
                "bridge_queue_dropped": self._bridge_drops() - self._bridge_drop_start,
                "playback_confirmed": False, "last_error": self.error or result["last_error"],
                "bridge_subscription_fault": bridge_fault,
                "restart_required": bridge_fault,
                "topic_in": [{"topic": self.topic, "format": FORMAT, "message_type": MESSAGE_TYPE}]
                if self.topic else []}

    def _open(self, topic, cancelled=None):
        if self.cfg.get("enabled") is not True:
            return {"state": "error", "error": "speaker disabled; explicit authorization required"}
        if not isinstance(topic, str) or not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", topic) or "//" in topic or topic.endswith("/"):
            return {"state": "error", "error": "valid absolute input_topic required"}
        current = self._info()
        if current["state"] in ("starting", "running", "reconnecting") and self.topic == topic:
            return current
        stopped = self.stop(cancel_pending=False)
        if stopped["state"] == "error" and (stopped.get("session_error") or stopped.get("last_error") == "worker_stop_timeout"):
            return stopped
        self.topic, self.dropped, self.error = topic, 0, None
        self._bridge_drop_start = self._bridge_drops()
        generation = self._generation

        def receive(msg):
            if generation != self._generation:
                return
            data = bytes(msg.data)
            if msg.format not in _PCM_FORMATS or not data or len(data) % 2 or len(data) > 6400:
                self.dropped += 1
                return
            if data == EOF:
                return
            self.audio.offer(data)
        try:
            from audio_msgs.msg import AudioChunk
            # Make the bounded playback queue available before DDS can deliver
            # the upstream's initial TTS burst inside subscription setup.
            state = self.audio.start("tx", cancelled=cancelled)["state"]
            if state == "idle":
                return self.stop(cancel_pending=False)
            self.subscription = self.nodes.core.create_subscription(AudioChunk, topic, receive, 10)
            return self._info()
        except Exception as exc:
            self.stop()
            self.error = ("core_audio_subscription_unconfirmed_restart_required"
                          if self._bridge_fault() else type(exc).__name__)
            return {**self._info(), "state": "error"}

    def stop(self, *, cancel_pending=True):
        if cancel_pending:
            with self._start_intent_lock:
                self._start_cancel.set()
        with self.lock:
            self._generation += 1
            result = self.audio.stop("tx")
            subscription_error = None
            if self.subscription is not None:
                try:
                    if self.nodes.core.destroy_subscription(self.subscription) is False:
                        raise RuntimeError("subscription release not confirmed")
                except Exception:
                    subscription_error = "core_subscription_cleanup_unconfirmed"
                finally:
                    self.subscription = None
            self.topic = None
            if subscription_error:
                self.error = subscription_error
                return {**self._info(), "state": "error"}
            return {**self._info(), "state": result["state"]}


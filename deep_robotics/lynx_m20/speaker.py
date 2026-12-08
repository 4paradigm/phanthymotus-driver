"""Opt-in speaker playback using the existing Core PCM audio contract."""
import queue
import re
import subprocess
import threading
from common.vendor_runtime import tool, action_schema
from audio_common import FORMAT, MESSAGE_TYPE, EOF, command, close_process

class SpeakerPlugin:
    def __init__(self, nodes, cfg):
        self.nodes, self.cfg = nodes, cfg
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.process = self.worker = self.subscription = self.topic = None
        self.frames = self.dropped = 0
        self.error = None

    def get_tool(self):
        result = tool("speaker","actuator","Optional configured ALSA speaker; plays mono 16 kHz PCM from a connected audio card.", action_schema({"start":(["input_topic"],"Start playback"),"stop":([],"Stop playback"),"info":([],"Playback status")},{"input_topic":{"type":"string"}}), topic_in=[{"format":FORMAT,"message_type":MESSAGE_TYPE}])
        result["inputSchema"]["x-resource"] = "mouth"
        return result

    def start(self):
        pass

    def _info(self):
        running = self.worker is not None and self.worker.is_alive() and self.process is not None and self.process.poll() is None and not self.cancel.is_set()
        return {"state":"running" if running else "idle","input_topic":self.topic,
                "frames_written":self.frames,"frames_dropped":self.dropped,"last_error":self.error}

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

    def _open(self, topic):
        with self.lock:
            if self.cfg.get("enabled") is not True:
                return {"state":"error","error":"speaker disabled; verify hardware and configure local ALSA device"}
            if not isinstance(topic,str) or not re.fullmatch(r"/[A-Za-z_][A-Za-z0-9_/]*",topic) or "//" in topic or topic.endswith("/"):
                return {"state":"error","error":"valid absolute input_topic required"}
            if self._info()["state"] == "running" and self.topic == topic: return self._info()
            self.stop()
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
                if msg.format != FORMAT or not data or data == EOF or len(data)%2 or len(data)>6400:
                    self.dropped += 1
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
                raise
            self.worker = threading.Thread(target=self._play,args=(process,pending),daemon=True)
            self.worker.start()
            return self._info()

    def stop(self):
        with self.lock:
            self.cancel.set()
            if self.subscription is not None:
                self.nodes.core.destroy_subscription(self.subscription)
                self.subscription = None
            close_process(self.process)
            if self.worker:
                self.worker.join(2)
                if self.worker.is_alive(): raise RuntimeError("playback worker has not stopped")
            self.worker = self.process = self.topic = None
            return self._info()

    def dispatch(self, action, args):
        with self.lock:
            if action == "start": return self._open(args.get("input_topic"))
            if action == "stop": return self.stop()
            if action == "info": return self._info()
        return None

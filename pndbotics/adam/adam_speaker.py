"""ReSpeaker Flex speaker card for the Adam Pro head computer."""

import queue
import subprocess
import threading

from audio_msgs.msg import AudioChunk
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from common.vendor_runtime import action_schema, tool


FORMAT = "audio/pcm-16k"
MESSAGE_TYPE = "audio_msgs/msg/AudioChunk"
EOF = b"\x01\x00\xff\xff\x01\x00\xff\xff"
FFMPEG = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin"]


def _terminate(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


class SpeakerPlugin:
    PREFIX = "speaker"

    def __init__(self, config, namespace, executor):
        self.device = config["device"]
        self.executor = executor
        self.node = Node("adam_speaker", namespace=f"/{namespace}" if namespace else "/")
        self.executor.add_node(self.node)
        self.qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.speaker = None
        self.speaker_frames = 0
        self.utterances_played = 0
        self.speaker_error = None
        self.lock = threading.Lock()
        self.playback_lock = threading.Lock()
        self.playback_process = None

    def get_tool(self):
        schema = action_schema({"start": (["input_topic"], "启动音频流"),
                                "stop": ([], "停止音频流"), "info": (["input_topic"], "读取音频流状态")},
                               {"input_topic": {"type": "string", "description": "画布连接的 TTS 音频话题"}})
        schema["x-resource"] = "mouth"
        return tool(self.PREFIX, "actuator", "Adam Pro 扬声器：播放连接的 TTS PCM 音频。", schema,
                    topic_in=self._topic_in())

    @staticmethod
    def _topic_in(topic=None):
        endpoint = {"format": FORMAT, "message_type": MESSAGE_TYPE}
        if topic:
            endpoint["topic"] = topic
        return [endpoint]

    def start(self):
        pass  # The canvas starts each audio card when connected.

    def stop(self):
        with self.lock:
            self._stop_speaker()

    def close(self):
        self.executor.remove_node(self.node)
        self.node.destroy_node()

    def _play(self, pcm_queue, stopped):
        process = None
        try:
            while not stopped.is_set():
                try:
                    pcm = pcm_queue.get(timeout=0.1)
                except queue.Empty:
                    continue
                if pcm == EOF:
                    if process:
                        process.stdin.close()
                        if process.wait(timeout=3):
                            raise RuntimeError(f"ffmpeg playback exited ({process.returncode})")
                        process = None
                        self.utterances_played += 1
                    continue
                if process is None:
                    command = ["-probesize", "32", "-analyzeduration", "0", "-f", "s16le",
                               "-ar", "16000", "-ac", "1", "-i", "pipe:0", "-ac", "2",
                               "-f", "alsa", self.device]
                    with self.playback_lock:
                        if stopped.is_set():
                            return
                        process = subprocess.Popen(FFMPEG + command, stdin=subprocess.PIPE)
                        self.playback_process = process
                process.stdin.write(pcm)
                process.stdin.flush()
                self.speaker_frames += 1
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            if not stopped.is_set():
                self.speaker_error = str(exc)
        finally:
            if process:
                _terminate(process)
                try:
                    process.stdin.close()
                except BrokenPipeError:
                    pass
            with self.playback_lock:
                self.playback_process = None

    def _start_speaker(self, topic):
        if not isinstance(topic, str) or not topic.strip():
            return {"state": "error", "error": "input_topic is required"}
        topic = topic.strip()
        if self.speaker and self.speaker[0] == topic and self.speaker[3].is_alive():
            return {"state": "ready", "input_topic": topic, "topic_in": self._topic_in(topic)}
        self._stop_speaker()
        pcm_queue, stopped = queue.Queue(maxsize=128), threading.Event()

        def receive(msg):
            if msg.format not in (FORMAT, "pcm_16k_16bit_mono") or not msg.data or len(msg.data) % 2:
                return
            try:
                pcm_queue.put_nowait(bytes(msg.data))
            except queue.Full:
                self.speaker_error = "playback queue full; dropped audio"

        subscription = self.node.create_subscription(AudioChunk, topic, receive, self.qos)
        worker = threading.Thread(target=self._play, args=(pcm_queue, stopped), daemon=True)
        self.speaker_frames, self.speaker_error = 0, None
        self.utterances_played = 0
        self.speaker = (topic, subscription, stopped, worker)
        worker.start()
        return {"state": "ready", "input_topic": topic, "topic_in": self._topic_in(topic)}

    def _stop_speaker(self):
        if self.speaker:
            _, subscription, stopped, worker = self.speaker
            self.node.destroy_subscription(subscription)
            stopped.set()
            with self.playback_lock:
                if self.playback_process:
                    _terminate(self.playback_process)
            worker.join()
            self.speaker = None
        return {"state": "idle"}

    def dispatch(self, action, args):
        try:
            with self.lock:
                if action == "start":
                    return self._start_speaker(args.get("input_topic"))
                if action == "stop":
                    return self._stop_speaker()
                if action == "info":
                    configured_topic = args.get("input_topic")
                    topic = configured_topic.strip() if isinstance(configured_topic, str) else ""
                    topic = topic or (self.speaker[0] if self.speaker else None)
                    return {"state": "ready" if self.speaker and self.speaker[3].is_alive() else "idle",
                            "input_topic": topic, "topic_in": self._topic_in(topic),
                            "frames_played": self.speaker_frames, "utterances_played": self.utterances_played,
                            "error": self.speaker_error}
        except (OSError, ValueError) as exc:
            return {"state": "error", "error": str(exc)}
        return None

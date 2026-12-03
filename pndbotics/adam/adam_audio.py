"""ReSpeaker Flex audio cards for the Adam Pro head computer."""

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
FRAME_BYTES = 1024  # 32 ms of mono 16 kHz S16LE
FFMPEG = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin"]


def _tool(name, kind, description, topic):
    speaker = kind == "actuator"
    properties = {"input_topic": {"type": "string", "description": "画布连接的 TTS 音频话题"}} if speaker else {}
    schema = action_schema({"start": (["input_topic"] if speaker else [], "启动音频流"),
                            "stop": ([], "停止音频流"), "info": ([], "读取音频流状态")}, properties)
    if speaker:
        schema["x-resource"] = "mouth"
    return tool(name, kind, description, schema,
                topic_in=[topic] if speaker else None, topic_out=None if speaker else [topic])


def _terminate(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


class AudioPlugin:
    def __init__(self, config, namespace, executor):
        self.device = config["device"]
        self.executor = executor
        self.node = Node("adam_audio", namespace=f"/{namespace}" if namespace else "/")
        self.executor.add_node(self.node)
        self.qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.mic_topic = (f"/{namespace}" if namespace else "") + "/mic/audio"
        self.publisher = self.node.create_publisher(AudioChunk, self.mic_topic, self.qos)
        self.mic = None
        self.mic_frames = 0
        self.mic_error = None
        self.speaker = None
        self.speaker_frames = 0
        self.utterances_played = 0
        self.speaker_error = None
        self.lock = threading.Lock()
        self.playback_lock = threading.Lock()
        self.playback_process = None

    def get_tools(self):
        audio = {"format": FORMAT, "message_type": MESSAGE_TYPE}
        return [
            _tool("mic", "sensor", "Adam Pro 麦克风：输出 16 kHz 单声道 PCM，可连接 ASR。",
                  {**audio, "topic": self.mic_topic}),
            _tool("speaker", "actuator", "Adam Pro 扬声器：播放连接的 TTS PCM 音频。", audio),
        ]

    def start(self):
        pass  # The canvas starts each audio card when connected.

    def stop(self):
        with self.lock:
            self._stop_mic()
            self._stop_speaker()

    def close(self):
        self.executor.remove_node(self.node)
        self.node.destroy_node()

    def _capture(self, process, stopped):
        try:
            with process.stdout:
                while not stopped.is_set():
                    pcm = process.stdout.read(FRAME_BYTES)
                    if len(pcm) != FRAME_BYTES:
                        break
                    msg = AudioChunk()
                    msg.header.stamp = self.node.get_clock().now().to_msg()
                    msg.format, msg.data = FORMAT, pcm
                    self.publisher.publish(msg)
                    self.mic_frames += 1
        finally:
            _terminate(process)
            if not stopped.is_set():
                self.mic_error = f"ffmpeg capture exited ({process.returncode}); see driver logs"

    def _start_mic(self):
        if not self.mic or not self.mic[2].is_alive():
            self._stop_mic()
            # The 6-channel firmware sends processed speech on channel 0.
            command = ["-f", "alsa", "-ar", "16000", "-ac", "6", "-i", self.device,
                       "-af", "pan=mono|c0=c0", "-flush_packets", "1", "-f", "s16le", "pipe:1"]
            process = subprocess.Popen(FFMPEG + command, stdout=subprocess.PIPE)
            stopped = threading.Event()
            worker = threading.Thread(target=self._capture, args=(process, stopped), daemon=True)
            self.mic_frames, self.mic_error = 0, None
            self.mic = (process, stopped, worker)
            worker.start()
        return {"state": "running", "topic_out": self.get_tools()[0]["topic_out"]}

    def _stop_mic(self):
        if self.mic:
            process, stopped, worker = self.mic
            stopped.set()
            _terminate(process)
            worker.join()
            self.mic = None
        return {"state": "idle"}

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
            return {"state": "running", "input_topic": topic}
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
        return {"state": "running", "input_topic": topic}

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
                if args["_tool_name"] == "mic":
                    if action == "start":
                        return self._start_mic()
                    if action == "stop":
                        return self._stop_mic()
                    if action == "info":
                        return {"state": "running" if self.mic and self.mic[2].is_alive() else "idle",
                                "frames": self.mic_frames, "error": self.mic_error,
                                "topic_out": self.get_tools()[0]["topic_out"]}
                else:
                    if action == "start":
                        return self._start_speaker(args.get("input_topic"))
                    if action == "stop":
                        return self._stop_speaker()
                    if action == "info":
                        return {"state": "running" if self.speaker and self.speaker[3].is_alive() else "idle",
                                "input_topic": self.speaker[0] if self.speaker else None,
                                "frames_played": self.speaker_frames, "utterances_played": self.utterances_played,
                                "error": self.speaker_error}
        except (OSError, ValueError) as exc:
            return {"state": "error", "error": str(exc)}
        return None

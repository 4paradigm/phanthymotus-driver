"""ReSpeaker Flex microphone card for the Adam Pro head computer."""

import subprocess
import threading

from audio_msgs.msg import AudioChunk
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from common.vendor_runtime import action_schema, tool


FORMAT = "audio/pcm-16k"
FRAME_BYTES = 1024  # 32 ms of mono 16 kHz S16LE


def _terminate(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


class MicPlugin:
    def __init__(self, config, namespace, executor):
        self.device = config["device"]
        self.executor = executor
        self.node = Node("adam_mic", namespace=f"/{namespace}" if namespace else "/")
        self.executor.add_node(self.node)
        topic = (f"/{namespace}" if namespace else "") + "/mic/audio"
        self.topic_out = [{"topic": topic, "format": FORMAT, "message_type": "audio_msgs/msg/AudioChunk"}]
        qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.node.create_publisher(AudioChunk, topic, qos)
        self.mic = None
        self.frames = 0
        self.error = None
        self.lock = threading.Lock()

    def get_tool(self):
        schema = action_schema({"start": ([], "启动音频流"), "stop": ([], "停止音频流"),
                                "info": ([], "读取音频流状态")}, {})
        return tool("mic", "sensor", "Adam Pro 麦克风：输出 16 kHz 单声道 PCM，可连接 ASR。",
                    schema, topic_out=self.topic_out)

    def start(self):
        pass  # The canvas starts microphone capture when requested.

    def stop(self):
        with self.lock:
            return self._stop_mic()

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
                    self.frames += 1
        finally:
            _terminate(process)
            if not stopped.is_set():
                self.error = f"ffmpeg capture exited ({process.returncode}); see driver logs"

    def _start_mic(self):
        if not self.mic or not self.mic[2].is_alive():
            self._stop_mic()
            # The 6-channel firmware sends processed speech on channel 0.
            command = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin",
                       "-f", "alsa", "-ar", "16000", "-ac", "6", "-i", self.device,
                       "-af", "pan=mono|c0=c0", "-flush_packets", "1", "-f", "s16le", "pipe:1"]
            process = subprocess.Popen(command, stdout=subprocess.PIPE)
            stopped = threading.Event()
            worker = threading.Thread(target=self._capture, args=(process, stopped), daemon=True)
            self.frames, self.error = 0, None
            self.mic = (process, stopped, worker)
            worker.start()
        return {"state": "running", "topic_out": self.topic_out}

    def _stop_mic(self):
        if self.mic:
            process, stopped, worker = self.mic
            stopped.set()
            _terminate(process)
            worker.join()
            self.mic = None
        return {"state": "idle"}

    def dispatch(self, action, _args):
        try:
            with self.lock:
                if action == "start":
                    return self._start_mic()
                if action == "stop":
                    return self._stop_mic()
                if action == "info":
                    return {"state": "running" if self.mic and self.mic[2].is_alive() else "idle",
                            "frames": self.frames, "error": self.error, "topic_out": self.topic_out}
        except OSError as exc:
            return {"state": "error", "error": str(exc)}
        return None

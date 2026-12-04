"""DJI Mic Mini 2 microphone card for the Adam Pro head computer.

The USB-C receiver is plugged into the Jetson in the robot's head and presents
itself as a USB Audio Class capture device; the transmitter links to it
wirelessly.  The card converts whatever the receiver advertises into the
platform's ``audio/pcm-16k`` stream so it can feed ASR directly.
"""

import subprocess
import threading

from audio_msgs.msg import AudioChunk
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from adam_mic_alsa import FRAME_BYTES, OUTPUT_RATE, build_ffmpeg_command, \
    usb_capture_devices
from common.vendor_runtime import action_schema, tool


FORMAT = "audio/pcm-16k"


def _terminate(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


class MicPlugin:
    PREFIX = "mic"

    def __init__(self, config, namespace, executor):
        self.device = config.get("device") or ""
        self.input_rate = int(config.get("input_rate", 48000))
        self.input_channels = int(config.get("input_channels", 2))
        self.channel = int(config.get("channel", 0))
        self.executor = executor
        self.node = Node("adam_mic", namespace=f"/{namespace}" if namespace else "/")
        self.executor.add_node(self.node)
        topic = (f"/{namespace}" if namespace else "") + "/mic/audio"
        self.topic_out = [{"topic": topic, "format": FORMAT,
                           "message_type": "audio_msgs/msg/AudioChunk"}]
        qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.node.create_publisher(AudioChunk, topic, qos)
        self.mic = None
        self.frames = 0
        self.error = None
        self.device_used = None
        self.lock = threading.Lock()

    def get_tool(self):
        schema = action_schema({"start": ([], "启动麦克风音频流"),
                                "stop": ([], "停止麦克风音频流"),
                                "info": ([], "读取麦克风状态")}, {})
        return tool(
            "mic", "sensor",
            "使用DJI Mic Mini 2，输出 16 kHz 单声道 PCM",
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
                self.error = (f"ffmpeg capture exited ({process.returncode}); "
                              f"see driver logs")

    def _start_mic(self):
        if not self.mic or not self.mic[2].is_alive():
            self._stop_mic()
            self.device_used = None
            if not 0 <= self.channel < self.input_channels:
                self.error = (f"plugins.mic.channel={self.channel} is outside "
                              f"input_channels={self.input_channels}")
                return {"state": "error", "error": self.error,
                        "topic_out": self.topic_out}
            candidates = [self.device] if self.device else usb_capture_devices()
            if len(candidates) != 1:
                self.error = ("no USB capture device found; connect the DJI receiver"
                              if not candidates else
                              "multiple USB capture devices found; set plugins.mic.device")
                return {"state": "error", "error": self.error, "candidates": candidates,
                        "topic_out": self.topic_out}
            device = candidates[0]
            command = build_ffmpeg_command(
                device, input_rate=self.input_rate,
                input_channels=self.input_channels, channel=self.channel)
            process = subprocess.Popen(command, stdout=subprocess.PIPE)
            stopped = threading.Event()
            worker = threading.Thread(target=self._capture,
                                      args=(process, stopped), daemon=True)
            self.frames, self.error = 0, None
            self.device_used = device
            self.mic = (process, stopped, worker)
            worker.start()
        return {"state": "running", "device": self.device_used,
                "topic_out": self.topic_out}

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
                    running = bool(self.mic and self.mic[2].is_alive())
                    return {"state": "running" if running else "idle",
                            "frames": self.frames, "error": self.error,
                            "device": self.device_used,
                            "input": {"rate": self.input_rate,
                                      "channels": self.input_channels,
                                      "channel": self.channel,
                                      "output_rate": OUTPUT_RATE},
                            "topic_out": self.topic_out}
        except OSError as exc:
            return {"state": "error", "error": str(exc)}
        return None

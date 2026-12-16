"""Capture the Q1's onboard microphone and publish a Motus audio stream."""
import struct
import time
from threading import Condition, Lock

from pulse_capture import (CHANNELS, PULSE_SOURCE, SAMPLE_RATE, START_TIMEOUT_S,
                           STALL_TIMEOUT_S, PulseCapture, resolve_endpoint, start_parec)

from common.vendor_runtime import action_schema, tool

PCM_FORMAT = "audio/pcm-16k"
CHUNK_SAMPLES = 512
CAPTURE_BYTES = CHUNK_SAMPLES * CHANNELS * 2
_CAPTURE_FRAME = struct.Struct("<8h")
_MONO_CHUNK = struct.Struct(f"<{CHUNK_SAMPLES}h")


def mix_onboard_pcm(pcm):
    # The Q1 SDK uses hardware channels 5 and 6 with 10x gain.
    # Channels 1 and 2 carry speaker loopback.
    return _MONO_CHUNK.pack(*(
        max(-32768, min(32767, ((frame[4] + frame[5]) // 2) * 10))
        for frame in _CAPTURE_FRAME.iter_unpack(pcm)
    ))


class MicCard:
    PREFIX = "mic"

    def __init__(self, namespace, publish, pulse_server, source):
        self.topic_out = [{"topic": f"/{namespace}/mic/audio", "format": PCM_FORMAT}]
        self.publish = publish
        self.pulse_server = pulse_server
        self.source = source
        self.condition = Condition()
        self.start_lock = Lock()
        self.capture = None
        self.start_error = ""
        self.closed = False

    @classmethod
    def from_ros(cls, namespace, ros, config):
        from audio_msgs.msg import AudioChunk
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        node = Node("primebot_q1_mic", context=ros.ctx_core)
        ros.executor_core.add_node(node)
        publisher = node.create_publisher(
            AudioChunk, f"/{namespace}/mic/audio",
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

        def publish(pcm):
            message = AudioChunk()
            message.header.stamp = node.get_clock().now().to_msg()
            message.format = PCM_FORMAT
            message.data = list(pcm)
            publisher.publish(message)

        pulse_server, source = resolve_endpoint(config)
        return cls(namespace, publish, pulse_server, source)

    def get_tool(self):
        schema = action_schema({
            "start": ([], "开始采集 Q1 本体麦克风。"),
            "stop": ([], "停止采集并释放录音连接。"),
            "info": ([], "查看录音状态和已发布的音频块数。"),
        }, {})
        return tool(self.PREFIX, "sensor", "启元 Q1 本体麦克风，输出 16 kHz 单声道 PCM 音频。",
                    schema, topic_out=self.topic_out)

    def start(self):
        # Driver startup registers the card. Only a Canvas start opens the microphone.
        return {"state": "idle"}

    def stop(self):
        with self.condition:
            self.closed = True
        self._stop_capture()

    def dispatch(self, action, args):
        if action == "start":
            with self.start_lock:
                return self._start_capture()
        if action == "stop":
            self._stop_capture()
            with self.condition:
                self.start_error = ""
                return self._info()
        if action == "info":
            with self.condition:
                return self._info()
        return None

    def _start_capture(self):
        with self.condition:
            if self.closed:
                return {"state": "error", "error": "Q1 mic is shutting down"}
            capture = self.capture
            needs_restart = capture is None or bool(self._capture_error())
        if needs_restart:
            self._stop_capture()
            self.start_error = ""
            if not self.pulse_server:
                self.start_error = "Configure Q1_MIC_PULSE_SERVER to point to the Q1 PulseAudio server"
                return self._info()
            try:
                capture = PulseCapture(start_parec(self.pulse_server, self.source), CAPTURE_BYTES,
                                       self._on_chunk, self._on_capture_end, name="q1-mic")
            except (OSError, ValueError) as exc:
                self.start_error = f"Cannot start Q1 PulseAudio capture: {exc}"
                return self._info()
            with self.condition:
                if self.closed:
                    should_stop = True
                else:
                    should_stop = False
                    self.capture = capture
            if should_stop:
                capture.stop()
                return {"state": "error", "error": "Q1 mic is shutting down"}
            capture.start()

        with self.condition:
            received = self.condition.wait_for(
                lambda: self.capture is not capture or capture.chunks or capture.error,
                timeout=START_TIMEOUT_S,
            )
            active = self.capture is capture
            if active and not received:
                self.start_error = "No audio from Q1 PulseAudio; check the server and microphone source"
        if not active:
            return {"state": "idle"}
        if not received:
            self._stop_capture()
        with self.condition:
            return self._info()

    def _stop_capture(self):
        with self.condition:
            capture, self.capture = self.capture, None
            self.condition.notify_all()
        if capture is not None:
            capture.stop()

    def _on_chunk(self, raw_pcm, captured_at_us, capture):
        pcm = mix_onboard_pcm(raw_pcm)
        with self.condition:
            if self.capture is not capture:
                return
            self.publish(pcm)
            self.condition.notify_all()

    def _on_capture_end(self, error, capture):
        with self.condition:
            if self.capture is capture:
                self.capture.error = error
                self.condition.notify_all()

    def _capture_error(self):
        capture = self.capture
        if capture is None:
            return ""
        if capture.error:
            return capture.error
        if capture.last_chunk_at is not None and time.monotonic() - capture.last_chunk_at > STALL_TIMEOUT_S:
            return "Q1 PulseAudio stopped sending audio"
        return ""

    def _info(self):
        capture = self.capture
        error = self.start_error or self._capture_error()
        chunks = capture.chunks if capture else 0
        state = "idle" if capture is None else "running" if chunks else "starting"
        return {
            "state": "error" if error else state,
            "topic_out": self.topic_out,
            "sample_rate_hz": SAMPLE_RATE,
            "channels": 1,
            "chunks_published": chunks,
            **({"error": error} if error else {}),
        }

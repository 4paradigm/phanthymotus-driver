"""Capture the Q1's onboard microphone and publish a Motus audio stream."""
import json
import math
import os
import struct
import time
from subprocess import PIPE, Popen, TimeoutExpired
from threading import Condition, Thread

from common.vendor_runtime import action_schema, tool

PCM_FORMAT = "audio/pcm-16k"
PULSE_SOURCE = "alsa_input.platform-aw89403_sound.pro-input-0"
SAMPLE_RATE = 16_000
CHANNELS = 8
CHUNK_SAMPLES = 512
CAPTURE_BYTES = CHUNK_SAMPLES * CHANNELS * 2
START_TIMEOUT_S = 4.0
STALL_TIMEOUT_S = 3.0
_CAPTURE_FRAME = struct.Struct("<8h")
_MONO_CHUNK = struct.Struct(f"<{CHUNK_SAMPLES}h")


def mix_onboard_pcm(pcm):
    # The Q1 SDK uses hardware channels 5 and 6 with 10x gain.
    # Channels 1 and 2 carry speaker loopback.
    return _MONO_CHUNK.pack(*(
        max(-32768, min(32767, ((frame[4] + frame[5]) // 2) * 10))
        for frame in _CAPTURE_FRAME.iter_unpack(pcm)
    ))


def playback_rms(raw):
    """RMS of hardware loopback channels 1 and 2 in S16 sample units."""
    if len(raw) != CAPTURE_BYTES:
        raise ValueError("expected one Q1 microphone block")
    return math.sqrt(sum(a*a + b*b for a, b, *_ in _CAPTURE_FRAME.iter_unpack(raw))
                     / (2 * CHUNK_SAMPLES))


class Capture:
    def __init__(self, process):
        self.process = process
        self.chunks = 0
        self.last_chunk_at = None
        self.error = ""


class MicCard:
    PREFIX = "mic"

    def __init__(self, namespace, publish, pulse_server, source):
        self.topic_out = [{"topic": f"/{namespace}/mic/audio", "format": PCM_FORMAT}]
        self.publish = publish
        self.publish_reference = None
        self.pulse_server = pulse_server
        self.source = source
        self.condition = Condition()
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
            stamp = node.get_clock().now().to_msg()
            message.header.stamp = stamp
            message.format = PCM_FORMAT
            message.data = list(pcm)
            publisher.publish(message)
            return stamp

        card = cls(
            namespace, publish,
            os.environ.get("Q1_MIC_PULSE_SERVER") or config.get("pulse_server") or "",
            os.environ.get("Q1_MIC_SOURCE") or config.get("source") or PULSE_SOURCE,
        )
        if config.get("publish_playback_level") is True:
            from std_msgs.msg import String
            topic = f"/{namespace}/mic/playback_level"
            reference = node.create_publisher(
                String, topic, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

            def publish_reference(level, stamp):
                if stamp is None:
                    raise ValueError("missing PCM block timestamp")
                reference.publish(String(data=json.dumps({
                    "schema": "motus.playback_level/1", "unit": "s16",
                    "timestamp": stamp.sec + stamp.nanosec * 1e-9, "rms_s16": level})))

            card.publish_reference = publish_reference
            card.topic_out.append({
                "topic": topic,
                "format": "data/json",
                "schema": "motus.playback_level/1",
                "desc": "motus.playback_level/1",
            })
        return card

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
        with self.condition:
            if action == "start":
                return self._start_capture()
            if action == "stop":
                self._stop_capture()
                self.start_error = ""
                return self._info()
            if action == "info":
                return self._info()
        return None

    def _start_capture(self):
        if self.closed:
            return {"state": "error", "error": "Q1 mic is shutting down"}
        capture = self.capture
        if capture is None or self._capture_error():
            self._stop_capture()
            self.start_error = ""
            if not self.pulse_server:
                self.start_error = "Configure Q1_MIC_PULSE_SERVER to point to the Q1 PulseAudio server"
                return self._info()
            try:
                # PulseAudio resamples the 48 kHz source. Keep all eight channels
                # at capture so the array channels can be selected explicitly.
                process = Popen([
                    "parec", "--raw", "--format=s16le", f"--rate={SAMPLE_RATE}",
                    f"--channels={CHANNELS}", f"--device={self.source}",
                    "--channel-map=" + ",".join(f"aux{i}" for i in range(CHANNELS)),
                    "--latency-msec=32",
                ], stdout=PIPE, bufsize=0, env={**os.environ, "PULSE_SERVER": self.pulse_server})
            except (OSError, ValueError) as exc:
                self.start_error = f"Cannot start Q1 PulseAudio capture: {exc}"
                return self._info()
            capture = self.capture = Capture(process)
            Thread(target=self._read, args=(capture,), daemon=True, name="q1-mic").start()

        received = self.condition.wait_for(
            lambda: self.capture is not capture or capture.chunks or capture.error,
            timeout=START_TIMEOUT_S,
        )
        if self.capture is not capture:
            return {"state": "idle"}
        if not received:
            self._stop_capture()
            self.start_error = "No audio from Q1 PulseAudio; check the server and microphone source"
        return self._info()

    def _stop_capture(self):
        capture, self.capture = self.capture, None
        self.condition.notify_all()
        if capture is None:
            return
        process = capture.process
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=1)
            except TimeoutExpired:
                process.kill()
                process.wait(timeout=1)

    def _read(self, capture):
        pending = bytearray()
        error = "Q1 PulseAudio capture ended; check the server and microphone source"
        try:
            with capture.process.stdout as stream:
                while data := stream.read(CAPTURE_BYTES - len(pending)):
                    pending.extend(data)
                    if len(pending) < CAPTURE_BYTES:
                        continue
                    pcm = mix_onboard_pcm(pending)
                    level = playback_rms(pending) if self.publish_reference else None
                    pending.clear()
                    with self.condition:
                        if self.capture is not capture:
                            return
                        stamp = self.publish(pcm)
                        if level is not None:
                            self.publish_reference(level, stamp)
                        capture.chunks += 1
                        capture.last_chunk_at = time.monotonic()
                        if capture.chunks == 1:
                            self.condition.notify_all()
        except Exception as exc:
            error = f"Q1 microphone stream failed: {exc}"
        finally:
            with self.condition:
                if self.capture is capture:
                    capture.error = error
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

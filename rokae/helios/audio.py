"""Helios microphone and speaker cards (`audio/pcm-16k`, `audio_msgs/AudioChunk`).

Same contract as the other drivers' `mic` / `speaker` cards (deep_robotics/s10_pro
audio.py, unitree): ALSA `arecord` / `aplay`, 16 kHz mono S16_LE, 32 ms frames
(512 samples), `audio_msgs/msg/AudioChunk` with `format = "audio/pcm-16k"`.

* Microphone: the iFlytek AIUI USB array (ALSA card `AIUIUSBMC`) delivers 8
  interleaved channels at 16 kHz; one configured channel is published.
* Speaker: the Orin onboard codec (card `APE`, CVB-RT) line-out drives the
  amplifier, which `audio-amp.service` switches on while ALSA playback runs.
  The line-out switch (`CVB-RT OUT`) is muted in the factory state, so it is
  switched on only while the card plays and restored afterwards.

Nothing opens a device at Driver start; capture/playback start with the card.
"""

from __future__ import annotations

import array
import queue
import shutil
import subprocess
import threading
import time

from common.vendor_runtime import action_schema, tool

AUDIO_FORMAT = "audio/pcm-16k"
AUDIO_MESSAGE_TYPE = "audio_msgs/msg/AudioChunk"
SAMPLE_RATE = 16000
FRAME_SAMPLES = 512           # 32 ms at 16 kHz
SAMPLE_BYTES = 2              # S16_LE
FRAME_MS = FRAME_SAMPLES * 1000 // SAMPLE_RATE  # 32 ms
DEFAULT_SPEAKER_QUEUE_MS = 400   # > browser mic 256 ms bursts and TTS 160 ms prebuffer; oldest dropped beyond
DEFAULT_SPEAKER_BUFFER_MS = 120  # aplay hardware buffer; ALSA default is several hundred ms
# The Helios amplifier is switched by audio-amp.service, which polls every 0.1 s for a running
# PCM and turns the amp off ~0.2 s after playback stops. The first word after a pause was
# lost on the robot ("我是第四范式" played as "是第四范式"), so playback that starts after a
# pause is preceded by this much silence to let the amplifier come up first.
DEFAULT_SPEAKER_PREROLL_MS = 300
SPEAKER_IDLE_GAP_S = 0.25  # longer than the amplifier's off delay: treat as a new utterance


def mono_to_stereo(data: bytes) -> bytes:
    """Duplicate S16_LE mono samples into L/R pairs.

    Helios' speaker hangs on one side of the CVB-RT line-out and the I2S mono-to-stereo
    mapping is 'Zero', so a mono stream stays silent; stereo plays on both sides (verified on site).
    """
    mono = array.array("h")
    mono.frombytes(data)
    stereo = array.array("h", bytes(len(data) * 2))
    stereo[0::2] = mono
    stereo[1::2] = mono
    return stereo.tobytes()


def pick_channel(frame: bytes, channels: int, channel: int) -> bytes:
    """Return one channel of an interleaved S16_LE frame as mono bytes."""
    if not 0 <= channel < channels:
        raise ValueError(f"channel {channel} out of range for {channels} channels")
    if len(frame) % (channels * SAMPLE_BYTES):
        raise ValueError("frame is not a whole number of interleaved samples")
    samples = array.array("h")
    samples.frombytes(frame)
    return samples[channel::channels].tobytes()


class RosAudio:
    """Minimal rclpy wiring; replaced by a fake in tests."""

    def __init__(self, ros2, node_name):
        self._ros2 = ros2
        self._node_name = node_name
        self._node = None
        self._publishers = {}

    def _ensure_node(self):
        if self._node is None:
            from rclpy.node import Node
            self._node = Node(self._node_name, context=self._ros2.ctx_core)
            self._ros2.executor_core.add_node(self._node)
        return self._node

    @staticmethod
    def _qos():
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        return QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                          history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)

    def publisher(self, topic):
        """One publisher per topic, reused across start/stop so restarts do not pile up endpoints."""
        if topic in self._publishers:
            return self._publishers[topic]
        from audio_msgs.msg import AudioChunk
        node = self._ensure_node()
        pub = node.create_publisher(AudioChunk, topic, self._qos())

        def publish(data: bytes):
            message = AudioChunk()
            message.header.stamp = node.get_clock().now().to_msg()
            message.format = AUDIO_FORMAT
            message.data = data
            pub.publish(message)
        self._publishers[topic] = publish
        return publish

    def subscribe(self, topic, callback):
        from audio_msgs.msg import AudioChunk
        node = self._ensure_node()
        sub = node.create_subscription(AudioChunk, topic,
                                       lambda m: callback(m.format, bytes(m.data)), self._qos())
        return lambda: node.destroy_subscription(sub)

    def close(self):
        if self._node is not None:
            try:
                self._ros2.executor_core.remove_node(self._node)
            finally:
                self._node.destroy_node()
                self._node = None
                self._publishers = {}


class HeliosMic:
    PREFIX = "mic"

    def __init__(self, config, namespace="rokae_helios", ros2=None, *, ros=None, popen=subprocess.Popen):
        self._device = config.get("mic_device", "plughw:CARD=AIUIUSBMC,DEV=0")
        self._channels = int(config.get("mic_channels", 8))
        self._channel = int(config.get("mic_channel", 2))
        pick_channel(bytes(self._channels * SAMPLE_BYTES), self._channels, self._channel)  # validate
        self._topic = f"/{namespace}/audio/mic"
        self._ros = ros or RosAudio(ros2, "helios_mic")
        self._popen = popen
        self._lock = threading.Lock()
        self._process = None
        self._thread = None
        self._frames = 0
        self._last_error = None

    def get_tools(self):
        return [tool("mic", "sensor",
                     "Helios 麦克风：科大讯飞 AIUI USB 阵列（8 声道 16 kHz）取第 "
                     f"{self._channel} 路，发布 16 kHz 单声道 PCM（audio/pcm-16k，32 ms/帧），"
                     "可接 Perception ASR / VAD / 唤醒词。卡片启动时才打开麦克风。",
                     action_schema({"start": ([], "Start capture"), "stop": ([], "Stop capture"),
                                    "info": ([], "Capture state and frame count")}, {}),
                     topic_out=[{"topic": self._topic, "format": AUDIO_FORMAT,
                                 "message_type": AUDIO_MESSAGE_TYPE}])]

    def start(self):
        pass  # Do not open the microphone at Driver start.

    def stop(self):
        self._stop_capture()
        self._ros.close()

    def _command(self):
        return ["arecord", "-q", "-D", self._device, "-t", "raw", "-f", "S16_LE",
                "-r", str(SAMPLE_RATE), "-c", str(self._channels)]

    def _start_capture(self):
        with self._lock:
            if self._process is not None and self._process.poll() is None:
                return self._status()
            if self._popen is subprocess.Popen and not shutil.which("arecord"):
                raise RuntimeError("arecord is not available in the driver image")
            publish = self._ros.publisher(self._topic)
            self._process = self._popen(self._command(), stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, bufsize=0)
            self._frames = 0
            self._last_error = None
            self._thread = threading.Thread(target=self._loop, args=(self._process, publish),
                                            daemon=True, name="helios-mic")
            self._thread.start()
            return self._status()

    def _loop(self, process, publish):
        size = FRAME_SAMPLES * self._channels * SAMPLE_BYTES
        buffer = b""
        while True:
            chunk = process.stdout.read(size - len(buffer))
            if not chunk:
                break
            buffer += chunk
            if len(buffer) < size:
                continue
            try:
                publish(pick_channel(buffer, self._channels, self._channel))
                self._frames += 1
            except Exception as exc:
                self._last_error = f"publish failed: {exc}"
            buffer = b""
        if process.poll() not in (None, 0, -15):
            err = process.stderr.read(2048) if process.stderr else b""
            self._last_error = (err.decode(errors="replace").strip()
                                or f"arecord exited with {process.returncode}")

    def _stop_capture(self):
        with self._lock:
            process, self._process = self._process, None
            thread, self._thread = self._thread, None
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except Exception:
                process.kill()
        if thread is not None:
            thread.join(timeout=2)

    def _status(self):
        running = self._process is not None and self._process.poll() is None
        return {"state": "running" if running else "idle", "frames": self._frames,
                "device": self._device, "channel": self._channel, "last_error": self._last_error,
                "topic_out": [{"topic": self._topic, "format": AUDIO_FORMAT}]}

    def dispatch(self, action, args):
        if action == "start":
            return self._start_capture()
        if action == "stop":
            self._stop_capture()
            return {**self._status(), "state": "idle"}
        if action == "info":
            return self._status()
        raise ValueError(f"unknown mic action: {action}")


class Amixer:
    """Reads and sets one playback switch on an ALSA card."""

    def __init__(self, card, control, run=subprocess.run):
        self.card, self.control, self._run = card, control, run

    def get(self):
        result = self._run(["amixer", "-c", self.card, "sget", self.control],
                           capture_output=True, text=True, timeout=5)
        if result.returncode != 0:
            raise RuntimeError(result.stderr.strip() or f"cannot read {self.control}")
        return "[on]" in result.stdout

    def set(self, on):
        result = self._run(["amixer", "-q", "-c", self.card, "sset", self.control, "on" if on else "off"],
                           capture_output=True, text=True, timeout=5)
        if result.returncode != 0:
            raise RuntimeError(result.stderr.strip() or f"cannot set {self.control}")


class HeliosSpeaker:
    PREFIX = "speaker"

    def __init__(self, config, ros2=None, *, ros=None, popen=subprocess.Popen, mixer=None,
                 clock=time.monotonic):
        self._device = config.get("speaker_device", "plughw:CARD=APE,DEV=0")
        self._out_channels = int(config.get("speaker_channels", 2))
        if self._out_channels not in (1, 2):
            raise ValueError("speaker_channels must be 1 or 2")
        self._buffer_ms = int(config.get("speaker_buffer_ms", DEFAULT_SPEAKER_BUFFER_MS))
        queue_ms = int(config.get("speaker_queue_ms", DEFAULT_SPEAKER_QUEUE_MS))
        if not 40 <= self._buffer_ms <= 2000 or not 100 <= queue_ms <= 5000:
            raise ValueError("speaker_buffer_ms must be 40-2000 and speaker_queue_ms 100-5000")
        self._queue_frames = max(4, -(-queue_ms // FRAME_MS))
        self._preroll_ms = int(config.get("speaker_preroll_ms", DEFAULT_SPEAKER_PREROLL_MS))
        if not 0 <= self._preroll_ms <= 1000:
            raise ValueError("speaker_preroll_ms must be 0-1000")
        self._clock = clock
        self._last_write = None
        card = config.get("speaker_card", "APE")
        control = config.get("speaker_line_out_control", "CVB-RT OUT")
        self._mixer = mixer if mixer is not None else (Amixer(card, control) if control else None)
        self._ros = ros or RosAudio(ros2, "helios_speaker")
        self._popen = popen
        self._lock = threading.Lock()
        self._process = None
        self._unsubscribe = None
        self._queue = None
        self._writer = None
        self._restore_line_out = None
        self._topic = None
        self._frames = 0
        self._dropped = 0
        self._last_error = None

    def get_tools(self):
        definition = tool("speaker", "actuator",
                     "Helios 扬声器：接收 16 kHz 单声道 PCM（audio/pcm-16k），经 Orin 板载声卡线路输出和功放播放，"
                     "可接 Perception TTS / 音乐。播放期间打开出厂静音的线路输出，停止后恢复。",
                     action_schema({"start": (["input_topic"], "Subscribe the connected audio/pcm-16k input and play it"),
                                    "stop": ([], "Stop playback"),
                                    "info": ([], "Playback state")}, {}),
                     topic_in=[{"format": AUDIO_FORMAT, "message_type": AUDIO_MESSAGE_TYPE}])
        # Speaker actions hold only the "mouth" channel, not every physical resource
        # (same as unitree/g1 and deep_robotics/s10_pro).
        definition["inputSchema"]["x-resource"] = "mouth"
        return [definition]

    def start(self):
        pass  # Playback starts only when Core starts the card with an input topic.

    def stop(self):
        self._stop_playback()
        self._ros.close()

    def _command(self):
        return ["aplay", "-q", "-D", self._device, "-t", "raw", "-f", "S16_LE",
                "-r", str(SAMPLE_RATE), "-c", str(self._out_channels),
                f"--buffer-time={self._buffer_ms * 1000}", f"--period-time={self._buffer_ms * 250}"]

    def _start_playback(self, topic):
        if not topic:
            raise ValueError("input_topic is required (connect an audio/pcm-16k source)")
        with self._lock:
            alive = self._process is not None and self._process.poll() is None
            if alive and topic == self._topic:
                return self._status()
            # Another topic, or aplay has exited: release the old subscription, writer and
            # queue before starting again, so no stale callback keeps feeding the new queue.
            if self._process is not None or self._unsubscribe is not None or self._writer is not None:
                self._cleanup_locked()
        with self._lock:
            if self._popen is subprocess.Popen and not shutil.which("aplay"):
                raise RuntimeError("aplay is not available in the driver image")
            if self._mixer is not None:
                was_on = self._mixer.get()
                if not was_on:
                    self._mixer.set(True)
                self._restore_line_out = was_on
            try:
                self._process = self._popen(self._command(), stdin=subprocess.PIPE,
                                            stderr=subprocess.PIPE, bufsize=0)
                self._queue = queue.Queue(maxsize=self._queue_frames)
                self._last_write = None  # new aplay process: the first audio gets the preroll
                self._writer = threading.Thread(target=self._write_loop,
                                                args=(self._process, self._queue),
                                                daemon=True, name="helios-speaker")
                self._writer.start()
                self._unsubscribe = self._ros.subscribe(topic, self._on_chunk)
            except Exception:
                self._cleanup_locked()
                raise
            self._topic, self._frames, self._dropped, self._last_error = topic, 0, 0, None
            return self._status()

    def _on_chunk(self, fmt, data):
        q = self._queue
        if q is None or not data:
            return
        if fmt and fmt not in (AUDIO_FORMAT, "pcm_16k_16bit_mono"):
            self._last_error = f"unsupported audio format {fmt!r}"
            return
        if len(data) % SAMPLE_BYTES:
            data = data[:-1]
        # Queue whole 32 ms frames so the queue bound is a time bound whatever chunk size the
        # producer uses (a 2 s TTS chunk must not occupy a single slot).
        frame_bytes = FRAME_SAMPLES * SAMPLE_BYTES
        for offset in range(0, len(data), frame_bytes):
            self._enqueue(q, data[offset:offset + frame_bytes])

    def _enqueue(self, q, frame):
        try:
            q.put_nowait(frame)
        except queue.Full:
            try:
                q.get_nowait()
                self._dropped += 1
            except queue.Empty:
                pass
            try:
                q.put_nowait(frame)
            except queue.Full:
                self._dropped += 1

    def _write_loop(self, process, q):
        while True:
            data = q.get()
            if data is None:
                break
            if self._out_channels == 2:
                data = mono_to_stereo(data)
            now = self._clock()
            if self._preroll_ms and (self._last_write is None or now - self._last_write > SPEAKER_IDLE_GAP_S):
                samples = SAMPLE_RATE * self._preroll_ms // 1000
                data = bytes(samples * self._out_channels * SAMPLE_BYTES) + data
            try:
                process.stdin.write(data)
                self._frames += 1
                self._last_write = self._clock()
            except (BrokenPipeError, ValueError, OSError) as exc:
                self._last_error = f"aplay stopped: {exc}"
                break

    def _cleanup_locked(self):
        if self._unsubscribe is not None:
            try:
                self._unsubscribe()
            except Exception:
                pass
            self._unsubscribe = None
        if self._queue is not None:
            try:
                self._queue.put_nowait(None)
            except queue.Full:
                try:
                    self._queue.get_nowait()
                    self._queue.put_nowait(None)
                except queue.Empty:
                    pass
        if self._writer is not None:
            self._writer.join(timeout=2)
            self._writer = None
        self._queue = None
        process, self._process = self._process, None
        if process is not None:
            try:
                process.stdin.close()
            except Exception:
                pass
            try:
                process.wait(timeout=2)
            except Exception:
                process.kill()
        if self._mixer is not None and self._restore_line_out is False:
            try:
                self._mixer.set(False)
            except Exception as exc:
                self._last_error = f"cannot restore line-out: {exc}"
        self._restore_line_out = None
        self._topic = None

    def _stop_playback(self):
        with self._lock:
            self._cleanup_locked()

    def _status(self):
        playing = self._process is not None and self._process.poll() is None
        status = {"state": "playing" if playing else "idle", "frames": self._frames,
                  "dropped": self._dropped, "device": self._device, "last_error": self._last_error}
        if self._topic:
            status["topic_in"] = [{"topic": self._topic, "format": AUDIO_FORMAT}]
        return status

    def dispatch(self, action, args):
        if action == "start":
            return self._start_playback(args.get("input_topic"))
        if action == "stop":
            self._stop_playback()
            return {**self._status(), "state": "idle"}
        if action == "info":
            return self._status()
        raise ValueError(f"unknown speaker action: {action}")

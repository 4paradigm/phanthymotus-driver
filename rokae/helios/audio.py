"""Helios microphone and speaker cards (`audio/pcm-16k`, `audio_msgs/AudioChunk`).

Same contract as the other drivers' `mic` / `speaker` cards (deep_robotics/s10_pro
audio.py, unitree): ALSA `arecord` / `aplay`, 16 kHz mono S16_LE, 32 ms frames
(512 samples), `audio_msgs/msg/AudioChunk` with `format = "audio/pcm-16k"`.

* Microphone: the iFlytek AIUI USB array (ALSA card `AIUIUSBMC`) delivers 8
  interleaved channels at 16 kHz; one configured channel is published.
* Speaker: the Orin onboard codec (card `APE`, CVB-RT) line-out drives the
  amplifier, which `audio-amp.service` switches on while ALSA playback runs.
  The line-out switch (`CVB-RT OUT`) is muted in the factory state, so it is
  switched on only while the card plays and restored afterwards. Its playback
  volume (0-39, 31 = 0 dB) is the card's `set_volume` / `get_volume`.

Latency: capture uses 32 ms ALSA periods, so each frame is published as soon as
it is recorded. Playback keeps the PCM running with silence while the card is
started (the amplifier stays on, so no pre-roll silence is inserted in front of
live audio), keeps a small ALSA buffer, writes that silence only when aplay's stdin
pipe has run dry (unpaced, it filled the 64 KiB pipe: ~1 s of hidden delay in
front of every word), and drops the standing backlog that network
jitter leaves behind (the lowest queue depth over each second, minus a small
jitter cushion; the quietest frames go first). Audio
callbacks run on their own executor thread, not the one shared with the camera,
IMU and joint publishers.

Nothing opens a device at Driver start; capture/playback start with the card.
"""

from __future__ import annotations

import array
import fcntl
import math
import queue
import re
import shutil
import struct
import subprocess
import termios
import threading
import time

from common.vendor_runtime import action_schema, tool

AUDIO_FORMAT = "audio/pcm-16k"
AUDIO_MESSAGE_TYPE = "audio_msgs/msg/AudioChunk"
SAMPLE_RATE = 16000
FRAME_SAMPLES = 512           # 32 ms at 16 kHz
SAMPLE_BYTES = 2              # S16_LE
FRAME_MS = FRAME_SAMPLES * 1000 // SAMPLE_RATE  # 32 ms
# Non-live inputs (TTS) are complete utterances, paced in real time by the sender, so nothing of
# them may be dropped: Perception TTS sends a 500 ms prebuffer (5 x 100 ms) at once and catches up
# in bursts of up to 2 s (MIX_VITS_MAX_BURST_FRAMES 20), which a 400 ms queue cut from the front
# ("我爱第四范式" lost its "我"). Oldest dropped only beyond this.
DEFAULT_SPEAKER_QUEUE_MS = 3000
DEFAULT_SPEAKER_BUFFER_MS = 64   # aplay hardware buffer; the paced keep-alive keeps it fed, ALSA default ~500 ms
DEFAULT_SPEAKER_JITTER_MS = 64  # standing backlog kept as a cushion against late bursts; the rest is dropped
DEFAULT_SPEAKER_LIVE_TOPICS = ("/remote_control/mic",)  # Core's browser mic (remote_mic card)
DEFAULT_SPEAKER_LIVE_QUIET_PEAK = 800  # live input: a frame quieter than this (of 32767) is a pause
DEFAULT_SPEAKER_LIVE_QUEUE_MS = 288  # live input: one 256 ms browser burst + one frame; older audio dropped at once
BACKLOG_WINDOW_S = 1.0  # the standing backlog is the lowest queue depth seen over this window
MIC_PERIOD_US = FRAME_SAMPLES * 1_000_000 // SAMPLE_RATE  # 32 ms periods: no 125 ms default batches
MIC_BUFFER_US = 8 * MIC_PERIOD_US
# The Helios amplifier is switched by audio-amp.service, which polls every 0.1 s for a running
# PCM and turns the amp off ~0.2 s after playback stops. The first word after a pause was
# lost on the robot ("我是第四范式" played as "是第四范式"), so playback that starts after a
# pause is preceded by this much silence to let the amplifier come up first.
DEFAULT_SPEAKER_PREROLL_MS = 300
SPEAKER_IDLE_GAP_S = 0.25  # longer than the amplifier's off delay: treat as a new utterance
# aplay's stdin pipe is a buffer of its own (64 KiB by default: ~1 s of 16 kHz stereo) that the
# queue depth never shows. Shrink it to four output frames so at most 128 ms can wait there.
SPEAKER_PIPE_FRAMES = 4
IDLE_POLL_S = 0.1  # without keep-alive: how often an idle writer checks that aplay still runs
# Largest single audio message accepted (8 s of 16 kHz mono), as MAX_AUDIO_FRAME_BYTES in the
# S10 card: a larger one is rejected before it is split, so it cannot hold the ROS executor.
MAX_AUDIO_CHUNK_BYTES = 256 * 1024
PIPE_POLL_S = 0.004  # how often the writer checks whether aplay has read the last frame
F_SETPIPE_SZ = getattr(fcntl, "F_SETPIPE_SZ", 1031)  # Linux


def _pipe_fd(stream):
    """The descriptor of a pipe whose unread bytes FIONREAD can count, or None (not a pipe)."""
    try:
        fd = stream.fileno()
        fcntl.ioctl(fd, termios.FIONREAD, b"\0\0\0\0")
        return fd
    except (AttributeError, OSError, ValueError):  # io.UnsupportedOperation is both
        return None


def _pipe_bytes(fd):
    """Bytes written to the pipe that aplay has not read yet."""
    try:
        return struct.unpack("i", fcntl.ioctl(fd, termios.FIONREAD, b"\0\0\0\0"))[0]
    except OSError:
        return 0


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
        self._executor = None
        self._publishers = {}

    def _ensure_node(self):
        if self._node is None:
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            self._node = Node(self._node_name, context=self._ros2.ctx_core)
            # Own executor thread: speaker callbacks must not wait behind the camera, IMU and
            # joint callbacks on the driver's shared executor.
            self._executor = SingleThreadedExecutor(context=self._ros2.ctx_core)
            self._executor.add_node(self._node)
            threading.Thread(target=self._executor.spin, daemon=True,
                             name=f"{self._node_name}-executor").start()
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
                self._executor.shutdown(timeout_sec=1.0)
            finally:
                self._node.destroy_node()
                self._node = None
                self._executor = None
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
        self._max_gap_ms = None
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
                "-r", str(SAMPLE_RATE), "-c", str(self._channels),
                f"--period-time={MIC_PERIOD_US}", f"--buffer-time={MIC_BUFFER_US}"]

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
            self._max_gap_ms = None
            self._last_error = None
            self._thread = threading.Thread(target=self._loop, args=(self._process, publish),
                                            daemon=True, name="helios-mic")
            self._thread.start()
            return self._status()

    def _loop(self, process, publish):
        size = FRAME_SAMPLES * self._channels * SAMPLE_BYTES
        buffer = b""
        last = None
        while True:
            chunk = process.stdout.read(size - len(buffer))
            if not chunk:
                break
            buffer += chunk
            if len(buffer) < size:
                continue
            now = time.monotonic()
            if last is not None:  # worst publish interval: 32 ms when frames arrive as recorded
                gap = round((now - last) * 1000, 1)
                if self._max_gap_ms is None or gap > self._max_gap_ms:
                    self._max_gap_ms = gap
            last = now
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
                "period_ms": FRAME_MS, "max_gap_ms": self._max_gap_ms,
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
        return None  # unknown action: the bundle reports it as unsupported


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

    def get_volume(self):
        """Playback volume as {volume: 0-100 %, volume_db}; amixer reports e.g. "Playback 31 [79%] [0.00dB]"."""
        result = self._run(["amixer", "-c", self.card, "sget", self.control],
                           capture_output=True, text=True, timeout=5)
        if result.returncode != 0:
            raise RuntimeError(result.stderr.strip() or f"cannot read {self.control}")
        match = re.search(r"Playback \d+ \[(\d+)%\](?: \[(-?[\d.]+)dB\])?", result.stdout)
        if match is None:
            raise RuntimeError(f"{self.control} reports no playback volume")
        db = float(match.group(2)) if match.group(2) is not None else None
        return {"volume": int(match.group(1)), "volume_db": db}

    def set_volume(self, percent):
        result = self._run(["amixer", "-q", "-c", self.card, "sset", self.control, f"{percent}%"],
                           capture_output=True, text=True, timeout=5)
        if result.returncode != 0:
            raise RuntimeError(result.stderr.strip() or f"cannot set {self.control} volume")
        return self.get_volume()


def _volume_percent(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) \
            or not 0 <= value <= 100:
        raise ValueError(f"volume must be a number from 0 to 100, got {value!r}")
    return int(round(value))


def _frame_peak(frame):
    samples = array.array("h")
    samples.frombytes(frame[:len(frame) - len(frame) % SAMPLE_BYTES])
    return max(max(samples), -min(samples)) if samples else 0


def _drop_quietest(q, count):
    """Remove up to `count` audio frames from queue `q`, quietest first, keeping the order of the
    rest (a dropped pause is inaudible, a dropped word is not). The stop sentinel is kept."""
    with q.mutex:
        frames = list(q.queue)
        audio = [i for i, f in enumerate(frames) if f is not None]
        drop = set(sorted(audio, key=lambda i: (_frame_peak(frames[i]), i))[:count])
        if not drop:
            return 0
        q.queue.clear()
        q.queue.extend(f for i, f in enumerate(frames) if i not in drop)
        q.not_full.notify_all()
    return len(drop)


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
        # Keep-alive: feed silence while the card is started, so the PCM keeps running and the
        # amplifier stays on. Then no pre-roll has to be inserted in front of live audio, where it
        # would stay as a permanent delay (input and output run at the same rate).
        self._keep_alive = config.get("speaker_keep_alive", True) is not False
        self._jitter_ms = int(config.get("speaker_jitter_ms", DEFAULT_SPEAKER_JITTER_MS))
        if not 0 <= self._jitter_ms <= queue_ms:
            raise ValueError(f"speaker_jitter_ms must be 0-{queue_ms}")
        # Live mode: for a live talk-through source (Core's remote_mic) delay matters more than
        # completeness, so the queue holds at most speaker_live_queue_ms and the oldest audio is
        # dropped as soon as it would wait longer, instead of building up to speaker_queue_ms.
        live_topics = config.get("speaker_live_topics", list(DEFAULT_SPEAKER_LIVE_TOPICS)) or []
        if isinstance(live_topics, str):
            live_topics = [live_topics]
        self._live_topics = frozenset(str(t) for t in live_topics)
        live_queue_ms = int(config.get("speaker_live_queue_ms", DEFAULT_SPEAKER_LIVE_QUEUE_MS))
        if not FRAME_MS <= live_queue_ms <= queue_ms:
            raise ValueError(f"speaker_live_queue_ms must be {FRAME_MS}-{queue_ms}")
        self._live_frames = max(1, live_queue_ms // FRAME_MS)
        self._live = False
        # Live input arrives in 256 ms browser bursts. A pause in front of newer audio would only
        # delay it, so in live mode a quiet frame is skipped whenever more audio is waiting: speech
        # that starts mid-burst plays at once instead of after the silence before it. Speech itself
        # is never dropped by this, and a pause with nothing behind it still plays. 0 disables it.
        self._quiet_peak = int(config.get("speaker_live_quiet_peak", DEFAULT_SPEAKER_LIVE_QUIET_PEAK))
        if not 0 <= self._quiet_peak <= 32767:
            raise ValueError("speaker_live_quiet_peak must be 0-32767")
        self._skipped = 0
        volume = config.get("speaker_volume")
        self._volume = None if volume is None else _volume_percent(volume)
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
        self._rejected = 0
        # Bytes of an incoming chunk short of a whole 32 ms frame, carried into the next chunk.
        # Queued on their own they took a slot each: a 100 ms TTS chunk filled 4 slots (3 frames
        # and 4 ms), so the time-bounded queue held about 22% less audio than its size.
        self._partial = b""
        self._partial_lock = threading.Lock()
        self._filled = 0
        self._trimmed = 0
        self._max_queue_ms = 0
        self._pipe_fd = None
        self._writer_stop = None
        self._underruns = 0
        self._max_wake_late_ms = 0.0
        self._last_error = None

    def get_tools(self):
        definition = tool("speaker", "actuator",
                     "Helios 扬声器：接收 16 kHz 单声道 PCM（audio/pcm-16k），经 Orin 板载声卡线路输出和功放播放，"
                     "可接 Perception TTS / 音乐。播放期间打开出厂静音的线路输出，停止后恢复。",
                     action_schema({"start": (["input_topic"], "Subscribe the connected audio/pcm-16k input and play it"),
                                    "stop": ([], "Stop playback"),
                                    "info": ([], "Playback state, queue delay and counters"),
                                    "get_volume": ([], "Read the speaker volume (0-100)"),
                                    "set_volume": (["volume"], "Set the speaker volume (0-100)"),
                                    "set_latency": (["live_queue_ms", "buffer_ms"],
                                                    "Tune delay (either or both): live_queue_ms 288 + "
                                                    "buffer_ms 64 plays every frame (default); 96 + 64 "
                                                    "keeps only the newest audio of each browser burst, "
                                                    "like the PrimeBot Q1 speaker (lower delay, choppier)")},
                                   {"volume": {"type": "integer", "minimum": 0, "maximum": 100,
                                               "description": "Speaker volume 0-100 (line-out CVB-RT OUT; 79 = 0 dB)"},
                                    "live_queue_ms": {"type": "integer", "minimum": FRAME_MS,
                                                      "maximum": self._queue_frames * FRAME_MS,
                                                      "description": "Most live (remote_mic) audio allowed to "
                                                                     "wait, ms (288 default: no loss; 96: like "
                                                                     "the PrimeBot Q1 speaker)"},
                                    "buffer_ms": {"type": "integer", "minimum": 40, "maximum": 2000,
                                                  "description": "aplay (ALSA) buffer, ms (64 default; 96 "
                                                                 "if underruns grows). "
                                                                 "Restarts playback if it is running"}}),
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
            try:
                # Mixer setup is inside the guarded block: if the start volume (or anything
                # after it) fails, _cleanup_locked() switches the line-out back off.
                if self._mixer is not None:
                    was_on = self._mixer.get()
                    self._restore_line_out = was_on
                    if not was_on:
                        self._mixer.set(True)
                    if self._volume is not None:
                        self._mixer.set_volume(self._volume)
                # Reset before the stderr reader and the writer start counting into them.
                self._underruns, self._max_wake_late_ms = 0, 0.0
                self._process = self._popen(self._command(), stdin=subprocess.PIPE,
                                            stderr=subprocess.PIPE, bufsize=0)
                self._pipe_fd = _pipe_fd(self._process.stdin)
                if self._pipe_fd is not None:
                    try:
                        fcntl.fcntl(self._pipe_fd, F_SETPIPE_SZ,
                                    SPEAKER_PIPE_FRAMES * self._out_frame_bytes())
                    except OSError:
                        pass  # not Linux, or below the page size: paced silence still bounds it
                # aplay reports every underrun on stderr; unread, that pipe fills and blocks aplay.
                threading.Thread(target=self._drain_stderr, args=(self._process,), daemon=True,
                                 name="helios-speaker-stderr").start()
                live = topic in self._live_topics
                self._queue = queue.Queue(maxsize=self._live_frames if live else self._queue_frames)
                with self._partial_lock:
                    self._partial = b""
                self._last_write = None  # new aplay process: the first audio gets the preroll
                self._writer_stop = threading.Event()
                self._writer = threading.Thread(target=self._write_loop,
                                                args=(self._process, self._queue, self._writer_stop),
                                                daemon=True, name="helios-speaker")
                self._writer.start()
                self._unsubscribe = self._ros.subscribe(topic, self._on_chunk)
            except Exception:
                self._cleanup_locked()
                raise
            self._topic, self._frames, self._dropped, self._last_error = topic, 0, 0, None
            self._live = live
            self._filled = self._trimmed = self._max_queue_ms = self._skipped = 0
            return self._status()

    def _out_frame_bytes(self):
        return FRAME_SAMPLES * SAMPLE_BYTES * self._out_channels

    def _pipe_ms(self, fd):
        if fd is None:
            return 0
        return _pipe_bytes(fd) * 1000 // (SAMPLE_RATE * SAMPLE_BYTES * self._out_channels)

    def _drain_stderr(self, process):
        stream = getattr(process, "stderr", None)
        if stream is None:
            return
        try:
            for line in iter(stream.readline, b""):
                if b"underrun" in line:
                    self._underruns += 1
        except (OSError, ValueError):
            pass

    def _on_chunk(self, fmt, data):
        q = self._queue
        if q is None or not data:
            return
        if fmt and fmt not in (AUDIO_FORMAT, "pcm_16k_16bit_mono"):
            self._last_error = f"unsupported audio format {fmt!r}"
            return
        if len(data) > MAX_AUDIO_CHUNK_BYTES:
            self._rejected += 1
            self._last_error = (f"audio message of {len(data)} bytes rejected "
                                f"(limit {MAX_AUDIO_CHUNK_BYTES})")
            return
        if len(data) % SAMPLE_BYTES:
            data = data[:-1]
        # Queue whole 32 ms frames so the queue bound is a time bound whatever chunk size the
        # producer uses (a 2 s TTS chunk must not occupy a single slot). A short remainder waits
        # for the next chunk; the writer plays it out when nothing else arrives.
        frame_bytes = FRAME_SAMPLES * SAMPLE_BYTES
        with self._partial_lock:
            data = self._partial + bytes(data)
            whole = len(data) - len(data) % frame_bytes
            self._partial = data[whole:]
        for offset in range(0, whole, frame_bytes):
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

    def _write_loop(self, process, q, stop):
        silence = bytes(FRAME_SAMPLES * SAMPLE_BYTES)
        fd = self._pipe_fd
        out_frame = self._out_frame_bytes()
        timeout = FRAME_MS / 2000 if fd is not None else FRAME_MS / 1000
        window_start = window_min = None
        # The amplifier comes on only after audio-amp.service sees the new PCM running (it polls
        # every 0.1 s). With keep-alive the first audio would otherwise play at once and lose its
        # first syllable (TTS "我爱第四范式" played as "爱第四范式"), so a freshly started aplay
        # gets speaker_preroll_ms of silence first; audio arriving meanwhile waits in the queue.
        warm_until = time.monotonic() + self._preroll_ms / 1000 if self._keep_alive else 0.0
        # Audio that arrives during the warm-up must not overflow the queue: TTS sends a 160 ms
        # prebuffer and then real time, so 300 ms of warm-up pushed it past the 400 ms cap and the
        # oldest frames, the start of the first word, were dropped ("我" cut in half). The cap is
        # raised by the warm-up length and goes back once the queue is under the normal cap again;
        # the standing-backlog trimming below sheds the extra delay, quietest frames first.
        raised = self._keep_alive and self._preroll_ms > 0
        if raised:
            with q.mutex:
                q.maxsize += -(-self._preroll_ms // FRAME_MS)
        while True:
            if raised and time.monotonic() >= warm_until:
                normal = self._live_frames if self._live else self._queue_frames
                if q.qsize() <= normal:
                    with q.mutex:
                        q.maxsize = normal
                    raised = False
            if time.monotonic() < warm_until:
                while fd is not None and _pipe_bytes(fd) >= out_frame:
                    if stop.wait(PIPE_POLL_S):
                        return
                if stop.is_set():
                    return
                data = mono_to_stereo(silence) if self._out_channels == 2 else silence
                try:
                    process.stdin.write(data)
                    self._filled += 1
                except (BrokenPipeError, ValueError, OSError) as exc:
                    self._playback_failed(process, exc)
                    return
                if fd is None and stop.wait(FRAME_MS / 1000):
                    return
                continue
            # aplay reads only as fast as it plays. Hand it the next frame (audio or keep-alive
            # silence) only once it has read the last, so whatever waits stays in the queue, where
            # the caps and the backlog trimming apply. Unpaced, the keep-alive filled the pipe and
            # every word waited behind ~1 s of silence.
            while fd is not None and _pipe_bytes(fd) >= out_frame:
                if stop.wait(PIPE_POLL_S):
                    return
            try:
                waited = time.monotonic()
                data = q.get(timeout=timeout if self._keep_alive else IDLE_POLL_S)
            except queue.Empty:
                # Thread wake-up lateness: GIL or scheduler stalls show up here.
                late_ms = (time.monotonic() - waited - timeout) * 1000
                if self._keep_alive:
                    self._max_wake_late_ms = max(self._max_wake_late_ms, late_ms)
                if process.poll() is not None:
                    # aplay died while nothing was being written (without keep-alive no write
                    # would ever fail): clean up as stop would, so the line-out goes back off.
                    self._playback_failed(process, f"aplay exited with code {process.poll()}")
                    return
                with self._partial_lock:
                    tail, self._partial = self._partial, b""
                if tail:
                    data, filler = tail, False  # the end of an utterance, short of a whole frame
                elif not self._keep_alive:
                    continue
                else:
                    data, filler = silence, True  # nothing to play: keep the PCM (and amplifier) running
            else:
                filler = False
            if data is None:
                break
            if (not filler and self._live and q.qsize() > 0
                    and _frame_peak(data) < self._quiet_peak):
                self._skipped += 1  # a pause with newer audio waiting behind it: skip it
                continue
            # The standing delay is what waits in the queue and in aplay's pipe.
            depth_ms = q.qsize() * FRAME_MS + self._pipe_ms(fd)
            self._max_queue_ms = max(self._max_queue_ms, depth_ms)
            # Bursty input (the browser mic sends 256 ms at once) makes the queue swing between
            # empty and one burst; that swing is not extra delay. But every burst that arrives late
            # is bridged with silence, and from then on the audio stays that much later, since input
            # and output run at the same rate. That standing delay is the lowest depth over a
            # window: drop it down to the jitter cushion.
            now = self._clock()
            if window_start is None:
                window_start, window_min = now, depth_ms
            else:
                window_min = min(window_min, depth_ms)
                # Live talk-through only: TTS is paced by its sender and its prebuffer is a
                # deliberate cushion; trimming it would cut syllables out of the utterance.
                if self._live and now - window_start >= BACKLOG_WINDOW_S:
                    cushion = min(self._jitter_ms, q.maxsize * FRAME_MS)
                    excess = (window_min - cushion) // FRAME_MS
                    if excess > 0:
                        self._trimmed += _drop_quietest(q, excess)
                    window_start, window_min = now, q.qsize() * FRAME_MS
            if self._out_channels == 2:
                data = mono_to_stereo(data)
            now = self._clock()
            if filler:
                try:
                    process.stdin.write(data)
                    self._filled += 1
                except (BrokenPipeError, ValueError, OSError) as exc:
                    self._playback_failed(process, exc)
                    return
                continue
            if (self._preroll_ms and not self._keep_alive
                    and (self._last_write is None or now - self._last_write > SPEAKER_IDLE_GAP_S)):
                samples = SAMPLE_RATE * self._preroll_ms // 1000
                data = bytes(samples * self._out_channels * SAMPLE_BYTES) + data
            try:
                process.stdin.write(data)
                self._frames += 1
                self._last_write = self._clock()
            except (BrokenPipeError, ValueError, OSError) as exc:
                self._playback_failed(process, exc)
                return

    def _playback_failed(self, process, exc):
        """aplay died or its pipe broke (device removed, ALSA error). The writer cannot clean up
        itself (_cleanup_locked joins the writer), so a separate thread releases the subscription,
        the process and the line-out, as stop would."""
        self._last_error = f"aplay stopped: {exc}"
        threading.Thread(target=self._cleanup_after_failure, args=(process,), daemon=True,
                         name="helios-speaker-cleanup").start()

    def _cleanup_after_failure(self, process):
        with self._lock:
            if self._process is not process:
                return  # already stopped, or a newer playback started: leave it alone
            self._cleanup_locked()  # keeps last_error ("aplay stopped" or a line-out restore error)

    def _cleanup_locked(self):
        if self._writer_stop is not None:
            self._writer_stop.set()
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
        self._pipe_fd = None  # closed with stdin below; the descriptor number may be reused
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
        self._live = False

    def _set_latency(self, live_queue_ms=None, buffer_ms=None):
        limit = self._queue_frames * FRAME_MS
        if live_queue_ms is None and buffer_ms is None:
            raise ValueError("give live_queue_ms and/or buffer_ms")
        if live_queue_ms is not None and (type(live_queue_ms) is not int
                                          or not FRAME_MS <= live_queue_ms <= limit):
            raise ValueError(f"live_queue_ms must be an integer {FRAME_MS}-{limit}")
        if buffer_ms is not None and (type(buffer_ms) is not int or not 40 <= buffer_ms <= 2000):
            raise ValueError("buffer_ms must be an integer 40-2000")
        restart = None
        with self._lock:
            if live_queue_ms is not None:
                self._live_frames = max(1, live_queue_ms // FRAME_MS)
                q = self._queue
                if q is not None and self._live:
                    # Applies at once to a running live input: the oldest frames beyond the cap go.
                    with q.mutex:
                        q.maxsize = self._live_frames
                        while len(q.queue) > q.maxsize:
                            q.queue.popleft()
                            self._dropped += 1
            if buffer_ms is not None and buffer_ms != self._buffer_ms:
                self._buffer_ms = buffer_ms
                if self._process is not None and self._process.poll() is None:
                    restart = self._topic  # aplay takes its buffer size only when it opens the device
        if restart:
            self._stop_playback()
            return self._start_playback(restart)
        return self._status()

    def _stop_playback(self):
        with self._lock:
            self._cleanup_locked()

    def _status(self):
        playing = self._process is not None and self._process.poll() is None
        q = self._queue
        # Actuator lifecycle state is "ready"/"idle" (README_dev.md); "playing" says whether aplay runs.
        status = {"state": "ready" if playing else "idle", "playing": playing, "frames": self._frames,
                  "dropped": self._dropped, "rejected": self._rejected, "trimmed": self._trimmed,
                  "silence_frames": self._filled,
                  "queue_ms": q.qsize() * FRAME_MS if q is not None else 0,
                  "max_queue_ms": self._max_queue_ms, "alsa_buffer_ms": self._buffer_ms,
                  "pipe_ms": self._pipe_ms(self._pipe_fd) if playing else 0,
                  "underruns": self._underruns,
                  "max_wake_late_ms": round(self._max_wake_late_ms, 1),
                  "live": self._live,
                  "queue_limit_ms": q.maxsize * FRAME_MS if q is not None else None,
                  "live_queue_ms": self._live_frames * FRAME_MS,
                  "skipped_quiet": self._skipped,
                  "keep_alive": self._keep_alive, "device": self._device, "last_error": self._last_error}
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
        if action == "set_latency":
            return self._set_latency(args.get("live_queue_ms"), args.get("buffer_ms"))
        if action in ("get_volume", "set_volume"):
            if self._mixer is None or not hasattr(self._mixer, "set_volume"):
                raise ValueError("no speaker volume control is configured (speaker_line_out_control)")
            if action == "get_volume":
                return {**self._mixer.get_volume(), "state": self._status()["state"]}
            volume = _volume_percent(args.get("volume"))
            self._volume = volume  # also applied when playback next starts
            return {**self._mixer.set_volume(volume), "state": self._status()["state"]}
        return None  # unknown action: the bundle reports it as unsupported

"""Bounded, timestamped JPEG/PCM recording for A3.

A3 cameras are relayed (Jazzy→Humble) and publish to `/agibot_a3/camera_chest_front_d457_rgb`
with ROS wall-clock stamps.  Audio is on `/agibot_a3/mic/audio` (pcm-16k, 16 kHz).
This module subscribes to both, spools them, and muxes with ffmpeg.
"""

import os
import subprocess
import tempfile
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional
from uuid import uuid4
from collections import deque
from datetime import datetime
from pathlib import Path

from common import snapshot_archive as sa


try:  # package import in the image; flat import in the offline tests
    from .media_collect import RATE, RecordingError, collect
except ImportError:  # pragma: no cover - flat import for offline tests
    from media_collect import RATE, RecordingError, collect

ENCODE_TIMEOUT_S = 30
MAX_QUEUE_BYTES = 16 * 1024 * 1024
# The media callback pauses for ~0.55 s shortly after the recording node is
# created (measured 2026-12-02).  Collect reads both streams for this long
# before it lets the first video frame set the window origin, so the pause
# lands before the window instead of inside it.
RECORD_START_DELAY_S = 1.2


def ffmpeg_executable():
    """The ffmpeg binary to run: the pinned imageio-ffmpeg build, else PATH.

    The image installs ffmpeg from a sha256-pinned imageio-ffmpeg wheel instead
    of from the base image's unsigned apt sources.  Development machines and the
    offline tests may have neither the wheel nor a matching binary; they fall
    back to whatever ``ffmpeg`` is on PATH.
    """
    try:
        import imageio_ffmpeg
    except ImportError:
        return "ffmpeg"
    try:
        return imageio_ffmpeg.get_ffmpeg_exe()
    except RuntimeError:
        # The wheel is installed but carries no binary for this platform.
        return "ffmpeg"


class InputBuffer:
    """Keeps media in memory until we decide to keep it (ffmpeg spooling phase)."""

    def __init__(self):
        self.condition = threading.Condition()
        self.items = deque()
        self.bytes = 0
        self.error = None
        self.closed = False

    def put(self, kind, stamp_ns, data):
        received = time.monotonic()
        age = (time.time_ns() - stamp_ns) / 1e9
        with self.condition:
            if self.closed or self.error:
                return
            if stamp_ns <= 0 or not -0.1 <= age <= 2.0:
                self.error = RecordingError(
                    "INVALID_MEDIA_TIMESTAMP", "Media must use a fresh ROS wall clock stamp")
            elif kind == "audio" and (not data or len(data) % 2 or len(data) > RATE * 2):
                self.error = RecordingError(
                    "INVALID_AUDIO", "Expected bounded mono 16 kHz s16le PCM")
            elif len(self.items) >= 512 or self.bytes + len(data) > MAX_QUEUE_BYTES:
                self.error = RecordingError(
                    "RECORD_BUFFER_OVERFLOW", "Recording input buffer exceeded its limit")
            else:
                self.items.append((kind, stamp_ns, data, received, age))
                self.bytes += len(data)
            self.condition.notify_all()

    def get(self, timeout):
        with self.condition:
            if not self.items and not self.error and not self.closed:
                self.condition.wait(max(0, timeout))
            if self.error:
                raise self.error
            if not self.items:
                return None
            item = self.items.popleft()
            self.bytes -= len(item[2])
            return item

    def close(self):
        with self.condition:
            self.closed = True
            self.items.clear()
            self.bytes = 0
            self.condition.notify_all()


def prepare_frames(directory, frames, duration_s):
    """Expose source PTS through image2's nanosecond file timestamps."""
    end_tick = round(duration_s * 1000) - 1
    previous = -1
    for t, name in frames:
        tick = round(t * 1000)
        if tick <= previous or tick >= end_tick:
            raise RecordingError("INVALID_MEDIA_TIMESTAMP", "Video frames need distinct millisecond timestamps")
        stamp = 10_000_000_000 + tick * 1_000_000
        os.utime(directory / name, ns=(stamp, stamp))
        previous = tick
    # A single cheap repeat closes the final frame's presentation interval.
    last = directory / ("%06d.jpg" % len(frames))
    last.write_bytes((directory / frames[-1][1]).read_bytes())
    stamp = 10_000_000_000 + end_tick * 1_000_000
    os.utime(last, ns=(stamp, stamp))
    return directory / "%06d.jpg"


def encoder_command(images, audio, output, duration_s, crf=18, executable="ffmpeg"):
    """Build the ffmpeg mux command; *audio* is None for a video-only take."""
    command = [executable, "-nostdin", "-y", "-loglevel", "error",
               "-f", "image2", "-ts_from_file", "2", "-start_number", "0", "-i", str(images)]
    if audio is not None:
        command += ["-i", str(audio), "-map", "0:v:0", "-map", "1:a:0"]
    else:
        command += ["-map", "0:v:0"]
    # ffmpeg 5.1 replaced -vsync with -fps_mode and ffmpeg 9 dropped -vsync;
    # the pinned wheel is ffmpeg 9, which rejects the old spelling outright.
    command += ["-fps_mode", "vfr", "-enc_time_base:v", "1:1000",
                "-c:v", "libx264", "-preset", "veryfast", "-crf", str(crf),
                "-threads", "2",
                "-x264-params", "fps=30/1:force-cfr=0",
                "-pix_fmt", "yuv420p", "-video_track_timescale", "1000000"]
    if audio is not None:
        command += ["-c:a", "aac", "-b:a", "64k"]
    command += ["-t", str(duration_s), "-movflags", "+faststart", str(output)]
    return command


def make_input_node(video_topic, audio_topic, buffer, context=None, subscribe_audio=True):
    """Subscribe to camera + mic, copy into buffer.

    *context* must be the core-domain context the driver initialised.  The A3
    runtime (vendor_runtime.DualDomainROS2) calls rclpy.init only on its two
    named contexts, never on the default one, so a Node created without a
    context fails at runtime -- and offline tests stub rclpy, so they cannot
    catch it.
    """
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import CompressedImage
    from audio_msgs.msg import AudioChunk

    node = Node("a3_av_capture", context=context)

    def receive(kind, msg):
        data = bytes(msg.data)
        if kind == "audio" and msg.format != "audio/pcm-16k":
            return
        if kind == "video" and not (data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")):
            return
        buffer.put(kind, int(msg.header.stamp.sec) * 1000000000
                   + int(msg.header.stamp.nanosec), data)

    subscriptions = [("video", CompressedImage, video_topic, 4)]
    if subscribe_audio:
        subscriptions.append(("audio", AudioChunk, audio_topic, 64))
    try:
        for kind, msg_type, topic, depth in subscriptions:
            qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
            node.create_subscription(msg_type, topic,
                                     lambda msg, k=kind: receive(k, msg), qos)
    except Exception:
        node.destroy_node()
        raise
    return node


@dataclass(frozen=True)
class RecordingHost:
    """What the recorder needs from the card; the card supplies an adapter."""

    output_dir: Path
    camera_topic: str
    audio_topic: str
    executor: object
    audio_tap_register: Optional[Callable[[], object]] = None
    audio_tap_unregister: Optional[Callable[[object], None]] = None

    @property
    def context(self):
        return getattr(self.executor, "context", None)


def _pump_audio_tap(tap, buffer, stop):
    """Feed the device's paced PCM frames into the recorder's InputBuffer.

    A3 publishes mic audio through a separate bridge process; on the real robot
    the recorder's own subscription on /agibot_a3/mic/audio never discovered
    that publisher (the camera topic in the same bridge did). The device already
    receives, decodes and paces the same 32 ms frames, so the recorder taps that
    in-process stream instead of opening a second DDS subscription.
    """
    while not stop.is_set():
        try:
            item = tap.get(timeout=0.05)
        except Exception:
            continue
        if item is None:
            return
        stamp_ns, data = item
        # Preserve the publisher's ROS stamp so audio and video line up on the
        # same clock, as the recording result already claims.
        buffer.put("audio", stamp_ns, data)


def _open_node(host, buffer, collect_audio=True):
    """Create and attach the video node before any audio is consumed."""
    node = make_input_node(host.camera_topic, host.audio_topic, buffer,
                           context=host.context,
                           subscribe_audio=collect_audio and host.audio_tap_register is None)
    host.executor.add_node(node)
    return node


def _close_node(host, node, buffer):
    """Close the buffer first so no writer outlives the node it feeds."""
    buffer.close()
    if node is None:
        return
    try:
        host.executor.remove_node(node)
    finally:
        node.destroy_node()


def _encode(session, spool_dir, frames, output_dir, audio_path=None):
    """Encode the spooled frames into a hidden temp MP4.

    Returns ``(final_path, temp_path)``; the caller publishes *temp_path* under
    *final_path*.  Both names are registered on the session, which owns them from
    here on, so :meth:`RecordingSlot.stop` can terminate the encoder and a
    cancelled take can remove what it wrote. *audio_path* is None for a
    video-only take.
    """
    if session.cancelled:
        raise RecordingError("RECORD_CANCELLED", "Video recording was cancelled")
    session.set_state("encoding")
    images = prepare_frames(spool_dir, frames, session.duration_s)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = output_dir / ("video_%s.mp4" % stamp)
    # Encode into a hidden temp file: a half-written MP4 must never be visible
    # to list/delete, and only a finished file gets published.  The name keeps
    # the .mp4 suffix so ffmpeg can pick its muxer; the leading dot keeps
    # list/delete from touching it.  Do not pre-create it: let ffmpeg create
    # the destination itself so its overwrite policy never rejects an empty file.
    temp = path.with_name(f".{path.stem}.{uuid4().hex}.mp4")
    with tempfile.TemporaryFile() as errors:
        session.set_temp_output(temp)
        if session.cancelled:
            raise RecordingError("RECORD_CANCELLED", "Video recording was cancelled")
        process = subprocess.Popen(
            encoder_command(images, audio_path, temp, session.duration_s,
                            executable=ffmpeg_executable()),
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=errors)
        session.set_process(process)
        encode_deadline = time.monotonic() + ENCODE_TIMEOUT_S
        while True:
            if session.cancel_event.wait(0.05):
                raise RecordingError("RECORD_CANCELLED", "Video recording was cancelled")
            if time.monotonic() >= encode_deadline:
                raise RecordingError("ENCODE_TIMEOUT", "FFmpeg exceeded the 30-second encode budget")
            if process.poll() is not None:
                if process.returncode != 0 or not temp.stat().st_size:
                    errors.seek(0)
                    raise RecordingError("AV_ENCODE_FAILED", errors.read(4096).decode("utf-8", "replace"))
                return path, temp


def record_av(host, session, *, collect_audio=True, video_min_width=None,
              video_wait_s=0.0, audio_meta=None):
    """Collect JPEG/PCM, then mux H.264+AAC through ffmpeg.

    ``collect_audio=False`` records video only (no microphone is usable).
    ``video_min_width`` asks the collector to wait for the relay's high-quality
    profile before opening the window. ``audio_meta`` carries the card's
    microphone-probe facts into the result.
    """
    buffer = InputBuffer()
    node = tap = tap_thread = None
    tap_stop = threading.Event()
    complete = False
    try:
        directory = host.output_dir / "videos"
        directory.mkdir(parents=True, exist_ok=True)
        node = _open_node(host, buffer, collect_audio)
        if collect_audio and host.audio_tap_register is not None:
            tap = host.audio_tap_register()
            tap_thread = threading.Thread(
                target=_pump_audio_tap, args=(tap, buffer, tap_stop),
                daemon=True, name="a3-av-audio-tap")
            tap_thread.start()
        with tempfile.TemporaryDirectory(prefix=".av-", dir=str(directory)) as tmp:
            tmp = Path(tmp)
            result = collect(buffer, tmp, session.duration_s, session.cancel_event,
                             origin_delay_s=RECORD_START_DELAY_S,
                             collect_audio=collect_audio,
                             tolerate_audio_interruptions=True,
                             video_min_width=video_min_width,
                             video_wait_s=video_wait_s)
            frames, audio_info = result.frames, result.audio_info
            audio_path = (tmp / "audio.wav") if collect_audio else None
            path, temp = _encode(session, tmp, frames, directory, audio_path)
            try:
                sa.publish_file(temp, path)
            except FileExistsError:
                raise RecordingError("FILE_EXISTS", "A recording with this timestamp already exists")
            temp.unlink(missing_ok=True)
            # Only now does the final name belong to this take.
            session.set_final_output(path)
            complete = True
        payload = {"ok": True, "media_type": "video", "file_path": str(path),
                   "include_audio": bool(collect_audio), "video_timing": "vfr",
                   "timestamp_source": "ros_publish_header",
                   "recorded_duration_s": session.duration_s, "frames": len(frames),
                   "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                   "quality": getattr(result, "quality", None),
                   "video_width": getattr(result, "video_width", None),
                   "video_height": getattr(result, "video_height", None)}
        if collect_audio:
            payload["audio_codec"] = "aac"
            if audio_info:
                payload.update(audio_info)
        else:
            payload["audio_state"] = "disabled"
        # The probe describes the microphone before the window opened; what the
        # take actually received (interrupted, no_signal, where it stopped) is
        # the fact the caller needs, so it wins over the probe's state.
        collected_state = payload.pop("audio_state", None)
        payload.update(audio_meta or {})
        if collected_state is not None:
            payload["audio_state"] = collected_state
        return payload
    except Exception as exc:
        return {"ok": False, "code": getattr(exc, "code", "AV_RECORD_FAILED"), "message": str(exc)}
    finally:
        _close_node(host, node, buffer)
        tap_stop.set()
        if tap is not None and host.audio_tap_unregister is not None:
            host.audio_tap_unregister(tap)
        if tap_thread is not None:
            tap_thread.join(0.5)
        sa.terminate_process(session.process)
        session.set_process(None)
        if not complete:
            # The session removes only what it registered: the hidden temp,
            # plus the final name if this take published it.  A refused publish
            # registers nothing final, so an earlier recording's file survives.
            session.discard_output()

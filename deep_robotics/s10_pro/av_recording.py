"""10-second front-camera recording for the S10 Pro: spool, then mux with ffmpeg.

Forked from ``agibot/A3/av_recording.py``. The A3 recorder subscribes to the
camera topic with its own rclpy node; the S10 driver publishes the front camera
and the microphone into Agent Core's DDS domain from loopback-only bridge
processes, so a second subscriber inside the driver would need its own DDS
profile. Instead both inputs come from ``CoreBridge`` taps: the bridge hands the
recorder each message object before it is queued for DDS, with the stamp the
publisher put in the header.

The card supplies a :class:`RecordingHost`; this module never touches rclpy.

Deliberate fork, like ``media_collect.py``: fixes to the A3 or G1 recorder do
not reach this copy, and the reverse. Lifting the copies into ``common/`` is
tracked in #999. The tap seam is also S10's own — ``CoreBridge.add_tap`` /
``remove_tap`` cover video and audio, where A3's device exposes
``register_audio_tap`` for audio only.
"""

import shutil
import subprocess
import tempfile
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Callable, Optional
from uuid import uuid4

from common import snapshot_archive as sa

try:  # package import in the image; flat import in the offline tests
    from .media_collect import RATE, RecordingError, collect, looks_like_jpeg
    from .vision_capture import AUDIO_LANE, LANE as VIDEO_LANE
except ImportError:  # pragma: no cover - flat import for offline tests
    from media_collect import RATE, RecordingError, collect, looks_like_jpeg
    from vision_capture import AUDIO_LANE, LANE as VIDEO_LANE

ENCODE_TIMEOUT_S = 30
MAX_QUEUE_ITEMS = 1024
MAX_QUEUE_BYTES = 16 * 1024 * 1024


def ffmpeg_executable():
    """The image installs Ubuntu's ffmpeg; development boxes use PATH too."""
    return shutil.which("ffmpeg") or "ffmpeg"


class InputBuffer:
    """Bounded queue between the bridge taps and the collector thread."""

    def __init__(self, clock_ns=time.time_ns):
        self.condition = threading.Condition()
        self.items = deque()
        self.bytes = 0
        self.error = None
        self.closed = False
        self._clock_ns = clock_ns

    def put(self, kind, stamp_ns, data):
        received = time.monotonic()
        age = (self._clock_ns() - stamp_ns) / 1e9
        with self.condition:
            if self.closed or self.error:
                return
            if stamp_ns <= 0 or not -0.1 <= age <= 2.0:
                self.error = RecordingError(
                    "INVALID_MEDIA_TIMESTAMP", "Media must carry a fresh wall-clock stamp")
            elif kind == "audio" and (not data or len(data) % 2 or len(data) > RATE * 2):
                self.error = RecordingError("INVALID_AUDIO", "Expected bounded mono 16 kHz s16le PCM")
            elif kind == "video" and not looks_like_jpeg(data):
                # A truncated frame is skipped; the collector notices a stall.
                return
            elif len(self.items) >= MAX_QUEUE_ITEMS or self.bytes + len(data) > MAX_QUEUE_BYTES:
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


def message_stamp_ns(message):
    """ROS header stamp of *message* in nanoseconds, or 0 when absent."""
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return 0
    return int(getattr(stamp, "sec", 0)) * 1_000_000_000 + int(getattr(stamp, "nanosec", 0))


def prepare_frames(directory, frames, duration_s):
    """Write an ffmpeg concat list that carries each frame's real duration.

    The first frame opens the collection window, so it always sits at 0.
    Frame *i* lasts until frame *i+1* starts; the last one lasts until the end
    of the window. Two frames that round to the same millisecond keep the
    first; dropping one 15 fps frame beats aborting a finished take. The concat
    demuxer ignores the final ``duration`` unless the last file is listed once
    more, hence the repeat.
    """
    end_tick = round(duration_s * 1000)
    kept = []
    for t, name in frames:
        tick = round(t * 1000)
        if tick >= end_tick:
            break
        if kept and tick <= kept[-1][0]:
            continue
        kept.append((tick, name))
    if not kept:
        raise RecordingError("VIDEO_UNAVAILABLE", "No video frame fell inside the recording window")
    lines = ["ffconcat version 1.0"]
    for index, (tick, name) in enumerate(kept):
        following = kept[index + 1][0] if index + 1 < len(kept) else end_tick
        lines.append(f"file '{name}'")
        lines.append(f"duration {(following - tick) / 1000:.3f}")
    lines.append(f"file '{kept[-1][1]}'")
    listing = directory / "frames.ffconcat"
    listing.write_text("\n".join(lines) + "\n", encoding="ascii")
    return listing, len(kept)


def encoder_command(listing, audio, output, duration_s, crf=18, executable="ffmpeg"):
    """Build the ffmpeg mux command; *audio* is None for a video-only take.

    Encoder settings match ``agibot/A3/av_recording.py`` (crf 18, millisecond
    encoder time base, x264 VFR hint). The one spelling difference: Ubuntu 22.04
    ships ffmpeg 4.4, which predates ``-fps_mode``, so ``-vsync vfr`` stands in;
    A3 pins the imageio ffmpeg wheel, which rejects ``-vsync``.
    """
    command = [executable, "-nostdin", "-y", "-loglevel", "error",
               "-f", "concat", "-safe", "0", "-i", str(listing)]
    if audio is not None:
        command += ["-i", str(audio), "-map", "0:v:0", "-map", "1:a:0"]
    else:
        command += ["-map", "0:v:0"]
    command += ["-vsync", "vfr", "-enc_time_base:v", "1:1000",
                "-c:v", "libx264", "-preset", "veryfast", "-crf", str(crf),
                "-threads", "2",
                "-x264-params", "fps=30/1:force-cfr=0",
                "-pix_fmt", "yuv420p", "-video_track_timescale", "1000000"]
    if audio is not None:
        command += ["-c:a", "aac", "-b:a", "64k"]
    command += ["-t", str(duration_s), "-movflags", "+faststart", str(output)]
    return command


@dataclass
class RecordingHost:
    """What the recorder needs from the card.

    ``add_tap(lane, callback)`` / ``remove_tap(lane, callback)`` are the
    ``CoreBridge`` tap hooks; ``acquire_camera`` / ``release_camera`` keep the
    front RTSP pull alive for the duration of the take.
    """

    output_dir: Path
    add_tap: Callable[[str, Callable], None]
    remove_tap: Callable[[str, Callable], None]
    acquire_camera: Optional[Callable[[], Optional[bool]]] = None
    release_camera: Optional[Callable[[], None]] = None
    start_timeout_s: float = 5.0


def _encode(session, spool_dir, frames, output_dir, audio_path=None):
    """Encode the spooled frames into a hidden temp MP4.

    Returns ``(final_path, temp_path, frames_encoded)``.
    """
    if session.cancelled:
        raise RecordingError("RECORD_CANCELLED", "Video recording was cancelled")
    session.set_state("encoding")
    listing, kept = prepare_frames(spool_dir, frames, session.duration_s)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = output_dir / ("video_%s.mp4" % stamp)
    # The leading dot keeps list/delete away from a half-written file; the
    # .mp4 suffix lets ffmpeg pick its muxer.
    temp = path.with_name(f".{path.stem}.{uuid4().hex}.mp4")
    with tempfile.TemporaryFile() as errors:
        session.set_temp_output(temp)
        if session.cancelled:
            raise RecordingError("RECORD_CANCELLED", "Video recording was cancelled")
        process = subprocess.Popen(
            encoder_command(listing, audio_path, temp, session.duration_s,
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
                if process.returncode != 0 or not temp.exists() or not temp.stat().st_size:
                    errors.seek(0)
                    raise RecordingError("AV_ENCODE_FAILED", errors.read(4096).decode("utf-8", "replace"))
                return path, temp, kept


def record_av(host, session, *, collect_audio=True, audio_meta=None):
    """Collect JPEG/PCM from the bridge taps, then mux H.264(+AAC) with ffmpeg."""
    buffer = InputBuffer()

    def on_video(message):
        buffer.put("video", message_stamp_ns(message), bytes(getattr(message, "data", b"") or b""))

    def on_audio(message):
        buffer.put("audio", message_stamp_ns(message), bytes(getattr(message, "data", b"") or b""))

    taps = []
    camera_held = complete = False
    try:
        directory = host.output_dir / "videos"
        directory.mkdir(parents=True, exist_ok=True)
        if host.acquire_camera is not None:
            # False: the lane has no RTSP URL or media_workers is off. Waiting
            # start_timeout_s for a frame that cannot come would misreport a
            # config error as a slow stream.
            if host.acquire_camera() is False:
                raise RecordingError(
                    "CAMERA_UNAVAILABLE",
                    f"前置相机 {VIDEO_LANE} 未配置 RTSP 流或媒体拉流未开启，无法录像")
            camera_held = True
        host.add_tap(VIDEO_LANE, on_video)
        taps.append((VIDEO_LANE, on_video))
        if collect_audio:
            host.add_tap(AUDIO_LANE, on_audio)
            taps.append((AUDIO_LANE, on_audio))
        with tempfile.TemporaryDirectory(prefix=".av-", dir=str(directory)) as tmp:
            tmp = Path(tmp)
            result = collect(buffer, tmp, session.duration_s, session.cancel_event,
                             collect_audio=collect_audio, start_timeout_s=host.start_timeout_s)
            # Stop feeding the buffer before the CPU-heavy encode.
            for lane, callback in taps:
                host.remove_tap(lane, callback)
            taps.clear()
            audio_path = (tmp / "audio.wav") if collect_audio else None
            path, temp, frames_encoded = _encode(session, tmp, result.frames, directory, audio_path)
            try:
                sa.publish_file(temp, path)
            except FileExistsError:
                raise RecordingError("FILE_EXISTS", "A recording with this timestamp already exists")
            temp.unlink(missing_ok=True)
            session.set_final_output(path)
            complete = True
        payload = {"ok": True, "media_type": "video", "file_path": str(path),
                   "include_audio": bool(collect_audio), "video_timing": "vfr",
                   "timestamp_source": "bridge_publish_header", "camera": VIDEO_LANE,
                   "recorded_duration_s": session.duration_s,
                   "frames": frames_encoded,
                   "video_width": result.video_width, "video_height": result.video_height,
                   "captured_at": datetime.now().astimezone().isoformat(timespec="seconds")}
        if collect_audio:
            payload["audio_codec"] = "aac"
            payload.update(result.audio_info or {})
        # What the take actually received wins over what the card expected.
        collected_state = payload.pop("audio_state", None)
        payload.update(audio_meta or {})
        if collected_state is not None:
            payload["audio_state"] = collected_state
        return payload
    except Exception as exc:
        return {"ok": False, "code": getattr(exc, "code", "AV_RECORD_FAILED"), "message": str(exc)}
    finally:
        buffer.close()
        for lane, callback in taps:
            try:
                host.remove_tap(lane, callback)
            except Exception:
                pass
        if camera_held and host.release_camera is not None:
            try:
                host.release_camera()
            except Exception as exc:
                print(f"[vision_capture] release_camera failed: {exc}", flush=True)
        sa.terminate_process(session.process)
        session.set_process(None)
        if not complete:
            session.discard_output()

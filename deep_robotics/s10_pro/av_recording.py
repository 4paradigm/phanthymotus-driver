"""Video recording for the S10 Pro ``vision_capture`` card.

Two halves:

- the input source, :class:`BridgeInput`: the card taps ``CoreBridge`` in
  process. The S10 driver publishes the front camera and the microphone into
  Agent Core's DDS domain from loopback-only bridge processes, so a second
  subscriber inside the driver would need its own DDS profile. Instead both
  inputs come from taps: the bridge hands the recorder each message object
  before it is queued for DDS, with the stamp the publisher put in the header.
- the recorder: a bounded input buffer, the ffmpeg concat list and encode
  command, the hidden-temp-file encode with cancel and timeout, and
  :func:`record_av`, which collects, encodes and publishes one take.

The card supplies a :class:`RecordingHost` whose ``source`` is an input source
with two methods: ``start(put)`` begins delivering video and audio and calls
``put(kind, stamp_ns, data)`` for each item, and ``stop()`` ends delivery.

This is the A3 driver's recorder, brought here for this card. A3, G1 and bumi
carry their own copies; one shared recorder for all of them is tracked in #999.

``media_collect`` owns the collection loop and audio placement; this module
imports it one-way.
"""


import re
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
from common.ffmpeg import ffmpeg_executable
from deep_robotics.s10_pro.media_collect import (
    DEFAULT_START_TIMEOUT_S, RATE, RecordingError, collect, looks_like_jpeg)

ENCODE_TIMEOUT_S = 30
MAX_QUEUE_ITEMS = 512
MAX_QUEUE_BYTES = 16 * 1024 * 1024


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
            if kind == "video" and not looks_like_jpeg(data):
                # A truncated frame is skipped before its stamp is examined:
                # a broken frame must not end the take, whichever stamp it
                # came with. The collector notices a stall if frames keep
                # failing.
                return
            if stamp_ns <= 0 or not -0.1 <= age <= 2.0:
                self.error = RecordingError(
                    "INVALID_MEDIA_TIMESTAMP", "Media must use a fresh ROS wall clock stamp")
            elif kind == "audio" and (not data or len(data) % 2 or len(data) > RATE * 2):
                self.error = RecordingError(
                    "INVALID_AUDIO", "Expected bounded mono 16 kHz s16le PCM")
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


def prepare_frames(directory, frames, duration_s):
    """Write an ffmpeg concat list that carries each frame's real duration.

    Frame *i* lasts until frame *i+1* starts; the last one lasts until the end
    of the window. Two frames that round to the same millisecond keep the first;
    dropping one frame beats aborting a finished take. The concat demuxer
    ignores the final ``duration`` unless the last file is listed once more,
    hence the repeat.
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


_FPS_MODE_MIN = (5, 1)  # ffmpeg 5.1 replaced -vsync with -fps_mode; 9 dropped -vsync.
_fps_mode = {}


def _supports_fps_mode(executable):
    """True when *executable* is ffmpeg 5.1 or newer. Asked once per executable."""
    if executable not in _fps_mode:
        try:
            first = subprocess.run([executable, "-version"], stdin=subprocess.DEVNULL,
                                   capture_output=True, text=True, timeout=10).stdout.splitlines()[0]
            numbers = re.findall(r"(\d+)", first.split("ffmpeg version", 1)[1])
            version = tuple(int(n) for n in numbers[:2])
            _fps_mode[executable] = version >= _FPS_MODE_MIN
        except Exception:
            _fps_mode[executable] = False  # the old spelling is accepted by every older build
    return _fps_mode[executable]


def encoder_command(listing, audio, output, duration_s, crf=18, executable="ffmpeg",
                    fps_mode=None):
    """Build the ffmpeg mux command; *audio* is None for a video-only take.

    *fps_mode* selects the variable-frame-rate flag by spelling: True is
    ``-fps_mode vfr`` (ffmpeg 5.1 and newer), False is the older ``-vsync vfr``.
    Left as None it is read from the executable's version.
    """
    if fps_mode is None:
        fps_mode = _supports_fps_mode(executable)
    command = [executable, "-nostdin", "-y", "-loglevel", "error",
               "-f", "concat", "-safe", "0", "-i", str(listing)]
    if audio is not None:
        command += ["-i", str(audio), "-map", "0:v:0", "-map", "1:a:0"]
    else:
        command += ["-map", "0:v:0"]
    command += ["-fps_mode", "vfr"] if fps_mode else ["-vsync", "vfr"]
    command += ["-enc_time_base:v", "1:1000",
                "-c:v", "libx264", "-preset", "veryfast", "-crf", str(crf),
                "-threads", "2",
                "-x264-params", "fps=30/1:force-cfr=0",
                "-pix_fmt", "yuv420p", "-video_track_timescale", "1000000"]
    if audio is not None:
        command += ["-c:a", "aac", "-b:a", "64k"]
    command += ["-t", str(duration_s), "-movflags", "+faststart", str(output)]
    return command


@dataclass(frozen=True)
class RecordingHost:
    """What the recorder needs from the card; the card supplies an adapter.

    ``source`` is the input source: ``start(put)`` begins delivering items and
    calls ``put(kind, stamp_ns, data)`` for each (``kind`` is ``"video"`` or
    ``"audio"``), ``stop()`` ends delivery and is always called, including when
    the take fails. ``timestamp_source`` and ``camera`` describe the stamps for
    the result.
    """

    output_dir: Path
    source: object
    # How long to wait for the first video frame (a cold camera can be slow to
    # start); the card sets it from ``frame_wait_s``.
    start_timeout_s: float = DEFAULT_START_TIMEOUT_S
    timestamp_source: str = "bridge_publish_header"
    camera: Optional[str] = None


def _encode(session, spool_dir, frames, output_dir, audio_path=None):
    """Encode the spooled frames into a hidden temp MP4.

    Returns ``(final_path, temp_path, frames_encoded)``. Both names are
    registered on the session, which owns them from here on, so
    :meth:`RecordingSlot.stop` can terminate the encoder and a cancelled take
    can remove what it wrote. *audio_path* is None for a video-only take.
    """
    if session.cancelled:
        raise RecordingError("RECORD_CANCELLED", "Video recording was cancelled")
    executable = ffmpeg_executable()
    if not executable:
        raise RecordingError("ENCODER_UNAVAILABLE", "Recording requires ffmpeg")
    session.set_state("encoding")
    listing, kept = prepare_frames(spool_dir, frames, session.duration_s)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = output_dir / ("video_%s.mp4" % stamp)
    # Encode into a hidden temp file: a half-written MP4 must never be visible
    # to list/delete, and only a finished file gets published. The name keeps
    # the .mp4 suffix so ffmpeg can pick its muxer; the leading dot keeps
    # list/delete from touching it. Do not pre-create it: let ffmpeg create the
    # destination itself so its overwrite policy never rejects an empty file.
    temp = path.with_name(f".{path.stem}.{uuid4().hex}.mp4")
    with tempfile.TemporaryFile() as errors:
        session.set_temp_output(temp)
        if session.cancelled:
            raise RecordingError("RECORD_CANCELLED", "Video recording was cancelled")
        process = subprocess.Popen(
            encoder_command(listing, audio_path, temp, session.duration_s,
                            executable=executable),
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


def stop_source(source):
    """Call ``source.stop()`` and report whether it returned without raising."""
    try:
        source.stop()
        return True
    except Exception:
        return False


def record_av(host, session, *, collect_audio=True, audio_meta=None):
    """Collect JPEG/PCM, then mux H.264+AAC through ffmpeg.

    ``collect_audio=False`` records video only. ``audio_meta`` carries the
    card's microphone-probe facts into the result.
    """
    buffer = InputBuffer()
    complete = False
    stopped = False
    try:
        directory = host.output_dir / "videos"
        directory.mkdir(parents=True, exist_ok=True)
        host.source.start(buffer.put)
        with tempfile.TemporaryDirectory(prefix=".av-", dir=str(directory)) as tmp:
            result = collect(buffer, Path(tmp), session.duration_s, session.cancel_event,
                             collect_audio=collect_audio,
                             start_timeout_s=host.start_timeout_s)
            # Stop feeding the buffer before the CPU-heavy encode.
            stopped = stop_source(host.source)
            audio_path = (Path(tmp) / "audio.wav") if collect_audio else None
            path, temp, frames_encoded = _encode(session, Path(tmp), result.frames,
                                                 directory, audio_path)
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
                   "timestamp_source": host.timestamp_source,
                   "recorded_duration_s": session.duration_s,
                   "frames": frames_encoded,
                   "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                   "video_width": result.video_width,
                   "video_height": result.video_height}
        if host.camera is not None:
            payload["camera"] = host.camera
        if collect_audio:
            payload["audio_codec"] = "aac"
            if result.audio_info:
                payload.update(result.audio_info)
        # The probe describes the microphone before the window opened; what the
        # take actually received (interrupted, no_signal, where it stopped) is
        # the fact the caller needs, so it wins over the probe's state.
        collected_state = payload.pop("audio_state", None)
        payload.update(audio_meta or {})
        if collected_state is not None:
            payload["audio_state"] = collected_state
        elif "audio_state" not in payload:
            # No audio was collected and the card gave no reason: it was not
            # requested.
            payload["audio_state"] = "disabled"
        return payload
    except Exception as exc:
        return {"ok": False, "code": getattr(exc, "code", "AV_RECORD_FAILED"), "message": str(exc)}
    finally:
        # Stop the source also when the take failed before collection ended,
        # so no callback keeps writing into a closed buffer. A stop that
        # already succeeded is not repeated.
        if not stopped:
            stop_source(host.source)
        buffer.close()
        sa.terminate_process(session.process)
        session.set_process(None)
        if not complete:
            # The session removes only what it registered: the hidden temp,
            # plus the final name if this take published it. A refused publish
            # registers nothing final, so an earlier recording's file survives.
            session.discard_output()

def message_stamp_ns(message):
    """ROS header stamp of *message* in nanoseconds, or 0 when absent."""
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return 0
    return int(getattr(stamp, "sec", 0)) * 1_000_000_000 + int(getattr(stamp, "nanosec", 0))


class BridgeInput:
    """Input source for :class:`RecordingHost`: the bridge's video and mic lanes.

    ``start(put)`` keeps the front RTSP pull alive for the take and adds a tap
    per lane; every message is handed to ``put`` with its header stamp.
    ``stop()`` removes the taps and releases the camera. It is idempotent, so
    the recorder may call it after a successful collection and again during
    cleanup.

    The S10 mic stamps are SSH arrival times, so PCM is placed on a sample
    clock: see ``SampleClockAssembler``.
    """

    def __init__(self, bridge, video_lane, audio_lane, *, collect_audio=True,
                 acquire_camera: Optional[Callable[[], Optional[bool]]] = None,
                 release_camera: Optional[Callable[[], None]] = None,
                 unconfigured_message="The camera stream is not configured"):
        self._bridge = bridge
        self._video_lane = video_lane
        self._audio_lane = audio_lane
        self._unconfigured_message = unconfigured_message
        self._collect_audio = collect_audio
        self._acquire_camera = acquire_camera
        self._release_camera = release_camera
        self._taps = []
        self._camera_held = False
        self.started = False

    def start(self, put):
        if self.started:
            return
        if self._acquire_camera is not None:
            # False: the lane has no RTSP URL or media_workers is off. Waiting
            # start_timeout_s for a frame that cannot come would misreport a
            # config error as a slow stream.
            if self._acquire_camera() is False:
                raise RecordingError("CAMERA_UNAVAILABLE", self._unconfigured_message)
            self._camera_held = True

        def on_video(message):
            put("video", message_stamp_ns(message), bytes(getattr(message, "data", b"") or b""))

        def on_audio(message):
            # The recorder muxes mono 16 kHz s16le PCM. audio.py is the only
            # publisher on the mic lane today; anything else is ignored here
            # instead of reaching the buffer, where it would end the take.
            if getattr(message, "format", None) != "audio/pcm-16k":
                return
            put("audio", message_stamp_ns(message), bytes(getattr(message, "data", b"") or b""))

        try:
            self._bridge.add_tap(self._video_lane, on_video)
            self._taps.append((self._video_lane, on_video))
            if self._collect_audio:
                self._bridge.add_tap(self._audio_lane, on_audio)
                self._taps.append((self._audio_lane, on_audio))
        except Exception:
            # Report why the start failed, not a cleanup error on top of it;
            # record_av calls stop() again in its cleanup and retries there.
            try:
                self.stop()
            except Exception:
                pass
            raise
        self.started = True

    def stop(self):
        """Remove the taps and release the camera.

        Raises when a tap or the camera could not be released, and keeps what
        is still held, so the recorder's cleanup can call ``stop()`` again and
        retry instead of leaving the front lane held by a finished take.
        """
        kept = []
        for lane, callback in self._taps:
            try:
                self._bridge.remove_tap(lane, callback)
            except Exception:
                kept.append((lane, callback))
        self._taps = kept
        failure = None
        if self._camera_held and self._release_camera is not None:
            try:
                self._release_camera()
                self._camera_held = False
            except Exception as exc:
                print(f"[vision_capture] release_camera failed: {exc}", flush=True)
                failure = exc
        self.started = False
        if failure is not None:
            raise failure
        if kept:
            raise RuntimeError(f"could not remove {len(kept)} bridge tap(s)")

"""Bounded A/V collection for the S10 Pro recorder: spool JPEGs + PCM.

Forked from ``agibot/A3/media_collect.py``; the window rules are the same —
start timeout, ``duration_s`` window, 3 s video interruption, 500 ms clock
check, 256 MB spool limit, frame ordering, and a PCM overlap above 250 ms is a
clock fault.

Deliberate fork. The repo has other copies of this recording core
(``agibot/A3/media_collect.py`` + ``av_recording.py``, ``unitree/g1/
av_recording.py``) and none lives in ``common/``. Lifting one into ``common/``
would change cards that are already merged and in use, so this card keeps its
own copy and touches no other driver. Consequence: a fix to the shared loop in
one copy does not reach the others; port it by hand. Differences from the A3
copy are listed below; everything else (window rules, InputBuffer limits
aside) is meant to match.

What differs from A3, and why:

* No high-quality profile: the recorder uses the published 640x360 front
  camera frames as they are, so there is no width gate before the window.
* A3-only knobs are dropped: ``origin_delay_s`` (an A3 media-node stall),
  ``video_min_width`` / ``video_wait_s`` / ``quality`` (A3's relay HQ
  profile), strict audio mode (this card never fails a take on audio) and
  ``AudioBurstAssembler._stretch`` (A3's 12.8 kHz capture endpoint).
* Audio is placed on a sample clock. The S10 microphone card reads ``arecord``
  over SSH and stamps every 32 ms frame when it arrives, minus one frame
  duration, as an estimate of its *first* sample (``audio.py``). Arrivals bunch
  up over SSH, so placing each frame by its stamp (the A3 approach) would treat
  a bunch as overlap and trim real samples. ``SampleClockAssembler`` converts
  the first stamp to an end-of-chunk time, lays frames back to back from there,
  and re-anchors only when a stamp runs ahead of the sample clock by more than
  ``MAX_GAP_S`` — that is, when samples were really lost.
"""

from __future__ import annotations

import contextlib
import sys
import time
import wave
from array import array
from collections import deque
from pathlib import Path
from typing import Protocol

RATE = 16000
MAX_GAP_S = 0.25
MAX_SPOOL_BYTES = 256 * 1024 * 1024
DEFAULT_START_TIMEOUT_S = 5.0
VIDEO_INTERRUPT_S = 3.0

JPEG_SOI = b"\xff\xd8"
JPEG_EOI = b"\xff\xd9"
# SOF markers that carry the frame dimensions; C4 (DHT), C8 (JPG) and CC (DAC)
# are not frame headers.
_SOF_MARKERS = frozenset(
    (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7,
     0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF))


class RecordingError(RuntimeError):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def looks_like_jpeg(data):
    data = bytes(data or b"")
    return data.startswith(JPEG_SOI) and data.endswith(JPEG_EOI)


def jpeg_dimensions(data):
    """Return ``(width, height)`` from a JPEG header, or None if unparsable."""
    data = bytes(data or b"")
    size = len(data)
    if size < 4 or not data.startswith(JPEG_SOI):
        return None
    index = 2
    while index + 1 < size:
        if data[index] != 0xFF:
            index += 1
            continue
        marker = data[index + 1]
        if marker == 0xFF:
            index += 1
            continue
        if marker == 0x00 or 0xD0 <= marker <= 0xD9:
            index += 2
            continue
        if index + 3 >= size:
            return None
        length = (data[index + 2] << 8) | data[index + 3]
        if length < 2:
            return None
        if marker in _SOF_MARKERS:
            if index + 8 >= size:
                return None
            height = (data[index + 5] << 8) | data[index + 6]
            width = (data[index + 7] << 8) | data[index + 8]
            return (width, height) if width and height else None
        index += 2 + length
    return None


class FrameBuffer(Protocol):
    """Thread-safe bounded queue that yields (kind, stamp_ns, data, received_mono, age)."""

    def get(self, timeout_s: float):
        """Return an item or ``None`` on timeout."""


class CollectResult:
    """Immutable result of a successful collect."""

    def __init__(self, frames, audio_info, video_width=None, video_height=None):
        self.frames = frames  # [(relative_s, filename), …]
        self.audio_info = audio_info  # {audio_samples, audio_gap_s, …} or None
        self.video_width = video_width
        self.video_height = video_height


class AudioTimeline:
    """Place PCM on the video clock, padding gaps with silence.

    Always tolerant: a microphone that stops mid-take does not abort the
    recording. ``finish`` reports ``audio_state`` (ok / interrupted /
    no_signal) so the card keeps the video and tells the caller what happened.
    *stamp_ns* passed to :meth:`add` is the time of the chunk's **last** sample.
    """

    def __init__(self, wav, origin_ns, duration_s):
        self.wav = wav
        self.origin_ns = origin_ns
        self.limit = round(duration_s * RATE)
        self.position = 0
        self.padded = 0
        self.trimmed = 0
        self.received = 0
        self.last_stamp = None
        self.has_signal = False
        self.interrupted = False
        self.interruption_at_s = None
        wav.setparams((1, 2, RATE, 0, "NONE", "not compressed"))

    def mark_interrupted(self):
        if self.interrupted:
            return
        self.interrupted = True
        self.interruption_at_s = self.position / RATE

    def _pad(self, count):
        if count > round(MAX_GAP_S * RATE):
            self.mark_interrupted()
        self.wav.writeframesraw(b"\0\0" * count)
        self.position += count
        self.padded += count

    def add(self, stamp_ns, pcm):
        if not pcm or len(pcm) % 2 or len(pcm) > RATE * 2:
            raise RecordingError("INVALID_AUDIO", "Expected bounded mono 16 kHz s16le PCM")
        if self.last_stamp is not None and stamp_ns <= self.last_stamp:
            raise RecordingError("INVALID_MEDIA_TIMESTAMP", "PCM timestamps moved backwards or repeated")
        self.last_stamp = stamp_ns
        samples = len(pcm) // 2
        start = round((stamp_ns - self.origin_ns) * RATE / 1e9) - samples
        end = min(start + samples, self.limit)
        if end <= 0 or start >= self.limit:
            return
        start_clip = max(start, 0)
        if start_clip > self.position:
            self._pad(start_clip - self.position)
        overlap = max(0, self.position - start_clip)
        if overlap > round(MAX_GAP_S * RATE):
            raise RecordingError("INVALID_MEDIA_TIMESTAMP", "PCM overlap exceeded 250 ms")
        begin = max(self.position, start_clip)
        if begin >= end:
            self.trimmed += samples
            return
        chunk = pcm[(begin - start) * 2:(end - start) * 2]
        values = array("h", chunk)
        if sys.byteorder != "little":
            values.byteswap()
        self.has_signal = self.has_signal or any(values)
        self.wav.writeframesraw(chunk)
        self.received += len(chunk) // 2
        self.trimmed += overlap
        self.position = end

    def finish(self):
        self._pad(self.limit - self.position)
        if not self.has_signal:
            state = "no_signal"
        elif self.interrupted or self.padded > self.limit * 0.10:
            state = "interrupted"
        else:
            state = "ok"
        info = {"audio_samples": self.position, "audio_gap_s": round(self.padded / RATE, 3),
                "audio_overlap_trim_s": round(self.trimmed / RATE, 3), "audio_state": state}
        if self.interruption_at_s is not None:
            info["audio_interrupted_at_s"] = round(self.interruption_at_s, 3)
        return info


class SampleClockAssembler:
    """Lay arecord chunks back to back; re-anchor only on a real gap.

    The chunk stamps come from arrival times, so their spacing jitters with SSH
    and scheduling while the samples themselves are continuous. Stamps mark the
    first sample; the timeline wants the last, so each is shifted by the chunk
    duration. The first chunk anchors the clock; each later chunk is placed right after the previous one.
    When a chunk arrives more than ``MAX_GAP_S`` after the sample clock says it
    should have ended, samples were lost upstream: the clock jumps to the
    arrival time and the timeline pads the hole with silence.
    """

    def __init__(self, timeline):
        self.timeline = timeline
        self.clock_end_ns = None
        self.reanchors = 0

    @property
    def position(self):
        return self.timeline.position

    @property
    def pending_duration_s(self):
        return 0.0

    def mark_interrupted(self):
        self.timeline.mark_interrupted()

    def add(self, stamp_ns, pcm):
        """*stamp_ns* is the chunk's first-sample time, as audio.py publishes it."""
        if not pcm or len(pcm) % 2 or len(pcm) > RATE * 2:
            raise RecordingError("INVALID_AUDIO", "Expected bounded mono 16 kHz s16le PCM")
        duration_ns = round(len(pcm) // 2 * 1e9 / RATE)
        stamped_end = stamp_ns + duration_ns
        if self.clock_end_ns is None:
            placed = stamped_end
        else:
            placed = self.clock_end_ns + duration_ns
            if stamped_end - placed > MAX_GAP_S * 1e9:
                placed = stamped_end
                self.reanchors += 1
        self.clock_end_ns = placed
        self.timeline.add(placed, pcm)

    def finish(self):
        return {**self.timeline.finish(),
                "audio_timestamp_mode": "arrival_anchored_sample_clock",
                "audio_reanchors": self.reanchors}


def collect(buffer: FrameBuffer, directory: Path, duration_s, cancel, *,
            collect_audio=True, start_timeout_s=DEFAULT_START_TIMEOUT_S) -> CollectResult:
    """Spool JPEGs and PCM for one take and validate the timing.

    The first video frame opens the window; audio that arrived before it is
    kept and placed relative to that frame. ``collect_audio=False`` records
    video only and writes no WAV. Raises :class:`RecordingError` on cancel,
    no video, a 3 s video stall, a clock jump, or the spool limit.
    """
    frames: list[tuple[float, str]] = []
    pre_audio: deque[tuple[int, bytes]] = deque(maxlen=64)
    origin = origin_mono = timeline = None
    last_audio_received = None
    last_video_mono = time.monotonic()
    deadline = last_video_mono + float(start_timeout_s)
    total_bytes = 0
    video_width = video_height = None

    audio_file = (wave.open(str(directory / "audio.wav"), "wb") if collect_audio
                  else contextlib.nullcontext())
    with audio_file as wav:
        if collect_audio:
            wav.setparams((1, 2, RATE, 0, "NONE", "not compressed"))
        while True:
            if cancel.is_set():
                raise RecordingError("RECORD_CANCELLED", "Video recording was cancelled")
            now = time.monotonic()
            if now >= deadline:
                break
            # A microphone that goes quiet mid-take is reported, not fatal.
            if timeline is not None:
                since = last_audio_received if last_audio_received is not None else origin_mono
                if now - since > MAX_GAP_S + 0.75:
                    timeline.mark_interrupted()
            if frames and now - last_video_mono > VIDEO_INTERRUPT_S:
                raise RecordingError("VIDEO_INTERRUPTED", "No camera frame received for 3 seconds")
            item = buffer.get(min(0.05, deadline - now))
            if item is None:
                continue
            kind, stamp_ns, data, received, age = item
            if kind == "audio":
                last_audio_received = received
            if origin is None:
                if kind == "audio":
                    if collect_audio:
                        pre_audio.append((stamp_ns, data))
                    continue
                dims = jpeg_dimensions(data)
                if dims:
                    video_width, video_height = dims
                origin = stamp_ns
                origin_mono = received - age
                deadline = origin_mono + duration_s
                if collect_audio:
                    timeline = SampleClockAssembler(AudioTimeline(wav, origin, duration_s))
                    for stamp, pcm in pre_audio:
                        timeline.add(stamp, pcm)
                pre_audio.clear()
            # skew > 0: the stamp is ahead of its arrival (a clock fault).
            # Video must also not arrive more than 500 ms late; audio is placed
            # by the sample clock, so late delivery only costs placement.
            relative = (stamp_ns - origin) / 1e9
            skew = relative - (received - origin_mono)
            if skew > 0.5 or (kind != "audio" and skew < -0.5):
                raise RecordingError(
                    "INVALID_MEDIA_TIMESTAMP",
                    "Media clock jumped or delivery exceeded 500 ms (%s skew %.3f s)" % (kind, skew))
            if kind == "audio":
                if timeline is not None:
                    timeline.add(stamp_ns, data)
                continue
            if relative < 0 or relative >= duration_s - 0.001:
                continue
            if frames and relative <= frames[-1][0]:
                raise RecordingError("INVALID_MEDIA_TIMESTAMP", "Video timestamps moved backwards or repeated")
            total_bytes += len(data)
            if total_bytes > MAX_SPOOL_BYTES or len(frames) >= 1000:
                raise RecordingError("RECORD_SPOOL_LIMIT", "Recording temporary storage limit exceeded")
            name = "%06d.jpg" % len(frames)
            (directory / name).write_bytes(data)
            frames.append((relative, name))
            last_video_mono = received
        if not frames:
            raise RecordingError(
                "VIDEO_UNAVAILABLE",
                "No front camera frame arrived within %g seconds" % float(start_timeout_s))
        if time.monotonic() - last_video_mono > VIDEO_INTERRUPT_S:
            raise RecordingError("VIDEO_INTERRUPTED", "Camera stopped before recording ended")
        audio_info = timeline.finish() if timeline is not None else None
    return CollectResult(frames, audio_info, video_width=video_width, video_height=video_height)

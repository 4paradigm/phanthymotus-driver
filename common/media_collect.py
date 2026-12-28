"""Bounded A/V collection for a ``vision_capture`` recording.

Spool JPEG frames and PCM, and own the audio timeline. The loop is the
camera- and transport-independent half of a recording: the start timeout, the
``duration_s`` window, video interruption, media clock validation, spool limits
and frame ordering.

How PCM chunks land on the timeline depends on how the robot stamps them, so
the caller passes the placement in (``place_audio``); without one, each chunk's
stamp is taken as the time of its last sample. S10 passes its
``SampleClockAssembler`` (``deep_robotics/s10_pro/bridge_recording.py``).

Taken from the A3 driver's recording loop. S10 Pro is the only user today;
A3, G1 and bumi still carry their own loops, and moving them here is #999.
"""

from __future__ import annotations

import contextlib
import sys
import time
import wave
from array import array
from collections import deque
from pathlib import Path
from typing import Callable, Optional, Protocol

from common.jpeg import jpeg_dimensions


RATE = 16000
MAX_GAP_S = 0.25
MAX_SPOOL_BYTES = 256 * 1024 * 1024
DEFAULT_START_TIMEOUT_S = 5.0


class RecordingError(RuntimeError):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class FrameBuffer(Protocol):
    """Thread-safe bounded queue that yields (kind, stamp_ns, data, received_mono, age)."""

    def get(self, timeout_s: float):
        """Return an item or ``None`` on timeout."""


class CollectResult:
    """Immutable result of a successful collect."""

    def __init__(self, frames: list[tuple[float, str]], audio_info, video_width=None,
                 video_height=None):
        self.frames = frames  # [(relative_s, filename), …]
        self.audio_info = audio_info  # {audio_samples, audio_gap_s, …} or None
        self.video_width = video_width  # of the first frame, or None
        self.video_height = video_height


class AudioTimeline:
    """Place PCM on the video clock, trimming overlap and bounding gap fill.

    A dead or silent microphone does not abort the take. Gaps are filled with
    silence and the final result reports ``audio_state`` (ok / interrupted /
    no_signal) so the card can keep the video and tell the user what happened.
    A PCM stamp that moves backwards, or overlaps more than ``MAX_GAP_S``, is
    a clock fault and still raises.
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
        """Record that the microphone stopped delivering at the current position."""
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
        info = {"audio_samples": self.position, "audio_gap_s": self.padded / RATE,
                "audio_overlap_trim_s": self.trimmed / RATE, "audio_state": state}
        if self.interruption_at_s is not None:
            info["audio_interrupted_at_s"] = round(self.interruption_at_s, 3)
        return info


def collect(buffer: FrameBuffer, directory: Path, duration_s: int, cancel,
            *, collect_audio=True, start_timeout_s=DEFAULT_START_TIMEOUT_S,
            place_audio: Optional[Callable[["AudioTimeline"], object]] = None) -> CollectResult:
    """Spool JPEGs and PCM, validate all timing constraints.

    The first video frame opens the window. *collect_audio=False* records video
    only; with audio, a dead or silent microphone is reported in the result
    instead of aborting the take. *start_timeout_s* bounds the wait for the
    first video frame. *place_audio* wraps the :class:`AudioTimeline` in the
    robot's placement (an object with ``add``, ``mark_interrupted`` and
    ``finish``); left as None, chunks go onto the timeline by their stamps.

    Returns a :class:`CollectResult`.  Raises :class:`RecordingError` on any
    violation: cancelled, unavailable, clock jump, spool limit.
    """
    frames: list[tuple[float, str]] = []
    pre_audio: deque[tuple[int, bytes]] = deque(maxlen=64)
    origin = origin_mono = timeline = None
    last_audio_received = None
    last_video_mono = time.monotonic()
    deadline = last_video_mono + float(start_timeout_s)
    total_bytes = 0
    video_width = video_height = None

    # A video-only take never touches the audio path, so it leaves no WAV behind.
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
            # --- audio idle detection ---
            if timeline is not None:
                since = last_audio_received if last_audio_received is not None else origin_mono
                idle_s = now - since
                # Liveness, not sample-gap validation: a GIL/scheduler stall on
                # the robot must not abort a healthy stream. Real missing PCM is
                # caught by AudioTimeline's 250 ms gap check.
                budget_s = MAX_GAP_S + 0.75
                if idle_s > budget_s:
                    # Keep the video: stop waiting for PCM, mark where it
                    # stopped, and let the window finish.
                    timeline.mark_interrupted()
            # --- video interruption detection ---
            if frames and now - last_video_mono > 3.0:
                raise RecordingError(
                    "VIDEO_INTERRUPTED", "No camera frame received for 3 seconds"
                )
            # --- dequeue a frame ---
            item = buffer.get(min(0.05, deadline - now))
            if item is None:
                continue
            kind, stamp_ns, data, received, age = item
            if kind == "audio":
                last_audio_received = received
            # --- origin bootstrap ---
            if origin is None:
                if kind == "audio":
                    if collect_audio:
                        pre_audio.append((stamp_ns, data))
                    continue
                # The first frame's size is reported with the recording, as the
                # photo's is. A frame whose header cannot be read still starts
                # the take; only its size is left out.
                dims = jpeg_dimensions(data)
                if dims:
                    video_width, video_height = dims
                origin = stamp_ns
                origin_mono = received - age
                deadline = origin_mono + duration_s
                if collect_audio:
                    timeline = AudioTimeline(wav, origin, duration_s)
                    if place_audio is not None:
                        timeline = place_audio(timeline)
                    for stamp, pcm in pre_audio:
                        timeline.add(stamp, pcm)
                pre_audio.clear()
            # --- clock drift validation ---
            # skew < 0: the sample arrived late; skew > 0: its stamp is ahead
            # of the time it arrived.  Video must stay within 500 ms both ways.
            # Audio is placed on the timeline by its own clock, not by when
            # it arrived, so arriving late is harmless (up to the input
            # buffer's 2 s age bound); only a stamp running ahead of the
            # arrival time is a clock fault.
            relative = (stamp_ns - origin) / 1e9
            skew = relative - (received - origin_mono)
            if skew > 0.5 or (kind != "audio" and skew < -0.5):
                raise RecordingError(
                    "INVALID_MEDIA_TIMESTAMP",
                    "Media clock jumped or delivery exceeded 500 ms "
                    "(%s skew %.3f s)" % (kind, skew),
                )
            if kind == "audio":
                if timeline is not None:
                    timeline.add(stamp_ns, data)
                continue
            # --- video frame: bounds, ordering, spool ---
            if relative < 0 or relative >= duration_s - 0.001:
                continue
            if frames and relative <= frames[-1][0]:
                raise RecordingError(
                    "INVALID_MEDIA_TIMESTAMP",
                    "Video timestamps moved backwards or repeated",
                )
            total_bytes += len(data)
            if total_bytes > MAX_SPOOL_BYTES or len(frames) >= 1000:
                raise RecordingError(
                    "RECORD_SPOOL_LIMIT",
                    "Recording temporary storage limit exceeded",
                )
            name = "%06d.jpg" % len(frames)
            (directory / name).write_bytes(data)
            frames.append((relative, name))
            last_video_mono = received
        # --- completion checks ---
        if not frames:
            raise RecordingError(
                "VIDEO_UNAVAILABLE",
                "No timestamped RGB frame arrived within %g seconds" % float(start_timeout_s),
            )
        if time.monotonic() - last_video_mono > 3.0:
            raise RecordingError(
                "VIDEO_INTERRUPTED", "Camera stopped before recording ended"
            )
        audio_info = timeline.finish() if timeline is not None else None
    return CollectResult(frames, audio_info, video_width=video_width,
                         video_height=video_height)

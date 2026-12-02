"""Bounded A/V collection: spool JPEGs + PCM, own the audio timeline.

This module owns the collection loop — deadline management (5 s start timeout,
duration_s window), audio idle detection with dynamic budget, video interruption
detection (3 s), media clock drift validation (500 ms), spool byte limits
(256 MB), frame ordering — and the primitives it validates against: the sample
rate, gap budget, spool limit, ``RecordingError``, ``AudioTimeline`` and
``AudioBurstAssembler``.

``av_recording`` imports this module one-way; nothing here imports
``av_recording``.  The loop is unit-testable with the real ``InputBuffer`` or a
fixture buffer.
"""

from __future__ import annotations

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

    def __init__(self, frames: list[tuple[float, str]], audio_info: dict):
        self.frames = frames  # [(relative_s, filename), …]
        self.audio_info = audio_info  # {audio_samples, audio_gap_s, …}


class AudioTimeline:
    """Place PCM on the video clock, trimming overlap and bounding gap fill."""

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
        wav.setparams((1, 2, RATE, 0, "NONE", "not compressed"))

    def _pad(self, count):
        if count > round(MAX_GAP_S * RATE):
            raise RecordingError("AUDIO_INTERRUPTED", "Microphone PCM gap exceeded 250 ms")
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
        if not self.received:
            raise RecordingError("AUDIO_UNAVAILABLE", "No microphone PCM covered the recording")
        self._pad(self.limit - self.position)
        if self.padded > self.limit * 0.10:
            raise RecordingError("AUDIO_INTERRUPTED", "More than 10% of audio samples were missing")
        if not self.has_signal:
            raise RecordingError("AUDIO_NO_SIGNAL", "Only zero PCM received; check microphone mute/capture")
        return {"audio_samples": self.position, "audio_gap_s": self.padded / RATE,
                "audio_overlap_trim_s": self.trimmed / RATE}


class AudioBurstAssembler:
    """Recover sample timing from A3's paced PCM publications.

    A3's media node paces mic chunks at 32 ms with its own clock, so timestamps
    advance roughly monotonically.  We keep the last stamp of each burst and
    tolerate small host-clock scheduling jitter between complete bursts.
    """

    def __init__(self, timeline):
        self.timeline = timeline
        self.pending = bytearray()
        self.last_stamp = None
        self.adjusted_bursts = 0
        self.max_adjust_s = 0.

    @property
    def position(self):
        return self.timeline.position

    @property
    def received(self):
        return self.timeline.received

    @property
    def pending_duration_s(self):
        return len(self.pending) / (RATE * 2)

    def add(self, stamp_ns, pcm):
        if not pcm or len(pcm) % 2 or len(pcm) > RATE * 2:
            raise RecordingError("INVALID_AUDIO", "Expected bounded mono 16 kHz s16le PCM")
        if self.last_stamp is not None:
            delta = (stamp_ns - self.last_stamp) / 1e9
            if delta <= 0:
                raise RecordingError("INVALID_MEDIA_TIMESTAMP", "PCM timestamps moved backwards or repeated")
            if delta > 0.016:
                self.flush()
        if len(self.pending) + len(pcm) > RATE * 2:
            raise RecordingError("INVALID_AUDIO", "PCM publication burst exceeded one second")
        self.pending.extend(pcm)
        self.last_stamp = stamp_ns

    def flush(self):
        if not self.pending:
            return
        t = self.timeline
        samples = len(self.pending) // 2
        stamp = self.last_stamp
        start = round((stamp - t.origin_ns) * RATE / 1e9) - samples
        adjustment = start - t.position
        # Below a full 32 ms input chunk: do not hide a lost standard packet.
        # Preserve the sample clock instead of inserting/trimming on each tiny
        # scheduling fluctuation.
        if t.received and abs(adjustment) <= round(.020 * RATE):
            stamp = t.origin_ns + round((t.position + samples) * 1e9 / RATE)
            if adjustment:
                self.adjusted_bursts += 1
                self.max_adjust_s = max(self.max_adjust_s, abs(adjustment) / RATE)
        t.add(stamp, bytes(self.pending))
        self.pending.clear()

    def finish(self):
        self.flush()
        return {**self.timeline.finish(),
                "audio_timestamp_mode": "paced_and_pcm_sample_clock",
                "audio_adjusted_bursts": self.adjusted_bursts,
                "audio_max_clock_adjust_s": self.max_adjust_s}


def collect(buffer: FrameBuffer, directory: Path, duration_s: int, cancel) -> CollectResult:
    """Spool JPEGs and PCM, validate all timing constraints.

    Returns a :class:`CollectResult`.  Raises :class:`RecordingError` on any
    violation: cancelled, unvailable, interrupted, clock jump, spool limit.
    """
    frames: list[tuple[float, str]] = []
    pre_audio: deque[tuple[int, bytes]] = deque(maxlen=64)
    origin = origin_mono = timeline = None
    last_audio_received = None
    last_video_mono = time.monotonic()
    deadline = last_video_mono + 5.0  # 5 s start timeout
    total_bytes = 0

    with wave.open(str(directory / "audio.wav"), "wb") as wav:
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
                budget_s = MAX_GAP_S + 0.75 + timeline.pending_duration_s
                if idle_s > budget_s:
                    code = "AUDIO_INTERRUPTED" if last_audio_received is not None else "AUDIO_UNAVAILABLE"
                    raise RecordingError(
                        code,
                        "No fresh microphone PCM during recording "
                        "(input idle %.3fs, budget %.3fs, buffered %.3fs)"
                        % (idle_s, budget_s, timeline.pending_duration_s),
                    )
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
                    pre_audio.append((stamp_ns, data))
                    continue
                origin = stamp_ns
                origin_mono = received - age
                deadline = origin_mono + duration_s
                timeline = AudioBurstAssembler(AudioTimeline(wav, origin, duration_s))
                for stamp, pcm in pre_audio:
                    timeline.add(stamp, pcm)
                pre_audio.clear()
            # --- clock drift validation ---
            relative = (stamp_ns - origin) / 1e9
            if abs(relative - (received - origin_mono)) > 0.5:
                raise RecordingError(
                    "INVALID_MEDIA_TIMESTAMP",
                    "Media clock jumped or delivery exceeded 500 ms",
                )
            if kind == "audio":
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
                "No timestamped RGB frame arrived within 5 seconds",
            )
        if time.monotonic() - last_video_mono > 3.0:
            raise RecordingError(
                "VIDEO_INTERRUPTED", "Camera stopped before recording ended"
            )
        audio_info = timeline.finish()
    return CollectResult(frames, audio_info)

"""Bounded A/V collection loop: spool JPEGs + PCM, validate deadlines.

This module owns the 68-line collection loop: deadline management (5 s start
timeout, duration_s window), audio idle detection with dynamic budget, video
interruption detection (3 s), media clock drift validation (500 ms), spool
byte limits (256 MB), frame ordering, and AudioTimeline completion.

Called by ``record_av()`` in ``av_recording.py``; unit-testable in isolation
by passing an ``InputBuffer`` pre-loaded with fixtures.
"""

from __future__ import annotations

import time
import wave
from collections import deque
from pathlib import Path
from typing import Protocol

try:  # package import in the image; flat import in the offline tests
    from .av_recording import (
        MAX_GAP_S,
        MAX_SPOOL_BYTES,
        RATE,
        RecordingError,
    )
except ImportError:  # pragma: no cover - exercised by tests/test_av_recording.py
    from av_recording import (
        MAX_GAP_S,
        MAX_SPOOL_BYTES,
        RATE,
        RecordingError,
    )


class FrameBuffer(Protocol):
    """Thread-safe bounded queue that yields (kind, stamp_ns, data, received_mono, age)."""

    def get(self, timeout_s: float):
        """Return an item or ``None`` on timeout."""


class CollectResult:
    """Immutable result of a successful collect."""

    def __init__(self, frames: list[tuple[float, str]], audio_info: dict):
        self.frames = frames  # [(relative_s, filename), …]
        self.audio_info = audio_info  # {audio_samples, audio_gap_s, …}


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
                budget_s = MAX_GAP_S + 0.1 + timeline.pending_duration_s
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
                timeline = _make_timeline(wav, origin, duration_s)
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


def _make_timeline(wav, origin: int, duration_s: int):
    """Construct AudioBurstAssembler-backed AudioTimeline."""
    try:
        from .av_recording import AudioBurstAssembler, AudioTimeline
    except ImportError:  # pragma: no cover - flat import for offline tests
        from av_recording import AudioBurstAssembler, AudioTimeline

    return AudioBurstAssembler(AudioTimeline(wav, origin, duration_s))

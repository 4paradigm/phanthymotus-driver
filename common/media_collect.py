"""Bounded A/V collection for recording cards: spool JPEGs + PCM, own the audio timeline.

This is the camera- and transport-independent half of a ``vision_capture``
recording, shared by the drivers' cards. It owns the collection loop (start
timeout, ``duration_s`` window, video interruption, media clock validation,
spool limits, frame ordering) and the primitives it validates against: the
sample rate, gap budget, spool limit, ``RecordingError``, ``AudioTimeline`` and
the audio assemblers.

How PCM is placed on the video clock depends on how the microphone stamps its
chunks, so the caller picks an assembler:

* :class:`AudioBurstAssembler` groups paced PCM publications into bursts and
  stretches each burst to its wall-clock length (A3: its capture endpoint
  delivers ~12.8 kHz on a 16 kHz label).
* :class:`SampleClockAssembler` lays chunks back to back on a sample clock and
  re-anchors only when samples were really lost (S10: its mic stamps are SSH
  arrival times, which jitter).

``av_recording`` imports this module one-way; nothing here imports
``av_recording``. The loop is unit-testable with the real ``InputBuffer`` or a
fixture buffer.

The loop was lifted from the A3 driver's recorder and is used by the S10 Pro
card. A3, G1 and bumi still run their own copies; moving them onto this module
is tracked in #999.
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

JPEG_SOI = b"\xff\xd8"
JPEG_EOI = b"\xff\xd9"


def looks_like_jpeg(data):
    return data.startswith(JPEG_SOI) and data.endswith(JPEG_EOI)


# SOF markers that carry the frame dimensions: baseline, extended, progressive
# and the lossless/arithmetic variants.  C4 (DHT), C8 (JPG) and CC (DAC) are
# deliberately absent — they are not frame headers.
_SOF_MARKERS = frozenset(
    (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7,
     0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF))


def jpeg_dimensions(data):
    """Return ``(width, height)`` from a JPEG header, or None if unparsable.

    Only the header is walked, so a truncated payload returns None instead of a
    guessed size.
    """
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
        # Fill bytes (FF FF ...) precede a marker; skip the extra FF.
        if marker == 0xFF:
            index += 1
            continue
        if marker == 0x00 or 0xD0 <= marker <= 0xD9:
            index += 2
            continue
        if index + 3 >= size:
            return None
        length = (data[index + 2] << 8) | (data[index + 3])
        if length < 2:
            return None
        if marker in _SOF_MARKERS:
            if index + 8 >= size:
                return None
            height = (data[index + 5] << 8) | data[index + 6]
            width = (data[index + 7] << 8) | (data[index + 8])
            return (width, height) if width and height else None
        index += 2 + length
    return None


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
                 video_height=None, quality=None):
        self.frames = frames  # [(relative_s, filename), …]
        self.audio_info = audio_info  # {audio_samples, audio_gap_s, …} or None
        self.video_width = video_width
        self.video_height = video_height
        self.quality = quality  # "hq" / "preview" / None (no profile requested)


class AudioTimeline:
    """Place PCM on the video clock, trimming overlap and bounding gap fill.

    ``tolerate_interruptions`` is the recording-card mode: a dead or silent
    microphone does not abort the take. Gaps are filled with silence and the
    final result reports ``audio_state`` (ok / interrupted / no_signal) so the
    caller can keep the video and tell the user what happened. The strict mode
    (default) keeps the original raise-on-any-gap contract for callers that
    treat audio as mandatory.
    """

    def __init__(self, wav, origin_ns, duration_s, tolerate_interruptions=False):
        self.wav = wav
        self.origin_ns = origin_ns
        self.limit = round(duration_s * RATE)
        self.position = 0
        self.padded = 0
        self.trimmed = 0
        self.received = 0
        self.last_stamp = None
        self.has_signal = False
        self.tolerate_interruptions = tolerate_interruptions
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
            if not self.tolerate_interruptions:
                raise RecordingError("AUDIO_INTERRUPTED", "Microphone PCM gap exceeded 250 ms")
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
        if not self.tolerate_interruptions:
            if not self.received:
                raise RecordingError("AUDIO_UNAVAILABLE", "No microphone PCM covered the recording")
            self._pad(self.limit - self.position)
            if self.padded > self.limit * 0.10:
                raise RecordingError("AUDIO_INTERRUPTED", "More than 10% of audio samples were missing")
            if not self.has_signal:
                raise RecordingError("AUDIO_NO_SIGNAL", "Only zero PCM received; check microphone mute/capture")
            state = "ok"
        else:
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
        self.stretched_bursts = 0
        self.stretch_ratio = 1.0

    @property
    def position(self):
        return self.timeline.position

    @property
    def received(self):
        return self.timeline.received

    @property
    def pending_duration_s(self):
        return len(self.pending) / (RATE * 2)

    def mark_interrupted(self):
        """Flush what arrived, then note where the microphone stopped."""
        self.flush()
        self.timeline.mark_interrupted()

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
        # A steady stream whose inter-arrival jitter never exceeds the burst
        # threshold must not grow without bound: the timeline can only take
        # one second at a time, so flush at half a second.
        if len(self.pending) >= RATE:
            self.flush()

    @staticmethod
    def _stretch(pcm, target_samples):
        """Linear-interpolation upsample; keeps the stream's real duration.

        The A3 capture endpoint delivers ~12.4 kHz of samples on a 16 kHz
        labelled clock, so every burst is stretched to its wall-clock length.
        Nearest-neighbour duplication (the first implementation) adds audible
        roughness at every one-in-four sample; interpolation keeps the same
        timeline without that artefact.
        """
        values = array("h", pcm)
        if sys.byteorder != "little":
            values.byteswap()
        count = len(values)
        if target_samples <= 0:
            return b""
        if count == 0:
            return b"\0\0" * target_samples
        if count == target_samples:
            return pcm
        if count == 1 or target_samples == 1:
            stretched = array("h", [values[0]] * target_samples)
        else:
            scale = (count - 1) / (target_samples - 1)
            out = []
            for index in range(target_samples):
                position = index * scale
                left = int(position)
                fraction = position - left
                right = min(left + 1, count - 1)
                sample = values[left] + (values[right] - values[left]) * fraction
                out.append(int(round(sample)))
            stretched = array("h", out)
        if sys.byteorder != "little":
            stretched.byteswap()
        return stretched.tobytes()

    def flush(self):
        if not self.pending:
            return
        t = self.timeline
        samples = len(self.pending) // 2
        payload = bytes(self.pending)
        stamp = self.last_stamp
        # Place the burst by the wall clock.  The A3 capture endpoint reports
        # 16 kHz while delivering 128 samples every 10 ms (12.8 kHz): trusting
        # the sample count alone leaves a 20% hole that accumulates until the
        # timeline pads past its limit.  Fill up to the clock, but never more
        # than half a burst — beyond that the microphone really stopped, and
        # the gap check must still see it.
        expected = round((stamp - t.origin_ns) * RATE / 1e9) - t.position
        if samples * 1.02 <= expected <= round(samples * 1.5):
            payload = self._stretch(payload, expected)
            self.stretched_bursts += 1
            self.stretch_ratio = expected / samples
            samples = expected
            stamp = t.origin_ns + round((t.position + samples) * 1e9 / RATE)
        t.add(stamp, payload)
        self.pending.clear()

    def finish(self):
        self.flush()
        return {**self.timeline.finish(),
                "audio_timestamp_mode": "paced_and_pcm_sample_clock",
                "audio_stretched_bursts": self.stretched_bursts,
                "audio_stretch_ratio": self.stretch_ratio}


class SampleClockAssembler:
    """Lay arecord chunks back to back; re-anchor only on a real gap.

    The chunk stamps come from arrival times, so their spacing jitters with SSH
    and scheduling while the samples themselves are continuous. Stamps mark the
    first sample; the timeline wants the last, so each is shifted by the chunk
    duration. The first chunk anchors the clock; each later chunk is placed
    right after the previous one. When a chunk arrives more than ``MAX_GAP_S``
    after the sample clock says it should have ended, samples were lost
    upstream: the clock jumps to the arrival time and the timeline pads the
    hole with silence.
    """

    def __init__(self, timeline):
        self.timeline = timeline
        self.clock_end_ns = None
        self.reanchors = 0

    @property
    def pending_duration_s(self):
        """Nothing is held back: every chunk is placed as it arrives."""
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


def collect(buffer: FrameBuffer, directory: Path, duration_s: int, cancel,
            origin_delay_s: float = 0.0, *, collect_audio=True,
            tolerate_audio_interruptions=False, video_min_width=None,
            video_wait_s=0.0, start_timeout_s=DEFAULT_START_TIMEOUT_S,
            assembler=None) -> CollectResult:
    """Spool JPEGs and PCM, validate all timing constraints.

    *origin_delay_s* opens the window only after that many seconds of reading,
    so a known startup stall in the media stream falls outside the recording.

    *video_min_width* holds the window open until a frame at least that wide
    arrives (the relay's recording profile), falling back to the first frame
    after *video_wait_s*. *collect_audio=False* records video only; with
    *tolerate_audio_interruptions* a dead microphone is reported instead of
    aborting the take. *start_timeout_s* bounds the wait for the first video
    frame. *assembler* is the class that places PCM on the timeline
    (:class:`AudioBurstAssembler`, the default, or :class:`SampleClockAssembler`).

    Returns a :class:`CollectResult`.  Raises :class:`RecordingError` on any
    violation: cancelled, unavailable, clock jump, spool limit.
    """
    frames: list[tuple[float, str]] = []
    pre_audio: deque[tuple[int, bytes]] = deque(maxlen=64)
    origin = origin_mono = timeline = None
    last_audio_received = None
    last_video_mono = time.monotonic()
    origin_after = last_video_mono + origin_delay_s
    deadline = last_video_mono + float(start_timeout_s)
    total_bytes = 0
    video_min_width = int(video_min_width) if video_min_width else None
    hq_deadline = None
    video_width = video_height = None
    quality = None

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
                budget_s = MAX_GAP_S + 0.75 + timeline.pending_duration_s
                if idle_s > budget_s:
                    if tolerate_audio_interruptions:
                        # The card keeps the video: stop waiting for PCM, mark
                        # where it stopped, and let the window finish.
                        timeline.mark_interrupted()
                    else:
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
                    if collect_audio:
                        pre_audio.append((stamp_ns, data))
                    continue
                if origin_delay_s > 0 and received < origin_after:
                    continue
                # A recording profile was requested: wait for the relay to
                # switch the stream, then take the first HQ frame as origin.
                # If it never arrives, start on the preview frame and report
                # the downgrade instead of failing the take.
                if video_min_width is not None:
                    if hq_deadline is None:
                        hq_deadline = origin_after + max(0.0, float(video_wait_s or 0.0))
                    dims = jpeg_dimensions(data)
                    frame_width, frame_height = dims if dims else (0, 0)
                    if frame_width < video_min_width and now < hq_deadline:
                        continue
                    quality = "hq" if frame_width >= video_min_width else "preview"
                    video_width, video_height = frame_width or None, frame_height or None
                origin = stamp_ns
                origin_mono = received - age
                deadline = origin_mono + duration_s
                if collect_audio:
                    timeline = (assembler or AudioBurstAssembler)(AudioTimeline(
                        wav, origin, duration_s,
                        tolerate_interruptions=tolerate_audio_interruptions))
                    for stamp, pcm in pre_audio:
                        timeline.add(stamp, pcm)
                pre_audio.clear()
            # --- clock drift validation ---
            # skew < 0: the sample arrived late; skew > 0: its stamp is ahead
            # of the time it arrived.  Video must stay within 500 ms both ways.
            # The A3 HAL delivers microphone PCM in bursts up to ~0.7 s late
            # (measured 2026-12-07); audio is placed on the timeline by its
            # capture stamp, so lateness is fine up to InputBuffer's 2 s age
            # bound and only a stamp running ahead is a clock fault.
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
                         video_height=video_height, quality=quality)

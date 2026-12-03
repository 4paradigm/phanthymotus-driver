"""Tests for media_collect — the bounded collection loop.

Tests use StubBuffer to bypass InputBuffer's wall-clock stamp validation
and focus on collect's own logic: deadlines, idle detection, clock drift,
spool limits, and frame ordering.
"""

import threading
import time
from pathlib import Path

import pytest

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import agibot.A3.media_collect as media_collect
from agibot.A3.media_collect import collect, CollectResult, RecordingError


JPEG = b"\xff\xd8payload\xff\xd9"
PCM = b"\x00\x01" * 800  # non-zero PCM, 10 ms


class StubBuffer:
    """Pre-loaded queue; returns None (timed out) when exhausted."""

    def __init__(self, items):
        self.items = list(items)

    def get(self, timeout_s):
        if self.items:
            return self.items.pop(0)
        time.sleep(min(0.05, timeout_s))
        return None


def _frame(kind, rel_s, mono):
    """Buffer item whose *received* = mono + rel_s for clock-drift alignment."""
    return (kind, int(rel_s * 1e9), JPEG if kind == "video" else PCM, mono + rel_s, 0.0)


class TestDeadlineManagement:
    def test_duration_window_stops_at_duration(self, tmp_path):
        origin = time.monotonic()
        items = [_frame("video", 0.1, origin), _frame("audio", 0.0, origin)]
        for i in range(1, 40):
            items.append(_frame("video", i * 0.033, origin))
            items.append(_frame("audio", i * 0.033, origin))
        buf = StubBuffer(items)
        cancel = threading.Event()
        result = collect(buf, tmp_path, 1, cancel)
        assert isinstance(result, CollectResult)
        assert len(result.frames) > 0

    def test_cancel_aborts(self, tmp_path):
        origin = time.monotonic()
        buf = StubBuffer([_frame("video", 0.1, origin)])
        cancel = threading.Event()

        def cancel_after_0_1():
            time.sleep(0.1)
            cancel.set()

        threading.Thread(target=cancel_after_0_1, daemon=True).start()
        with pytest.raises(RecordingError) as exc:
            collect(buf, tmp_path, 10, cancel)
        assert exc.value.code == "RECORD_CANCELLED"


class TestAudioIdleDetection:
    def test_audio_unavailable_no_mic(self, tmp_path):
        origin = time.monotonic()
        buf = StubBuffer([_frame("video", 0.1, origin)])
        cancel = threading.Event()
        with pytest.raises(RecordingError) as exc:
            collect(buf, tmp_path, 3, cancel)
        assert exc.value.code == "AUDIO_UNAVAILABLE"

    def test_audio_interrupted_gap(self, tmp_path):
        origin = time.monotonic()
        items = [
            _frame("video", 0.1, origin),
            _frame("audio", 0.0, origin),
            _frame("audio", 0.24, origin),
            _frame("audio", 0.51, origin),  # gap of 270 ms > MAX_GAP_S (0.25)
        ]
        buf = StubBuffer(items)
        cancel = threading.Event()
        with pytest.raises(RecordingError) as exc:
            collect(buf, tmp_path, 3, cancel)
        assert exc.value.code == "AUDIO_INTERRUPTED"


class TestVideoInterruption:
    def test_no_frames_for_3_seconds(self, tmp_path):
        origin = time.monotonic()
        # Fill audio to prevent AUDIO_INTERRUPTED from firing first
        items = [_frame("video", 0.1, origin), _frame("audio", 0.0, origin)]
        for i in range(1, 100):
            items.append(_frame("audio", i * 0.032, origin))
        items += [None] * 100  # simulate silence
        buf = StubBuffer(items)
        cancel = threading.Event()
        with pytest.raises(RecordingError) as exc:
            collect(buf, tmp_path, 5, cancel)
        assert exc.value.code == "VIDEO_INTERRUPTED"


class TestClockDrift:
    def test_jump_over_500ms(self, tmp_path):
        origin = time.monotonic()
        items = [
            _frame("video", 0.1, origin),
            _frame("audio", 0.0, origin),
            # Jump: stamp says 2 s but received is 0.1 s → drift = 1.9 s
            ("video", int(2.0 * 1e9), JPEG, origin + 0.1, 0.0),
        ]
        buf = StubBuffer(items)
        cancel = threading.Event()
        with pytest.raises(RecordingError) as exc:
            collect(buf, tmp_path, 3, cancel)
        assert exc.value.code == "INVALID_MEDIA_TIMESTAMP"
        assert "500 ms" in str(exc.value)


class TestSpoolLimit:
    def test_exceeds_spool_budget(self, tmp_path, monkeypatch):
        # Lower the budget instead of writing 256 MB of JPEGs to disk.
        monkeypatch.setattr(media_collect, "MAX_SPOOL_BYTES", 10)
        origin = time.monotonic()
        items = [_frame("video", 0.0, origin)]  # JPEG fixture is 20 bytes
        buf = StubBuffer(items)
        cancel = threading.Event()
        with pytest.raises(RecordingError) as exc:
            collect(buf, tmp_path, 3, cancel)
        assert exc.value.code == "RECORD_SPOOL_LIMIT"


class TestFrameOrdering:
    def test_backwards_timestamp(self, tmp_path):
        origin = time.monotonic()
        items = [
            _frame("video", 0.20, origin),
            _frame("video", 0.22, origin),
            # Positive offset but earlier than the last frame → repeated/backwards.
            _frame("video", 0.21, origin),
        ]
        buf = StubBuffer(items)
        cancel = threading.Event()
        with pytest.raises(RecordingError) as exc:
            collect(buf, tmp_path, 3, cancel)
        assert exc.value.code == "INVALID_MEDIA_TIMESTAMP"
        assert "backwards" in str(exc.value)


class TestCompletion:
    def test_collect_uses_the_real_input_buffer(self, tmp_path):
        # Real InputBuffer pacing: wall-clock stamps, 32 ms audio chunks.
        from agibot.A3.av_recording import InputBuffer
        pcm32 = b"\x00\x01" * 512  # 32 ms at 16 kHz, like the A3 media node
        buf = InputBuffer()
        stop = threading.Event()

        def feed():
            next_t = time.monotonic()
            while not stop.is_set():
                now = time.time_ns()
                buf.put("video", now, JPEG)
                buf.put("audio", now, pcm32)
                next_t += 0.032
                time.sleep(max(0, next_t - time.monotonic()))

        thread = threading.Thread(target=feed, daemon=True)
        thread.start()
        try:
            result = collect(buf, tmp_path, 1, threading.Event())
        finally:
            stop.set()
            buf.close()
            thread.join(1)
        assert result.frames
        assert result.audio_info["audio_samples"] > 0

    def test_successful_collect(self, tmp_path):
        origin = time.monotonic()
        items = [_frame("video", 0.0, origin), _frame("audio", 0.0, origin)]
        for i in range(1, 60):
            items.append(_frame("video", i * 0.033, origin))
            items.append(_frame("audio", i * 0.033, origin))
        buf = StubBuffer(items)
        cancel = threading.Event()
        result = collect(buf, tmp_path, 2, cancel)
        assert isinstance(result, CollectResult)
        assert len(result.frames) == 60
        assert result.audio_info["audio_samples"] > 0


class TestAudioRateMismatch:
    """The A3 internal mic delivers 12.8 kHz in a stream labelled 16 kHz."""

    def _run(self, tmp_path, samples_per_chunk, interval_s, duration_s):
        import wave
        from agibot.A3.media_collect import AudioBurstAssembler, AudioTimeline
        origin = 1_700_000_000_000_000_000
        with wave.open(str(tmp_path / "a.wav"), "wb") as wav:
            timeline = AudioTimeline(wav, origin, duration_s)
            assembler = AudioBurstAssembler(timeline)
            pcm = b"\x01\x00" * samples_per_chunk
            count = int(duration_s / interval_s)
            for i in range(count):
                assembler.add(origin + int(i * interval_s * 1e9), pcm)
            return assembler.finish()

    def test_128_samples_per_10ms_is_stretched_to_the_clock(self, tmp_path):
        info = self._run(tmp_path, 128, 0.010, 2.0)
        assert info["audio_stretched_bursts"] > 0
        assert 1.20 <= info["audio_stretch_ratio"] <= 1.30
        assert info["audio_gap_s"] < 0.05

    def test_16khz_stream_is_not_stretched(self, tmp_path):
        info = self._run(tmp_path, 160, 0.010, 1.0)
        assert info["audio_stretched_bursts"] == 0
        assert info["audio_gap_s"] < 0.05

    def test_jittery_short_bursts_still_stretch(self, tmp_path):
        # Real host scheduling splits the stream into 1-2 chunk bursts: a
        # per-burst estimate is noise there, the session estimate is not.
        import wave
        from agibot.A3.media_collect import AudioBurstAssembler, AudioTimeline
        origin = 1_700_000_000_000_000_000
        with wave.open(str(tmp_path / "a.wav"), "wb") as wav:
            timeline = AudioTimeline(wav, origin, 2.0)
            assembler = AudioBurstAssembler(timeline)
            pcm = b"\x01\x00" * 128
            t = 0.0
            for i in range(200):
                assembler.add(origin + int(t * 1e9), pcm)
                t += 0.002 if i % 2 else 0.018   # averages 10 ms, flushes often
            info = assembler.finish()
        assert info["audio_stretched_bursts"] > 0
        assert info["audio_gap_s"] < 0.10

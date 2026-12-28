"""Tests for the collection loop S10 Pro uses: ``common/media_collect.py``.

Tests use StubBuffer to bypass InputBuffer's wall-clock stamp validation
and focus on collect's own logic: deadlines, idle detection, clock drift,
spool limits, and frame ordering. Without ``place_audio`` PCM is placed by its
stamps; S10's ``SampleClockAssembler`` is exercised through the card in
``test_s10_vision_capture.py``.
"""

import sys
import threading
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from common import media_collect
from common.media_collect import collect, CollectResult, RecordingError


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
    """A microphone that delivers nothing, or stops, does not end the take.

    The video is kept and the audio state in the result says what happened.
    """

    def test_no_microphone_audio_is_reported_as_no_signal(self, tmp_path):
        origin = time.monotonic()
        buf = StubBuffer([_frame("video", 0.1, origin)])
        result = collect(buf, tmp_path, 1, threading.Event())
        assert result.frames, "the video frames are kept"
        assert result.audio_info["audio_state"] == "no_signal"

    def test_an_audio_gap_is_reported_as_interrupted(self, tmp_path):
        origin = time.monotonic()
        items = [
            _frame("video", 0.1, origin),
            _frame("audio", 0.0, origin),
            _frame("audio", 0.24, origin),
            _frame("audio", 0.51, origin),  # gap of 270 ms > MAX_GAP_S (0.25)
        ]
        result = collect(StubBuffer(items), tmp_path, 1, threading.Event())
        assert result.frames, "the video frames are kept"
        assert result.audio_info["audio_state"] == "interrupted"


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

    def test_late_video_still_fails(self, tmp_path):
        """Video keeps the two-sided 500 ms bound: a frame 0.7 s late means the
        camera clock and the host disagree."""
        origin = time.monotonic()
        items = [_frame("video", 0.0, origin), _frame("audio", 0.0, origin),
                 ("video", int(0.1 * 1e9), JPEG, origin + 0.8, 0.7)]
        with pytest.raises(RecordingError) as exc:
            collect(StubBuffer(items), tmp_path, 3, threading.Event())
        assert exc.value.code == "INVALID_MEDIA_TIMESTAMP"
        assert "video" in str(exc.value)

    def test_audio_stamp_running_ahead_still_fails(self, tmp_path):
        origin = time.monotonic()
        items = [_frame("video", 0.0, origin), _frame("audio", 0.0, origin),
                 ("audio", int(1.0 * 1e9), PCM, origin + 0.1, 0.0)]
        with pytest.raises(RecordingError) as exc:
            collect(StubBuffer(items), tmp_path, 3, threading.Event())
        assert exc.value.code == "INVALID_MEDIA_TIMESTAMP"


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
        from common.av_recording import InputBuffer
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


def jpeg_with_size(width, height):
    sof = b"\xff\xc0\x00\x11\x08" + height.to_bytes(2, "big") + width.to_bytes(2, "big")
    return b"\xff\xd8" + sof + b"\x03" + b"\xff\xd9"


def test_the_result_carries_the_size_of_the_first_frame(tmp_path):
    """The recording reply reports the frame size, as the photo's does.

    The size is read from the first frame whatever the stream's profile. A
    frame whose header cannot be read still starts the take, without a size.
    """
    origin = time.monotonic()

    def frames(first):
        items = [("video", 0, first, origin, 0.0)]
        for i in range(1, 30):
            items.append(_frame("video", i * 0.033, origin))
        return StubBuffer(items)

    sized = collect(frames(jpeg_with_size(1280, 720)), tmp_path, 1, threading.Event(),
                    collect_audio=False)
    assert (sized.video_width, sized.video_height) == (1280, 720)

    unreadable = collect(frames(JPEG), tmp_path, 1, threading.Event(), collect_audio=False)
    assert unreadable.frames
    assert (unreadable.video_width, unreadable.video_height) == (None, None)
def test_tolerant_audio_reports_no_signal_instead_of_failing(tmp_path):
    origin = time.monotonic()
    items = [_frame("video", 0.1, origin)]
    for i in range(1, 60):
        items.append(_frame("video", 0.1 + i * 0.033, origin))
    buf = StubBuffer(items)
    result = collect(buf, tmp_path, 1, threading.Event())
    assert result.audio_info["audio_state"] == "no_signal"
    assert result.audio_info["audio_gap_s"] > 0


def test_tolerant_audio_marks_a_mid_take_gap(tmp_path):
    origin = time.monotonic()
    items = [
        _frame("video", 0.0, origin),
        _frame("audio", 0.0, origin),
        _frame("audio", 0.1, origin),
    ]
    for i in range(1, 60):
        items.append(_frame("video", i * 0.033, origin))
    buf = StubBuffer(items)
    result = collect(buf, tmp_path, 1, threading.Event())
    assert result.audio_info["audio_state"] == "interrupted"
    assert result.audio_info["audio_interrupted_at_s"] is not None


def test_video_only_collect_skips_audio(tmp_path):
    origin = time.monotonic()
    items = [_frame("video", 0.0, origin)]
    for i in range(1, 60):
        items.append(_frame("video", i * 0.033, origin))
    buf = StubBuffer(items)
    result = collect(buf, tmp_path, 1, threading.Event(), collect_audio=False)
    assert result.audio_info is None
    assert result.frames
    assert not (tmp_path / "audio.wav").exists()


def test_place_audio_wraps_the_timeline(tmp_path):
    """The caller's placement receives every chunk and reports the result."""
    origin = time.monotonic()
    items = [_frame("video", 0.0, origin)]
    for i in range(1, 30):
        items.append(_frame("video", i * 0.033, origin))
        items.append(_frame("audio", i * 0.033, origin))
    seen = []

    class Placement:
        def __init__(self, timeline):
            self.timeline = timeline

        def mark_interrupted(self):
            self.timeline.mark_interrupted()

        def add(self, stamp_ns, pcm):
            seen.append(stamp_ns)
            self.timeline.add(stamp_ns, pcm)

        def finish(self):
            return {**self.timeline.finish(), "placed_by": "caller"}

    result = collect(StubBuffer(items), tmp_path, 1, threading.Event(), place_audio=Placement)
    assert result.audio_info["placed_by"] == "caller"
    assert len(seen) == 29


def test_without_place_audio_chunks_go_by_their_stamps(tmp_path):
    origin = time.monotonic()
    items = [_frame("video", 0.0, origin)]
    for i in range(1, 30):
        items.append(_frame("video", i * 0.033, origin))
        items.append(_frame("audio", i * 0.033, origin))
    result = collect(StubBuffer(items), tmp_path, 1, threading.Event())
    assert "placed_by" not in result.audio_info
    assert result.audio_info["audio_samples"] == 16000

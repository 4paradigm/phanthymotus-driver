"""Offline tests for the S10 Pro recorder: ``deep_robotics/s10_pro/av_recording.py``.

They cover the input buffer, the encode command and the start/stop sequencing
of the input source, with no ROS. Most encode tests stub the encoder process;
one records a real take through the encoder the recorder resolves, and is
skipped where none is installed. The collection loop is covered by
``test_s10_media_collect.py``.
"""

from array import array
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import threading
import time
import types

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from deep_robotics.s10_pro import av_recording as av
from deep_robotics.s10_pro import media_collect as mc
from common.ffmpeg import ffmpeg_executable


class StubSession(av.sa.RecordingSession):
    """The real session, minus the slot that normally constructs it.

    record_av's cleanup goes through the session's own output methods; using
    the real class keeps that behaviour under test instead of re-stating it.
    """

    def __init__(self, duration_s=1, cancelled=False):
        import threading
        super().__init__("aid", lock=threading.RLock(), duration_s=duration_s,
                         include_audio=True)
        if cancelled:
            self.cancel_event.set()


def pcm(count, value=1000):
    data = array("h", [value] * count)
    if sys.byteorder != "little":
        data.byteswap()
    return data.tobytes()


def jpeg(seed=0):
    return b"\xff\xd8" + bytes([seed & 0xFF] * 100) + b"\xff\xd9"


class _FixedClock:
    """Stands in for the ``time`` module inside the input buffer.

    The buffer compares each stamp with the wall clock it reads when the item
    arrives. When both come from the real clock, a wall-clock step between the
    two reads (an NTP correction in a test container) turns a valid stamp into
    an invalid one and the test fails for a reason it does not test.
    """

    now_ns = 1_700_000_000_000_000_000

    @classmethod
    def time_ns(cls):
        return cls.now_ns

    monotonic = staticmethod(time.monotonic)


@pytest.fixture
def fixed_clock(monkeypatch):
    _FixedClock.now_ns = 1_700_000_000_000_000_000
    monkeypatch.setattr(av, "time", _FixedClock)
    return _FixedClock


def stub_encoder(monkeypatch, popen):
    """仅替换录像模块的编码进程，保留 imageio-ffmpeg 的探测调用。"""
    subprocess_stub = types.SimpleNamespace(Popen=popen, DEVNULL=av.subprocess.DEVNULL)
    monkeypatch.setattr(av, "subprocess", subprocess_stub)


def test_fixed_duration_limits_samples():
    """超过 duration 的 PCM 被截到 limit。"""
    import io
    import wave
    raw = io.BytesIO()
    wav = wave.open(raw, "wb")
    t = mc.AudioTimeline(wav, 10_000_000_000, 10)
    for i in range(120):
        t.add(10_000_000_000 + i * 100_000_000, pcm(1600))
    info = t.finish()
    assert info["audio_samples"] == 10 * 16000


def _timeline():
    """An AudioTimeline over an in-memory WAV, opened like collect() opens it."""
    import io
    import wave
    wav = wave.open(io.BytesIO(), "wb")
    return mc.AudioTimeline(wav, 10_000_000_000, 10)


def test_an_audio_gap_is_padded_and_reported_as_interrupted():
    """A 500 ms hole in the PCM is filled with silence, and the result says so.

    The card keeps the video and reports the state; it does not abort the take.
    """
    t = _timeline()
    t.add(10_000_000_000, pcm(1600))
    t.add(10_000_000_000 + int(0.5e9), pcm(1600))  # 500 ms gap, over the 250 ms budget
    info = t.finish()
    assert info["audio_state"] == "interrupted"
    assert info["audio_gap_s"] >= 0.5
    assert info["audio_samples"] == 10 * mc.RATE  # the window is still fully covered


def test_no_microphone_audio_is_reported_as_no_signal():
    """No PCM at all: the track is silence and the result says no_signal."""
    info = _timeline().finish()
    assert info["audio_state"] == "no_signal"
    assert info["audio_samples"] == 10 * mc.RATE
    assert info["audio_gap_s"] == 10.0


def test_all_zero_audio_is_reported_as_no_signal():
    """Samples that are all zero (a muted or dead microphone) are no_signal."""
    t = _timeline()
    for i in range(120):
        t.add(10_000_000_000 + i * 100_000_000, pcm(1600, 0))
    info = t.finish()
    assert info["audio_state"] == "no_signal"
    assert info["audio_samples"] == 10 * mc.RATE


def test_overlapping_packet_trimmed():
    """32ms 块铺满 1s：position 截到 limit，无 gap、无重叠标记。"""
    import io
    import wave
    raw = io.BytesIO()
    wav = wave.open(raw, "wb")
    t = mc.AudioTimeline(wav, 10_000_000_000, 1)
    for i in range(32):
        t.add(10_000_000_000 + i * 32_000_000, pcm(512))  # 0–1.024s 连续 32ms 块
    info = t.finish()
    assert info["audio_samples"] == 16000
    # finish 把 position 补齐到 limit = 16000，pad 的 0.008s 是「补齐」不是 gap。
    assert info["audio_gap_s"] <= 0.01
    assert info["audio_overlap_trim_s"] == 0.0


def test_backwards_stamp_rejected():
    """时间戳倒退 → 报错。"""
    import io
    import wave
    raw = io.BytesIO()
    wav = wave.open(raw, "wb")
    t = mc.AudioTimeline(wav, 10_000_000_000, 1)
    t.add(10_032_000_000, pcm(512))
    try:
        t.add(10_000_000_000, pcm(512))  # 倒退 32ms
    except av.RecordingError as e:
        assert e.code == "INVALID_MEDIA_TIMESTAMP"
    else:
        raise AssertionError("expected RecordingError")


def test_input_buffer_odd_audio_rejected(fixed_clock):
    """奇数长度的 PCM 视为非法音频。"""
    b = av.InputBuffer()
    b.put("audio", fixed_clock.time_ns(), b"\0" * 101)
    try:
        b.get(0)
    except av.RecordingError as e:
        assert "INVALID_AUDIO" == e.code
    else:
        raise AssertionError("expected InvalidAudio")


def test_input_buffer_overlong_audio_rejected(fixed_clock):
    """超过 3200 字节的音频块视为非法。"""
    b = av.InputBuffer()
    b.put("audio", fixed_clock.time_ns(), b"\0" * (av.RATE * 2 + 1))
    try:
        b.get(0)
    except av.RecordingError as e:
        assert "INVALID_AUDIO" == e.code
    else:
        raise AssertionError("expected InvalidAudio")


def test_input_buffer_invalid_media_timestamp():
    """stamp <= 0 的样本不通过。"""
    b = av.InputBuffer()
    b.put("video", 0, jpeg())
    try:
        b.get(0)
    except av.RecordingError as e:
        assert "INVALID_MEDIA_TIMESTAMP" == e.code
    else:
        raise AssertionError("expected InvalidMediaTimestamp")


def test_input_buffer_overflow_by_item_count(fixed_clock):
    """More queued items than the bound is an overflow, not silent loss."""
    b = av.InputBuffer()
    now = fixed_clock.time_ns()
    for _ in range(av.MAX_QUEUE_ITEMS):
        b.put("video", now, jpeg())
    b.put("video", now + 1_000_000, jpeg())  # one over the bound
    with pytest.raises(av.RecordingError) as raised:
        b.get(0)
    assert raised.value.code == "RECORD_BUFFER_OVERFLOW"


def test_input_buffer_overflow_with_large_audio(fixed_clock):
    """A reader that fell behind gets an overflow, whichever bound trips first.

    The buffer is bounded by item count and by bytes. The largest accepted PCM
    chunk is one second (32 KB), so 512 items come to 16.4 MB, just under the
    16 MiB byte bound: with real media the item count always trips first and the
    byte bound is a backstop for larger items. Either way the take fails with
    RECORD_BUFFER_OVERFLOW instead of losing media silently.
    """
    b = av.InputBuffer()
    now = fixed_clock.time_ns()
    for index in range(av.MAX_QUEUE_ITEMS + 1):
        b.put("audio", now - 100_000_000, pcm(16000))  # same stamp is fine: put does not order
    with pytest.raises(av.RecordingError) as raised:
        b.get(0)
    assert raised.value.code == "RECORD_BUFFER_OVERFLOW"
    assert b.bytes <= av.MAX_QUEUE_BYTES  # nothing was kept past the bound


def test_input_buffer_drops_a_truncated_frame(fixed_clock):
    """A frame without its EOI marker is skipped; a whole frame after it still arrives."""
    b = av.InputBuffer()
    now = fixed_clock.time_ns()
    b.put("video", now, b"\xff\xd8" + b"\x00" * 40)  # no EOI
    b.put("video", now + 33_000_000, jpeg(seed=7))
    kind, _stamp, data, _received, _age = b.get(0)
    assert (kind, data) == ("video", jpeg(seed=7))
    assert b.error is None


def test_a_broken_frame_with_no_stamp_is_dropped_not_fatal(fixed_clock):
    """A broken frame is dropped even when its stamp is unusable.

    S10 stamps a tapped message with 0 when it carries no header stamp. A
    truncated frame that arrives that way is skipped; it must not end the
    take with a timestamp error.
    """
    b = av.InputBuffer()
    b.put("video", 0, b"\xff\xd8" + b"\x00" * 40)  # no EOI, and stamp 0
    assert b.error is None
    b.put("video", fixed_clock.time_ns(), jpeg(seed=9))
    kind, _stamp, data, _received, _age = b.get(0)
    assert (kind, data) == ("video", jpeg(seed=9))
    # A whole frame with an unusable stamp is still refused.
    b.put("video", 0, jpeg(seed=10))
    with pytest.raises(av.RecordingError) as raised:
        b.get(0)
    assert raised.value.code == "INVALID_MEDIA_TIMESTAMP"


def test_encoder_command_matches_h264_aac():
    """编码命令与 G1 一致：H.264 + AAC + faststart。"""
    cmd = av.encoder_command(
        Path("/tmp/a.jpg"), Path("/tmp/a.wav"), Path("/tmp/out.mp4"), 10.0)
    assert "libx264" in cmd
    assert "aac" in cmd
    assert cmd[-1] == "/tmp/out.mp4"
    assert cmd[0] == "ffmpeg"


def test_encoder_command_spells_vfr_by_ffmpeg_version():
    """-vsync was replaced by -fps_mode in ffmpeg 5.1; the caller picks the
    spelling its build accepts (A3's pinned wheel is ffmpeg 9, S10's apt build
    is 4.4)."""
    for audio in (Path("/tmp/a.wav"), None):
        modern = av.encoder_command(Path("/tmp/a.jpg"), audio, Path("/tmp/out.mp4"), 10.0,
                                    fps_mode=True)
        assert modern[modern.index("-fps_mode") + 1] == "vfr"
        assert "-vsync" not in modern
        older = av.encoder_command(Path("/tmp/a.jpg"), audio, Path("/tmp/out.mp4"), 10.0,
                                   fps_mode=False)
        assert older[older.index("-vsync") + 1] == "vfr"
        assert "-fps_mode" not in older


def test_encoder_command_asks_the_executable_once():
    """The spelling follows the executable's own version, and each executable
    is probed once however many commands are built from it."""
    versions = {"/opt/ffmpeg9/bin/ffmpeg": "ffmpeg version 9.0.2 Copyright",
                "/usr/bin/ffmpeg": "ffmpeg version 4.4.2-0ubuntu0.22.04.1 Copyright"}
    asked = []

    def version_of(cmd, **_):
        asked.append(cmd[0])
        return types.SimpleNamespace(stdout=versions[cmd[0]] + "\n")

    monkey = pytest.MonkeyPatch()
    monkey.setattr(av.subprocess, "run", version_of)
    try:
        for _ in range(2):
            modern = av.encoder_command(Path("/tmp/a.jpg"), None, Path("/tmp/out.mp4"), 10.0,
                                        executable="/opt/ffmpeg9/bin/ffmpeg")
            older = av.encoder_command(Path("/tmp/a.jpg"), None, Path("/tmp/out.mp4"), 10.0,
                                       executable="/usr/bin/ffmpeg")
            assert "-fps_mode" in modern and "-vsync" not in modern
            assert "-vsync" in older and "-fps_mode" not in older
    finally:
        monkey.undo()
    assert sorted(asked) == ["/opt/ffmpeg9/bin/ffmpeg", "/usr/bin/ffmpeg"]
    # An executable that cannot be asked keeps the spelling every build accepts.
    monkey.setattr(av.subprocess, "run", lambda *a, **k: (_ for _ in ()).throw(OSError("gone")))
    try:
        fallback = av.encoder_command(Path("/tmp/a.jpg"), None, Path("/tmp/out.mp4"), 10.0,
                                      executable="/missing/ffmpeg")
    finally:
        monkey.undo()
    assert "-vsync" in fallback


def test_encoder_command_runs_the_given_executable():
    cmd = av.encoder_command(Path("/tmp/a.jpg"), None, Path("/tmp/out.mp4"), 10.0,
                             executable="/opt/ffmpeg/bin/ffmpeg")
    assert cmd[0] == "/opt/ffmpeg/bin/ffmpeg"


def test_the_encode_runs_the_resolved_executable(tmp_path, monkeypatch):
    seen = {}

    class Done:
        stdin, returncode = None, None

        def __init__(self, cmd):
            self.cmd = cmd
            seen["cmd"] = cmd

        def poll(self):
            if self.returncode is None:
                Path(self.cmd[-1]).write_bytes(b"mp4")
                self.returncode = 0
            return self.returncode

    monkeypatch.setattr(av, "ffmpeg_executable", lambda: "/pinned/ffmpeg")
    stub_encoder(monkeypatch, lambda cmd, **kwargs: Done(cmd))
    spool = tmp_path / "spool"
    spool.mkdir()
    (spool / "000000.jpg").write_bytes(jpeg())
    av._encode(StubSession(), spool, [(0.0, "000000.jpg")], tmp_path, None)
    assert seen["cmd"][0] == "/pinned/ffmpeg"


def test_missing_encoder_reports_unavailable_before_spawning(tmp_path, monkeypatch):
    import pytest
    monkeypatch.setattr(av, 'ffmpeg_executable', lambda: None)
    monkeypatch.setattr(av.subprocess, 'Popen', lambda *a, **kw: pytest.fail('encoder was not available'))
    with pytest.raises(av.RecordingError) as failure:
        av._encode(StubSession(), tmp_path, [], tmp_path)
    assert failure.value.code == 'ENCODER_UNAVAILABLE'


class FailedEncoder:
    """A Popen stand-in that exits non-zero after writing a broken file."""

    stdin = None

    def __init__(self, cmd):
        self.cmd, self.returncode = cmd, None

    def poll(self):
        if self.returncode is None:
            Path(self.cmd[-1]).write_bytes(b"broken mp4")
            self.returncode = 2
        return self.returncode

    def terminate(self):
        self.returncode = -15

    def wait(self, timeout=None):
        return self.returncode


def test_encoder_command_video_only_has_no_audio_stream():
    cmd = av.encoder_command(Path("/tmp/a.jpg"), None, Path("/tmp/out.mp4"), 10.0)
    assert "aac" not in cmd
    assert cmd.count("-i") == 1
    assert "-map" in cmd and "1:a:0" not in cmd
    assert "-crf" in cmd


def _take_with_counting_source(monkeypatch, collect_raises=False, first_stop_raises=False):
    """Run one take on a source that counts its calls.

    Collection and the encode are stubbed, so the take is short and what is
    left is the recorder's own start/stop sequencing.
    """
    calls = []

    class Source:
        def start(self, put):
            calls.append("start")

        def stop(self):
            calls.append("stop")
            if first_stop_raises and calls.count("stop") == 1:
                raise RuntimeError("stop failed once")

    def fake_collect(buffer, directory, duration_s, cancel, **kwargs):
        if collect_raises:
            raise av.RecordingError("VIDEO_UNAVAILABLE", "no frame")
        (directory / "000000.jpg").write_bytes(jpeg())
        return types.SimpleNamespace(frames=[(0.0, "000000.jpg")], audio_info={},
                               video_width=None, video_height=None)

    class Done:
        stdin, returncode = None, None

        def __init__(self, cmd):
            self.cmd = cmd

        def poll(self):
            if self.returncode is None:
                Path(self.cmd[-1]).write_bytes(b"mp4")
                self.returncode = 0
            return self.returncode

        def terminate(self):
            self.returncode = -15

        def wait(self, timeout=None):
            return self.returncode

    monkeypatch.setattr(av, "collect", fake_collect)
    monkeypatch.setattr(av, "ffmpeg_executable", lambda: "/pinned/ffmpeg")
    monkeypatch.setattr(av, "_supports_fps_mode", lambda executable: True)
    stub_encoder(monkeypatch, lambda cmd, **kwargs: Done(cmd))
    host = av.RecordingHost(output_dir=Path(tempfile.mkdtemp()), source=Source())
    result = av.record_av(host, StubSession())
    return result, calls


def test_a_successful_take_stops_the_source_once(tmp_path, monkeypatch):
    """The source is stopped when collection ends, before the encode, and the
    cleanup does not stop it a second time."""
    result, calls = _take_with_counting_source(monkeypatch)
    assert result["ok"] is True
    assert calls == ["start", "stop"]


def test_a_failed_collection_still_stops_the_source(tmp_path, monkeypatch):
    result, calls = _take_with_counting_source(monkeypatch, collect_raises=True)
    assert result["code"] == "VIDEO_UNAVAILABLE"
    assert calls == ["start", "stop"]


def test_a_failed_stop_is_retried_during_cleanup(tmp_path, monkeypatch):
    """A stop that raises may have left a callback running; cleanup tries again."""
    result, calls = _take_with_counting_source(monkeypatch, first_stop_raises=True)
    assert result["ok"] is True
    assert calls == ["start", "stop", "stop"]


# -- one real encode, through the encoder the recorder itself resolves --

def _encoder_has_both_codecs(executable):
    try:
        listing = subprocess.run([executable, "-hide_banner", "-encoders"], capture_output=True,
                                 text=True, timeout=30).stdout
    except Exception:
        return False
    return " libx264 " in listing and " aac " in listing


def _real_encoder():
    """The recorder's own encoder when it can mux H.264 and AAC, else a skip."""
    executable = ffmpeg_executable()
    if not executable or not _encoder_has_both_codecs(executable):
        pytest.skip("no ffmpeg with libx264 and aac for the recorder (imageio-ffmpeg or PATH)")
    return executable


def _decode_frame(executable, width=64, height=36, colour="0x5080c0"):
    """A JPEG that ffmpeg produces, so libx264 has real pixels to encode."""
    return subprocess.run(
        [executable, "-loglevel", "error", "-f", "lavfi", "-i",
         f"color=c={colour}:s={width}x{height}:d=0.04", "-frames:v", "1",
         "-f", "image2pipe", "-vcodec", "mjpeg", "-"],
        check=True, capture_output=True).stdout


class TimedSource:
    """An input source that hands the buffer a short take in real time.

    Frames arrive 50 ms apart with slightly uneven gaps, which is what makes
    the variable-frame-rate path matter: each frame keeps its real duration.
    The buffer admits a stamp only when it is not from the future, so items
    are handed over when their time comes, as a live subscription does.
    """

    def __init__(self, executable, frames, audio):
        self._executable = executable
        self._frames = frames
        self._audio = audio
        self.calls = []

    def start(self, put):
        self.calls.append("start")
        # The frame is decoded before the clock is read, so the first item is
        # handed over right after the clock is read.
        first = _decode_frame(self._executable)
        origin = time.time_ns()
        for index in range(self._frames):
            due = origin + index * 50_000_000
            time.sleep(max(0.0, (due - time.time_ns()) / 1e9))
            put("video", due + (3_000_000 if index % 3 == 1 else 0), first)
            if self._audio:
                put("audio", due, pcm(800, 1000 + index))

    def stop(self):
        self.calls.append("stop")


def _probe(executable, path):
    out = subprocess.run([executable, "-hide_banner", "-i", str(path)], capture_output=True,
                         text=True).stderr
    return out


@pytest.mark.parametrize("with_audio", [True, False])
def test_record_av_encodes_with_the_resolved_encoder(tmp_path, with_audio):
    """The recorder's real encode path, on the encoder it resolves at runtime.

    Every other encode test in this file stubs the encoder process. This one
    runs the concat list and the encode command through the binary that
    ``ffmpeg_executable()`` finds: the apt ffmpeg in the S10 image, or one on
    PATH elsewhere. It is skipped where none is installed.
    """
    executable = _real_encoder()
    monkey = pytest.MonkeyPatch()
    monkey.setattr(av, "ffmpeg_executable", lambda: executable)
    try:
        source = TimedSource(executable, frames=40, audio=with_audio)
        host = av.RecordingHost(output_dir=tmp_path, source=source)
        result = av.record_av(host, StubSession(duration_s=2), collect_audio=with_audio)
    finally:
        monkey.undo()
    assert result["ok"] is True, result
    path = Path(result["file_path"])
    assert path.exists() and path.stat().st_size > 0
    assert source.calls == ["start", "stop"]
    assert result["include_audio"] is with_audio
    report = _probe(executable, path)
    assert "Video: h264" in report, report[-600:]
    assert ("Audio: aac" in report) is with_audio
    duration = float(re.search(r"Duration: (\d+):(\d+):(\d+\.\d+)", report).group(3)) \
        + 60 * float(re.search(r"Duration: (\d+):(\d+):(\d+\.\d+)", report).group(2))
    assert abs(duration - 2.0) < 0.2, report[-600:]


def test_record_av_refuses_to_encode_when_no_frame_arrived(tmp_path):
    """With no frame inside the window the take fails before ffmpeg runs."""
    class Empty:
        def start(self, put):
            self.put = put

        def stop(self):
            pass

    empty = Empty()
    host = av.RecordingHost(output_dir=tmp_path, source=empty, start_timeout_s=0.2)
    result = av.record_av(host, StubSession(duration_s=1), collect_audio=False)
    assert result["ok"] is False and result["code"] == "VIDEO_UNAVAILABLE"


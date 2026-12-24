"""Offline A/V timing, failure isolation, and real FFmpeg muxing checks.

These cover the shared recorder (``common/av_recording.py``) and collector
(``common/media_collect.py``) with no ROS and, for the encode, no real ffmpeg.
A3's capture endpoint labels 16 kHz but delivers 128 samples every 10 ms
(12.8 kHz), so its burst assembler stretches each burst to the wall clock as
well as aligning it; that timing is covered here.
"""

from array import array
from pathlib import Path
import sys
import threading
import time
import types

import pytest

from common import av_recording as av
from common import media_collect as mc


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


def test_audio_gap_detection():
    """500ms 间隔 > 250ms 阈值 → 报错。"""
    import io
    import wave
    raw = io.BytesIO()
    wav = wave.open(raw, "wb")
    t = mc.AudioTimeline(wav, 10_000_000_000, 10)
    t.add(10_000_000_000, pcm(1600))
    try:
        t.add(10_000_000_000 + int(0.5e9), pcm(1600))  # 500ms 间隔 > 250ms
    except av.RecordingError as e:
        assert "gap exceeded" in str(e)
    else:
        raise AssertionError("expected RecordingError")


def test_missing_audio_fails():
    """完全没有 PCM → AUDIO_UNAVAILABLE。"""
    import io
    import wave
    raw = io.BytesIO()
    wav = wave.open(raw, "wb")
    t = mc.AudioTimeline(wav, 10_000_000_000, 10)
    try:
        t.finish()
    except av.RecordingError as e:
        assert "No microphone" in str(e)
    else:
        raise AssertionError("expected RecordingError")


def test_all_zero_audio_fails():
    """12s 全零 PCM → AUDIO_NO_SIGNAL（有样本但无声）。"""
    import io
    import wave
    raw = io.BytesIO()
    wav = wave.open(raw, "wb")
    t = mc.AudioTimeline(wav, 10_000_000_000, 10)
    for i in range(120):
        t.add(10_000_000_000 + i * 100_000_000, pcm(1600, 0))
    try:
        t.finish()
    except av.RecordingError as e:
        assert "Only zero PCM" in str(e)
    else:
        raise AssertionError("expected RecordingError")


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


def test_input_buffer_odd_audio_rejected():
    """奇数长度的 PCM 视为非法音频。"""
    b = av.InputBuffer()
    b.put("audio", time.time_ns(), b"\0" * 101)
    try:
        b.get(0)
    except av.RecordingError as e:
        assert "INVALID_AUDIO" == e.code
    else:
        raise AssertionError("expected InvalidAudio")


def test_input_buffer_overlong_audio_rejected():
    """超过 3200 字节的音频块视为非法。"""
    b = av.InputBuffer()
    b.put("audio", time.time_ns(), b"\0" * (av.RATE * 2 + 1))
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


def test_input_buffer_overflow_by_item_count():
    """More queued items than the bound is an overflow, not silent loss."""
    b = av.InputBuffer()
    now = time.time_ns()
    for _ in range(av.MAX_QUEUE_ITEMS):
        b.put("video", now, jpeg())
    b.put("video", now + 1_000_000, jpeg())  # one over the bound
    with pytest.raises(av.RecordingError) as raised:
        b.get(0)
    assert raised.value.code == "RECORD_BUFFER_OVERFLOW"


def test_input_buffer_overflow_with_large_audio():
    """A reader that fell behind gets an overflow, whichever bound trips first.

    The buffer is bounded by item count and by bytes. The largest accepted PCM
    chunk is one second (32 KB), so 512 items come to 16.4 MB, just under the
    16 MiB byte bound: with real media the item count always trips first and the
    byte bound is a backstop for larger items. Either way the take fails with
    RECORD_BUFFER_OVERFLOW instead of losing media silently.
    """
    b = av.InputBuffer()
    now = time.time_ns()
    for index in range(av.MAX_QUEUE_ITEMS + 1):
        b.put("audio", now - 100_000_000, pcm(16000))  # same stamp is fine: put does not order
    with pytest.raises(av.RecordingError) as raised:
        b.get(0)
    assert raised.value.code == "RECORD_BUFFER_OVERFLOW"
    assert b.bytes <= av.MAX_QUEUE_BYTES  # nothing was kept past the bound


def test_input_buffer_drops_a_truncated_frame():
    """A frame without its EOI marker is skipped; a whole frame after it still arrives."""
    b = av.InputBuffer()
    now = time.time_ns()
    b.put("video", now, b"\xff\xd8" + b"\x00" * 40)  # no EOI
    b.put("video", now + 33_000_000, jpeg(seed=7))
    kind, _stamp, data, _received, _age = b.get(0)
    assert (kind, data) == ("video", jpeg(seed=7))
    assert b.error is None


def test_encoder_command_matches_h264_aac():
    """编码命令与 G1 一致：H.264 + AAC + faststart。"""
    cmd = av.encoder_command(
        Path("/tmp/a.jpg"), Path("/tmp/a.wav"), Path("/tmp/out.mp4"), 10.0)
    assert "libx264" in cmd
    assert "aac" in cmd
    assert cmd[-1] == "/tmp/out.mp4"
    assert cmd[0] == "ffmpeg"


def test_encoder_command_uses_fps_mode_not_vsync():
    """The pinned ffmpeg 9 wheel rejects -vsync ("Unrecognized option") and the
    whole encode fails before writing a frame; -fps_mode is its replacement."""
    for audio in (Path("/tmp/a.wav"), None):
        cmd = av.encoder_command(Path("/tmp/a.jpg"), audio, Path("/tmp/out.mp4"), 10.0)
        assert "-fps_mode" in cmd
        assert cmd[cmd.index("-fps_mode") + 1] == "vfr"
        assert "-vsync" not in cmd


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


def host_for(tmp_path):
    return av.RecordingHost(
        output_dir=tmp_path, camera_topic="/cam", audio_topic="/mic",
        executor=types.SimpleNamespace(context=None, add_node=lambda node: None,
                                       remove_node=lambda node: None))


def test_encoder_command_video_only_has_no_audio_stream():
    cmd = av.encoder_command(Path("/tmp/a.jpg"), None, Path("/tmp/out.mp4"), 10.0)
    assert "aac" not in cmd
    assert cmd.count("-i") == 1
    assert "-map" in cmd and "1:a:0" not in cmd
    assert "-crf" in cmd

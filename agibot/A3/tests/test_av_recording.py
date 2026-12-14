"""Offline A/V timing, failure isolation, and real FFmpeg muxing checks.

A3 的 av_recording 与 G1 同源（`unitree/g1/av_recording.py` 为原始实现）。
A3 的 capture 端点标称 16 kHz，实际每 10 ms 只给 128 个采样（12.8 kHz），
burst 合并因此除了对齐时钟还要把采样补齐到墙钟（见 media_collect 的
AudioBurstAssembler）。本文件只测离线时间线 + 编码命令，不接 ROS。
"""

from array import array
from pathlib import Path
import queue
import sys
import threading
import time
import types

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import av_recording as av
import media_collect as mc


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


def test_the_pinned_wheel_supplies_the_ffmpeg_binary(monkeypatch):
    """The image's ffmpeg comes from imageio-ffmpeg, not from apt."""
    wheel = types.SimpleNamespace(get_ffmpeg_exe=lambda: "/site/imageio_ffmpeg/binaries/ffmpeg")
    monkeypatch.setitem(sys.modules, "imageio_ffmpeg", wheel)
    assert av.ffmpeg_executable() == "/site/imageio_ffmpeg/binaries/ffmpeg"


def test_without_the_wheel_ffmpeg_comes_from_path(monkeypatch):
    monkeypatch.setitem(sys.modules, "imageio_ffmpeg", None)  # import raises ImportError
    assert av.ffmpeg_executable() == "ffmpeg"


def test_a_wheel_without_a_binary_falls_back_to_path(monkeypatch):
    def missing():
        raise RuntimeError("No ffmpeg exe could be found")

    monkeypatch.setitem(sys.modules, "imageio_ffmpeg",
                        types.SimpleNamespace(get_ffmpeg_exe=missing))
    assert av.ffmpeg_executable() == "ffmpeg"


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

def test_input_node_uses_the_given_context(monkeypatch):
    """A3 initialises only its named contexts; the default one is never rclpy.init'd."""
    import types
    created = []

    class FakeNode:
        def __init__(self, name, context=None):
            created.append((name, context))

        def create_subscription(self, *args, **kwargs):
            return object()

        def destroy_node(self):
            pass

    modules = {"rclpy": types.ModuleType("rclpy"),
               "rclpy.node": types.ModuleType("rclpy.node"),
               "rclpy.qos": types.ModuleType("rclpy.qos"),
               "sensor_msgs": types.ModuleType("sensor_msgs"),
               "sensor_msgs.msg": types.ModuleType("sensor_msgs.msg"),
               "audio_msgs": types.ModuleType("audio_msgs"),
               "audio_msgs.msg": types.ModuleType("audio_msgs.msg")}
    modules["rclpy.node"].Node = FakeNode
    modules["rclpy.qos"].QoSProfile = lambda **kwargs: object()
    modules["rclpy.qos"].ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT="best_effort")
    modules["rclpy.qos"].HistoryPolicy = types.SimpleNamespace(KEEP_LAST="keep_last")
    modules["sensor_msgs.msg"].CompressedImage = object
    modules["audio_msgs.msg"].AudioChunk = object
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    context = object()
    av.make_input_node("/cam", "/mic", av.InputBuffer(), context=context)
    assert created == [("a3_av_capture", context)]


def test_mp4_is_published_only_after_a_successful_encode(tmp_path, monkeypatch):
    """ffmpeg writes a hidden temp; list/delete never see a partial MP4."""
    import threading
    import types

    def fake_collect(buffer, directory, duration_s, cancel, **kwargs):
        (directory / "000000.jpg").write_bytes(jpeg())
        (directory / "audio.wav").write_bytes(b"RIFF")
        return types.SimpleNamespace(
            frames=[(0.0, "000000.jpg")], audio_info={"audio_samples": 16000})

    monkeypatch.setattr(av, "collect", fake_collect)
    released = threading.Event()
    started = {}

    def fake_node(video_topic, audio_topic, buffer, context=None, subscribe_audio=True):
        started["subscribe_audio"] = subscribe_audio
        return types.SimpleNamespace(destroy_node=lambda: None)

    monkeypatch.setattr(av, "make_input_node", fake_node)

    class FakeProcess:
        """Stands in for Popen, so it answers the questions the real cleanup
        asks (poll / terminate / wait) and writes its file exactly once."""

        def __init__(self, cmd):
            self.cmd = cmd
            self.returncode = None
            self.stdin = None

        def poll(self):
            if released.is_set() and self.returncode is None:
                Path(self.cmd[-1]).write_bytes(b"mp4")
                self.returncode = 0
            return self.returncode

        def terminate(self):
            self.returncode = -15

        def wait(self, timeout=None):
            return self.returncode

    def fake_popen(cmd, **kwargs):
        started["cmd"] = cmd
        return FakeProcess(cmd)

    stub_encoder(monkeypatch, fake_popen)
    tap = queue.Queue()
    host = av.RecordingHost(
        output_dir=tmp_path, camera_topic="/cam", audio_topic="/mic",
        executor=types.SimpleNamespace(context=object(),
                                       add_node=lambda node: None,
                                       remove_node=lambda node: None),
        audio_tap_register=lambda: tap,
        audio_tap_unregister=lambda q: started.setdefault("tap_unregistered", True))
    session = StubSession()
    result = {}
    worker = threading.Thread(
        target=lambda: result.update(av.record_av(host, session)))
    worker.start()
    deadline = time.monotonic() + 3
    while "cmd" not in started and time.monotonic() < deadline:
        time.sleep(0.01)
    assert "cmd" in started, "encoder never started"
    # ffmpeg picks the muxer from the extension; the hidden temp must stay .mp4.
    assert Path(started["cmd"][-1]).suffix == ".mp4"
    assert Path(started["cmd"][-1]).name.startswith(".")
    videos = tmp_path / "videos"
    visible = [p.name for p in videos.iterdir() if not p.name.startswith(".")]
    assert visible == []  # nothing published while ffmpeg is still running
    released.set()
    worker.join(3)
    assert result["ok"] is True
    published = Path(result["file_path"])
    assert published.exists() and published.name.startswith("video_")
    assert not any(p.name.startswith(".") for p in videos.iterdir())
    # The tap replaces the audio subscription; it is released on the way out.
    assert started["subscribe_audio"] is False
    assert started.get("tap_unregistered") is True


def test_publish_failure_keeps_the_existing_recording(tmp_path, monkeypatch):
    """A colliding final name belongs to someone else; only the temp is ours."""
    import types
    videos = tmp_path / "videos"
    videos.mkdir()
    existing = videos / "video_20261202_000000_000000.mp4"
    existing.write_bytes(b"earlier recording")
    temp = videos / ".video_20261202_000000_000000.deadbeef.mp4"
    temp.write_bytes(b"finished encode")

    def fake_encode(session, spool_dir, frames, output_dir, audio_path=None):
        session.set_temp_output(temp)
        return existing, temp

    def fail_publish(temporary, destination):
        raise FileExistsError

    monkeypatch.setattr(av, "collect", lambda *a, **k: types.SimpleNamespace(
        frames=[], audio_info={}))
    monkeypatch.setattr(av, "make_input_node", lambda *a, **k: types.SimpleNamespace(
        destroy_node=lambda: None))
    monkeypatch.setattr(av, "_encode", fake_encode)
    monkeypatch.setattr(av.sa, "publish_file", fail_publish)
    host = av.RecordingHost(
        output_dir=tmp_path, camera_topic="/cam", audio_topic="/mic",
        executor=types.SimpleNamespace(context=None, add_node=lambda node: None,
                                       remove_node=lambda node: None))
    result = av.record_av(host, StubSession())
    assert result["ok"] is False and result["code"] == "FILE_EXISTS"
    assert existing.read_bytes() == b"earlier recording"
    assert not temp.exists()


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


def test_a_failed_encode_removes_the_temp_and_reports_ffmpegs_error(tmp_path, monkeypatch):
    def fake_collect(buffer, directory, duration_s, cancel, **kwargs):
        (directory / "000000.jpg").write_bytes(jpeg())
        return types.SimpleNamespace(frames=[(0.0, "000000.jpg")], audio_info={})

    monkeypatch.setattr(av, "collect", fake_collect)
    monkeypatch.setattr(av, "make_input_node", lambda *a, **k: types.SimpleNamespace(
        destroy_node=lambda: None))
    seen = {}

    def fake_popen(cmd, **kwargs):
        seen["temp"] = Path(cmd[-1])
        return FailedEncoder(cmd)

    stub_encoder(monkeypatch, fake_popen)
    result = av.record_av(host_for(tmp_path), StubSession())
    assert result["ok"] is False and result["code"] == "AV_ENCODE_FAILED"
    assert not seen["temp"].exists()
    assert list((tmp_path / "videos").iterdir()) == []


def test_cancelling_during_the_encode_removes_the_temp(tmp_path, monkeypatch):
    def fake_collect(buffer, directory, duration_s, cancel, **kwargs):
        (directory / "000000.jpg").write_bytes(jpeg())
        return types.SimpleNamespace(frames=[(0.0, "000000.jpg")], audio_info={})

    monkeypatch.setattr(av, "collect", fake_collect)
    monkeypatch.setattr(av, "make_input_node", lambda *a, **k: types.SimpleNamespace(
        destroy_node=lambda: None))
    started, stopped = threading.Event(), threading.Event()
    seen = {}

    class Encoding:
        stdin = None

        def __init__(self, cmd):
            self.cmd, self.returncode = cmd, None
            Path(cmd[-1]).write_bytes(b"half written")
            seen["temp"] = Path(cmd[-1])

        def poll(self):
            # Like the real Popen.poll: returns at once and never blocks.
            started.set()
            return self.returncode

        def terminate(self):
            self.returncode = -15
            stopped.set()

        def wait(self, timeout=None):
            return self.returncode

    stub_encoder(monkeypatch, lambda cmd, **k: Encoding(cmd))
    session = StubSession()
    result = {}

    def cancel_when_encoding():
        assert started.wait(3)
        session.cancel_event.set()

    threading.Thread(target=cancel_when_encoding, daemon=True).start()
    threading.Thread(target=lambda: result.update(av.record_av(host_for(tmp_path), session))).start()
    deadline = time.monotonic() + 3
    while not result and time.monotonic() < deadline:
        time.sleep(0.01)
    assert result["ok"] is False and result["code"] == "RECORD_CANCELLED"
    assert not seen["temp"].exists()
    assert list((tmp_path / "videos").iterdir()) == []


def test_audio_tap_feeds_the_input_buffer():
    import threading
    buffer = av.InputBuffer()
    tap = queue.Queue()
    stamp_ns = time.time_ns()
    tap.put((stamp_ns, pcm(512)))  # 32 ms at 16 kHz
    stop = threading.Event()
    thread = threading.Thread(target=av._pump_audio_tap, args=(tap, buffer, stop))
    thread.start()
    try:
        item = buffer.get(1.0)
    finally:
        stop.set()
        thread.join(1)
    assert item is not None
    kind, stamp, data, _, age = item
    assert kind == "audio" and stamp == stamp_ns
    assert len(data) == 1024 and age < 1.0


def test_record_av_subscribes_in_the_core_domain(tmp_path, monkeypatch):
    """record_av must build its node on the executor's context, not the default."""
    import threading
    import types
    seen = {}

    def fake_make_input_node(video_topic, audio_topic, buffer, context=None, **kwargs):
        seen["context"] = context
        raise RuntimeError("abort before collecting")

    monkeypatch.setattr(av, "make_input_node", fake_make_input_node)
    host = av.RecordingHost(
        output_dir=tmp_path, camera_topic="/cam", audio_topic="/mic",
        executor=types.SimpleNamespace(context="core-domain-context"))
    session = StubSession()
    result = av.record_av(host, session)
    assert seen["context"] == "core-domain-context"
    assert result["ok"] is False
    assert "abort before collecting" in result["message"]


# -- 需求一/二：无声录像、编码档位 --

def test_encoder_command_video_only_has_no_audio_stream():
    cmd = av.encoder_command(Path("/tmp/a.jpg"), None, Path("/tmp/out.mp4"), 10.0)
    assert "aac" not in cmd
    assert cmd.count("-i") == 1
    assert "-map" in cmd and "1:a:0" not in cmd
    assert "-crf" in cmd


def test_video_only_recording_never_opens_the_audio_path(tmp_path, monkeypatch):
    import types
    started = {}
    released = threading.Event()

    def fake_collect(buffer, directory, duration_s, cancel, **kwargs):
        assert kwargs["collect_audio"] is False
        (directory / "000000.jpg").write_bytes(jpeg())
        return types.SimpleNamespace(frames=[(0.0, "000000.jpg")], audio_info=None,
                                     quality=None, video_width=384, video_height=216)

    monkeypatch.setattr(av, "collect", fake_collect)

    def fake_node(video_topic, audio_topic, buffer, context=None, subscribe_audio=True):
        started["subscribe_audio"] = subscribe_audio
        return types.SimpleNamespace(destroy_node=lambda: None)

    monkeypatch.setattr(av, "make_input_node", fake_node)

    class FakeProcess:
        """Stands in for Popen, so it answers the questions the real cleanup
        asks (poll / terminate / wait) and writes its file exactly once."""

        def __init__(self, cmd):
            self.cmd = cmd
            self.returncode = None
            self.stdin = None

        def poll(self):
            if released.is_set() and self.returncode is None:
                Path(self.cmd[-1]).write_bytes(b"mp4")
                self.returncode = 0
            return self.returncode

        def terminate(self):
            self.returncode = -15

        def wait(self, timeout=None):
            return self.returncode

    def fake_popen(cmd, **kwargs):
        started["cmd"] = cmd
        return FakeProcess(cmd)

    stub_encoder(monkeypatch, fake_popen)
    host = av.RecordingHost(
        output_dir=tmp_path, camera_topic="/cam", audio_topic="/mic",
        executor=types.SimpleNamespace(context=object(),
                                       add_node=lambda node: None,
                                       remove_node=lambda node: None),
        audio_tap_register=lambda: started.setdefault("tap_registered", True),
        audio_tap_unregister=lambda tap: None)
    result = {}
    worker = threading.Thread(
        target=lambda: result.update(av.record_av(
            host, StubSession(), collect_audio=False)))
    worker.start()
    deadline = time.monotonic() + 3
    while "cmd" not in started and time.monotonic() < deadline:
        time.sleep(0.01)
    assert "cmd" in started, "encoder never started"
    assert started["subscribe_audio"] is False
    assert "tap_registered" not in started
    assert "aac" not in started["cmd"]
    released.set()
    worker.join(3)
    assert result["ok"] is True
    assert result["include_audio"] is False
    assert result["audio_state"] == "disabled"


def test_mid_take_interruption_wins_over_the_probe_state(tmp_path, monkeypatch):
    """The probe said "ok" before the window; the take itself lost the mic."""
    frames = [("videos/.av-x/000000.jpg", 0.0)]
    collected = mc.CollectResult(
        frames,
        {"audio_samples": 16000, "audio_gap_s": 0.4, "audio_overlap_trim_s": 0.0,
         "audio_state": "interrupted", "audio_interrupted_at_s": 3.2},
        video_width=1280, video_height=720, quality="hq")
    monkeypatch.setattr(av, "collect", lambda *args, **kwargs: collected)
    spool = tmp_path / "videos" / ".av-x"
    spool.mkdir(parents=True)
    temp = spool / "a.mp4"
    temp.write_bytes(b"mp4")
    monkeypatch.setattr(av, "_encode", lambda *args, **kwargs: (tmp_path / "videos" / "a.mp4", temp))
    monkeypatch.setattr(av, "_open_node", lambda *args, **kwargs: None)
    monkeypatch.setattr(av, "_close_node", lambda *args, **kwargs: None)
    host = types.SimpleNamespace(
        output_dir=tmp_path, camera_topic="/cam", audio_topic="/mic",
        executor=None, context=None, audio_tap_register=None,
        audio_tap_unregister=None)
    result = av.record_av(
        host, StubSession(),
        audio_meta={"audio_source": "external", "audio_state": "ok",
                    "audio_switched": False})
    assert result["ok"] is True
    assert result["audio_state"] == "interrupted"
    assert result["audio_interrupted_at_s"] == 3.2
    assert result["audio_source"] == "external"  # the probe's facts survive
    assert (result["quality"], result["video_width"]) == ("hq", 1280)

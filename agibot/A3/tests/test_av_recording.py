"""A3's recorder wiring: the rclpy input node and the device's audio tap.

The recording loop, buffering and encoding are tested once in
``tests/test_common_av_recording.py`` against the shared modules. This file covers
what is A3's own: the node is created on the core-domain context, the audio tap
feeds the buffer, and the input source is started and stopped around a take.
"""

from array import array
from pathlib import Path
import queue
import sys
import threading
import time
import types

from common import av_recording as av
from common import media_collect as mc
from agibot.A3 import av_recording as a3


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
    a3.make_input_node("/cam", "/mic", lambda kind, stamp, data: None, context=context)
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

    def fake_node(video_topic, audio_topic, put, context=None, subscribe_audio=True):
        started["subscribe_audio"] = subscribe_audio
        return types.SimpleNamespace(destroy_node=lambda: None)

    monkeypatch.setattr(a3, "make_input_node", fake_node)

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
        output_dir=tmp_path,
        source=a3.RosNodeInput(
            camera_topic="/cam", audio_topic="/mic",
            executor=types.SimpleNamespace(context=object(),
                                           add_node=lambda node: None,
                                           remove_node=lambda node: None),
            audio_tap_register=lambda: tap,
            audio_tap_unregister=lambda q: started.setdefault("tap_unregistered", True)),
        origin_delay_s=a3.RECORD_START_DELAY_S, assembler=a3.AudioBurstAssembler)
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
        return existing, temp, len(frames)  # (final, temp, frames encoded)

    def fail_publish(temporary, destination):
        raise FileExistsError

    # One spooled frame: the recorder refuses to encode a take with no frames.
    monkeypatch.setattr(av, "collect", lambda *a, **k: types.SimpleNamespace(
        frames=[(0.0, "000000.jpg")], audio_info={}))
    monkeypatch.setattr(a3, "make_input_node", lambda *a, **k: types.SimpleNamespace(
        destroy_node=lambda: None))
    monkeypatch.setattr(av, "_encode", fake_encode)
    monkeypatch.setattr(av.sa, "publish_file", fail_publish)
    host = host_for(tmp_path)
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
        output_dir=tmp_path,
        source=a3.RosNodeInput(camera_topic="/cam", audio_topic="/mic",
                               executor=types.SimpleNamespace(context=None, add_node=lambda node: None,
                                                              remove_node=lambda node: None)),
        origin_delay_s=a3.RECORD_START_DELAY_S, assembler=a3.AudioBurstAssembler)


def test_a_failed_encode_removes_the_temp_and_reports_ffmpegs_error(tmp_path, monkeypatch):
    def fake_collect(buffer, directory, duration_s, cancel, **kwargs):
        (directory / "000000.jpg").write_bytes(jpeg())
        return types.SimpleNamespace(frames=[(0.0, "000000.jpg")], audio_info={})

    monkeypatch.setattr(av, "collect", fake_collect)
    monkeypatch.setattr(a3, "make_input_node", lambda *a, **k: types.SimpleNamespace(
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
    monkeypatch.setattr(a3, "make_input_node", lambda *a, **k: types.SimpleNamespace(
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
    thread = threading.Thread(target=a3._pump_audio_tap, args=(tap, buffer.put, stop))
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

    def fake_make_input_node(video_topic, audio_topic, put, context=None, **kwargs):
        seen["context"] = context
        raise RuntimeError("abort before collecting")

    monkeypatch.setattr(a3, "make_input_node", fake_make_input_node)
    host = av.RecordingHost(
        output_dir=tmp_path,
        source=a3.RosNodeInput(camera_topic="/cam", audio_topic="/mic",
                               executor=types.SimpleNamespace(context="core-domain-context")))
    session = StubSession()
    result = av.record_av(host, session)
    assert seen["context"] == "core-domain-context"
    assert result["ok"] is False
    assert "abort before collecting" in result["message"]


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

    def fake_node(video_topic, audio_topic, put, context=None, subscribe_audio=True):
        started["subscribe_audio"] = subscribe_audio
        return types.SimpleNamespace(destroy_node=lambda: None)

    monkeypatch.setattr(a3, "make_input_node", fake_node)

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
        output_dir=tmp_path,
        source=a3.RosNodeInput(
            camera_topic="/cam", audio_topic="/mic",
            executor=types.SimpleNamespace(context=object(),
                                           add_node=lambda node: None,
                                           remove_node=lambda node: None),
            audio_tap_register=lambda: started.setdefault("tap_registered", True),
            audio_tap_unregister=lambda tap: None,
            collect_audio=False),
        origin_delay_s=a3.RECORD_START_DELAY_S, assembler=a3.AudioBurstAssembler)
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
    monkeypatch.setattr(av, "_encode",
                        lambda *args, **kwargs: (tmp_path / "videos" / "a.mp4", temp, len(args[2])))
    monkeypatch.setattr(a3.RosNodeInput, "start", lambda self, put: None)
    monkeypatch.setattr(a3.RosNodeInput, "stop", lambda self: None)
    host = av.RecordingHost(
        output_dir=tmp_path,
        source=a3.RosNodeInput(camera_topic="/cam", audio_topic="/mic", executor=None),
        origin_delay_s=a3.RECORD_START_DELAY_S, assembler=a3.AudioBurstAssembler)
    result = av.record_av(
        host, StubSession(),
        audio_meta={"audio_source": "external", "audio_state": "ok",
                    "audio_switched": False})
    assert result["ok"] is True
    assert result["audio_state"] == "interrupted"
    assert result["audio_interrupted_at_s"] == 3.2
    assert result["audio_source"] == "external"  # the probe's facts survive
    assert (result["quality"], result["video_width"]) == ("hq", 1280)

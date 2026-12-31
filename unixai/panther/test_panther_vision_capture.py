"""Exercise photo capture with synthetic RGB frames and a temporary data mount."""

import importlib.util
import json
import os
from pathlib import Path
from queue import Queue
import shutil
import struct
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import yaml

DRIVER = Path(__file__).resolve().parent
ROOT = DRIVER.parents[1]


def _load(name):
    spec = importlib.util.spec_from_file_location(f"panther_capture_{name}", DRIVER / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def capture(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT))
    monkeypatch.syspath_prepend(str(DRIVER))
    cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
    cfg["plugins"] = {"vision_capture": {**cfg["plugins"]["vision_capture"], "output_dir": str(tmp_path)}}
    runtime = object.__new__(_load("camera").PantherCameraRuntime)
    runtime._lock = threading.RLock()
    runtime._photo_ready = threading.Condition(runtime._lock)
    runtime._photo_waiting = False
    runtime._photo_frame = None
    runtime._active = set()
    runtime._closed = False
    runtime._config = {}
    # Photos are rectified like the preview; an identity map keeps pixels unchanged.
    import numpy as np
    grid_y, grid_x = np.mgrid[0:16, 0:16].astype(np.float32)
    runtime._geometry = {"frame_id": "rgb", "source_layout": {"rgb": (16, 16)},
                         "color_x": grid_x, "color_y": grid_y}
    runtime._geometry_error = ""
    runtime._frames = {"rgb": None}
    runtime._last_frame_at = {"rgb": 0.0}
    runtime._node = SimpleNamespace(count_publishers=lambda _: 0)
    device_module = _load("device")
    device = object.__new__(device_module.PantherDevice)
    device._cfg, device._camera, device._node = cfg, runtime, runtime._node
    completions = Queue()
    device._vision = device_module.VisionCapture(runtime, cfg["plugins"]["vision_capture"],
                                                lambda *args: completions.put(args))
    from common.vendor_runtime import DriverBundle

    try:
        yield DriverBundle(_load("plugins").build_plugins(cfg, "test", device)), runtime, completions
    finally:
        device._vision.close()


def test_capture_saves_next_rgb_frame_without_consuming_preview(capture, tmp_path):
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    bundle, runtime, _ = capture
    photo, = bundle.get_all_tools()
    assert photo["name"] == "vision_capture"
    assert "capture_photo" in photo["inputSchema"]["properties"]["action"]["enum"]

    def frame(sec, color):
        return SimpleNamespace(
            header=SimpleNamespace(frame_id="rgb", stamp=SimpleNamespace(sec=sec, nanosec=0)),
            encoding="rgb8", width=16, height=16, step=48, data=bytes(color) * 256,
        )

    runtime._active.add("rgb")
    runtime._on_rgb(frame(10, (0, 0, 255)))
    waiting = threading.Event()
    runtime._node.count_publishers = lambda _: waiting.set() or 1
    result = Queue()
    worker = threading.Thread(target=lambda: result.put(bundle.dispatch("vision_capture", {"action": "capture_photo"})))
    worker.start()
    try:
        assert waiting.wait(timeout=1.0)
        new_frame = frame(11, (255, 0, 0))
        runtime._on_rgb(new_frame)
        output = result.get(timeout=3.0)
        assert output["ok"], output
        assert output["stamp"] == {"sec": 11, "nanosec": 0}
        path = Path(output["file_path"])
        assert path.parent == tmp_path / "photos"
        image = cv2.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
        assert image[8, 8, 2] > 240 and image[8, 8, 0] < 10
        assert runtime._frames["rgb"] is new_frame
        assert list(path.parent.iterdir()) == [path]
        assert bundle.dispatch("vision_capture", {"action": "delete", "name": str(path)})["code"] == "INVALID_ARGUMENT"
        listed = bundle.dispatch("vision_capture", {"action": "list"})
        assert [file["filename"] for file in listed["files"]] == [path.name]
        assert bundle.dispatch("vision_capture", {"action": "delete", "name": path.name})["ok"]
        assert not path.exists()
    finally:
        worker.join(timeout=4.0)


def test_capture_reports_missing_publisher_and_does_not_write_a_file(capture, tmp_path):
    bundle, runtime, _ = capture
    # The lifecycle start is always "ready"; the missing source is reported beside it.
    started = bundle.dispatch("vision_capture", {"action": "start"})
    assert started["state"] == "ready"
    assert started["camera_available"] is False
    assert started["audio_available"] is False  # The test config enables no mic plugin.
    info = bundle.dispatch("vision_capture", {"action": "info"})
    assert (info["state"], info["camera_available"]) == ("waiting_for_camera", False)
    assert info["audio_available"] is False
    runtime._node.count_publishers = lambda _: 1
    started = bundle.dispatch("vision_capture", {"action": "start"})
    assert (started["state"], started["camera_available"]) == ("ready", True)
    assert bundle.dispatch("vision_capture", {"action": "info"})["state"] == "ready"
    runtime._node.count_publishers = lambda _: 0
    result = bundle.dispatch("vision_capture", {"action": "capture_photo"})
    assert result["code"] == "CAPTURE_FAILED"
    assert "start camera_color first" in result["message"]
    assert not (tmp_path / "photos").exists()


def test_publisher_without_fresh_frames_times_out_and_releases_capture_slot(capture):
    _, runtime, _ = capture
    runtime._node.count_publishers = lambda _: 1
    for _ in range(2):
        with pytest.raises(TimeoutError, match="no new RGB frame"):
            runtime.capture_jpeg(timeout_s=0.01)


def test_record_video_schema_and_mic_config_reuse():
    media = _load("panther_media")
    vision = media.VisionCapture(SimpleNamespace(), {}, lambda *_args: None)
    audio_cfg = {"server": "auto", "uid": 1001, "gid": 1002,
                 "source": "mic-source", "sink": "speaker-sink"}
    device = SimpleNamespace(_vision=vision, vision_capture=lambda _args: None,
                             vision_capture_configure_mic=lambda cfg: setattr(vision, "mic_config", cfg))
    config = {"plugins": {"vision_capture": {"enabled": True}, "audio": audio_cfg,
                          "mic": {"enabled": True}}}
    built = _load("plugins").build_plugins(config, "test", device)
    card = next(plugin for plugin in built if plugin.name == "vision_capture")
    schema = card.get_tool()["inputSchema"]
    assert schema["properties"]["include_audio"] == {
        "type": "boolean", "default": False,
        "description": "Off by default, which keeps the microphone closed; true requests microphone audio"}
    assert schema["x-action-params"]["record_video"]["params"] == ["duration_s", "include_audio"]
    assert vision.mic_config == {"server": "auto", "uid": 1001, "gid": 1002, "device": "mic-source"}
    vision.close()


def test_audio_alignment_trims_early_audio_and_pads_late_audio():
    media = _load("panther_media")
    pcm = b"\x01\x00" * (16_000 * 2)
    early, status = media._align_audio(pcm, 9.5, 10.0, 1)
    assert status == "recorded"
    assert early == pcm[16_000:48_000]  # Drop 0.5 s before the first video frame.
    late, status = media._align_audio(pcm, 10.25, 10.0, 1)
    assert status == "recorded"
    assert late == bytes(8_000) + pcm[:12_000 * 2]
    assert media._align_audio(b"", 10.0, 10.0, 1) == (b"", "unavailable")
    assert media._align_audio(pcm[:200], 10.0, 10.0, 1)[1] == "interrupted"


def test_record_video_encodes_rgb_mp4_and_can_be_deleted(capture, tmp_path, monkeypatch):
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    encoder = shutil.which("ffmpeg")
    if encoder is None:
        encoder = pytest.importorskip("imageio_ffmpeg").get_ffmpeg_exe()
    monkeypatch.setattr(shutil, "which", lambda _: encoder)
    bundle, runtime, completions = capture
    runtime._node.count_publishers = lambda _: 1

    def capture_jpeg(timeout_s):
        ok, image = cv2.imencode(".jpg", np.full((15, 17, 3), 80, dtype=np.uint8))
        assert ok
        return {"data": image.tobytes()}

    monkeypatch.setattr(runtime, "capture_jpeg", capture_jpeg)
    job = bundle.dispatch("vision_capture", {"action": "record_video", "duration_s": 1, "include_audio": False})
    assert job["state"] == "recording"
    bundle.action_response_sent(job["action_id"])
    # A lifecycle start mid-recording is still just "ready"; info reports the recording.
    assert bundle.dispatch("vision_capture", {"action": "start"})["state"] == "ready"
    during = bundle.dispatch("vision_capture", {"action": "info"})
    assert (during["state"], during["action_id"]) == ("recording", job["action_id"])
    assert bundle.dispatch("vision_capture", {"action": "record_video", "duration_s": 1})["code"] == "RESOURCE_BUSY"
    action_id, state, result, tool = completions.get(timeout=20)
    assert (action_id, state, tool) == (job["action_id"], "completed", "vision_capture"), result
    path = Path(result["file_path"])
    assert path.parent == tmp_path / "videos"
    assert result["audio_status"] == "disabled"
    assert result["audio_requested"] is False
    assert result["include_audio"] is False
    assert result["video_timing"] == "nominal_10fps"
    # The reply already named the file, since the completion's fields do not reach the model.
    assert (job["filename"], job["file_path"]) == (path.name, str(path))
    video = cv2.VideoCapture(str(path))
    try:
        assert video.get(cv2.CAP_PROP_FRAME_COUNT) == 10
        ok, frame = video.read()
        assert ok and frame.shape[:2] == (16, 18)
    finally:
        video.release()
    assert list(path.parent.iterdir()) == [path]
    assert bundle.dispatch("vision_capture", {"action": "delete", "name": path.name})["ok"]
    assert not path.exists()


def test_record_video_can_encode_a_real_aac_track(capture, tmp_path, monkeypatch):
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    encoder = shutil.which("ffmpeg")
    if encoder is None:
        encoder = pytest.importorskip("imageio_ffmpeg").get_ffmpeg_exe()
    monkeypatch.setattr(shutil, "which", lambda _: encoder)
    import panther_media

    class Mic:
        def __init__(self, _config, _cancel):
            pass

        def start(self):
            pass

        def finish(self, _start, duration):
            return b"\0\0" * 16_000 * duration, "recorded"

        def close(self):
            pass

    monkeypatch.setattr(panther_media, "_Microphone", Mic)
    bundle, runtime, completions = capture
    vision = bundle.plugins[0].device._vision
    vision.mic_config = {"server": "test", "device": "test", "uid": 1001, "gid": 1002}
    runtime._node.count_publishers = lambda _: 1

    def capture_jpeg(timeout_s):
        ok, image = cv2.imencode(".jpg", np.full((16, 18, 3), 100, dtype=np.uint8))
        assert ok
        return {"data": image.tobytes()}

    monkeypatch.setattr(runtime, "capture_jpeg", capture_jpeg)
    job = bundle.dispatch("vision_capture", {"action": "record_video", "duration_s": 1, "include_audio": True})
    assert job["audio_requested"] is True
    bundle.action_response_sent(job["action_id"])
    _, state, result, _ = completions.get(timeout=20)
    assert state == "completed", result
    assert result["include_audio"] is True and result["audio_status"] == "recorded"
    ffprobe = str(Path(encoder).with_name("ffprobe"))
    probe = subprocess.run([ffprobe, "-v", "error", "-show_streams", "-of", "json",
                            result["file_path"]], capture_output=True, text=True)
    assert probe.returncode == 0, probe.stderr
    streams = json.loads(probe.stdout)["streams"]
    assert {stream["codec_type"] for stream in streams} == {"video", "audio"}
    assert next(stream for stream in streams if stream["codec_type"] == "audio")["codec_name"] == "aac"


def test_record_video_rejects_non_boolean_audio_option_before_work(capture, monkeypatch):
    bundle, runtime, _ = capture
    runtime._node.count_publishers = lambda _: 1
    monkeypatch.setattr(shutil, "which", lambda _: "/unused/ffmpeg")
    result = bundle.dispatch("vision_capture", {"action": "record_video", "duration_s": 1,
                                                   "include_audio": "yes"})
    assert result["code"] == "INVALID_AUDIO_OPTION"


def test_cancelled_video_does_not_publish_a_partial_file(capture, tmp_path, monkeypatch):
    bundle, runtime, completions = capture
    monkeypatch.setattr(shutil, "which", lambda _: "unused-encoder")
    runtime._node.count_publishers = lambda _: 1
    frame_requested, release = threading.Event(), threading.Event()

    def capture_jpeg(timeout_s):
        frame_requested.set()
        assert release.wait(2)
        return {"data": b"synthetic frame"}

    monkeypatch.setattr(runtime, "capture_jpeg", capture_jpeg)
    job = bundle.dispatch("vision_capture", {"action": "record_video", "duration_s": 2})
    bundle.action_response_sent(job["action_id"])
    try:
        assert frame_requested.wait(1)
        assert bundle.dispatch("vision_capture", {"action": "stop"})["state"] == "stopping"
    finally:
        release.set()
    _, state, _, _ = completions.get(timeout=4)
    assert state == "cancelled"
    assert not list((tmp_path / "videos").iterdir())


def test_record_video_keeps_the_microphone_closed_unless_audio_is_requested(capture, monkeypatch):
    import panther_media

    opened = []
    monkeypatch.setattr(panther_media, "_Microphone", lambda *args: opened.append(args))
    bundle, runtime, completions = capture
    # The shipped config enables the mic plugin beside vision_capture.
    bundle.plugins[0].device.vision_capture_configure_mic(
        {"server": "test", "device": "test", "uid": 1001, "gid": 1002})
    assert bundle.dispatch("vision_capture", {"action": "info"})["audio_available"] is True
    monkeypatch.setattr(shutil, "which", lambda _: "unused-encoder")
    runtime._node.count_publishers = lambda _: 1
    frame_requested = threading.Event()
    monkeypatch.setattr(runtime, "capture_jpeg",
                        lambda timeout_s: frame_requested.set() or {"data": b"synthetic frame"})
    job = bundle.dispatch("vision_capture", {"action": "record_video", "duration_s": 2})
    assert job["audio_requested"] is False
    bundle.action_response_sent(job["action_id"])
    assert frame_requested.wait(1)
    assert bundle.dispatch("vision_capture", {"action": "stop"})["state"] == "stopping"
    assert completions.get(timeout=4)[1] == "cancelled"
    assert not opened


def test_recording_slot_stays_taken_until_the_terminal_event_is_sent(capture, monkeypatch):
    bundle, runtime, completions = capture
    vision = bundle.plugins[0].device._vision
    monkeypatch.setattr(shutil, "which", lambda _: "unused-encoder")
    runtime._node.count_publishers = lambda _: 1
    monkeypatch.setattr(runtime, "capture_jpeg", lambda timeout_s: {"data": b"synthetic frame"})
    held, gate_wait = threading.Event(), vision._gate.wait
    monkeypatch.setattr(vision._gate, "wait", lambda *args, **kwargs: held.set() or gate_wait(*args, **kwargs))
    record = {"action": "record_video", "duration_s": 2}
    job = bundle.dispatch("vision_capture", record)
    assert bundle.dispatch("vision_capture", {"action": "stop"})["state"] == "stopping"
    # The take is over, but its cancelled event waits for the dispatch response.
    assert held.wait(2)
    assert completions.empty()
    assert bundle.dispatch("vision_capture", record)["code"] == "RESOURCE_BUSY"
    bundle.action_response_sent(job["action_id"])
    action_id, state, _, _ = completions.get(timeout=2)
    assert (action_id, state) == (job["action_id"], "cancelled")
    deadline = time.monotonic() + 2
    while bundle.dispatch("vision_capture", {"action": "info"})["action_id"] and time.monotonic() < deadline:
        time.sleep(0.01)
    following = bundle.dispatch("vision_capture", record)
    assert following["state"] == "recording" and following["action_id"] != job["action_id"]
    bundle.action_response_sent(following["action_id"])


class _Parec:
    """Stands in for the parec child on a real pipe, so select() and read() run as shipped."""

    def __init__(self):
        read_fd, self.write_fd = os.pipe()
        self.stdout = os.fdopen(read_fd, "rb", buffering=0)
        self.launches = []
        self.terminated = threading.Event()
        self._feeders = []

    def __call__(self, command, **options):
        self.launches.append((command, options))
        return self

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.stdout.close()
        return False

    def poll(self):
        return 0 if self.terminated.is_set() else None

    def terminate(self):
        self.terminated.set()

    kill = terminate

    def wait(self, timeout=None):
        return 0

    def feed(self, pcm):
        def write():
            view = memoryview(pcm)
            try:
                while view:
                    view = view[os.write(self.write_fd, view):]
            except OSError:
                pass  # The reader hung up with PCM still queued.

        self._feeders.append(threading.Thread(target=write, daemon=True))
        self._feeders[-1].start()

    def hang_up(self):
        os.close(self.write_fd)
        self.write_fd = None

    def close(self):
        self.stdout.close()  # Unblocks a feeder that is still writing.
        for feeder in self._feeders:
            feeder.join(timeout=2)
        if self.write_fd is not None:
            self.hang_up()


@pytest.fixture
def microphone(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT))
    monkeypatch.syspath_prepend(str(DRIVER))
    media, audio, parec = _load("panther_media"), _load("audio"), _Parec()
    monkeypatch.setitem(sys.modules, "audio", audio)
    monkeypatch.setattr(audio, "_resolve_pulse",
                        lambda config, mode, cancel=None: {**config, "server": "unix:/test/native"})
    monkeypatch.setattr(media.subprocess, "Popen", parec)
    monkeypatch.setattr(media, "AUDIO_START_TIMEOUT_S", 0.3)
    mics = []

    def open_mic(cancel=None):
        config = {"server": "auto", "device": "mic-source", "uid": os.geteuid(), "gid": os.getegid()}
        mics.append(media._Microphone(config, cancel or threading.Event()))
        return mics[-1]

    try:
        yield media, audio, parec, open_mic
    finally:
        for mic in mics:
            mic.close()
        parec.close()


def test_microphone_aligns_captured_pcm_to_the_first_video_frame(microphone):
    media, audio, parec, open_mic = microphone
    # A ramp, so a shifted or truncated track cannot pass for the right one.
    fed = b"".join(struct.pack("<h", sample) for sample in range(24_000))  # 1.5 s
    mic = open_mic()
    os.write(parec.write_fd, fed[:audio.CHUNK_BYTES])
    before = time.monotonic()
    mic.start()
    after = time.monotonic()
    command, options = parec.launches[0]
    assert command[0] == "parec" and "--device=mic-source" in command
    assert options["env"]["PULSE_SERVER"] == "unix:/test/native"
    # The first block is 64 ms long, so its first sample predates its arrival by that much.
    assert before - 0.064 <= mic.first_sample <= after - 0.064
    start = mic.first_sample + 0.25  # The first JPEG arrives a quarter second into the audio.
    mic.end = start + 1
    parec.feed(fed[audio.CHUNK_BYTES:])
    pcm, status = mic.finish(start, 1)
    assert status == "recorded"
    assert pcm == fed[8_000:40_000]
    assert not mic.thread.is_alive() and parec.terminated.is_set()


@pytest.mark.parametrize("source", ["silent", "closed", "unreachable"])
def test_microphone_without_samples_reports_unavailable(microphone, monkeypatch, source):
    media, audio, parec, open_mic = microphone
    if source == "closed":
        parec.hang_up()
    elif source == "unreachable":
        def unreachable(*_args, **_kwargs):
            raise RuntimeError("No reachable host PulseAudio server")

        monkeypatch.setattr(audio, "_resolve_pulse", unreachable)
    mic = open_mic()
    mic.start()
    assert mic.finish(time.monotonic(), 1) == (b"", "unavailable")
    mic.close()
    assert not mic.thread.is_alive()
    # A stream that opened is always torn down; an unreachable server never opens one.
    assert bool(parec.launches) == parec.terminated.is_set() == (source != "unreachable")


def test_microphone_opens_no_stream_once_discovery_outlasts_the_start_timeout(microphone, monkeypatch):
    media, audio, parec, open_mic = microphone
    found = threading.Event()

    def slow(config, mode, cancel=None):
        assert found.wait(5)
        return {**config, "server": "unix:/test/native"}

    monkeypatch.setattr(audio, "_resolve_pulse", slow)
    mic = open_mic()
    mic.start()
    found.set()
    # No close() yet: giving up at the timeout is what must keep the stream shut.
    mic.thread.join(timeout=2)
    assert not mic.thread.is_alive()
    assert not parec.launches
    assert mic.finish(time.monotonic(), 1) == (b"", "unavailable")


@pytest.mark.parametrize("ending", ["close", "cancel"])
def test_microphone_teardown_terminates_parec_mid_stream(microphone, ending):
    media, audio, parec, open_mic = microphone
    cancel = threading.Event()
    mic = open_mic(cancel)
    os.write(parec.write_fd, bytes(audio.CHUNK_BYTES))
    mic.start()
    assert mic.first_sample is not None and not parec.terminated.is_set()
    if ending == "cancel":
        cancel.set()
        mic.thread.join(timeout=1)
    else:
        mic.close()
    assert not mic.thread.is_alive()
    assert parec.terminated.is_set()


def test_microphone_stops_reading_at_the_storage_bound(microphone, monkeypatch):
    media, audio, parec, open_mic = microphone
    monkeypatch.setattr(media, "MAX_DURATION_S", 0)  # Leaves the 6 s margin as the whole bound.
    limit = 6 * media.SAMPLE_RATE * 2
    mic = open_mic()
    parec.feed(bytes(limit + 64_000))
    mic.start()
    mic.thread.join(timeout=5)
    assert not mic.thread.is_alive()
    assert limit <= len(mic.pcm) < limit + audio.CHUNK_BYTES
    assert parec.terminated.is_set()


def test_captures_are_refused_when_saved_media_reach_the_limit(capture, tmp_path, monkeypatch):
    bundle, runtime, _ = capture
    vision = bundle.plugins[0].device._vision
    runtime._node.count_publishers = lambda _: 1
    monkeypatch.setattr(shutil, "which", lambda _: "unused-encoder")
    taken = []
    monkeypatch.setattr(runtime, "capture_jpeg", lambda timeout_s: taken.append(1))
    videos = tmp_path / "videos"
    videos.mkdir()
    (videos / f"VID_20261201_120000_{'a' * 32}.mp4").write_bytes(b"x" * 2048)
    vision._max_total = 1024
    for args in ({"action": "capture_photo"}, {"action": "record_video", "duration_s": 1}):
        result = bundle.dispatch("vision_capture", args)
        assert result["code"] == "STORAGE_FULL", result
    vision._max_total = 1 << 40
    vision._min_free = float("inf")
    result = bundle.dispatch("vision_capture", {"action": "capture_photo"})
    assert result["code"] == "STORAGE_FULL" and "free on the data mount" in result["message"]
    assert not taken and not (tmp_path / "photos").exists()

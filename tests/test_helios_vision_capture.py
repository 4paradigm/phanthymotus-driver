from contextlib import nullcontext
from io import BytesIO
import json
from pathlib import Path
import shutil
import ssl
import subprocess
import sys
import threading
import time
from urllib.error import URLError

from PIL import Image
import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios.camera_capture import SOURCES, CameraCapture, CameraSources
from rokae.helios import vision_capture
from rokae.helios.vision_capture import DATA_DIR, VisionCapture


HAS_VIDEO_ENCODER = bool(shutil.which("gst-inspect-1.0")) and subprocess.run(
    ["gst-inspect-1.0", "x264enc"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
).returncode == 0
requires_video_encoder = pytest.mark.skipif(not HAS_VIDEO_ENCODER, reason="requires GStreamer x264enc")
requires_video_decoder = pytest.mark.skipif(not shutil.which("ffmpeg"), reason="requires FFmpeg to verify MP4 output")


@pytest.fixture(autouse=True)
def channel_mount(monkeypatch):
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/work/resource/test-media")


@pytest.fixture
def camera_rig():
    workers = []
    colors = dict(zip(SOURCES, ("red", "blue", "green", "yellow", "purple")))

    def factory(source, callback, fps):
        key = next(k for k, v in SOURCES.items() if v is source)
        buffer = BytesIO()
        Image.new("RGB", (32, 32), colors[key]).save(buffer, "JPEG")
        program = f"""import sys, time
frame = bytes.fromhex('{buffer.getvalue().hex()}')
while True:
    sys.stdout.buffer.write(frame)
    sys.stdout.buffer.flush()
    time.sleep(.04)
"""
        capture = CameraCapture(source, callback, fps, device_resolver=lambda _: key,
                                command_builder=lambda *_: [sys.executable, "-u", "-c", program])
        workers.append((key, capture))
        return capture

    return CameraSources({}, factory=factory), workers


def test_card_contract(camera_rig, tmp_path):
    cameras, workers = camera_rig
    bundle = DriverBundle([VisionCapture(cameras, folder=tmp_path)])
    tool, = bundle.get_all_tools()
    assert (tool["name"], tool["type"]) == ("vision_capture", "actuator")
    assert "topic_in" not in tool and not tool.get("topic_out")
    assert tool["multiInstance"] is True
    schema = tool["inputSchema"]
    assert "camera" not in tool.get("configSchema", {}).get("properties", {})
    options = schema["properties"]["camera"]
    assert options["default"] == "" and options["enum"] == ["", *SOURCES]
    assert [item["title"] for item in options["oneOf"]] == [
        "Select Camera", "Chest", "Head", "Head Front Fisheye",
        "Head Rear Left Fisheye", "Head Rear Right Fisheye"]
    assert schema["x-completion"]["actions"] == ["record_video"]
    for action in ("capture_image", "record_video", "start_recording", "stop_recording"):
        assert "camera" in schema["x-action-params"][action]["params"]
        assert "instance_id" not in schema["x-action-params"][action]["params"]
    for action in ("start", "stop"):
        assert "instance_id" in bundle.dispatch("vision_capture", {"action": action})["error"]
    assert bundle.dispatch("vision_capture", {"action": "info"})["state"] == "idle"
    for source in SOURCES:
        args = {"instance_id": source}
        assert bundle.dispatch("vision_capture", {"action": "start", **args})["state"] == "ready"
        info = bundle.dispatch("vision_capture", {"action": "info", "camera": source, **args})
        assert info["camera"] == source and info["topic_out"] == []
        assert bundle.dispatch("vision_capture", {"action": "stop", **args})["state"] == "idle"
    assert not workers


@pytest.mark.parametrize("camera", [None, "", " ", "all", "nonexistent", False, 1])
def test_missing_or_invalid_camera_never_opens_hardware(camera, camera_rig, tmp_path):
    pool, workers = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    assert card.dispatch("start", {"instance_id": "real"})["state"] == "ready"
    for action in ("capture_image", "start_recording", "record_video", "stop_recording"):
        args = {"camera": camera} if camera is not None else {}
        result = card.dispatch(action, args)
        assert result["state"] == "error" and "camera" in result["error"].lower()
    assert card.dispatch("info", {})["topic_out"] == []
    assert "camera" not in card.dispatch("info", {})
    assert card.dispatch("info", {"instance_id": "real"})["state"] == "ready"
    assert not workers and not list(tmp_path.iterdir())


@pytest.mark.parametrize("camera", list(SOURCES))
def test_photo_without_preview_for_each_camera(camera, camera_rig, tmp_path, monkeypatch):
    pool, workers = camera_rig
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/work/media")
    card = VisionCapture(pool, folder=tmp_path)
    args = {"camera": camera, "image_name": "sample"}
    result = card.dispatch("capture_image", args)
    assert result["state"] == "captured" and result["camera"] == camera
    assert result["channel_reply_path"] == "/work/media/sample.jpg" and result["mime"] == "image/jpeg"
    assert [source for source, _ in workers] == [camera]
    assert workers[0][1].snapshot()["state"] == "idle"
    with Image.open(result["path"]) as photo:
        assert photo.format == "JPEG" and photo.size == (32, 32)
        expected = {"chest_rgb": (255, 0, 0), "head_rgb": (0, 0, 255),
                    "head_front_fisheye": (0, 128, 0), "head_rear_left_fisheye": (255, 255, 0),
                    "head_rear_right_fisheye": (128, 0, 128)}
        assert max(abs(a - b) for a, b in zip(photo.getpixel((0, 0)), expected[camera])) <= 3
    prior_photo = Path(result["path"]).read_bytes()
    assert card.dispatch("capture_image", args) == {
        "state": "error", "error": "File already exists: sample.jpg",
    }
    assert len(workers) == 1
    assert Path(result["path"]).read_bytes() == prior_photo
    assert card.dispatch("list", {})["files"][0]["channel_reply_path"] == result["channel_reply_path"]
    assert card.dispatch("delete", {"name": "../sample.jpg"})["state"] == "error"
    assert card.dispatch("delete", {"name": "sample.jpg"})["state"] == "deleted"


def test_preview_and_capture_share_one_producer(camera_rig, tmp_path):
    cameras, workers = camera_rig
    card = VisionCapture(cameras, folder=tmp_path)
    preview_frames = []
    def preview(frame, timestamp):
        preview_frames.append(timestamp)

    source = cameras.acquire("head_rgb", preview)
    try:
        timestamp = time.monotonic()
        assert source.frame_since(timestamp)
        assert source.snapshot()["frame_count"] >= 2
        result = card.dispatch("capture_image", {"camera": "head_rgb"})
        assert result["state"] == "captured" and len(workers) == 1
        assert preview_frames and source.snapshot()["available"]
    finally:
        cameras.release("head_rgb", preview)
    assert source.snapshot()["state"] == "idle"


def test_unavailable_camera_fails_without_fallback_or_file(tmp_path):
    attempted = []

    def unavailable(source, listener, fps):
        def resolver(selected):
            attempted.append(selected["device_name"])
            raise ValueError("camera unavailable")
        return CameraCapture(source, listener, fps, device_resolver=resolver, command_builder=lambda *_: [])

    card = VisionCapture(CameraSources({}, factory=unavailable), folder=tmp_path)
    for _ in range(2):
        result = card.dispatch("capture_image", {"camera": "head_rgb"})
        assert result == {"state": "error", "error": "camera unavailable"}
    assert attempted == [SOURCES["head_rgb"]["device_name"]] * 2
    assert not list(tmp_path.iterdir())


@requires_video_encoder
@requires_video_decoder
def test_video_completion_and_overlapping_preview(camera_rig, tmp_path, monkeypatch):
    pool, workers = camera_rig
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/work/attachments")
    completed = threading.Event()
    results = {}

    def notify(self, job, result):
        results[job["id"]] = result
        completed.set()

    monkeypatch.setattr(VisionCapture, "notify", notify)
    card = VisionCapture(pool, folder=tmp_path)
    start = card.dispatch("record_video", {"camera": "head_front_fisheye", "video_name": "clip", "duration": 1})
    assert start["state"] == "recording" and "path" not in start
    card.response_sent(start["action_id"])
    preview = pool.acquire("head_front_fisheye")
    pool.release("head_front_fisheye")
    assert preview.snapshot()["available"] and len(workers) == 1
    assert card.dispatch("start_recording", {"camera": "head_front_fisheye"})["state"] == "error"
    assert completed.wait(8)
    result = results[start["action_id"]]
    assert result["state"] == "recorded" and result["camera"] == "head_front_fisheye"
    assert result["mime"] == "video/mp4" and result["channel_reply_path"] == "/work/attachments/clip.mp4"
    assert card.dispatch("list", {})["files"][0]["path"] == result["path"]
    # Decode all recorded frames: a valid filename or an MP4 header alone is insufficient.
    pixels = subprocess.check_output(["ffmpeg", "-v", "error", "-i", result["path"], "-f", "rawvideo",
                                      "-pix_fmt", "rgb24", "pipe:1"])
    assert len(pixels) == pool.fps * 32 * 32 * 3
    assert preview.snapshot()["state"] == "idle"


@requires_video_encoder
@requires_video_decoder
def test_five_independent_recordings(camera_rig, tmp_path):
    pool, workers = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    try:
        for index, source in enumerate(SOURCES):
            args = {"instance_id": f"card-{index}", "camera": source}
            assert card.dispatch("start", {"instance_id": f"card-{index}"})["state"] == "ready"
            assert card.dispatch("start_recording", {**args, "video_name": source})["state"] == "recording"
        assert len(workers) == 5
        assert card.dispatch("stop", {"instance_id": "card-0"})["state"] == "idle"
        for index, source in enumerate(list(SOURCES)[1:], 1):
            args = {"camera": source}
            assert card.dispatch("info", args)["recording"]
            result = card.dispatch("stop_recording", args)
            assert result["state"] == "recorded" and result["camera"] == source
            subprocess.run(["ffmpeg", "-v", "error", "-i", result["path"], "-f", "null", "-"], check=True)
        assert not (tmp_path / "chest_rgb.mp4").exists()
        assert all(worker.snapshot()["state"] == "idle" for _, worker in workers)
    finally:
        card.stop()


@requires_video_encoder
def test_plain_core_recordings_release_on_last_card_stop(camera_rig, tmp_path):
    pool, workers = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    try:
        for identity, camera in [("one", "head_rgb"), ("two", "chest_rgb")]:
            assert card.dispatch("start", {"instance_id": identity})["state"] == "ready"
            assert card.dispatch("start_recording", {"camera": camera})["state"] == "recording"
        assert card.dispatch("stop", {})["state"] == "error"
        assert card.dispatch("stop", {"instance_id": "unrelated"})["state"] == "idle"
        assert card.dispatch("stop", {"instance_id": "one"})["state"] == "idle"
        assert card.dispatch("info", {"camera": "head_rgb"})["recording"]
        assert card.dispatch("info", {"camera": "chest_rgb"})["recording"]
        assert card.dispatch("stop", {"instance_id": "two"})["state"] == "idle"
        assert all(worker.snapshot()["state"] == "idle" for _, worker in workers)
    finally:
        card.stop()


@pytest.mark.parametrize("core_url", [
    "https://127.0.0.1:15678",
    "https://localhost:15678/",
    "https://helios-core:15678",
    "https://example.invalid:15678",
])
def test_acp_uses_core_tls_policy_for_configured_url(core_url, monkeypatch, tmp_path):
    monkeypatch.setenv("AGENT_CORE_URL", core_url)
    received = []

    def complete(request, *, timeout, context):
        verify = "example.invalid" in core_url
        assert context.check_hostname is verify
        assert context.verify_mode == (ssl.CERT_REQUIRED if verify else ssl.CERT_NONE)
        assert timeout == 3
        received.append((request.full_url, json.loads(request.data)))
        return nullcontext()

    monkeypatch.setattr("urllib.request.urlopen", complete)
    card = VisionCapture(CameraSources({}), folder=tmp_path)
    result = {"state": "recorded", "channel_reply_path": "/work/resource/images/clip.mp4"}
    card.notify({"id": "capture-job"}, result)
    (url, payload), = received
    assert url == core_url.rstrip("/") + "/api/acp/complete"
    assert payload["action_id"] == "capture-job"
    assert payload["status"] == "completed"
    assert payload["result"] == result


def test_acp_failure_logs_action_id(monkeypatch, tmp_path, capsys):
    monkeypatch.setenv("AGENT_CORE_URL", "https://helios-core:15678")

    def unavailable(*args, **kwargs):
        raise URLError("Core is unreachable")

    monkeypatch.setattr("urllib.request.urlopen", unavailable)
    card = VisionCapture(CameraSources({}), folder=tmp_path)
    card.notify({"id": "capture-job"}, {"state": "recorded"})
    log = capsys.readouterr().out
    assert "ACP callback failed for action capture-job" in log
    assert "Core is unreachable" in log


def test_attachment_paths_follow_persistent_mount(monkeypatch):
    monkeypatch.delenv("PHANTHY_CHANNEL_OUTPUT_DIR", raising=False)
    card = VisionCapture(CameraSources({}))
    assert card.folder == DATA_DIR / "images"
    info = card.dispatch("info", {})
    assert info["channel_output_dir"] == "/work/resource/images"
    custom = VisionCapture(CameraSources({}), folder=DATA_DIR / "media" / "captures")
    assert custom.dispatch("info", {})["channel_output_dir"] == "/work/resource/media/captures"


def test_record_video_waits_for_mcp_response_before_acp_callback(camera_rig, tmp_path, monkeypatch):
    pool, _ = camera_rig
    completed = threading.Event()
    received = []

    real_popen = subprocess.Popen

    def fail_immediately(command, *args, **kwargs):
        if command and command[0] == "gst-launch-1.0":
            raise OSError("encoder launch failed")
        return real_popen(command, *args, **kwargs)

    def notify(self, job, result):
        received.append((str(job["id"]), result))
        completed.set()

    monkeypatch.setattr(vision_capture.subprocess, "Popen", fail_immediately)
    monkeypatch.setattr(VisionCapture, "notify", notify)
    bundle = DriverBundle([VisionCapture(pool, folder=tmp_path)])
    start = bundle.dispatch("vision_capture", {"action": "record_video", "camera": "head_rgb", "duration": 1})
    assert start["state"] == "recording"
    assert not completed.wait(0.05)
    bundle.action_response_sent(start["action_id"])
    assert completed.wait(2)
    assert received == [(start["action_id"], {"state": "error", "error": "encoder launch failed"})]


def test_custom_media_directory_needs_explicit_channel_mount(tmp_path, monkeypatch):
    monkeypatch.delenv("PHANTHY_CHANNEL_OUTPUT_DIR", raising=False)
    with pytest.raises(ValueError, match="PHANTHY_CHANNEL_OUTPUT_DIR"):
        VisionCapture(CameraSources({}), folder=tmp_path)

@pytest.mark.parametrize("duration", [True, None, "5", 0, 61, float("nan")])
def test_bad_duration_never_opens_a_camera(camera_rig, tmp_path, duration):
    pool, workers = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    result = card.dispatch("record_video", {"camera": "head_rgb", "duration": duration})
    assert result["state"] == "error"
    assert not workers

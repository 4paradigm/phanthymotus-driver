from base64 import b64decode
from contextlib import nullcontext
import json
import os
from pathlib import Path
import shutil
import ssl
import subprocess
import sys
import threading
import time
from urllib.error import URLError

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios.camera_capture import SOURCES, CameraCapture, CameraSources, jpeg_dimensions
from rokae.helios import vision_capture
from rokae.helios.vision_capture import DATA_DIR, VisionCapture


# Five solid 32x32 JPEGs (quality 75, 4:2:0) share the same header through SOS.
# Keep the per-camera scan data and end markers separate to avoid duplicating the tables.
JPEG_HEADER = b64decode(
    "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAgGBgcGBQgHBwcJCQgKDBQNDAsLDBkSEw8UHRofHh0aHBwgJC4nICIs"
    "IxwcKDcpLDAxNDQ0Hyc5PTgyPC4zNDL/2wBDAQkJCQwLDBgNDRgyIRwhMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIy"
    "MjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjL/wAARCAAgACADASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAA"
    "AAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAk"
    "M2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKT"
    "lJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QA"
    "HwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdh"
    "cRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hp"
    "anN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk"
    "5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwA="
)
CAMERA_FRAMES = {
    "chest_rgb": JPEG_HEADER + bytes.fromhex("e2e8a28af993f710a28a2800a28a2800a28a2803ffd9"),  # red
    "head_rgb": JPEG_HEADER + bytes.fromhex("f1ca28a2bf713cc0a28a2800a28a2800a28a2803ffd9"),  # blue
    "head_front_fisheye": JPEG_HEADER + bytes.fromhex("e2a8a28af9a3e3c28a28a0028a28a0028a28a00fffd9"),  # green
    "head_rear_left_fisheye": JPEG_HEADER + bytes.fromhex("f62a28a2bf0d3d30a28a2800a28a2800a28a2803ffd9"),  # yellow
    "head_rear_right_fisheye": JPEG_HEADER + bytes.fromhex("f34a28a2be94fb00a28a2800a28a2800a28a2803ffd9"),  # purple
}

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

    def factory(source, callback, fps):
        key = next(k for k, v in SOURCES.items() if v is source)
        program = f"""import sys, time
frame = bytes.fromhex('{CAMERA_FRAMES[key].hex()}')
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
    assert VisionCapture.PREFIX == tool["name"]
    assert (tool["name"], tool["type"]) == ("vision_capture", "actuator")
    assert "topic_in" not in tool and not tool.get("topic_out")
    assert tool["multiInstance"] is True
    schema = tool["inputSchema"]
    assert "camera" not in tool.get("configSchema", {}).get("properties", {})
    options = schema["properties"]["camera"]
    assert options["default"] == "" and options["enum"] == ["", *SOURCES]
    assert [item["title"] for item in options["oneOf"]] == [
        "Select Camera", *[source["label"] for source in SOURCES.values()]]
    assert schema["x-completion"]["actions"] == ["record_video"]
    for action in ("capture_image", "record_video", "start_recording", "stop_recording"):
        assert schema["x-action-params"][action]["required"] == ["camera"]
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
    assert list(tmp_path.iterdir()) == [tmp_path / "sample.jpg"]
    assert [source for source, _ in workers] == [camera]
    assert workers[0][1].snapshot()["state"] == "idle"
    assert result["file_path"] == result["path"]
    prior_photo = Path(result["path"]).read_bytes()
    assert jpeg_dimensions(prior_photo) == (32, 32)
    assert prior_photo == CAMERA_FRAMES[camera]
    duplicate = card.dispatch("capture_image", args)
    assert duplicate["code"] == "FILE_EXISTS" and duplicate["error"] == "File already exists: sample.jpg"
    assert len(workers) == 1
    assert Path(result["path"]).read_bytes() == prior_photo
    assert card.dispatch("list", {})["files"][0]["channel_reply_path"] == result["channel_reply_path"]
    assert card.dispatch("delete", {"name": "../sample.jpg"})["code"] == "INVALID_ARGUMENT"
    assert card.dispatch("delete", {"name": "sample.jpg"})["state"] == "deleted"
    assert card.dispatch("delete", {"name": "sample.jpg"})["code"] == "NOT_FOUND"


def test_photo_rejects_non_string_before_camera_access(camera_rig, tmp_path):
    pool, workers = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    for name in (False, 0, []):
        result = card.dispatch("capture_image", {"camera": "head_rgb", "image_name": name})
        assert result["code"] == "INVALID_ARGUMENT"
    assert not workers


def test_list_orders_media_together_by_modification_time(tmp_path):
    card = VisionCapture(CameraSources({}), folder=tmp_path)
    for stamp, name in enumerate(["old.jpg", "middle.mp4", "new.jpg"], 1):
        path = tmp_path / name
        path.touch()
        os.utime(path, (stamp, stamp))
    (tmp_path / "link.jpg").symlink_to(tmp_path / "old.jpg")
    assert [f["filename"] for f in card.dispatch("list", {})["files"]] == ["new.jpg", "middle.mp4", "old.jpg"]


def test_list_uses_the_same_channel_mount_as_capture(tmp_path, monkeypatch):
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "")
    monkeypatch.setattr(vision_capture, "DATA_DIR", tmp_path)
    folder = tmp_path / "images"
    card = VisionCapture(CameraSources({}), folder=folder)
    folder.mkdir()
    (folder / "sample.jpg").write_bytes(CAMERA_FRAMES["head_rgb"])
    listed = card.dispatch("list", {})["files"][0]
    assert listed["channel_reply_path"] == "/work/resource/images/sample.jpg"


def test_preview_and_capture_share_one_producer(camera_rig, tmp_path):
    cameras, workers = camera_rig
    card = VisionCapture(cameras, folder=tmp_path)
    preview_frames = []
    def preview(frame, timestamp):
        preview_frames.append(timestamp)

    source = cameras.acquire("head_rgb", preview)
    try:
        timestamp = time.monotonic()
        assert source.frame_after(timestamp)[1] > timestamp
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
        assert result["state"] == "error" and result["error"] == "camera unavailable"
    assert attempted == [SOURCES["head_rgb"]["device_name"]] * 2
    assert not list(tmp_path.iterdir())


def replace_encoder(monkeypatch, encoder):
    popen = subprocess.Popen

    def launch(command, **kwargs):
        if command[0] == "gst-launch-1.0":
            output = command[-1].removeprefix("location=")
            command = [sys.executable, "-c", encoder, output]
        return popen(command, **kwargs)

    monkeypatch.setattr(subprocess, "Popen", launch)


@pytest.fixture
def record_once(monkeypatch, tmp_path):
    def record(pool, encoder):
        completed = threading.Event()
        results = []

        def notify(self, action_id, status, result):
            results.append(result)
            completed.set()

        replace_encoder(monkeypatch, encoder)
        monkeypatch.setattr(VisionCapture, "notify", notify)
        card = VisionCapture(pool, folder=tmp_path)
        args = {"camera": "head_rgb", "duration": 1}
        start = card.dispatch("record_video", args)
        assert start["state"] == "recording"
        card.response_sent(start["action_id"])
        assert completed.wait(4)
        # Join the terminal callback before inspecting the slot.
        card.dispatch("stop_recording", args)
        info = card.dispatch("info", args)
        assert not info["recording"] and results == [info["last_recording"]]
        return card, results[0]

    return record


# A subprocess that consumes the input pipe without requiring GStreamer.
COPY_INPUT = "import pathlib, sys; pathlib.Path(sys.argv[1]).write_bytes(sys.stdin.buffer.read())"


def test_late_manual_stop_collects_only_the_finished_take(camera_rig, tmp_path, monkeypatch):
    pool, _ = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    replace_encoder(monkeypatch, COPY_INPUT)
    monkeypatch.setattr(vision_capture, "MAX_DURATION_S", 1)
    args = {"camera": "head_rgb", "video_name": "short"}
    assert card.dispatch("start_recording", args)["state"] == "recording"
    deadline = time.monotonic() + 5
    while card.dispatch("info", args)["recording"]:
        assert time.monotonic() < deadline
        time.sleep(.02)
    assert card.dispatch("stop_recording", {"camera": "chest_rgb"})["state"] == "idle"
    result = card.dispatch("stop_recording", args)
    assert result["state"] == "recorded" and result["duration_limit_reached"]
    assert result["file_path"] == result["path"]
    assert result["filename"] == "short.mp4" and Path(result["path"]).is_file()
    assert card.dispatch("stop_recording", args)["state"] == "idle"


def test_publish_collision_preserves_winner(camera_rig, record_once, monkeypatch, tmp_path):
    pool, _ = camera_rig
    publish = vision_capture.archive.publish_file

    def race(temp, path):
        if path.parent == tmp_path:
            path.write_bytes(b"other camera")
        publish(temp, path)

    monkeypatch.setattr(vision_capture.archive, "publish_file", race)
    card, video = record_once(pool, COPY_INPUT)
    photo = card.dispatch("capture_image", {"camera": "head_rgb"})
    assert video["code"] == photo["code"] == "FILE_EXISTS"
    assert [p.read_bytes() for p in tmp_path.iterdir()] == [b"other camera"] * 2


def test_release_timeout_reports_cleanup_and_allows_reopen(camera_rig, record_once, monkeypatch):
    pool, workers = camera_rig
    stop = CameraCapture.stop

    def fail_once(self):
        monkeypatch.setattr(CameraCapture, "stop", stop)
        raise RuntimeError("camera capture worker did not stop")

    monkeypatch.setattr(CameraCapture, "stop", fail_once)
    card, result = record_once(pool, COPY_INPUT)
    assert result["state"] == "recorded" and Path(result["path"]).exists()
    assert result["cleanup_error"] == "camera capture worker did not stop"
    try:
        assert card.dispatch("start_recording", {"camera": "head_rgb"})["state"] == "recording"
        assert len(workers) == 2 and workers[0][1].snapshot()["state"] == "idle"
    finally:
        card.stop()


@pytest.mark.parametrize("owner", ["card", ""])
def test_stop_preserves_pending_encoder_state(camera_rig, tmp_path, owner, monkeypatch):
    pool, workers = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    entered, release = threading.Event(), threading.Event()

    def slow_encoder(job, session, temp):
        entered.set()
        assert release.wait(5)
        temp.write_bytes(b"late output")

    monkeypatch.setattr(card._sessions["head_rgb"], "_encode", slow_encoder)
    args = {"instance_id": "card"}
    assert card.dispatch("start", args)["state"] == "ready"
    try:
        request = {"instance_id": owner, "camera": "head_rgb"}
        assert card.dispatch("start_recording", request)["state"] == "recording"
        assert entered.wait(3)
        for _ in range(2):
            assert card.dispatch("stop", args)["state"] == "stopping"
        assert card.dispatch("info", args)["state"] == "stopping"
        assert card.dispatch("info", {"camera": "head_rgb"})["state"] == "stopping"
        assert card.dispatch("info", {"instance_id": "other"})["state"] == "idle"
    finally:
        release.set()
    stop_and_wait(card, "card")
    assert not list(tmp_path.iterdir())
    assert workers[0][1].snapshot()["state"] == "idle"


def test_last_card_cancels_all_cameras_concurrently(tmp_path, monkeypatch):
    card = VisionCapture(CameraSources({}), folder=tmp_path)
    barrier = threading.Barrier(len(SOURCES), timeout=3)

    def stop():
        barrier.wait()
        return {"state": "stopping"}

    for session in card._sessions.values():
        session.recording = {"instance_id": "", "finish": threading.Event()}
        monkeypatch.setattr(session.slot, "stop", stop)
    args = {"instance_id": "last"}
    assert card.dispatch("start", args)["state"] == "ready"
    assert card.dispatch("stop", args)["state"] == "stopping"
    assert all(session.recording["finish"].is_set() for session in card._sessions.values())


def test_lifecycle_stop_can_cancel_a_pending_manual_finish(camera_rig, tmp_path, monkeypatch):
    pool, _ = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    session = card._sessions["head_rgb"]
    finishing = threading.Event()

    def encode(job, active, temp):
        assert job["finish"].wait(3)
        finishing.set()
        assert active.cancel_event.wait(3)

    monkeypatch.setattr(session, "_encode", encode)
    args = {"instance_id": "one", "camera": "head_rgb"}
    assert card.dispatch("start_recording", args)["state"] == "recording"
    result = {}
    worker = threading.Thread(target=lambda: result.update(card.dispatch("stop_recording", args)))
    worker.start()
    try:
        assert finishing.wait(3)
        stop_and_wait(card, "one")
    finally:
        worker.join(5)
    assert result["code"] == "RECORD_CANCELLED"
    assert not list(tmp_path.iterdir())


def test_stalled_camera_does_not_encode_the_cached_frame_repeatedly(record_once, tmp_path):
    def factory(source, callback, fps):
        program = (f"import sys, time; sys.stdout.buffer.write({CAMERA_FRAMES['head_rgb']!r}); "
                   "sys.stdout.buffer.flush(); time.sleep(5)")
        return CameraCapture(source, callback, fps, device_resolver=lambda _: "test",
                             command_builder=lambda *_: [sys.executable, "-c", program])

    _, result = record_once(CameraSources({}, factory=factory), COPY_INPUT)
    assert result["state"] == "error" and "No fresh JPEG" in result["error"]
    assert not list(tmp_path.iterdir())


def test_encoder_large_stderr_returns_only_tail(camera_rig, record_once, tmp_path):
    pool, _ = camera_rig
    _, result = record_once(pool, """
import sys
sys.stderr.write("discard this prefix" + "x" * 200000 + "encoder failed")
sys.exit(1)
""")
    assert result["state"] == "error" and result["error"].endswith("encoder failed")
    assert "discard this prefix" not in result["error"]
    assert len(result["error"]) <= vision_capture.ENCODER_ERROR_BYTES + 100
    assert not list(tmp_path.iterdir())


@requires_video_encoder
@requires_video_decoder
def test_video_completion_and_overlapping_preview(camera_rig, tmp_path, monkeypatch):
    pool, workers = camera_rig
    # A valid JPEG comment forces each image across multiple fdsrc reads.
    frame = CAMERA_FRAMES["head_front_fisheye"]
    large_frame = frame[:2] + b"\xff\xfe\x40\x02" + b"x" * 16384 + frame[2:]
    monkeypatch.setitem(CAMERA_FRAMES, "head_front_fisheye", large_frame)
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/work/attachments")
    completed = threading.Event()
    results = {}

    def notify(self, action_id, status, result):
        results[action_id] = result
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


def stop_and_wait(card, instance):
    args = {"instance_id": instance}
    result = card.dispatch("stop", args)
    deadline = time.monotonic() + 5
    while result["state"] == "stopping" and time.monotonic() < deadline:
        time.sleep(0.02)
        result = card.dispatch("info", args)
    assert result["state"] == "idle"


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
        stop_and_wait(card, "card-0")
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
        stop_and_wait(card, "two")
        assert all(worker.snapshot()["state"] == "idle" for _, worker in workers)
    finally:
        card.stop()


@pytest.mark.parametrize("core_url", ["https://127.0.0.1:15678", "https://localhost:15678/"])
def test_acp_verifies_mounted_certificate_and_retries(core_url, monkeypatch, tmp_path):
    monkeypatch.setenv("AGENT_CORE_URL", core_url)
    cert = tmp_path / "cert.pem"
    cert.touch()
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    received = []

    def load_context(*, cafile):
        assert cafile == str(cert)
        return context

    def complete(request, *, timeout, context):
        assert not context.check_hostname and context.verify_mode == ssl.CERT_REQUIRED
        assert timeout == 3
        received.append((request.full_url, json.loads(request.data)))
        if len(received) < 3:
            raise URLError("transient failure")
        return nullcontext()

    monkeypatch.setattr(ssl, "create_default_context", load_context)
    monkeypatch.setattr("urllib.request.urlopen", complete)
    monkeypatch.setattr(time, "sleep", lambda _: None)
    card = VisionCapture(CameraSources({}), folder=tmp_path)
    result = {"ok": True, "state": "recorded", "channel_reply_path": "/work/resource/images/clip.mp4"}
    card.notify("capture-job", "completed", result)
    assert len(received) == 3 and received[0] == received[1] == received[2]
    url, payload = received[-1]
    assert url == core_url.rstrip("/") + "/api/acp/complete"
    assert payload["action_id"] == "capture-job" and payload["status"] == "completed"
    assert payload["result"] == result


def test_acp_missing_certificate_fails_closed(monkeypatch, tmp_path, capsys):
    monkeypatch.setenv("AGENT_CORE_URL", "https://127.0.0.1:15678")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    monkeypatch.setattr("urllib.request.urlopen", lambda *a, **kw: pytest.fail("unverified request"))
    card = VisionCapture(CameraSources({}), folder=tmp_path)
    card.notify("capture-job", "completed", {"ok": True, "state": "recorded"})
    log = capsys.readouterr().out
    assert "capture-job" in log and "AGENT_CORE_CA_CERT" in log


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

    release_callback = threading.Event()
    real_popen = subprocess.Popen

    def fail_immediately(command, *args, **kwargs):
        if command and command[0] == "gst-launch-1.0":
            raise OSError("encoder launch failed")
        return real_popen(command, *args, **kwargs)

    def notify(self, action_id, status, result):
        received.append((str(action_id), result))
        completed.set()
        release_callback.wait(3)

    monkeypatch.setattr(vision_capture.subprocess, "Popen", fail_immediately)
    monkeypatch.setattr(VisionCapture, "notify", notify)
    bundle = DriverBundle([VisionCapture(pool, folder=tmp_path)])
    start = bundle.dispatch("vision_capture", {"action": "record_video", "camera": "head_rgb", "duration": 1})
    assert start["state"] == "recording"
    assert not completed.wait(0.05)
    bundle.action_response_sent(start["action_id"])
    assert completed.wait(2)
    try:
        busy = bundle.dispatch("vision_capture", {"action": "start_recording", "camera": "head_rgb"})
        assert busy["code"] == "RECORD_IN_PROGRESS"
    finally:
        release_callback.set()
    (action_id, result), = received
    assert action_id == start["action_id"] and not result["ok"]
    assert result["state"] == "error" and result["message"] == result["error"] == "encoder launch failed"


def test_photo_release_failure_preserves_file_and_refreshes_channel(camera_rig, tmp_path, monkeypatch):
    pool, _ = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    release = pool.release

    def fail_release(camera):
        release(camera)
        raise RuntimeError("release failed")

    monkeypatch.setattr(pool, "release", fail_release)
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/work/new")
    result = card.dispatch("capture_image", {"camera": "head_rgb", "image_name": "sample"})
    assert result["ok"] and result["cleanup_error"] == "release failed"
    assert Path(result["path"]).read_bytes() == CAMERA_FRAMES["head_rgb"]
    assert result["channel_reply_path"] == "/work/new/sample.jpg"
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/work/latest")
    assert card.dispatch("info", {})["channel_output_dir"] == "/work/latest"
    assert card.dispatch("list", {})["files"][0]["channel_reply_path"] == "/work/latest/sample.jpg"


def test_recording_recovers_from_transient_frame_gap(record_once):
    def factory(source, callback, fps):
        program = f"""import sys, time
frame = {CAMERA_FRAMES["head_rgb"]!r}
sys.stdout.buffer.write(frame)
sys.stdout.buffer.flush()
time.sleep(.35)
while True:
    sys.stdout.buffer.write(frame)
    sys.stdout.buffer.flush()
    time.sleep(.06)
"""
        return CameraCapture(source, callback, fps, device_resolver=lambda _: "test",
                             command_builder=lambda *_: [sys.executable, "-c", program])

    _, result = record_once(CameraSources({}, factory=factory), COPY_INPUT)
    assert result["ok"] and result["state"] == "recorded"
    assert 1 < Path(result["path"]).read_bytes().count(CAMERA_FRAMES["head_rgb"]) < 15


@pytest.mark.parametrize("override", ["", "relative", "/work/../images"])
def test_bad_channel_mount_only_fails_media_requests(camera_rig, tmp_path, monkeypatch, override):
    monkeypatch.delenv("PHANTHY_CHANNEL_OUTPUT_DIR", raising=False)
    if override:
        monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", override)
    pool, workers = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    card.start()
    args = {"camera": "head_rgb", "instance_id": "a"}
    for action in ("start", "info", "capture_image", "start_recording", "record_video", "list"):
        result = card.dispatch(action, args)
        assert result["code"] == "INVALID_ARGUMENT" and "PHANTHY_CHANNEL_OUTPUT_DIR" in result["error"]
    assert not workers
    assert card.dispatch("stop", args)["state"] == "idle"
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/work/media")
    assert card.dispatch("start", args)["state"] == "ready"
    card.stop()


@pytest.mark.parametrize("duration", [True, None, "5", 0, 61, float("nan")])
def test_bad_duration_never_opens_a_camera(camera_rig, tmp_path, duration):
    pool, workers = camera_rig
    card = VisionCapture(pool, folder=tmp_path)
    result = card.dispatch("record_video", {"camera": "head_rgb", "duration": duration})
    assert result["state"] == "error"
    assert not workers

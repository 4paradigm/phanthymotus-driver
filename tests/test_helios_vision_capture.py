"""Photo capture contract: latest-frame buffering, file output and card lifecycle."""

import struct
import sys
import time
from pathlib import Path

from common.vendor_runtime import DriverBundle
from rokae.helios.camera import HeliosCamera
from rokae.helios.camera_capture import SOURCES, CameraCapture
from rokae.helios.vision_capture import HeliosVisionCapture


JPEG = b"\xff\xd8\xff\xe0" + b"helios-photo-test" + b"\xff\xd9"


def frame(data=JPEG, sequence=1, age_s=0.0):
    return {"data": data, "sequence": sequence,
            "received_ns": 1_700_000_000_000_000_000,
            "received_monotonic": time.monotonic() - age_s}


def header_jpeg(width=640, height=400, channels=3):
    return b"\xff\xd8\xff\xc0\x00\x08\x08" + struct.pack(">HHB", height, width, channels) + b"\xff\xd9"


def wait_for(predicate, timeout=3):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.01)
    assert predicate()


class FakeCamera:
    def __init__(self, frames=None, active=None):
        self.frames = dict(frames or {})
        self._active = list(self.frames) if active is None else list(active)

    def active_sources(self):
        return sorted(self._active)

    def latest_jpeg(self, source_id):
        return self.frames.get(source_id)


class FakeStream:
    def __init__(self, source_id, frame=None):
        self.source = source_id
        self.frame = frame
        self.started = self.stopped = 0
        self.attached = {}

    def start(self):
        self.started += 1

    def stop(self):
        self.stopped += 1

    def attach(self, instance, topic):
        self.attached[instance] = topic

    def detach(self, instance):
        self.attached.pop(instance, None)

    def snapshot(self):
        return {"state": "online", "available": True, "width": 640, "height": 400,
                "frame_count": 1, "received_at_ms": 123}

    def latest(self):
        return self.frame


def card(tmp_path, camera_plugin, **cfg):
    return HeliosVisionCapture(
        {"vision_capture": {"output_dir": str(tmp_path / "out"), **cfg}},
        "rokae_helios", camera_plugin)


def test_tool_contract(tmp_path):
    definition = card(tmp_path, FakeCamera()).get_tools()[0]
    assert definition["name"] == "vision_capture"
    assert definition["type"] == "actuator"
    assert set(definition["inputSchema"]["properties"]["action"]["enum"]) == {
        "start", "capture_photo", "info", "stop"}
    assert definition["inputSchema"]["x-action-params"]["capture_photo"]["params"] == ["camera"]
    assert definition["inputSchema"]["properties"]["camera"]["enum"] == list(SOURCES)
    assert "x-completion" not in definition["inputSchema"]


def test_capture_photo_writes_latest_frame(tmp_path):
    result = card(tmp_path, FakeCamera({"chest_rgb": frame(sequence=7)})).dispatch(
        "capture_photo", {"camera": "chest_rgb"})
    assert result["ok"] and result["media_type"] == "photo"
    path = Path(result["file_path"])
    assert path.parent == tmp_path / "out" / "photos"
    assert path.suffix == ".jpg" and path.read_bytes() == JPEG
    assert result["camera"] == "chest_rgb" and result["frame_sequence"] == 7
    assert result["frame_age_s"] >= 0


def test_default_camera_and_invalid_camera(tmp_path):
    plugin = card(tmp_path, FakeCamera({"head_rgb": frame()}), camera="head_rgb")
    assert plugin.dispatch("capture_photo", {})["ok"]
    invalid = plugin.dispatch("capture_photo", {"camera": "not_a_camera"})
    assert invalid["ok"] is False and invalid["code"] == "INVALID_CAMERA"


def test_capture_requires_a_running_source(tmp_path):
    result = card(tmp_path, FakeCamera({}, active=[])).dispatch(
        "capture_photo", {"camera": "chest_rgb"})
    assert result["ok"] is False and result["code"] == "CAPTURE_FAILED"
    assert "not running" in result["message"]
    assert not (tmp_path / "out" / "photos").exists()


def test_missing_camera_plugin_is_a_precondition_failure(tmp_path):
    plugin = card(tmp_path, None)
    result = plugin.dispatch("capture_photo", {})
    assert result["ok"] is False and result["code"] == "PRECONDITION_FAILED"
    info = plugin.dispatch("info", {})
    assert info["state"] == "error" and info["code"] == "PRECONDITION_FAILED"
    assert info["available_cameras"] == list(SOURCES)


def test_stale_frame_is_rejected_without_writing_a_file(tmp_path):
    result = card(tmp_path, FakeCamera({"chest_rgb": frame(age_s=5.0)}),
                  max_frame_age_s=1.0).dispatch("capture_photo", {})
    assert result["ok"] is False and "stale" in result["message"]
    assert not (tmp_path / "out" / "photos").exists()


def test_photo_paths_are_unique(tmp_path):
    plugin = card(tmp_path, FakeCamera({"chest_rgb": frame()}))
    first = plugin.dispatch("capture_photo", {})["file_path"]
    second = plugin.dispatch("capture_photo", {})["file_path"]
    assert first != second
    assert Path(first).exists() and Path(second).exists()


def test_info_reports_active_frames_and_last_capture(tmp_path):
    plugin = card(tmp_path, FakeCamera({"chest_rgb": frame(), "head_rgb": frame(age_s=3.0)}),
                  max_frame_age_s=1.0)
    plugin.dispatch("capture_photo", {"camera": "chest_rgb"})
    info = plugin.dispatch("info", {})
    assert info["state"] == "ready" and info["ok"]
    assert info["active_cameras"] == ["chest_rgb", "head_rgb"]
    assert info["frames"]["chest_rgb"]["fresh"] is True
    assert info["frames"]["head_rgb"]["fresh"] is False
    assert info["last_capture"]["camera"] == "chest_rgb"


def test_start_stop_does_not_touch_the_camera(tmp_path):
    plugin = card(tmp_path, FakeCamera())
    assert plugin.dispatch("start", {}) == {"state": "ready"}
    assert plugin.dispatch("stop", {})["state"] == "idle"


def test_bundle_dispatch_returns_a_plain_dict(tmp_path):
    plugin = card(tmp_path, FakeCamera({"chest_rgb": frame()}))
    bundle = DriverBundle([plugin])
    assert [definition["name"] for definition in bundle.get_all_tools()] == ["vision_capture"]
    result = bundle.dispatch("vision_capture", {"action": "capture_photo"})
    assert isinstance(result, dict) and result["ok"] is True


def test_helios_camera_exposes_latest_frame_per_active_source():
    stream = FakeStream("chest_rgb", frame())
    camera = HeliosCamera({}, "rokae_helios", stream_factory=lambda source_id: stream)
    assert camera.dispatch("start", {"instance_id": "card-a", "camera": "chest_rgb"})["state"] == "running"
    assert camera.active_sources() == ["chest_rgb"]
    assert camera.latest_jpeg("chest_rgb") == stream.frame
    assert camera.latest_jpeg("head_rgb") is None
    camera.dispatch("stop", {"instance_id": "card-a"})
    assert camera.active_sources() == [] and camera.latest_jpeg("chest_rgb") is None


def test_capture_worker_retains_the_newest_frame():
    expected = header_jpeg()
    command = [sys.executable, "-u", "-c",
               f"import sys,time\nwhile True:\n sys.stdout.buffer.write(bytes.fromhex('{expected.hex()}')); "
               "sys.stdout.buffer.flush(); time.sleep(.03)"]
    worker = CameraCapture(SOURCES["chest_rgb"], lambda jpeg, ts: None,
                           device_resolver=lambda _: "/dev/fake",
                           command_builder=lambda *_: command)
    try:
        assert worker.latest() is None
        worker.start(timeout=2)
        wait_for(lambda: worker.latest() is not None)
        latest = worker.latest()
        assert latest["data"] == expected
        assert latest["sequence"] >= 1 and latest["received_ns"] > 0
    finally:
        worker.stop()
    assert worker.latest() is None

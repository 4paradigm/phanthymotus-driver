"""FR3 media behavior without opening any robot or USB camera connection."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import ssl
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from common import snapshot_archive as sa
from franka.fr3 import camera_backend, capture_encoder
from franka.fr3 import vision_capture as media
from franka.fr3.camera import ExtCameraPlugin


FRAME_STAMP_NS = 1_700_000_000_123_999_999


def route(instance):
    return {"name": instance, "topic": f"/franka/ext_camera/{instance}/rgb",
            "frame_id": f"{instance}_optical", "binding": object(),
            "last_frame_age_s": 0}


@pytest.fixture
def capture(tmp_path, monkeypatch):
    monkeypatch.setattr(camera_backend, "_enumerate_ext_cameras", lambda: [])
    camera = ExtCameraPlugin({})
    monkeypatch.setattr(camera, "rgb_sources", Mock(return_value={"wrist": route("wrist")}))
    notify = Mock()
    monkeypatch.setattr(media.VisionCapturePlugin, "_notify_core", notify)
    card = media.VisionCapturePlugin({"output_dir": str(tmp_path)}, None, camera)
    card.start()
    return card, camera, notify


@pytest.fixture
def jpeg():
    import cv2
    import numpy as np

    ok, encoded = cv2.imencode(".jpg", np.zeros((64, 80, 3), dtype=np.uint8))
    assert ok
    return encoded.tobytes()


def install_frames(card, data, monkeypatch, *, stall=False, entered=None):
    """A selectable RGB stream whose frame production is independent of the encoder."""
    @contextmanager
    def subscribe(source, cancel):
        class Frames:
            def check(self):
                if cancel.is_set():
                    raise RuntimeError("cancelled")
                card._check_source(source)

            def next(self, after, deadline, max_age=3):
                self.check()
                if entered is not None:
                    entered.set()
                if stall and after:
                    cancel.wait(max(0, deadline - time.monotonic()))
                    self.check()
                    return None
                if after:
                    cancel.wait(min(1 / 30, max(0, deadline - time.monotonic())))
                    self.check()
                    if time.monotonic() >= deadline:
                        return None
                return (after + 1 if after else FRAME_STAMP_NS), time.monotonic(), data
        yield Frames()
    monkeypatch.setattr(card, "_subscribe", subscribe)


def wait_terminal(card, notify, result, *, acknowledged=False):
    if not acknowledged:
        card.response_sent(result["action_id"])
    end = time.monotonic() + 8
    while card.dispatch("info", {})["active_recording"] and time.monotonic() < end:
        time.sleep(0.01)
    notify.assert_called_once()
    term_id, status, payload = notify.call_args.args
    assert term_id == result["action_id"]
    return status, payload


def test_camera_titles_follow_physical_cameras_not_instance_names():
    config = yaml.safe_load(Path(media.__file__).with_name("config.yaml").read_text())
    sources = {
        "vla_wrist_rgb": {"serial": "263022071451"},
        "preview_rgb_0633": {"serial": "262922070633"},
        "preview_rgb_5182": {"serial": "263022075182"},
        "spare": {"serial": "999999995182"},
    }
    camera = SimpleNamespace(rgb_sources=lambda: sources)
    card = media.VisionCapturePlugin(config["vision_capture"], None, camera)

    def menu():
        selector = card.get_tools()[0]["inputSchema"]["properties"]["external_instance_id"]
        return [(o["const"], o["title"]) for o in selector["oneOf"]]

    assert menu() == [("preview_rgb_5182", "top"), ("preview_rgb_0633", "left"),
                      ("vla_wrist_rgb", "right"), ("spare", "spare")]
    sources["other"] = sources["vla_wrist_rgb"]
    assert ("other", "right (other)") in menu()
    assert ("vla_wrist_rgb", "right (vla_wrist_rgb)") in menu()
    del sources["vla_wrist_rgb"]
    assert ("other", "right") in menu()


def test_selects_existing_rgb_and_saves_a_real_jpeg(capture, jpeg, monkeypatch):
    card, camera, _ = capture
    camera.rgb_sources.return_value = {"wrist": route("wrist"), "overhead": route("overhead")}
    tool, = card.get_tools()
    assert tool["inputSchema"]["x-completion"]["actions"] == ["record_video"]
    assert tool["inputSchema"]["x-completion"]["timeout"] == 90
    assert "configSchema" not in tool
    instance = tool["inputSchema"]["properties"]["external_instance_id"]
    assert "default" not in instance
    assert instance["enum"] == ["overhead", "wrist"]
    assert [option["const"] for option in instance["oneOf"]] == ["overhead", "wrist"]
    assert [option["title"] for option in instance["oneOf"]] == ["overhead", "wrist"]
    assert set(tool["inputSchema"]["properties"]) == {"action", "external_instance_id", "duration_s"}
    params = tool["inputSchema"]["x-action-params"]
    assert params["capture_photo"]["params"] == ["external_instance_id"]
    assert params["record_video"]["params"] == ["duration_s", "external_instance_id"]
    install_frames(card, jpeg, monkeypatch)
    assert card.dispatch("capture_photo", {})["code"] == "CAPTURE_FAILED"
    rejected = card.dispatch("capture_photo", {"external_instance_id": "depth"})
    assert rejected["ok"] is False and rejected["state"] == "error"
    assert rejected["code"] == "CAPTURE_FAILED"
    response = card.dispatch("list_cameras", {})
    assert response["state"] == "listed"
    sources = response["cameras"]
    assert len(sources) == 2
    assert all("frame_id" not in source for source in sources)
    photo = card.dispatch("capture_photo", {"external_instance_id": "wrist"})
    assert photo["ok"] and photo["source"]["external_instance_id"] == "wrist"
    assert photo["state"] == "captured"
    assert datetime.fromisoformat(photo["captured_at"]).astimezone(timezone.utc) == datetime(
        2023, 11, 14, 22, 13, 20, 123000, tzinfo=timezone.utc)
    assert photo["filename"] == Path(photo["file_path"]).name
    assert photo["mime"] == "image/jpeg" and photo["size"] == len(jpeg)
    assert "channel_reply_path" not in photo  # The fixture writes outside the Core data mount.
    override = card.dispatch("capture_photo", {"external_instance_id": "overhead"})
    assert override["ok"] and override["source"]["external_instance_id"] == "overhead"
    assert Path(photo["file_path"]).read_bytes() == Path(override["file_path"]).read_bytes() == jpeg
    assert card.dispatch("capture_photo", {})["code"] == "CAPTURE_FAILED"
    camera.rgb_sources.return_value = {"wrist": route("wrist")}
    automatic = card.dispatch("capture_photo", {})
    assert automatic["ok"] and automatic["source"]["external_instance_id"] == "wrist"
    card.stop()
    assert card.dispatch("capture_photo", {})["code"] == "CAPTURE_FAILED"


def test_info_distinguishes_camera_availability_from_selection(capture):
    card, camera, _ = capture
    for names in (["wrist", "top", "side"], [], ["wrist"]):
        camera.rgb_sources.reset_mock()
        camera.rgb_sources.return_value = {name: route(name) for name in names}
        info = card.dispatch("info", {})
        assert info["state"] == ("ready" if names else "waiting_for_camera")
        if len(names) == 1:
            assert info["external_instance_id"] == "wrist"
            assert info["latest_frame_age_s"] == 0
        else:
            assert info["source"] is None and info["latest_frame_age_s"] is None
            assert info["message"]
        if len(names) > 1:
            assert "external_instance_id" in info["message"]
        camera.rgb_sources.assert_called_once_with()


def test_photo_uses_only_the_core_mount_mapping(capture, jpeg, monkeypatch, tmp_path):
    card, _, _ = capture
    monkeypatch.setattr(media, "ARCHIVE_ROOT", tmp_path / "vision_capture")
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/core")
    card._output = tmp_path / "vision_capture/franka/fr3"
    install_frames(card, jpeg, monkeypatch)
    photo = card.dispatch("capture_photo", {})
    assert photo["channel_reply_path"] == f"/core/franka/fr3/photos/{photo['filename']}"


def test_bad_jpeg_and_rebinding_leave_no_photo(capture, jpeg, monkeypatch, tmp_path):
    card, camera, _ = capture
    install_frames(card, b"\xff\xd8bad\xff\xd9", monkeypatch)
    assert card.dispatch("capture_photo", {})["code"] == "CAPTURE_FAILED"
    install_frames(card, jpeg, monkeypatch)
    camera.rgb_sources.side_effect = [{"wrist": route("wrist")}, {"wrist": route("wrist")}]
    assert card.dispatch("capture_photo", {})["code"] == "CAPTURE_FAILED"
    assert not list(tmp_path.rglob("*.jpg"))


@pytest.mark.parametrize("with_video", [False, True])
def test_stop_during_photo_write_cleans_hidden_file(capture, jpeg, monkeypatch, tmp_path, with_video):
    card, _, notify = capture
    install_frames(card, jpeg, monkeypatch)
    if with_video:
        def wait_for_cancel(session, source, temporary):
            assert session.cancel_event.wait(3)
            raise RuntimeError("cancelled")

        monkeypatch.setattr(card, "_encoder_available", lambda: True)
        monkeypatch.setattr(card, "_encode", wait_for_cancel)
        take = card.dispatch("record_video", {})
        card.response_sent(take["action_id"])
    observed = []

    def stop_during_write(fd):
        if not with_video:
            assert card.dispatch("cancel", {})["state"] == "idle"
            assert not card._photo.is_set()
        observed.append(card.stop()["state"])
        assert card._photo.is_set()
        observed.append(card.dispatch("info", {})["state"])
        observed.append(card.start()["code"])

    monkeypatch.setattr(os, "fsync", stop_during_write)
    result = card.dispatch("capture_photo", {})
    assert observed == ["stopping", "stopping", "CAPTURE_STOPPING"]
    assert card.dispatch("info", {})["state"] == "idle"
    if with_video:
        assert wait_terminal(card, notify, take, acknowledged=True)[0] == "cancelled"
    assert result["code"] == "CAPTURE_FAILED"
    assert not list((tmp_path / "photos").iterdir())


@pytest.mark.parametrize("publish_error", [False, True])
def test_photo_publish_serializes_stop_and_rebind(capture, jpeg, monkeypatch, tmp_path, publish_error):
    card, camera, _ = capture
    install_frames(card, jpeg, monkeypatch)
    publish = sa.publish_file
    observed = []

    def available(lock):
        if not lock.acquire(blocking=False):
            return False
        lock.release()
        return True

    def probe():
        # Probe from another thread because the publisher owns reentrant locks.
        return available(card._lock), available(camera._lock)

    def at_link(temporary, destination):
        observed.append(worker.submit(probe).result(timeout=3))
        if publish_error:
            raise OSError("cannot publish")
        publish(temporary, destination)

    monkeypatch.setattr(sa, "publish_file", at_link)
    with ThreadPoolExecutor(max_workers=1) as worker:
        result = card.dispatch("capture_photo", {})
        assert observed == [(False, False)]
        assert worker.submit(probe).result(timeout=3) == (True, True)
    if publish_error:
        assert result["code"] == "SAVE_FAILED"
        assert not list((tmp_path / "photos").iterdir())
    else:
        assert result["state"] == "captured"
        assert Path(result["file_path"]).read_bytes() == jpeg


def test_rebind_during_photo_write_prevents_publish(capture, jpeg, monkeypatch, tmp_path):
    card, camera, _ = capture
    install_frames(card, jpeg, monkeypatch)

    def rebind(fd):
        camera.rgb_sources.return_value = {"wrist": route("wrist")}

    monkeypatch.setattr(os, "fsync", rebind)
    assert card.dispatch("capture_photo", {})["code"] == "CAPTURE_FAILED"
    assert not list((tmp_path / "photos").iterdir())


def test_frame_mailbox_rejects_old_wrong_and_invalid_frames():
    current = [10_000_000_000]
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=current[0])))
    source = media.Source("wrist", "wrist", "/wrist/rgb", "wrist_optical", 1)
    mailbox = media.JpegFrames(node, source, threading.Event(), lambda: None)

    def message(seconds, identity, data, fmt="bgr8; jpeg compressed bgr8"):
        return SimpleNamespace(format=fmt, data=data, header=SimpleNamespace(
            frame_id=identity, stamp=SimpleNamespace(sec=seconds, nanosec=0)))

    jpeg = b"\xff\xd8test\xff\xd9"
    current[0] += 1_000_000_000
    mailbox.receive(message(9, "wrist_optical", jpeg))
    mailbox.receive(message(11, "other_optical", jpeg))
    mailbox.receive(message(11, "wrist_optical", b"broken"))
    assert mailbox.next(0, time.monotonic()) is None
    mailbox.receive(message(11, "wrist_optical", jpeg))
    frame = mailbox.next(0, time.monotonic())
    assert frame[2] == jpeg
    mailbox.receive(message(11, "wrist_optical", jpeg))
    assert mailbox.next(frame[0], time.monotonic()) is None


def test_cancel_wins_before_publish_and_releases_gate(capture, monkeypatch, tmp_path):
    card, _, notify = capture
    sessions = []
    started = threading.Event()
    allow_encode_finish = threading.Event()

    def fake_encode(session, source, temporary):
        temporary.parent.mkdir()
        temporary.write_bytes(b"encoded")
        sessions.append(session)
        started.set()
        assert allow_encode_finish.wait(2)
        return {"captured_at": "test", "duration_s": session.duration_s, "frames": 1}

    monkeypatch.setattr(card, "_encode", fake_encode)
    monkeypatch.setattr(card, "_encoder_available", lambda: True)
    assert card.dispatch("record_video", {"duration_s": True})["code"] == "INVALID_DURATION"
    result = card.dispatch("record_video", {"duration_s": 1})
    assert result["state"] == "recording" and started.wait(1)
    assert card.dispatch("record_video", {})["code"] == "RECORD_IN_PROGRESS"
    session, = sessions
    cancelled = []
    worker = threading.Thread(target=lambda: cancelled.append(card.dispatch("cancel", {})))
    worker.start()
    assert session.cancel_event.wait(1)
    allow_encode_finish.set()
    assert wait_terminal(card, notify, result)[0] == "cancelled"
    worker.join(timeout=2)
    assert cancelled[0]["state"] == "idle"
    assert not list(tmp_path.rglob("*.mp4"))
    assert card.dispatch("info", {})["state"] == "ready"


def test_cancel_after_link_removes_published_video(capture, monkeypatch, tmp_path):
    card, _, notify = capture
    linked = threading.Event()
    record = card._record

    def encode(session, source, temporary):
        temporary.parent.mkdir()
        temporary.write_bytes(b"encoded")
        return {"captured_at": "test", "duration_s": session.duration_s, "frames": 1}

    def after_link(session, source, destination):
        result = record(session, source, destination)
        linked.set()
        assert session.cancel_event.wait(5)
        return result

    monkeypatch.setattr(card, "_encoder_available", lambda: True)
    monkeypatch.setattr(card, "_encode", encode)
    monkeypatch.setattr(card, "_record", after_link)
    take = card.dispatch("record_video", {"duration_s": 1})
    card.response_sent(take["action_id"])
    assert linked.wait(2)
    path = Path(take["file_path"])
    assert path.read_bytes() == b"encoded"
    assert card.dispatch("cancel", {})["state"] == "idle"
    status, payload = wait_terminal(card, notify, take, acknowledged=True)
    assert status == "cancelled" and payload["code"] == "RECORD_CANCELLED"
    assert "file_path" not in payload and not list((tmp_path / "videos").iterdir())


def test_recording_reserves_its_source_and_rebind_blocks_publish(capture, monkeypatch, tmp_path):
    card, camera, notify = capture
    entered = threading.Event()
    release = threading.Event()
    wrist = route("wrist")
    overhead = route("overhead")
    camera.rgb_sources.return_value = {"wrist": wrist, "overhead": overhead}

    def fake_encode(session, source, temporary):
        temporary.parent.mkdir()
        temporary.write_bytes(b"encoded")
        entered.set()
        assert release.wait(3)
        return {"captured_at": "test", "duration_s": 1, "frames": 1}

    monkeypatch.setattr(card, "_encode", fake_encode)
    monkeypatch.setattr(card, "_encoder_available", lambda: True)
    take = card.dispatch("record_video", {"duration_s": 1, "external_instance_id": "wrist"})
    try:
        assert entered.wait(2)
        refused = card.dispatch("capture_photo", {"external_instance_id": "overhead"})
        assert refused["code"] == "RECORD_IN_PROGRESS"
        camera.rgb_sources.return_value = {"wrist": route("wrist"), "overhead": overhead}
    finally:
        release.set()
    status, result = wait_terminal(card, notify, take)
    assert status == "error" and result["code"] == "RECORD_FAILED"
    assert not list(tmp_path.rglob("*.mp4"))


def test_already_removed_temporary_file_preserves_published_video(capture, monkeypatch):
    card, _, notify = capture
    publish = media.publish_file

    def fake_encode(session, source, temporary):
        temporary.parent.mkdir()
        temporary.write_bytes(b"encoded")
        return {"captured_at": "test", "duration_s": session.duration_s, "frames": 1}

    def publish_and_remove(temporary, destination):
        publish(temporary, destination)
        temporary.unlink()

    monkeypatch.setattr(card, "_encode", fake_encode)
    monkeypatch.setattr(card, "_encoder_available", lambda: True)
    monkeypatch.setattr(media, "publish_file", publish_and_remove)
    status, result = wait_terminal(card, notify, card.dispatch("record_video", {"duration_s": 1}))
    assert status == "completed"
    assert Path(result["file_path"]).read_bytes() == b"encoded"


def test_recording_stays_busy_until_completion_delivery_returns(capture, monkeypatch):
    card, _, notify = capture
    entered, release = threading.Event(), threading.Event()

    def deliver(*args):
        entered.set()
        release.wait(3)

    notify.side_effect = deliver
    monkeypatch.setattr(card, "_encoder_available", lambda: True)
    monkeypatch.setattr(card, "_record", lambda *args: {"ok": True})
    take = card.dispatch("record_video", {})
    card.response_sent(take["action_id"])
    try:
        assert entered.wait(2)
        info = card.dispatch("info", {})
        assert info["active_recording"]["state"] == "stopping"
        assert info["last_recording"]["status"] == "completed"
        assert card.dispatch("record_video", {})["code"] == "RECORD_IN_PROGRESS"
    finally:
        release.set()
    assert wait_terminal(card, notify, take, acknowledged=True)[0] == "completed"
    assert card.dispatch("info", {})["active_recording"] is None
    notify.reset_mock()
    next_take = card.dispatch("record_video", {})
    assert next_take["ok"]
    assert wait_terminal(card, notify, next_take)[0] == "completed"


def test_immediate_error_waits_for_admission_and_runs_one_callback(capture, monkeypatch):
    from common.snapshot_archive import CompletionGate

    card, _, notify = capture
    wait = CompletionGate.wait
    observed = []

    def track_wait(gate, action_id, timeout):
        observed.append((action_id, timeout))
        return wait(gate, action_id, timeout)

    monkeypatch.setattr(CompletionGate, "wait", track_wait)
    monkeypatch.setattr(card, "_encoder_available", lambda: True)
    monkeypatch.setattr(card, "_encode", Mock(side_effect=OSError("encoder failed")))
    result = card.dispatch("record_video", {"duration_s": 1})
    end = time.monotonic() + 2
    while not card.dispatch("info", {})["last_recording"] and time.monotonic() < end:
        time.sleep(0.01)
    info = card.dispatch("info", {})
    assert info["last_recording"]["status"] == "error"
    assert info["active_recording"]["state"] == "stopping"
    notify.assert_not_called()
    assert wait_terminal(card, notify, result)[0] == "error"
    assert observed == [(result["action_id"], 10.0)]


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"),
                    reason="FFmpeg suite unavailable")
@pytest.mark.parametrize("fps,duration", [(1, 1), (15, 1), (15, 5)])
def test_real_h264_output(capture, jpeg, monkeypatch, fps, duration):
    card, _, notify = capture
    card._fps = fps
    install_frames(card, jpeg, monkeypatch)
    result = card.dispatch("record_video", {"duration_s": duration})
    path = Path(result["file_path"])
    assert not path.exists()
    status, payload = wait_terminal(card, notify, result)
    assert status == "completed", payload
    assert payload["file_path"] == str(path)
    assert path.stat().st_size > 0
    assert "channel_reply_path" not in payload
    assert payload["recorded_duration_s"] == duration
    assert datetime.fromisoformat(payload["captured_at"]).astimezone(timezone.utc) == datetime(
        2023, 11, 14, 22, 13, 20, 123000, tzinfo=timezone.utc)
    assert not list(path.parent.glob(".*"))


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"),
                    reason="FFmpeg suite unavailable")
def test_photo_during_same_source_recording(capture, jpeg, monkeypatch):
    card, _, notify = capture
    entered = threading.Event()
    install_frames(card, jpeg, monkeypatch, entered=entered)
    take = card.dispatch("record_video", {"duration_s": 2})
    card.response_sent(take["action_id"])
    assert entered.wait(2)
    photo = card.dispatch("capture_photo", {"external_instance_id": "wrist"})
    assert photo["ok"] and photo["source"] == take["source"]
    assert Path(photo["file_path"]).read_bytes() == jpeg
    assert card.dispatch("info", {})["active_recording"]["action_id"] == take["action_id"]
    status, payload = wait_terminal(card, notify, take, acknowledged=True)
    assert status == "completed", payload
    assert Path(payload["file_path"]).stat().st_size > 0


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"),
                    reason="FFmpeg suite unavailable")
def test_stop_after_real_encode_prevents_publication(capture, jpeg, monkeypatch, tmp_path):
    card, _, notify = capture
    install_frames(card, jpeg, monkeypatch)
    encoded = threading.Event()
    encode = card._encode
    publish = Mock(wraps=media.publish_file)

    def wait_for_stop(session, source, temporary):
        result = encode(session, source, temporary)
        encoded.set()
        assert session.cancel_event.wait(5)
        return result

    monkeypatch.setattr(card, "_encode", wait_for_stop)
    monkeypatch.setattr(media, "publish_file", publish)
    take = card.dispatch("record_video", {"duration_s": 1})
    card.response_sent(take["action_id"])
    assert encoded.wait(8)
    assert card.stop()["state"] == "idle"
    assert wait_terminal(card, notify, take, acknowledged=True)[0] == "cancelled"
    publish.assert_not_called()
    assert not list(tmp_path.rglob("*.mp4"))


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"),
                    reason="FFmpeg suite unavailable")
@pytest.mark.parametrize("fps", [1, 15])
def test_stalled_rgb_fails_without_publishing(capture, jpeg, monkeypatch, tmp_path, fps):
    card, _, notify = capture
    card._fps = fps
    install_frames(card, jpeg, monkeypatch, stall=True)
    result = card.dispatch("record_video", {"duration_s": 1})
    status, payload = wait_terminal(card, notify, result)
    assert status == "error", payload
    assert not list(tmp_path.rglob("*.mp4"))


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"),
                    reason="FFmpeg suite unavailable")
def test_cancel_running_encoder_removes_partial_file(capture, jpeg, monkeypatch, tmp_path):
    card, _, notify = capture
    entered = threading.Event()
    install_frames(card, jpeg, monkeypatch, entered=entered)
    result = card.dispatch("record_video", {"duration_s": 5})
    card.response_sent(result["action_id"])
    assert entered.wait(2)
    end = time.monotonic() + 2
    while not list(tmp_path.rglob(".*.mp4")) and time.monotonic() < end:
        time.sleep(0.02)
    assert list(tmp_path.rglob(".*.mp4"))
    assert card.dispatch("cancel", {})["state"] == "idle"
    assert wait_terminal(card, notify, result, acknowledged=True)[0] == "cancelled"
    assert not list(tmp_path.rglob("*.mp4"))


def test_tls_keeps_ca_verification_and_checks_ack(monkeypatch):
    import io
    context = SimpleNamespace(check_hostname=True, verify_mode=ssl.CERT_REQUIRED)
    tls = Mock(return_value=context)
    ack = b'{"ok":true,"action_id":"take1"}'
    send = Mock(side_effect=[ConnectionResetError("connection reset"), io.BytesIO(ack)])
    monkeypatch.setenv("AGENT_CORE_URL", "https://phanthy-motus:15678")
    monkeypatch.setenv("AGENT_CORE_CA_CERT", "/cert.pem")
    monkeypatch.setattr(ssl, "create_default_context", tls)
    monkeypatch.setattr(sa.urllib.request, "urlopen", send)
    monkeypatch.setattr(sa.time, "sleep", Mock())
    assert media.VisionCapturePlugin._notify_core("take1", "cancelled", {})
    tls.assert_called_once_with(cafile="/cert.pem")
    assert context.verify_mode == ssl.CERT_REQUIRED
    assert send.call_count == 2
    for call in send.call_args_list:
        request = call.args[0]
        assert call.kwargs["context"] is context
        assert request.full_url == "https://phanthy-motus:15678/api/acp/complete"
        body = json.loads(request.data)
        assert body["status"] == "cancelled"
        assert body["action_id"] == "take1"

    send.reset_mock()
    send.side_effect = lambda *a, **k: io.BytesIO(ack)
    assert not media.VisionCapturePlugin._notify_core("another-id", "completed", {})
    assert send.call_count == 3


@pytest.mark.parametrize("url", [None, "http://127.0.0.1:15678"])
def test_legacy_acp_uses_default_transport_without_ca(monkeypatch, url):
    from io import BytesIO

    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    monkeypatch.delenv("AGENT_CORE_URL", raising=False)
    if url:
        monkeypatch.setenv("AGENT_CORE_URL", url)
    send = Mock(return_value=BytesIO(b'{"ok": true, "action_id": "legacy"}'))
    monkeypatch.setattr(sa.urllib.request, "urlopen", send)

    assert media.VisionCapturePlugin._notify_core("legacy", "completed", {})
    request = send.call_args.args[0]
    assert request.full_url == (url or "https://localhost:15678") + "/api/acp/complete"
    context = send.call_args.kwargs["context"]
    assert context.verify_mode == (ssl.CERT_NONE if url is None else ssl.CERT_REQUIRED)


def test_acp_rejects_cleartext_remote_core(monkeypatch, capsys):
    monkeypatch.setenv("AGENT_CORE_URL", "http://core.example:15678")
    assert not media.VisionCapturePlugin._notify_core("take", "completed", {})
    assert "requires HTTPS" in capsys.readouterr().out


def test_stop_reports_stopping_until_the_recording_worker_exits(capture, monkeypatch, tmp_path):
    card, _, notify = capture
    entered = threading.Event()
    release = threading.Event()

    def blocked_encoder(session, source, temporary):
        temporary.parent.mkdir()
        temporary.write_bytes(b"unfinished")
        entered.set()
        assert release.wait(3)
        return {"captured_at": "test", "duration_s": 1, "frames": 1}

    monkeypatch.setattr(card, "_encode", blocked_encoder)
    monkeypatch.setattr(card, "_encoder_available", lambda: True)
    take = card.dispatch("record_video", {"duration_s": 1})
    monkeypatch.setattr(card._recording.slot, "_join_timeout_s", 0.01)
    try:
        assert entered.wait(2)
        assert card.stop() == {"ok": True, "state": "stopping", "action_id": take["action_id"]}
        assert list(tmp_path.rglob(".*.mp4"))
        assert card.dispatch("info", {})["state"] == "stopping"
        retry = card.start()
        assert retry["state"] == "error" and retry["code"] == "CAPTURE_STOPPING" and retry["message"]
        notify.assert_not_called()
    finally:
        release.set()
    assert wait_terminal(card, notify, take)[0] == "cancelled"
    assert card.stop() == {"ok": True, "state": "idle"}
    assert not list(tmp_path.rglob("*.mp4"))


def test_channel_mapping_requires_an_absolute_archive_location(monkeypatch):
    source = media.Source("wrist", "RGB", "/rgb", "wrist_optical", object())
    path = media.DEFAULT_OUTPUT / "photos/test.jpg"
    for invalid in ("", "relative/archive"):
        monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", invalid)
        result = media.VisionCapturePlugin._media(path, source, "photo", "test")
        assert "channel_reply_path" not in result
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/core/archive")
    for outside in (media.ARCHIVE_ROOT / "../test.jpg", media.ARCHIVE_ROOT.parent / "test.jpg"):
        result = media.VisionCapturePlugin._media(outside, source, "photo", "test")
        assert "channel_reply_path" not in result


@pytest.mark.parametrize("root", [None, "/work/resource/vision_capture", "/custom/archive"])
def test_media_path_resolves_to_the_core_data_mount(monkeypatch, root):
    monkeypatch.delenv("PHANTHY_CHANNEL_OUTPUT_DIR", raising=False)
    if root is not None:
        monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", root)
    expected_root = root or "/work/resource/vision_capture"
    source = media.Source("wrist", "RGB", "/rgb", "wrist_optical", object())
    for folder, name, kind in (("photos", "test.jpg", "photo"), ("videos", "test.mp4", "video")):
        path = media.DEFAULT_OUTPUT / folder / name
        result = media.VisionCapturePlugin._media(path, source, kind, "test")
        assert result["file_path"] == str(path)
        assert result["channel_reply_path"] == f"{expected_root}/franka/fr3/{folder}/{name}"


@pytest.mark.parametrize("invalid", [
    {"codec_name": "mjpeg"}, {"height": 0}, {"duration": "4.934"}, {"nb_frames": "74"},
])
def test_mp4_probe_rejects_an_invalid_stream(monkeypatch, invalid):
    stream = {"codec_name": "h264", "codec_type": "video", "width": 1280, "height": 720,
              "duration": "5.000", "nb_frames": "75", **invalid}
    metadata = {"streams": [stream], "format": {"duration": "5.000"}}
    monkeypatch.setattr(capture_encoder.subprocess, "check_output", lambda *a, **kw: json.dumps(metadata))
    with pytest.raises(RuntimeError, match="invalid"):
        capture_encoder._probe_silent_h264("clip.mp4", 5, 15)


def test_encoder_reports_stderr_when_closing_broken_pipe():
    from io import BytesIO

    process = Mock(returncode=1)
    process.stdin.close.side_effect = BrokenPipeError()
    with pytest.raises(RuntimeError, match="invalid JPEG marker"):
        capture_encoder._finish_encoder(process, BytesIO(b"invalid JPEG marker"), threading.Event())


def test_encoder_pipe_closes_between_poll_and_write():
    reader, writer = os.pipe()
    os.close(reader)
    with os.fdopen(writer, "wb", buffering=0) as pipe:
        process = Mock(stdin=pipe)
        process.poll.return_value = None
        assert not capture_encoder._write_encoder_frame(process, b"frame", threading.Event())


@pytest.mark.parametrize("extra_frame", [False, True])
def test_early_encoder_success_still_validates_output(tmp_path, monkeypatch, extra_frame):
    path = tmp_path / "clip.mp4"
    session = SimpleNamespace(duration_s=1, cancel_event=threading.Event(), set_process=Mock())
    # The encoder finishes just before either a regular write or the final boundary.
    script = ("import pathlib, sys; assert sys.stdin.buffer.read(2) == b'ab'; "
              "pathlib.Path(sys.argv[1]).write_bytes(b'encoded')")
    monkeypatch.setattr(capture_encoder, "_mjpeg_h264_command",
                        lambda *args: [sys.executable, "-c", script, str(path)])
    probe = Mock(return_value=1.0)
    monkeypatch.setattr(capture_encoder, "_probe_silent_h264", probe)
    check_source = Mock()

    def frames():
        yield b"a"
        yield b"b"
        process = session.set_process.call_args.args[0]
        assert process.wait(timeout=3) == 0
        if extra_frame:
            yield b"c"
        check_source()

    assert capture_encoder.encode_mjpeg_h264(session, path, 15, frames()) == (1.0, 2)
    check_source.assert_called_once_with()
    probe.assert_called_once_with(path, 1, 15)
    assert path.read_bytes() == b"encoded"


def test_early_encoder_exit_preserves_reason_and_cleans_output(capture, jpeg, monkeypatch, tmp_path):
    card, _, notify = capture
    install_frames(card, jpeg, monkeypatch)
    monkeypatch.setattr(card, "_encoder_available", lambda: True)

    def failing_encoder(path, duration, fps):
        script = ("import pathlib, sys; pathlib.Path(sys.argv[1]).write_bytes(b'partial'); "
                  "sys.exit('bad MJPEG stream')")
        return [sys.executable, "-c", script, str(path)]

    monkeypatch.setattr(capture_encoder, "_mjpeg_h264_command", failing_encoder)
    take = card.dispatch("record_video", {"duration_s": 2})
    status, result = wait_terminal(card, notify, take)
    assert status == "error" and result["code"] == "RECORD_FAILED"
    assert "bad MJPEG stream" in result["message"]
    assert not list((tmp_path / "videos").iterdir())


def test_delayed_cancel_cannot_stop_next_take(capture, monkeypatch):
    card, _, notify = capture
    stop_entered, release_stop = threading.Event(), threading.Event()
    finish_first, finish_second = threading.Event(), threading.Event()
    waits = iter([finish_first, finish_second])

    def encode(session, source, temporary):
        assert next(waits).wait(4)
        raise RuntimeError("end of test stream")

    monkeypatch.setattr(card, "_encode", encode)
    monkeypatch.setattr(card, "_encoder_available", lambda: True)
    first = card.dispatch("record_video", {})
    slot = card._recording.slot
    original_stop = slot.stop

    def delayed_stop():
        stop_entered.set()
        assert release_stop.wait(4)
        return original_stop()

    monkeypatch.setattr(slot, "stop", delayed_stop)
    worker = threading.Thread(target=card.dispatch, args=("cancel", {}))
    worker.start()
    try:
        assert stop_entered.wait(2)
        finish_first.set()
        assert wait_terminal(card, notify, first)[0] == "error"
        notify.reset_mock()
        second = card.dispatch("record_video", {})
        release_stop.set()
        worker.join(timeout=2)
        assert not worker.is_alive()
        active = card.dispatch("info", {})["active_recording"]
        assert active["action_id"] == second["action_id"] and active["state"] == "recording"
        finish_second.set()
        assert wait_terminal(card, notify, second)[0] == "error"
    finally:
        finish_first.set()
        finish_second.set()
        release_stop.set()
        worker.join(timeout=2)

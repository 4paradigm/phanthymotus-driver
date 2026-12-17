"""Exercise M20 recording through the driver bundle without a robot or Agent Core."""

import re
import shutil
import subprocess
from pathlib import Path
from queue import Queue
from threading import Event
from unittest.mock import Mock

import pytest

from common import snapshot_archive
from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20.vision_capture import M20VisionCapturePlugin


@pytest.fixture
def camera(monkeypatch, tmp_path):
    events = Queue()
    monkeypatch.setattr(snapshot_archive, "acp_notify", lambda *args, **kw: events.put(args))
    bundle = DriverBundle([M20VisionCapturePlugin("rtsp://robot/front", {"output_dir": tmp_path})])
    process = Mock(stdin=None, diagnostics=b"")
    process.wait.return_value = 0

    def launch(command, *, stderr):
        process.command = command
        stderr.write(process.diagnostics)
        Path(command[-1]).write_bytes(b"video")
        return process

    monkeypatch.setattr(subprocess, "Popen", launch)
    monkeypatch.setattr(subprocess, "check_output", Mock(return_value="5.000000"))
    monkeypatch.setattr(shutil, "disk_usage", lambda path: Mock(free=128 * 1024**2))
    yield bundle, process, events
    bundle.stop_all()


@pytest.mark.parametrize("args, expected, recorded", [
    ({}, 5, 5.0), ({}, 5, 4.5), ({}, 5, 5.2),
    ({"duration_s": 1}, 1, 1.1), ({"duration_s": 30}, 30, 29.9),
])
def test_record_video(camera, tmp_path, args, expected, recorded):
    bundle, process, events = camera
    schema = bundle.get_all_tools()[0]["inputSchema"]
    assert schema["x-completion"]["actions"] == ["record_video"]
    assert schema["properties"]["duration_s"] == {"type": "integer", "minimum": 1, "maximum": 30, "default": 5}
    subprocess.check_output.return_value = str(recorded)
    reply = bundle.dispatch("vision_capture", {"action": "record_video", **args})
    assert reply["state"] == "queued"
    assert reply["expected_duration_s"] == expected + 15
    assert reply["expected_duration_s"] + schema["x-completion"]["grace"] <= schema["x-completion"]["timeout"]
    bundle.action_response_sent(reply["action_id"])
    action_id, status, result, tool = events.get(timeout=2)
    assert (action_id, status, tool) == (reply["action_id"], "completed", "vision_capture")
    command = process.command
    assert command[command.index("-i") + 1] == "rtsp://robot/front"
    assert command[command.index("-t") + 1] == str(expected)
    assert command[command.index("-fs") + 1] == str(64 * 1024**2)
    assert command[command.index("-maxrate") + 1] == "12M"
    assert command[command.index("-bufsize") + 1] == "12M"
    decoder, encoder = command[:command.index("-i")], command[command.index("-i") + 2:]
    assert decoder[decoder.index("-threads") + 1] == "4"
    assert encoder[encoder.index("-threads") + 1] == "2"
    process.wait.assert_called_once_with(timeout=expected + 15)
    assert result["recorded_duration_s"] == recorded
    path = Path(result["file_path"])
    assert re.fullmatch(r"m20_front_[0-9]{8}_[0-9]{6}Z_[0-9a-f]{8}\.mp4", path.name)
    assert path.suffix == ".mp4" and path.read_bytes() == b"video"
    assert list((tmp_path / "videos").iterdir()) == [path]
    assert bundle.dispatch("vision_capture", {"action": "list"})["files"][0]["filename"] == path.name


def test_invalid_duration_never_starts_recording(camera, tmp_path):
    bundle, _, _ = camera
    for value in (0, 31, True, None, "5", 1.5):
        reply = bundle.dispatch("vision_capture", {"action": "record_video", "duration_s": value})
        assert reply["code"] == "INVALID_DURATION"
    assert not (tmp_path / "videos").exists()


@pytest.mark.parametrize("requested, recorded", [(1, 0.89), (5, 5.51), (30, 29.49)])
def test_reject_duration_outside_tolerance(camera, requested, recorded):
    subprocess.check_output.return_value = str(recorded)
    with pytest.raises(RuntimeError, match="Expected"):
        M20VisionCapturePlugin._probe_duration("clip.mp4", requested)


@pytest.mark.parametrize("failure", ["encoder", "timeout", "short", "no_stream", "probe_error", "probe_timeout", "fsync"])
def test_failed_recording_removes_partial_file(camera, tmp_path, failure, monkeypatch):
    bundle, process, events = camera
    if failure == "encoder":
        process.wait.return_value = 1
    elif failure == "timeout":
        process.wait.side_effect = [subprocess.TimeoutExpired("ffmpeg", 20), 0]
        process.poll.return_value = None
    elif failure == "probe_error":
        subprocess.check_output.side_effect = subprocess.CalledProcessError(1, "ffprobe")
    elif failure == "probe_timeout":
        subprocess.check_output.side_effect = subprocess.TimeoutExpired("ffprobe", 5)
    elif failure == "fsync":
        monkeypatch.setattr("os.fsync", Mock(side_effect=OSError("Sync failed")))
    else:
        subprocess.check_output.return_value = "1.0" if failure == "short" else ""
    reply = bundle.dispatch("vision_capture", {"action": "record_video"})
    bundle.action_response_sent(reply["action_id"])
    _, status, result, _ = events.get(timeout=2)
    assert status == "error" and result["code"] == "RECORD_FAILED"
    assert not list((tmp_path / "videos").iterdir())
    if failure == "timeout":
        process.terminate.assert_called_once()


def test_stop_before_process_registration(camera, tmp_path, monkeypatch):
    bundle, process, events = camera
    launch = subprocess.Popen
    remove = Mock(wraps=snapshot_archive.remove_partial)
    monkeypatch.setattr(snapshot_archive, "remove_partial", remove)

    def stop_during_launch(command, **kwargs):
        child = launch(command, **kwargs)
        bundle.dispatch("vision_capture", {"action": "stop"})
        return child

    monkeypatch.setattr(subprocess, "Popen", stop_during_launch)
    process.poll.return_value = None
    reply = bundle.dispatch("vision_capture", {"action": "record_video"})
    bundle.action_response_sent(reply["action_id"])
    _, status, result, _ = events.get(timeout=2)
    assert status == "cancelled" and result["code"] == "RECORD_CANCELLED"
    remove.assert_called_once_with(Path(process.command[-1]))
    process.terminate.assert_called_once()
    process.wait.assert_called_once()
    subprocess.check_output.assert_not_called()
    assert not list((tmp_path / "videos").iterdir())


def test_stop_during_publish_removes_both_names_once(camera, tmp_path, monkeypatch):
    bundle, process, events = camera
    publish = snapshot_archive.publish_file
    remove = Mock(wraps=snapshot_archive.remove_partial)

    def stop_during_publish(temp, path):
        publish(temp, path)
        bundle.dispatch("vision_capture", {"action": "stop"})

    monkeypatch.setattr(snapshot_archive, "publish_file", stop_during_publish)
    monkeypatch.setattr(snapshot_archive, "remove_partial", remove)
    reply = bundle.dispatch("vision_capture", {"action": "record_video"})
    bundle.action_response_sent(reply["action_id"])
    assert events.get(timeout=2)[1] == "cancelled"
    assert remove.call_count == 2
    assert not list((tmp_path / "videos").iterdir())


def test_stop_cancels_only_recording_and_rejects_overlap(camera, tmp_path):
    bundle, process, events = camera
    running, terminated = Event(), Event()

    def wait(timeout):
        running.set()
        assert terminated.wait(2)
        return -1

    process.wait.side_effect = wait
    process.poll.side_effect = lambda: -1 if terminated.is_set() else None
    process.terminate.side_effect = terminated.set
    reply = bundle.dispatch("vision_capture", {"action": "record_video"})
    bundle.action_response_sent(reply["action_id"])
    assert running.wait(2)
    overlap = bundle.dispatch("vision_capture", {"action": "record_video"})
    assert overlap["code"] == "RECORD_IN_PROGRESS" and "expected_duration_s" not in overlap
    assert bundle.dispatch("vision_capture", {"action": "stop"})["state"] == "idle"
    assert events.get(timeout=2)[1] == "cancelled"
    assert not list((tmp_path / "videos").iterdir())


@pytest.mark.parametrize("remaining", [[128 * 1024**2 - 1], [128 * 1024**2, 64 * 1024**2 - 1]])
def test_low_space_before_encoding_or_publication(camera, tmp_path, monkeypatch, remaining):
    bundle, process, events = camera
    usage = Mock(side_effect=[Mock(free=value) for value in remaining])
    monkeypatch.setattr(shutil, "disk_usage", usage)
    reply = bundle.dispatch("vision_capture", {"action": "record_video"})
    bundle.action_response_sent(reply["action_id"])
    _, status, result, _ = events.get(timeout=2)
    assert status == "error" and result["code"] == "INSUFFICIENT_STORAGE"
    assert process.wait.call_count == len(remaining) - 1
    assert all(call.args[0] == tmp_path / "videos" for call in usage.call_args_list)
    assert not list((tmp_path / "videos").iterdir())


def test_output_hitting_size_limit_is_discarded(camera, tmp_path, monkeypatch):
    bundle, _, events = camera
    monkeypatch.setattr("deep_robotics.lynx_m20.vision_capture.MAX_VIDEO_BYTES", len(b"video"))
    reply = bundle.dispatch("vision_capture", {"action": "record_video"})
    bundle.action_response_sent(reply["action_id"])
    _, status, result, _ = events.get(timeout=2)
    assert status == "error" and result["code"] == "VIDEO_TOO_LARGE"
    subprocess.check_output.assert_not_called()
    assert not list((tmp_path / "videos").iterdir())


def test_encoder_error_reports_bounded_diagnostic_without_rtsp_url(camera):
    bundle, process, events = camera
    process.wait.return_value = 1
    process.diagnostics = b"x" * 4096 + b"\nrtsp://camera/video1: Connection refused\n"
    reply = bundle.dispatch("vision_capture", {"action": "record_video"})
    bundle.action_response_sent(reply["action_id"])
    _, status, result, _ = events.get(timeout=2)
    assert status == "error" and result["code"] == "RECORD_FAILED"
    assert "Connection refused" in result["message"] and "rtsp://" not in result["message"]
    assert len(result["message"]) < 1100


def test_manage_only_m20_front_recordings(camera, tmp_path):
    bundle, _, _ = camera
    videos = tmp_path / "videos"
    videos.mkdir()
    current = "m20_front_20261217_093000Z_0123abcd.mp4"
    others = ["vision_capture_record_video_" + "a" * 32 + ".mp4", "another_robot.mp4", "photo.jpg", ".active.tmp"]
    for name in [current, *others]:
        (videos / name).write_bytes(b"sample")
    schema = bundle.get_all_tools()[0]["inputSchema"]["x-action-params"]
    assert schema["list"]["params"] == [] and schema["delete"]["params"] == ["name"]
    listed = bundle.dispatch("vision_capture", {"action": "list"})
    assert [item["filename"] for item in listed["files"]] == [current]
    for name in [*others, "../" + current, None]:
        assert bundle.dispatch("vision_capture", {"action": "delete", "name": name})["code"] == "INVALID_ARGUMENT"
    delete = {"action": "delete", "name": current}
    assert bundle.dispatch("vision_capture", delete)["state"] == "deleted"
    assert bundle.dispatch("vision_capture", delete)["code"] == "NOT_FOUND"
    assert {path.name for path in videos.iterdir()} == set(others)

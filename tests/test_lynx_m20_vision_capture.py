"""Exercise M20 recording through the driver bundle without a robot or Agent Core."""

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
    streams = {"camera_front": {"url": "rtsp://robot/front"}}
    bundle = DriverBundle([M20VisionCapturePlugin(streams, {"output_dir": tmp_path})])
    process = Mock(stdin=None)
    process.wait.return_value = 0

    def launch(command):
        process.command = command
        Path(command[-1]).write_bytes(b"video")
        return process

    monkeypatch.setattr(subprocess, "Popen", launch)
    monkeypatch.setattr(subprocess, "check_output", Mock(return_value="5.000000"))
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
    bundle.action_response_sent(reply["action_id"])
    action_id, status, result, tool = events.get(timeout=2)
    assert (action_id, status, tool) == (reply["action_id"], "completed", "vision_capture")
    command = process.command
    assert command[command.index("-i") + 1] == "rtsp://robot/front"
    assert command[command.index("-t") + 1] == str(expected)
    assert result["recorded_duration_s"] == recorded
    path = Path(result["file_path"])
    assert path.suffix == ".mp4" and path.read_bytes() == b"video"
    assert list((tmp_path / "videos").iterdir()) == [path]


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


@pytest.mark.parametrize("failure", ["encoder", "timeout", "short", "no_stream", "probe_error", "probe_timeout"])
def test_failed_recording_removes_partial_file(camera, tmp_path, failure):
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

    def stop_during_launch(command):
        child = launch(command)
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
    assert bundle.dispatch("vision_capture", {"action": "record_video"})["code"] == "RECORD_IN_PROGRESS"
    assert bundle.dispatch("vision_capture", {"action": "stop"})["state"] == "idle"
    assert events.get(timeout=2)[1] == "cancelled"
    assert not list((tmp_path / "videos").iterdir())

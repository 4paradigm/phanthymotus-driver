import io
import json
import struct
import subprocess
import sys
import time
from threading import Event
from unittest.mock import Mock, patch

import pytest

from deep_robotics.lynx_m20 import hikvision_camera as camera
from deep_robotics.lynx_m20 import hikvision_video as video

JPEG = bytes.fromhex("ffd8ffc0000b080002000301011100ffd9")


@pytest.fixture
def card():
    cfg = dict(enabled=True, host="127.0.0.1", rtsp_channel_id=102, allow_insecure_rtsp=True)
    card = camera.Camera(None, "test", "inspection_camera", cfg, client=Mock())
    card.client.credentials.return_value = ("synthetic-user", "synthetic-pass")
    card.pub = Mock()
    card._message = bytes
    with patch.object(camera, "Video", return_value=Mock(frames=0, overwritten=0)):
        yield card
        card.stop()


def test_preview_contract(card):
    card.start()
    assert card.info()["state"] == "idle"
    card.client.credentials.assert_not_called()
    tool = card.get_tool()
    assert tool["topic_out"] == [{"topic": card.topic, "format": "image/jpeg"}]
    defaults = {"target_fps": 25, "preview_width": 704, "preview_height": 576}
    assert card.dispatch("config", {})["config"] == defaults
    assert set(tool["configSchema"]["properties"]) == set(defaults)
    schema = tool["inputSchema"]
    assert set(schema["properties"]) == {"action", *defaults}
    assert set(schema["x-action-params"]["config"]["params"]) == set(defaults)


@pytest.mark.parametrize("key,value", [
    ("enabled", False), ("allow_insecure_rtsp", False), ("allow_insecure_rtsp", "true"),
    ("rtsp_channel_id", 202), ("rtsp_channel_id", True), ("rtsp_channel_id", "102"),
    ("rtsp_port", 0), ("target_fps", 31), ("preview_width", True), ("preview_height", 1),
])
def test_invalid_start_never_reads_credentials_or_opens_stream(card, key, value):
    card.cfg[key] = value
    if key == "allow_insecure_rtsp":
        card.dispatch("config", {"allow_insecure_rtsp": True})
    assert card.dispatch("start", {})["state"] == "error"
    assert card.info()["error"]
    camera.Video.assert_not_called()
    card.client.credentials.assert_not_called()


def test_missing_or_invalid_decoder_rejects_start_before_credentials(card, tmp_path):
    with patch.object(camera, "Video", video.Video), patch.object(video, "PYAV_ROOT", tmp_path):
        assert card.dispatch("start", {})["error"] == "offline PyAV decoder unavailable"
        (tmp_path / video.PYAV_WHEEL).write_bytes(b"invalid wheel")
        assert card.dispatch("start", {})["error"] == "offline PyAV decoder unavailable"
    assert card.info()["state"] == "error" and card.worker is None
    card.client.credentials.assert_not_called()


def test_stop_during_credentials_cancels_pending_start(card):
    card.client.credentials.side_effect = card.stop
    assert card.dispatch("start", {})["error"] == "preview start cancelled"
    camera.Video.assert_not_called()
    assert card.info()["state"] == "idle"


def test_preview_and_live_reconfiguration(card):
    sent = Event()
    stream = camera.Video.return_value
    card.pub.publish.side_effect = [OSError("private detail"), None, None]

    def read():
        if not card.count:
            return JPEG, time.monotonic()
        sent.set()
        card.cancel.wait(1)

    stream.next_frame = read
    assert card.dispatch("start", {})["state"] == "running"
    assert sent.wait(2)
    assert card.dispatch("start", {})["state"] == "running"
    camera.Video.assert_called_once()
    assert card.pub.publish.call_count == 2 and card.info()["retries"] == 0
    card.pub.publish.assert_called_with(JPEG)
    assert card.info()["preview_dimensions"] == [3, 2]
    card.client.credentials.side_effect = OSError("private detail")
    with pytest.raises(ValueError, match="credentials unavailable"):
        card.dispatch("config", {"target_fps": 10})
    assert "target_fps" not in card.cfg and card.info()["ready"]
    card.client.credentials.side_effect = None
    sent.clear()
    assert card.dispatch("config", {"target_fps": 10})["state"] == "configured"
    stream.close.assert_called_once()
    assert sent.wait(2) and camera.Video.call_args.args[0]["target_fps"] == 10
    assert card.dispatch("stop", {})["state"] == "idle"


@pytest.mark.parametrize("frame", [
    b"bad JPEG", b"\xff\xd8\xff\xd9",
    JPEG[:4] + b"\0\1" + JPEG[6:], JPEG[:4] + b"\xff\xff" + JPEG[6:],
    JPEG[:7] + struct.pack("!HH", 8193, 1) + JPEG[11:],
    JPEG[:7] + struct.pack("!HH", 6000, 6000) + JPEG[11:],
])
def test_bad_frame_reconnects_with_capped_backoff_and_safe_errors(card, caplog, frame):
    stream = camera.Video.return_value
    stream.next_frame.side_effect = [(frame, 0), OSError()]
    camera.Video.side_effect = [stream] + [OSError("private detail")] * 4
    with patch.object(card.cancel, "wait", side_effect=[False] * 4 + [True]) as wait:
        card._loop()
    card.pub.publish.assert_not_called()
    stream.close.assert_called_once()
    assert [c.args[0] for c in wait.call_args_list] == [1, 2, 4, 8, 8]
    assert card.info()["retries"] == 5
    assert "private detail" not in card.info()["error"] + caplog.text


def test_failed_close_prevents_restart_until_reclaimed(card):
    stream = camera.Video.return_value
    stream.next_frame.side_effect = video.VideoError("RTSP frame timeout")
    stream.close.side_effect = [OSError(), OSError(), None]
    card._loop()
    assert card.dispatch("start", {})["state"] == "error"
    assert card.info()["error"] == "RTSP frame timeout; RTSP decoder did not stop"
    camera.Video.assert_called_once()
    assert card.stop()["state"] == "idle"
    assert card.video is None


@pytest.mark.parametrize("status,error", [(0, "decoder exited"), (78, "offline PyAV decoder unavailable")])
def test_decoder_owns_stdout_until_reader_exits(card, status, error):
    reading, release = Event(), Event()
    size = struct.pack("!I", 3)
    frames = io.BytesIO(size + b"old" + size + b"new")

    def read(n):
        chunk = frames.read(n)
        if not chunk:
            reading.set()
            release.wait(3)
        return chunk

    process = Mock()
    process.stdout.read.side_effect = read
    process.stdin.write.side_effect = len
    process.poll.return_value = status
    with patch.object(subprocess, "Popen", return_value=process) as spawn:
        stream = video.Video(card.cfg, card.client.credentials())
    try:
        assert reading.wait(1)
        assert stream.next_frame(0)[0] == b"new"
        assert (stream.frames, stream.overwritten) == (2, 1)
        with pytest.raises(video.VideoError, match=error):
            stream.next_frame(0)
        with pytest.raises(RuntimeError, match="reader did not stop"):
            stream.close()
        process.stdout.close.assert_not_called()
    finally:
        release.set()
        stream.close()
    process.stdout.close.assert_called_once()
    command = " ".join(spawn.call_args.args[0])
    assert "synthetic" not in command and "rtsp://" not in command
    assert spawn.call_args.kwargs["stderr"] == subprocess.DEVNULL
    data = bytes(process.stdin.write.call_args.args[0])
    assert json.loads(data)["credentials"] == list(card.client.credentials())


def test_decode_scales_and_limits_real_jpegs(card):
    av = pytest.importorskip("av")
    settings, host, port, channel = video.video_settings(card.cfg)
    settings["preview_width"] = 32
    args = dict(settings=settings, host=host, port=port, channel=channel, credentials=["u", "p"])
    output = io.BytesIO()
    with (
        patch.object(video, "_load_av", return_value=av),
        patch.object(av, "open") as connect,
        patch.object(av.logging, "set_level"),
        patch.object(video, "time") as clock,
        patch.object(sys, "stdin", Mock(buffer=io.BytesIO(json.dumps(args).encode()))),
        patch.object(sys, "stdout", Mock(buffer=output)),
    ):
        source = connect.return_value.__enter__.return_value
        source.decode.return_value = [av.VideoFrame(64, 48, "yuv420p") for _ in range(3)]
        clock.monotonic_ns.side_effect = [0, 0, 1_000_000, 40_000_000]
        video.decode()
    output.seek(0)
    for _ in range(2):
        (size,) = struct.unpack("!I", output.read(4))
        jpeg = output.read(size)
        assert len(jpeg) == size and camera.jpeg_dimensions(jpeg) == (32, 24)
    assert not output.read()

import hashlib
import io
import json
import subprocess
import sys
import time
import zipfile
from pathlib import Path
from threading import Event
from unittest.mock import Mock, patch

import pytest

from deep_robotics.lynx_m20 import hikvision_camera as camera
from deep_robotics.lynx_m20 import hikvision_video as video

JPEG = bytes.fromhex("ffd8ffc0000b080002000301011100ffd9")


@pytest.fixture
def card():
    cfg = dict(enabled=True, host="127.0.0.1", rtsp_channel_id=102, allow_insecure_rtsp=True)
    nodes = Mock()
    nodes.core.errors.return_value = {}
    card = camera.Camera(nodes, "test", cfg)
    with (
        patch.dict(sys.modules, {"sensor_msgs.msg": Mock()}),
        patch.object(camera, "credentials_from_config", return_value=("synthetic-user", "synthetic-pass")),
        patch.object(camera, "prepare_decoder", return_value=None),
        patch.object(camera, "Video", return_value=Mock(frames=0, overwritten=0)),
    ):
        card.prepare_core()
        yield card
        card.stop()


def test_preview_contract(card):
    card.start()
    assert card.info()["state"] == "idle"
    camera.credentials_from_config.assert_not_called()
    tool = card.get_tool()
    assert tool["topic_out"] == [{"topic": card.topic, "format": "image/jpeg"}]
    defaults = {"target_fps": 25, "preview_width": 704, "preview_height": 576}
    assert card.dispatch("config", {})["config"] == defaults
    assert set(tool["inputSchema"]["properties"]) == {"action", *defaults}


@pytest.mark.parametrize("key,value", [
    ("allow_insecure_rtsp", False), ("rtsp_channel_id", 202), ("target_fps", 31),
])
def test_invalid_start_never_reads_credentials_or_opens_stream(card, key, value):
    card.cfg[key] = value
    if key == "allow_insecure_rtsp":
        card.dispatch("config", {"allow_insecure_rtsp": True})
    assert card.dispatch("start", {})["state"] == "error"
    assert card.info()["error"]
    camera.Video.assert_not_called()
    camera.credentials_from_config.assert_not_called()


def test_decoder_wheel_matches_robot_abi(monkeypatch):
    monkeypatch.setattr(video, "sys", Mock(version_info=(3, 10)))
    monkeypatch.setattr(video, "EXTENSION_SUFFIXES", [".cpython-310-aarch64-linux-gnu.so"])
    assert video.decoder_wheel() == "av-15.1.0-cp310-cp310-manylinux_2_28_aarch64.whl"


@pytest.mark.parametrize("minor,arch", [(10, "x86_64"), (12, "aarch64")])
def test_decoder_rejects_incompatible_base_image(monkeypatch, minor, arch):
    monkeypatch.setattr(video, "sys", Mock(version_info=(3, minor)))
    monkeypatch.setattr(video, "EXTENSION_SUFFIXES", [f".cpython-3{minor}-{arch}-linux-gnu.so"])
    with pytest.raises(video.DecoderUnavailable, match="ABI mismatch"):
        video.decoder_wheel()


def test_unpack_verified_decoder_and_reuse_private_copy(tmp_path, monkeypatch):
    package = tmp_path / "test.whl"
    core = "av/_core" + video.EXTENSION_SUFFIXES[0]
    with zipfile.ZipFile(package, "w") as wheel:
        wheel.writestr(core, b"synthetic")
    digest = hashlib.sha256(package.read_bytes()).hexdigest()
    lock = tmp_path / "requirements.arm64.lock"
    monkeypatch.setattr(video, "PYAV_LOCK", lock)
    monkeypatch.setenv("M20_PYAV_TMP", str(tmp_path / "cache"))
    lock.write_text(f"av=={video.PYAV_VERSION} --hash=sha256:{digest}")
    with patch.object(video, "EXTENSION_SUFFIXES", [".wrong-abi.so"]):
        with pytest.raises(video.DecoderUnavailable, match="ABI mismatch"):
            video._unpack_decoder(package)
    lock.write_text(f"# ARM64\nav=={video.PYAV_VERSION} \\\n    --hash=sha256:{digest}  # pinned\n")
    try:
        with video._unpack_decoder(package) as directory:
            assert (Path(directory) / core).read_bytes() == b"synthetic"
            assert video._unpack_decoder(package).name == directory
    finally:
        video._unpack_decoder.cache_clear()


@pytest.mark.parametrize("requirement", [
    "other==15.1.0", "av==1.0", "av==1\nav==15.1.0", "av==15.1.0 --hash=sha256:bad",
])
def test_decoder_lock_rejects_unexpected_requirements(tmp_path, monkeypatch, requirement):
    lock = tmp_path / "requirements.arm64.lock"
    lock.write_text(f"{requirement} --hash=sha256:{'0' * 64}")
    monkeypatch.setattr(video, "PYAV_LOCK", lock)
    with pytest.raises(video.DecoderUnavailable, match="lock"):
        video.decoder_digest()


def test_invalid_decoder_rejects_start_before_credentials(card, tmp_path):
    with (
        patch.object(camera, "prepare_decoder", video.prepare_decoder),
        patch.object(video, "PYAV_ROOT", tmp_path),
        patch.object(video, "decoder_wheel", return_value="test.whl"),
    ):
        assert card.dispatch("start", {})["error"] == "offline PyAV wheel missing"
        (tmp_path / "test.whl").write_bytes(b"invalid wheel")
        assert card.dispatch("start", {})["error"] == "offline PyAV wheel checksum mismatch"
    assert card.info()["state"] == "error" and card.worker is None
    camera.credentials_from_config.assert_not_called()


@pytest.mark.parametrize("failure", [ImportError, MemoryError])
def test_decoder_preparation_failure_allows_retry(card, failure):
    camera.prepare_decoder.side_effect = failure("private detail")
    assert card.dispatch("start", {}) == {"state": "error", "error": video.DecoderUnavailable.MESSAGE}
    camera.credentials_from_config.assert_not_called()
    assert card.dispatch("config", {"target_fps": 10})["state"] == "configured"
    camera.prepare_decoder.side_effect = None
    camera.Video.return_value.samples.return_value = iter(card.cancel.wait, True)
    assert card.dispatch("start", {})["state"] == "running"


@pytest.mark.parametrize("stage", ["prepare_decoder", "credentials_from_config"])
def test_stop_cancels_pending_start(card, stage):
    getattr(camera, stage).side_effect = lambda *_: card.stop()
    assert card.dispatch("start", {})["error"] == "preview start cancelled"
    if stage == "prepare_decoder":
        camera.credentials_from_config.assert_not_called()
    camera.Video.assert_not_called()
    assert card.info()["state"] == "idle"


def test_preview_and_live_reconfiguration(card):
    sent = Event()
    stream = camera.Video.return_value
    card.pub.publish.side_effect = [OSError("private detail"), False, True, True]

    def read(*_):
        while not card.count:
            yield JPEG, (3, 2), time.monotonic()
        sent.set()
        card.cancel.wait()

    stream.samples.side_effect = read
    assert card.dispatch("start", {})["state"] == "running"
    assert sent.wait(2)
    assert card.dispatch("start", {})["state"] == "running"
    camera.Video.assert_called_once()
    assert card.pub.publish.call_count == 3 and card.info()["retries"] == 0
    assert card.info()["dropped_frames"] == 2 and card.count == 1
    msg, = card.pub.publish.call_args.args
    assert msg.format == "jpeg" and bytes(msg.data) == JPEG
    assert card.info()["preview_dimensions"] == [3, 2]
    card.nodes.core.errors.return_value = {card.topic: "publish_failed"}
    assert not card.info()["ready"] and card.info()["error"] == "publish_failed"
    card.nodes.core.errors.return_value = {"other": "publish_failed"}
    assert card.info()["ready"] and card.info()["error"] is None
    camera.credentials_from_config.side_effect = OSError("private detail")
    with pytest.raises(ValueError, match="credentials unavailable"):
        card.dispatch("config", {"target_fps": 10})
    assert "target_fps" not in card.cfg and card.info()["ready"]
    camera.credentials_from_config.side_effect = None
    sent.clear()
    assert card.dispatch("config", {"target_fps": 10})["state"] == "configured"
    stream.close.assert_called_once()
    assert sent.wait(2) and stream.samples.call_args.args[0]["settings"]["target_fps"] == 10
    # The worker closes the stream while stop() waits for it to exit.
    during_stop = {}
    stream.close.side_effect = lambda: during_stop.update(card.dispatch("info", {}))
    assert card.dispatch("stop", {})["state"] == "idle"
    assert during_stop["state"] == "stopping" and during_stop["error"] is None
    assert not during_stop["ready"]


@pytest.mark.parametrize("frame,width", [(b"bad JPEG", 3), (JPEG, 705)])
def test_bad_frame_reconnects_with_capped_backoff_and_safe_errors(card, caplog, frame, width):
    pipe = io.BytesIO(video.FRAME_HEADER.pack(len(frame), width, 2) + frame)
    with patch.object(subprocess, "Popen", return_value=Mock(stdout=pipe)):
        stream = video.Video()
    camera.Video.side_effect = [stream] + [OSError("private detail")] * 4
    with patch.object(card.cancel, "wait", side_effect=[False] * 4 + [True]) as wait:
        card._loop(video.video_settings(card.cfg), None, None)
    card.pub.publish.assert_not_called()
    assert pipe.closed and "invalid preview frame" in caplog.text
    assert [c.args[0] for c in wait.call_args_list] == [1, 2, 4, 8, 8]
    assert card.info()["retries"] == 5
    assert "private detail" not in card.info()["error"] + caplog.text


def test_failed_close_prevents_restart_until_reclaimed(card):
    process = Mock()
    process.stdin.write.side_effect = BrokenPipeError("private detail")
    process.poll.side_effect = [OSError(), OSError(), 0]
    with patch.object(subprocess, "Popen", return_value=process):
        camera.Video.return_value = video.Video()
    card._loop(video.video_settings(card.cfg), None, None)
    assert card.dispatch("start", {})["state"] == "error"
    assert card.info()["error"] == "RTSP source unavailable or invalid; RTSP decoder did not stop"
    camera.Video.assert_called_once()
    assert card.stop()["state"] == "idle" and card.video is None
    process.stdin.close.assert_called_once()
    process.stdout.close.assert_called_once()


def test_latest_frame_and_truncated_tail(card):
    header = video.FRAME_HEADER.pack(len(JPEG), 3, 2)
    pipe = io.BytesIO(video.FRAME_HEADER.pack(3, 2, 2) + b"old" + header + JPEG + header + b"x")
    process = Mock(stdout=pipe)
    process.wait.return_value = video.DecoderUnavailable.EXIT_CODE
    with patch.object(subprocess, "Popen", return_value=process) as spawn:
        stream = video.Video()
    # Drain both complete frames before consuming the latest one.
    with patch.object(stream.reader, "start", stream._read):
        credentials = camera.credentials_from_config(card.cfg)
        frames = stream.samples(video.video_settings(card.cfg), credentials, card.cancel)
        assert next(frames)[:2] == (JPEG, (3, 2))
        with pytest.raises(video.DecoderUnavailable):
            next(frames)
    stream.close()
    assert pipe.closed and (stream.frames, stream.overwritten) == (2, 1)
    assert "synthetic" not in " ".join(spawn.call_args.args[0])
    assert spawn.call_args.kwargs["stderr"] == subprocess.DEVNULL
    assert json.loads(process.stdin.write.call_args.args[0])["credentials"] == list(credentials)


def test_blocked_reader_owns_pipe_until_decoder_is_killed():
    reading, release = Event(), Event()
    process = Mock()

    def blocked_read(size):
        reading.set()
        release.wait(3)
        return b""

    process.stdout.read.side_effect = blocked_read
    process.poll.return_value = None
    process.wait.side_effect = [subprocess.TimeoutExpired("decoder", 0), 0]
    with patch.object(subprocess, "Popen", return_value=process):
        stream = video.Video()
    stream.reader.start()
    try:
        assert reading.wait(1)
        with patch.object(video, "CLOSE_STEP_S", 0.05), pytest.raises(RuntimeError, match="reader did not stop"):
            stream.close()
        process.kill.assert_called_once()
        process.stdout.close.assert_not_called()
    finally:
        release.set()
        process.poll.return_value = 0
        stream.close()
    process.stdout.close.assert_called_once()


def decode_preview(card, av, frames=(), *, error=None):
    args = video.video_settings(dict(card.cfg, preview_width=32))
    args["credentials"] = ["u", "p"]
    output = io.BytesIO()
    with (
        patch.object(video, "_load_av", return_value=av),
        patch.object(av, "open", side_effect=error) as connect,
        patch.object(av.logging, "set_level"),
        patch.object(video, "time") as clock,
        patch.object(sys, "stdin", Mock(buffer=io.BytesIO(json.dumps(args).encode()))),
        patch.object(sys, "stdout", Mock(buffer=output)),
    ):
        source = connect.return_value.__enter__.return_value
        source.decode.return_value = frames
        clock.monotonic_ns.side_effect = [0, 0, 1_000_000, 40_000_000]
        video.decode()
    output.seek(0)
    return output


def test_decoder_errors_are_redacted(card):
    errors = {
        "HTTPUnauthorizedError": video.AUTH, "HTTPForbiddenError": video.AUTH,
        "HTTPNotFoundError": video.CHANNEL, "ExitError": video.CONNECTION,
        "InvalidDataError": video.CODEC, "DecoderNotFoundError": video.CODEC,
        "EncoderNotFoundError": video.CODEC,
    }
    try:
        import av
    except ModuleNotFoundError as exc:
        if exc.name != "av":
            raise
        # The shared M20 image deliberately ships without PyAV.
        av = Mock()
        for name in errors:
            setattr(av.error, name, type(name, (Exception,), {}))
    cases = [(getattr(av.error, name), code) for name, code in errors.items()]
    for error, code in [*cases, (ConnectionRefusedError, video.CONNECTION), (TimeoutError, video.CONNECTION)]:
        with pytest.raises(SystemExit) as exc:
            decode_preview(card, av, error=error(1, "private detail"))
        assert exc.value.code == code and "private detail" not in video.EXIT_ERRORS[code]


def test_decode_limits_fps_and_rounds_down_without_upscaling(card):
    av = Mock()
    av.CodecContext.create.return_value.encode.return_value = [JPEG]
    frames = [Mock(width=64, height=46), Mock(width=64, height=46), Mock(width=31, height=21)]
    output = decode_preview(card, av, frames)
    frames[0].reformat.assert_called_once_with(width=32, height=22, format="yuvj420p")
    frames[1].reformat.assert_not_called()
    frames[2].reformat.assert_called_once_with(width=30, height=20, format="yuvj420p")
    assert output.read() == b"".join(
        video.FRAME_HEADER.pack(len(JPEG), w, h) + JPEG for w, h in [(32, 22), (30, 20)]
    )


def test_decode_scales_and_limits_real_jpegs(card):
    av = pytest.importorskip("av")
    output = decode_preview(card, av, [av.VideoFrame(64, 48, "yuv420p") for _ in range(3)])
    for _ in range(2):
        size, width, height = video.FRAME_HEADER.unpack(output.read(video.FRAME_HEADER.size))
        jpeg = output.read(size)
        frame, = av.CodecContext.create("mjpeg", "r").decode(av.Packet(jpeg))
        assert len(jpeg) == size and (width, height) == (frame.width, frame.height) == (32, 24)
    assert not output.read()

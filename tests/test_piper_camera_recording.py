"""Exercise the recording pipeline with synthetic frames and temporary storage."""

import shutil
import time
from pathlib import Path
from threading import Event, Lock
from unittest.mock import MagicMock, patch

import cv2
import numpy as np
import pytest

from agilex.piper import camera_recording


@pytest.mark.skipif(shutil.which("ffmpeg") is None, reason="FFmpeg is required for MP4 encoding")
def test_record_video_writes_a_decodable_mp4(tmp_path):
    ok, jpeg = cv2.imencode(".jpg", np.full((48, 64, 3), 110, dtype=np.uint8))
    assert ok
    frame = (jpeg.tobytes(), time.time())

    result = camera_recording.record_video(lambda: frame, 15, tmp_path, 1, Event(), Lock())

    output = Path(result["file_path"])
    assert output.suffix == ".mp4"
    assert result["frames"] == 15
    assert result["unique_source_frames"] == 1
    video = cv2.VideoCapture(str(output))
    try:
        assert video.isOpened()
        assert video.get(cv2.CAP_PROP_FPS) == pytest.approx(15)
        decoded = 0
        while True:
            ok, image = video.read()
            if not ok:
                break
            assert image.shape == (48, 64, 3)
            decoded += 1
        assert decoded == 15
    finally:
        video.release()
    assert list(output.parent.iterdir()) == [output]


def test_cancelled_recording_removes_staged_files(tmp_path):
    cancel = Event()
    directory = tmp_path / "videos"

    def latest():
        if next(directory.glob(".recording-*/frames.mjpeg"), None) is not None:
            cancel.set()
        return b"unused JPEG payload", time.time()

    with patch.object(camera_recording.shutil, "which", return_value="ffmpeg"):
        with pytest.raises(RuntimeError, match="Recording cancelled"):
            camera_recording.record_video(latest, 15, tmp_path, 2, cancel, Lock())

    assert cancel.is_set()
    assert list(directory.iterdir()) == []


@pytest.mark.parametrize(("timeout", "expected_error", "message"), [
    (0, TimeoutError, "Video encoding timed out"),
    (20, RuntimeError, "Video encoding failed: broken input"),
])
def test_encoder_failure_cleans_up_partial_recording(tmp_path, timeout, expected_error, message):
    process = MagicMock()
    process.__enter__.return_value = process
    process.poll.return_value = None
    process.returncode = 1
    process.communicate.return_value = (b"", b"broken input")

    def start_encoder(command, **_kwargs):
        Path(command[-1]).write_bytes(b"partial MP4")
        return process

    frame = (b"synthetic frame for fake encoder", time.time())
    with (
        patch.object(camera_recording.shutil, "which", return_value="ffmpeg"),
        patch.object(camera_recording.subprocess, "Popen", side_effect=start_encoder),
        patch.object(camera_recording, "ENCODE_TIMEOUT_S", timeout),
        pytest.raises(expected_error, match=message),
    ):
        camera_recording.record_video(lambda: frame, 1, tmp_path, 1, Event(), Lock())

    if timeout == 0:
        process.kill.assert_called_once_with()
        process.communicate.assert_called_once_with()
    else:
        process.kill.assert_not_called()
    assert list((tmp_path / "videos").iterdir()) == []


def test_video_quota_preserves_existing_recordings(tmp_path):
    directory = tmp_path / "videos"
    directory.mkdir()
    existing = directory / "rgb_existing.mp4"
    existing.write_bytes(b"old video")

    def encode(_encoder, _source, target, _fps, _frames, _cancel):
        target.write_bytes(b"new video")

    frame = (b"synthetic frame for fake encoder", time.time())
    with (
        patch.object(camera_recording.shutil, "which", return_value="ffmpeg"),
        patch.object(camera_recording, "_encode", side_effect=encode),
        patch.object(camera_recording, "MAX_SAVED_BYTES", 10),
        pytest.raises(RuntimeError, match="available video storage"),
    ):
        camera_recording.record_video(lambda: frame, 1, tmp_path, 1, Event(), Lock())

    assert list(directory.iterdir()) == [existing]
    assert existing.read_bytes() == b"old video"

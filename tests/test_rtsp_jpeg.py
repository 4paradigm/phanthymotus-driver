"""FFmpeg pipe contracts, independent of ROS, RTSP and camera hardware."""

import sys

from common.rtsp_jpeg import camera_process, jpeg_frames


def test_preview_keeps_only_the_last_complete_frame_per_read():
    a, b, c, d = [b"\xff\xd8" + bytes([n]) + b"\xff\xd9" for n in range(4)]
    chunks = [b"noise" + a + b + c[:1], c[1:-1], c[-1:] + d, b""]
    assert list(jpeg_frames(chunks)) == [a, b, c, d]
    assert list(jpeg_frames(chunks, latest_only=True)) == [b, d]


def test_partial_markers_and_truncated_frames():
    frame = b"\xff\xd8ok\xff\xd9"
    chunks = [b"\xff\xd9\xff\xd8lost\xff", frame[1:-1], frame[-1:] + b"\xff\xd8unfinished"]
    for preview in (False, True):
        assert list(jpeg_frames(chunks, latest_only=preview)) == [frame]


def test_process_drains_diagnostics_and_closes_pipes():
    errors = []
    command = [sys.executable, "-c", "import sys; print('diagnostic', file=sys.stderr)"]
    with camera_process(command, stderr=errors.append) as proc:
        assert proc.wait(timeout=5) == 0
    assert errors == ["diagnostic"]
    assert proc.stdout.closed and proc.stderr.closed

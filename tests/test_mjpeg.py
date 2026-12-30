from common.mjpeg import jpeg_frames


def test_pipe_preserves_split_markers_and_can_skip_backlogged_frames():
    a, b, c = (b"\xff\xd8" + data + b"\xff\xd9" for data in (b"a", b"b", b"c"))
    chunks = [b"noise" + a[:1], a[1:] + b + c[:-1], c[-1:]]
    assert list(jpeg_frames(chunks)) == [a, b, c]
    assert list(jpeg_frames(chunks, latest_only=True)) == [b, c]

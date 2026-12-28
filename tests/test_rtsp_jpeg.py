from common.rtsp_jpeg import jpeg_frames


def test_preview_keeps_only_the_last_complete_frame_per_read():
    a, b, c, d = [b"\xff\xd8" + bytes([n]) + b"\xff\xd9" for n in range(4)]
    chunks = [b"noise\xff\xd8lost" + a + b + c[:1], c[1:-1], c[-1:] + d, b""]
    assert list(jpeg_frames(chunks)) == [a, b, c, d]
    assert list(jpeg_frames(chunks, latest_only=True)) == [b, d]

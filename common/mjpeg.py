"""FFmpeg output options and framing for MJPEG image pipes."""

MJPEG_PIPE = ("-threads", "1", "-f", "image2pipe", "-vcodec", "mjpeg", "pipe:1")


def jpeg_frames(chunks, *, latest_only=False):
    """Split image2pipe output, optionally keeping only the newest frame per read."""
    buffer = bytearray()
    find_end = buffer.rfind if latest_only else buffer.find
    for chunk in chunks:
        buffer.extend(chunk)
        while (end := find_end(b"\xff\xd9")) >= 0:
            start = buffer.rfind(b"\xff\xd8", 0, end)
            if start >= 0:
                yield bytes(buffer[start:end + 2])
            del buffer[:end + 2]
        if len(buffer) > 8 * 1024 * 1024:
            del buffer[:-1]  # SOI may straddle reads.

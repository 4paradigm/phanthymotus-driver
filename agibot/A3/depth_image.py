"""A3's ROS depth image encoding for Motus image/depth-zlib."""

import zlib


def compress_depth(message, resize):
    """Pack a full depth frame as 640×480 little-endian uint16 millimetres."""
    import numpy as np

    width, height = int(message.width), int(message.height)
    if message.encoding != "16UC1" or width <= 0 or height <= 0:
        raise ValueError("depth must be a non-empty 16UC1 image")

    step = int(message.step) or width * 2
    raw = bytes(message.data)
    if step < width * 2 or len(raw) < step * height:
        raise ValueError(f"invalid depth layout: {width}×{height}, step={step}, bytes={len(raw)}")

    dtype = ">u2" if message.is_bigendian else "<u2"
    image = np.ndarray((height, width), dtype=dtype, buffer=raw, strides=(step, 2))
    image = resize(image)
    return zlib.compress(image.astype("<u2", copy=False).tobytes(), 1)

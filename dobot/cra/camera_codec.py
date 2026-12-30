"""Convert owned camera buffers into the canvas's JPEG and depth-zlib payloads."""

from __future__ import annotations

from dataclasses import dataclass
from io import BytesIO
import math
from numbers import Real
import zlib


DEPTH_WIDTH, DEPTH_HEIGHT = 640, 480
_DEPTH_FORMATS = {"16UC1": "<u2", "16UC1_BE": ">u2", "32FC1": "<f4"}


@dataclass(frozen=True)
class RawFrame:
    """SDK buffer copied before release. Stride is bytes per row (0 = packed)."""

    data: bytes
    width: int
    height: int
    pixel_format: str
    stride: int = 0
    depth_scale_m: float | None = None
    invalid_values: tuple = ()


@dataclass(frozen=True)
class EncodedFrame:
    data: bytes
    width: int
    height: int
    source_size: tuple[int, int]
    content_xywh: tuple[int, int, int, int]


def _row_stride(frame: RawFrame, bytes_per_pixel: int) -> int:
    packed = frame.width * bytes_per_pixel
    stride = frame.stride or packed
    if stride < packed or len(frame.data) != stride * frame.height:
        raise ValueError("Invalid camera row stride or buffer length")
    return stride


def _yuv_to_rgb(frame: RawFrame, fmt: str):
    """Convert named YUV formats assuming BT.601 limited range."""
    import numpy as np

    w, h = frame.width, frame.height
    packed_422 = fmt in ("yuyv", "uyvy")
    row_bytes = 2 * w if packed_422 else w
    if frame.stride not in (0, row_bytes):
        raise ValueError("Only tightly packed color planes are supported")
    buf = np.frombuffer(frame.data, dtype=np.uint8)
    if w % 2 or (not packed_422 and h % 2):
        raise ValueError("Invalid dimensions for subsampled YUV")
    if packed_422:
        if buf.size != 2 * w * h:
            raise ValueError("Invalid YUV422 length")
        pairs = buf.reshape(h, w // 2, 4)
        y_offset = 0 if fmt == "yuyv" else 1
        y = pairs[:, :, y_offset::2]
        uv = pairs[:, :, 1 - y_offset::2]
    else:
        if buf.size != w * h * 3 // 2:
            raise ValueError("Invalid YUV420 length")
        y = buf[:w * h].reshape(h, w // 2, 2)
        uv = buf[w * h:].reshape(h // 2, w // 2, 2).repeat(2, axis=0)
        if fmt == "nv21":
            uv = uv[:, :, ::-1]

    # One U/V pair per two horizontal pixels. Keep signed headroom through
    # the matrix multiply, then clip each result before converting to uint8.
    c = 298 * (y.astype(np.int32) - 16) + 128
    u = uv[:, :, :1].astype(np.int32) - 128
    v = uv[:, :, 1:].astype(np.int32) - 128
    rgb = np.empty((*y.shape, 3), dtype=np.uint8)
    rgb[..., 0] = ((c + 409 * v) >> 8).clip(0, 255)
    rgb[..., 1] = ((c - 100 * u - 208 * v) >> 8).clip(0, 255)
    rgb[..., 2] = ((c + 516 * u) >> 8).clip(0, 255)
    return rgb.reshape(h, w, 3)


def _jpeg_bytes(frame: RawFrame) -> bytes:
    from PIL import Image

    size = (frame.width, frame.height)
    fmt = frame.pixel_format.lower()
    try:
        if fmt == "jpeg":
            if frame.stride or not frame.data.endswith(b"\xff\xd9"):
                raise ValueError("Invalid JPEG payload")
            # Decode once to reject truncated images, but do not recompress.
            with Image.open(BytesIO(frame.data), formats=("JPEG",)) as image:
                if image.size != size or image.mode != "RGB":
                    raise ValueError("Unexpected color JPEG dimensions or mode")
                image.load()
            return frame.data
        if fmt in ("rgb8", "bgr8"):
            order = "RGB" if fmt == "rgb8" else "BGR"
            image = Image.frombytes("RGB", size, frame.data, "raw", order, _row_stride(frame, 3), 1)
        elif fmt == "rgb8_planar":
            pixels = frame.width * frame.height
            if frame.stride not in (0, frame.width) or len(frame.data) != 3 * pixels:
                raise ValueError("Invalid planar RGB stride or length")
            # The SDK stores three full planes. Map each band without a copy
            # and let Pillow merge them directly into its native RGB layout.
            buf = memoryview(frame.data)
            bands = tuple(Image.frombuffer("L", size, buf[i:i + pixels], "raw", "L", 0, 1)
                          for i in range(0, 3 * pixels, pixels))
            image = Image.merge("RGB", bands)
        elif fmt in ("yuyv", "uyvy", "nv12", "nv21"):
            image = Image.fromarray(_yuv_to_rgb(frame, fmt))
        else:
            raise ValueError("Unsupported color pixel format")
        output = BytesIO()
        image.save(output, format="JPEG", quality=90)
        return output.getvalue()
    except (OSError, Image.DecompressionBombError) as exc:
        raise ValueError("Invalid color image") from exc


def _depth(frame: RawFrame) -> EncodedFrame:
    import numpy as np

    fmt = _DEPTH_FORMATS.get(frame.pixel_format)
    if fmt is None:
        raise ValueError("Unsupported depth pixel format")
    scale = frame.depth_scale_m
    if (not isinstance(scale, Real) or isinstance(scale, bool)
            or not math.isfinite(scale) or scale <= 0):
        raise ValueError("A positive, finite depth scale in metres per unit is required")
    dtype = np.dtype(fmt)
    stride = _row_stride(frame, dtype.itemsize)
    raw = np.ndarray((frame.height, frame.width), dtype=dtype, buffer=frame.data,
                     strides=(stride, dtype.itemsize))

    ratio = min(DEPTH_WIDTH / frame.width, DEPTH_HEIGHT / frame.height)
    w = max(1, int(frame.width * ratio + 0.5))
    h = max(1, int(frame.height * ratio + 0.5))
    left, top = (DEPTH_WIDTH - w) // 2, (DEPTH_HEIGHT - h) // 2
    if raw.shape != (h, w):
        # Sample source pixel centres before scaling to avoid full-resolution
        # float buffers and interpolation across invalid measurements.
        xs = (2 * np.arange(w) + 1) * frame.width // (2 * w)
        ys = (2 * np.arange(h) + 1) * frame.height // (2 * h)
        raw = raw[np.ix_(ys, xs)]

    preview = np.zeros((DEPTH_HEIGHT, DEPTH_WIDTH), dtype="<u2")
    content = preview[top:top + h, left:left + w]
    if dtype.kind == "u" and float(scale) == 0.001 and frame.invalid_values in ((), (0,)):
        # C16 already in millimetres. Assignment also handles big-endian input.
        content[:] = raw
    else:
        with np.errstate(over="ignore", invalid="ignore"):
            mm = raw.astype(np.float64) * (float(scale) * 1000)
        invalid = ~np.isfinite(mm) | (mm < 1) | (mm > 65535)
        for code in frame.invalid_values:
            invalid |= raw == code
        mm[invalid] = 0
        content[:] = np.floor(mm + 0.5)
    return EncodedFrame(zlib.compress(preview, 1), DEPTH_WIDTH, DEPTH_HEIGHT,
                        (frame.width, frame.height), (left, top, w, h))


def encode_frame(channel: str, frame: RawFrame) -> EncodedFrame:
    if (not isinstance(frame.data, bytes) or not isinstance(frame.pixel_format, str)
            or any(type(n) is not int for n in (frame.width, frame.height, frame.stride))
            or frame.width <= 0 or frame.height <= 0 or frame.stride < 0):
        raise ValueError("Invalid camera frame metadata or buffer")
    if channel == "rgb":
        size = (frame.width, frame.height)
        return EncodedFrame(_jpeg_bytes(frame), *size, size, (0, 0, *size))
    if channel == "depth":
        return _depth(frame)
    raise ValueError("Unsupported camera channel")

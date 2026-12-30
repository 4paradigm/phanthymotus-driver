"""Synthetic camera buffers through the two formats consumed by Canvas."""
from dataclasses import replace
from io import BytesIO
import zlib

import numpy as np
from PIL import Image
import pytest

from dobot.cra.camera_codec import RawFrame, encode_frame


def decode_depth(frame):
    out = encode_frame("depth", frame)
    assert (out.width, out.height) == (640, 480)
    assert out.source_size == (frame.width, frame.height)
    raw = zlib.decompress(out.data)
    assert len(raw) == 614400
    return np.frombuffer(raw, dtype="<u2").reshape(480, 640), out.content_xywh


@pytest.mark.parametrize("fmt,first,last", [
    ("rgb8", b"\xff\0\0", b"\0\0\xff"),
    ("bgr8", b"\0\0\xff", b"\xff\0\0"),
])
def test_color_order_and_row_padding(fmt, first, last):
    data = (first * 32 + b"pad!") * 16 + (last * 32 + b"pad!") * 16
    frame = RawFrame(data, 32, 32, fmt, stride=100)
    out = encode_frame("rgb", frame)
    assert (out.width, out.height) == out.source_size == (32, 32)
    assert out.content_xywh == (0, 0, 32, 32)
    with Image.open(BytesIO(out.data)) as image:
        assert image.format == "JPEG" and image.size == (32, 32)
        np.testing.assert_allclose(image.getpixel((8, 5)), (255, 0, 0), atol=5)
        np.testing.assert_allclose(image.getpixel((8, 26)), (0, 0, 255), atol=5)


def test_device_jpeg_is_verified_without_a_second_lossy_encoding():
    buf = BytesIO()
    Image.new("RGB", (35, 23), (0, 255, 0)).save(buf, "JPEG", quality=67)
    frame = RawFrame(buf.getvalue(), 35, 23, "jpeg")
    assert encode_frame("rgb", frame).data == frame.data
    for bad in (replace(frame, width=34), replace(frame, stride=80),
                replace(frame, data=frame.data[:-3]), replace(frame, data=b"bad\xff\xd9")):
        with pytest.raises(ValueError):
            encode_frame("rgb", bad)


def test_planar_jpeg_matches_interleaved_rgb_byte_for_byte():
    # Distinct rows and channels detect a full-plane vs. row-plane mix-up.
    rgb = np.random.default_rng(5).integers(0, 256, (47, 63, 3), dtype=np.uint8)
    expected = encode_frame("rgb", RawFrame(rgb.tobytes(), 63, 47, "rgb8"))
    planes = rgb.transpose(2, 0, 1).tobytes()
    assert encode_frame("rgb", RawFrame(planes, 63, 47, "rgb8_planar", stride=63)) == expected


@pytest.mark.parametrize("fmt", ["rgb8_planar", "yuyv", "uyvy", "nv12", "nv21"])
def test_compact_color_quadrants_stride_and_length(fmt):
    # Red / blue above black / white. The luma endpoints 16 and 235
    # distinguish limited-range BT.601 from full-range JPEG YCbCr.
    if fmt == "rgb8_planar":
        data = b"".join(
            (bytes([red]) * 16 + bytes([blue]) * 16) * 16 + (bytes(16) + b"\xff" * 16) * 16
            for red, blue in [(255, 0), (0, 0), (0, 255)]
        )
    elif fmt in ("yuyv", "uyvy"):
        def block(y, u, v):
            return bytes([y, u, y, v] if fmt == "yuyv" else [u, y, v, y]) * 8
        data = ((block(81, 90, 240) + block(41, 240, 110)) * 16
                + (block(16, 128, 128) + block(235, 128, 128)) * 16)
    else:
        y = ((bytes([81]) * 16 + bytes([41]) * 16) * 16
             + (bytes([16]) * 16 + bytes([235]) * 16) * 16)
        red, blue = ((90, 240), (240, 110)) if fmt == "nv12" else ((240, 90), (110, 240))
        data = y + (bytes(red) * 8 + bytes(blue) * 8) * 8 + bytes([128]) * 256
    frame = RawFrame(data, 32, 32, fmt, stride=64 if fmt in ("yuyv", "uyvy") else 32)
    out = encode_frame("rgb", frame)
    assert out == encode_frame("rgb", replace(frame, stride=0))
    with Image.open(BytesIO(out.data)) as image:
        pixels = np.asarray(image)[8::16, 8::16]
        np.testing.assert_allclose(pixels, [[[255, 0, 0], [0, 0, 255]],
                                            [[0, 0, 0], [255, 255, 255]]], atol=5)
    for bad in (replace(frame, data=data[:-1]), replace(frame, data=data + b"!"),
                replace(frame, stride=frame.stride + 1)):
        with pytest.raises(ValueError):
            encode_frame("rgb", bad)


@pytest.mark.parametrize("fmt,w,h,size", [
    ("yuyv", 3, 4, 24), ("uyvy", 3, 4, 24),
    ("nv12", 3, 4, 18), ("nv21", 4, 3, 18),
    ("yuv422", 4, 4, 32),  # Does not explicitly identify the byte order.
])
def test_reject_ambiguous_or_misaligned_chroma(fmt, w, h, size):
    with pytest.raises(ValueError):
        encode_frame("rgb", RawFrame(bytes(size), w, h, fmt))


def test_native_depth_roundtrips_all_uint16_values_little_endian():
    raw = np.arange(640 * 480, dtype="<u2").reshape(480, 640)
    pixels, rect = decode_depth(RawFrame(raw.tobytes(), 640, 480, "16UC1", depth_scale_m=.001))
    assert rect == (0, 0, 640, 480)
    assert pixels.tobytes() == raw.tobytes()
    assert pixels.ravel()[0x1234:0x1235].tobytes() == b"\x34\x12"


@pytest.mark.parametrize("fmt,dtype", [("16UC1", "<u2"), ("16UC1_BE", ">u2")])
def test_millimetre_depth_matches_canvas_bytes_with_row_padding(fmt, dtype):
    w, h = 1536, 1280
    rows = np.arange(h * (w + 1), dtype=dtype).reshape(h, w + 1)
    frame = RawFrame(rows.tobytes(), w, h, fmt, stride=2 * (w + 1),
                     depth_scale_m=.001, invalid_values=(0,))
    expected = np.zeros((480, 640), dtype="<u2")
    x = ((np.arange(576) + .5) * w / 576).astype(int)
    y = ((np.arange(480) + .5) * h / 480).astype(int)
    expected[:, 32:-32] = rows[np.ix_(y, x)]
    packet = encode_frame("depth", frame)
    assert packet.content_xywh == (32, 0, 576, 480)
    assert packet.data == zlib.compress(expected.tobytes(), 1)
    masked = replace(frame, invalid_values=(0, int(expected[0, 32])))
    expected[expected == expected[0, 32]] = 0
    assert encode_frame("depth", masked).data == zlib.compress(expected.tobytes(), 1)


def test_big_endian_padded_rows_mask_device_codes_before_scaling():
    rows = np.array([[1, 3, 5, 7], [10, 12, 0x1234, 65535], [22, 23, 24, 25]], dtype=">u2")
    data = b"".join(row.tobytes() + b"pad" for row in rows)
    frame = RawFrame(data, 4, 3, "16UC1_BE", stride=11, depth_scale_m=.0005,
                     invalid_values=(23, 65535))
    pixels, rect = decode_depth(frame)
    assert rect == (0, 0, 640, 480)
    expected = [[0, 2, 3, 4], [5, 6, 2330, 0], [11, 0, 12, 13]]
    np.testing.assert_array_equal(pixels[::160, ::160], expected)
    np.testing.assert_array_equal(pixels[159::160, 159::160], expected)


def test_floating_depth_invalid_values_and_overflow_never_wrap():
    raw = np.zeros((480, 640), dtype="<f4")
    raw[0, :12] = [np.nan, np.inf, -np.inf, -1, 0, .99, 1, 42.5, 65535, 65535.5, 65538, 99]
    frame = RawFrame(raw.tobytes(), 640, 480, "32FC1", depth_scale_m=.001,
                     invalid_values=(99,))
    pixels, _ = decode_depth(frame)
    assert pixels[0, :12].tolist() == [0, 0, 0, 0, 0, 0, 1, 43, 65535, 0, 0, 0]


def test_1280x1024_nearest_centres_and_invalid_side_borders():
    y, x = np.ogrid[:1024, :1280]
    raw = (1 + x + 31 * y).astype("<u2")
    pixels, rect = decode_depth(RawFrame(raw.tobytes(), 1280, 1024, "16UC1", depth_scale_m=.001))
    assert rect == (20, 0, 600, 480)
    assert not pixels[:, :20].any() and not pixels[:, 620:].any()
    sy = np.floor((np.arange(480) + .5) * 1024 / 480).astype(int)
    sx = np.floor((np.arange(600) + .5) * 1280 / 600).astype(int)
    np.testing.assert_array_equal(pixels[:, 20:620], raw[np.ix_(sy, sx)])


def test_wide_frame_adds_top_and_bottom_padding():
    frame = RawFrame(b"\xf4\1" * 8, 4, 2, "16UC1", depth_scale_m=.002)
    pixels, rect = decode_depth(frame)
    assert rect == (0, 80, 640, 320)
    assert not pixels[:80].any() and not pixels[-80:].any()
    assert (pixels[80:-80] == 1000).all()


@pytest.mark.parametrize("scale", [None, 0, -1, np.inf, np.nan, True, "0.001"])
def test_depth_requires_explicit_valid_unit(scale):
    with pytest.raises(ValueError, match="scale"):
        encode_frame("depth", RawFrame(b"\0\0", 1, 1, "16UC1", depth_scale_m=scale))


@pytest.mark.parametrize("channel,frame", [
    ("rgb", RawFrame(b"", 0, 1, "rgb8")),
    ("rgb", RawFrame(b"\0\0", 1, 1, "rgb8")),
    ("rgb", RawFrame(b"\0\0", 1, 1, "16UC1")),
    ("infrared", RawFrame(b"\0", 1, 1, "mono8")),
    ("depth", RawFrame(b"\0\0", 1, -1, "16UC1", depth_scale_m=.001)),
    ("depth", RawFrame(b"\0\0", 1, 1, "unknown", depth_scale_m=.001)),
    ("depth", RawFrame(b"\0\0", 2, 1, "16UC1", stride=2, depth_scale_m=.001)),
    ("depth", RawFrame(b"\0" * 614398, 640, 480, "16UC1", depth_scale_m=.001)),
    ("depth", RawFrame(b"\0" * 614402, 640, 480, "16UC1", depth_scale_m=.001)),
])
def test_reject_invalid_frame_or_channel(channel, frame):
    with pytest.raises(ValueError):
        encode_frame(channel, frame)

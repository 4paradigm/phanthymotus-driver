"""Pure-Python ROS 2 CDR (little-endian) encoder/decoder for rosbag2 SQLite3 messages."""

from __future__ import annotations

import struct
from typing import Tuple

CDR_LE_HEADER = b"\x00\x01\x00\x00"


def _pad4(buf: bytearray) -> None:
    rem = (len(buf) - 4) & 3
    if rem:
        buf.extend(b"\x00" * (4 - rem))


def encode_cdr_string(text: str) -> bytes:
    """Serialize std_msgs/msg/String into ROS 2 little-endian CDR."""
    raw = text.encode("utf-8") + b"\x00"
    return CDR_LE_HEADER + struct.pack("<I", len(raw)) + raw


def encode_cdr_compressed_image(
    *,
    sec: int,
    nanosec: int,
    frame_id: str,
    fmt: str,
    data: bytes,
) -> bytes:
    """Serialize sensor_msgs/msg/CompressedImage into ROS 2 little-endian CDR."""
    buf = bytearray(CDR_LE_HEADER)
    buf.extend(struct.pack("<II", int(sec) & 0xFFFFFFFF, int(nanosec) & 0xFFFFFFFF))

    frame_bytes = frame_id.encode("utf-8") + b"\x00"
    _pad4(buf)
    buf.extend(struct.pack("<I", len(frame_bytes)))
    buf.extend(frame_bytes)

    fmt_bytes = fmt.encode("utf-8") + b"\x00"
    _pad4(buf)
    buf.extend(struct.pack("<I", len(fmt_bytes)))
    buf.extend(fmt_bytes)

    _pad4(buf)
    buf.extend(struct.pack("<I", len(data)))
    buf.extend(data)
    return bytes(buf)


class CDRReader:
    """Minimal ROS 2 CDR reader."""

    def __init__(self, raw: bytes) -> None:
        if len(raw) < 4:
            raise ValueError("Truncated CDR buffer")
        self.endian = "<" if raw[1] == 1 else ">"
        self.buf = memoryview(raw)[4:]
        self.pos = 0

    def _align(self, n: int) -> None:
        r = self.pos % n
        if r:
            self.pos += n - r

    def u32(self) -> int:
        self._align(4)
        v = struct.unpack(self.endian + "I", self.buf[self.pos : self.pos + 4])[0]
        self.pos += 4
        return int(v)

    def text(self) -> str:
        n = self.u32()
        b = bytes(self.buf[self.pos : self.pos + n])
        self.pos += n
        return b[:-1].decode("utf-8")

    def bytes_seq(self) -> bytes:
        n = self.u32()
        b = bytes(self.buf[self.pos : self.pos + n])
        self.pos += n
        return b


def decode_cdr_string(raw: bytes) -> str:
    return CDRReader(raw).text()


def decode_cdr_compressed_image(raw: bytes) -> Tuple[int, int, str, str, bytes]:
    r = CDRReader(raw)
    sec, nsec = r.u32(), r.u32()
    frame_id = r.text()
    fmt = r.text()
    payload = r.bytes_seq()
    return sec, nsec, frame_id, fmt, payload

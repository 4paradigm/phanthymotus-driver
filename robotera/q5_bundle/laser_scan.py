"""Read-only Q5 Livox Mid-360 LiDAR card (`sensor/pointcloud`, `motus.scan/1`).

Communicates directly with Q5's built-in Livox Mid-360 over the official
Livox SDK2 UDP protocol (ports 56000 / 56100 / 56300) — zero C++ SDK build,
zero NUC SSH dependency, and zero interference with Q5's EtherCAT interface.

Hardware-verified on Beijing Q5 #010 (`192.168.8.40` Orin <-> `192.168.8.165`
Livox Mid-360 `47MCNAN0039879`, 0.7 ms RTT):
- Auto-discovers the Mid-360 on the Q5 LAN (or connects to a configured
  private IPv4 literal).
- Queries and saves the existing `kKeyLidarPointDataHostIpCfg` (`0x0006`)
  before redirecting point-cloud UDP packets to this host, and restores the
  previous target cleanly on `stop()`.
- Transforms Cartesian 32-bit mm points from `lidar_link` into `base_link`
  using Q5 URDF `lidar_joint` (`xyz=(0.1875, 0.1145, 0.1089)`, `rpy=(0, 0, 0)`),
  slices to the obstacle height band `[z_min_m, z_max_m]`, drops self-hits
  inside `self_filter_box`, projects each 10 Hz window to the nearest obstacle
  per azimuth sector (preserving true 3-D `(x, y, z)` in `base_link`), and
  publishes `motus.scan/1` (`<II` + `<fff * N`) to Domain 42
  `/{ns}/state/laser_scan/points` via `q5_media_bridge`.

Aligned with ``x-humanoid/tianyi2.0/device.py`` (`LaserScanPlugin`) and
``README_dev.md`` § LiDAR Scans (`motus.scan/1`).
"""

from __future__ import annotations

from collections import deque
import copy
import ipaddress
import math
import multiprocessing as mp
import os
import queue
import select
import socket
import struct
import sys
import threading
import time
import zlib

import numpy as np

CARD = "laser_scan"
TYPE = "sensor"

# Official Livox SDK2 protocol constants (from Livox-SDK2 sdk_core/comm/define.h
# and include/livox_lidar_def.h).
LIVOX_SOF = 0xAA
LIVOX_PROTO_VER = 0x00
LIVOX_HEADER_SIZE = 24
LIVOX_ETH_HEADER_SIZE = 36

LIVOX_DETECTION_PORT = 56000
LIVOX_MID360_CMD_PORT = 56100
LIVOX_MID360_POINT_PORT = 56300
LIVOX_DEFAULT_HOST_POINT_PORT = 56301

CMD_LIDAR_SEARCH = 0x0000
CMD_SET_PARAM = 0x0100
CMD_GET_PARAM = 0x0101

CMD_TYPE_REQ = 0x00
CMD_TYPE_ACK = 0x01
SENDER_HOST = 0x00
SENDER_LIDAR = 0x01

KEY_PCL_DATA_TYPE = 0x0000
KEY_POINT_DATA_HOST_IP_CFG = 0x0006
KEY_WORK_MODE = 0x001A
KEY_CUR_WORK_STATE = 0x8006

PCL_TYPE_CARTESIAN_HIGH = 0x01  # int32 x,y,z (mm) + uint8 refl + uint8 tag (14 bytes)
PCL_TYPE_CARTESIAN_LOW = 0x02   # int16 x,y,z (cm) + uint8 refl + uint8 tag (8 bytes)
WORK_MODE_NORMAL = 0x01

MID360_DEV_TYPES = frozenset((9, 35, 41))  # Mid-360, Mid-360s, Mid-360l

# Q5 URDF `resource/q5_model.urdf` `lidar_joint` fixed transform (base_link -> lidar_link).
DEFAULT_MOUNT_XYZ_M = (0.1875, 0.1145, 0.1089)
DEFAULT_MOUNT_RPY_RAD = (0.0, 0.0, 0.0)
DEFAULT_MOUNT_SOURCE = "urdf"
VALID_MOUNT_SOURCES = ("measured", "chassis_sdk", "vendor-spec", "urdf", "unverified")

# Q5 footprint is 582 x 519 mm (front/rear 0.291 m, half_width 0.260 m).
DEFAULT_SELF_FILTER_BOX = {"front": 0.30, "rear": 0.30, "half_width": 0.27}
DEFAULT_PUBLISH_HZ = 10.0
# Livox Mid-360 uses a non-repetitive petal scan; at the full 200k pts/s stream
# (zero-lag subprocess drain), a 250 ms sliding window (~50k raw points across
# 2-3 slices) populates all forward/flank sectors cleanly while keeping
# rotational smear small during obstacle bypass turns.
DEFAULT_INTEGRATION_WINDOW_S = 0.25
DEFAULT_UDP_RCVBUF_BYTES = 262_144  # 256 KiB (~120 ms cap; avoids multi-second FIFO lag)
MAX_PAYLOADS_PER_FLUSH = 320        # ~150 ms of 2,083 pkt/s Mid-360 packets per 10 Hz flush
DEFAULT_Z_MIN_M = 0.05   # base_link z=0 is wheel axis (~8-10 cm above floor)
DEFAULT_Z_MAX_M = 1.65   # Q5 standing height
DEFAULT_MIN_RANGE_M = 0.15
DEFAULT_MAX_RANGE_M = 20.0
# Near-field (< 1.0 m) 2D cell support filter suppresses isolated Livox Mid-360
# flying pixels off dark/sharp obstacle edges without attenuating distant sparse
# obstacles (verified on live Beijing Q5 #010 Mid-360 capture).
DEFAULT_NEAR_SUPPORT_MIN_POINTS = 3
DEFAULT_NEAR_SUPPORT_CELL_M = 0.03
DEFAULT_NEAR_SUPPORT_RANGE_M = 1.0
DEFAULT_SECTOR_COUNT = 720
DEFAULT_BROADCASTS = ("192.168.8.255", "255.255.255.255")

_STREAM_TIMEOUT_S = 3.0
_BACKOFF_SCHEDULE = (1.0, 2.0, 4.0, 8.0)

_DTYPE_HIGH = np.dtype([
    ("x", "<i4"), ("y", "<i4"), ("z", "<i4"), ("refl", "u1"), ("tag", "u1"),
])
_DTYPE_LOW = np.dtype([
    ("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("refl", "u1"), ("tag", "u1"),
])


# ── CRC & Livox SDK2 packet helpers (pure Python, unit-testable offline) ──────

def _make_crc16_table() -> tuple[int, ...]:
    table = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else (c << 1) & 0xFFFF
        table.append(c)
    return tuple(table)


_CRC16_TABLE = _make_crc16_table()


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, check=0x29B1) per Livox-SDK2."""
    crc = 0xFFFF
    for byte in data:
        crc = ((crc << 8) ^ _CRC16_TABLE[((crc >> 8) ^ byte) & 0xFF]) & 0xFFFF
    return crc


def crc32_ieee(data: bytes) -> int:
    """Standard IEEE CRC-32 (check=0xCBF43926) per Livox-SDK2 FastCRC32."""
    return 0 if not data else (zlib.crc32(data) & 0xFFFFFFFF)


def pack_livox_cmd(
    seq: int,
    cmd_id: int,
    payload: bytes = b"",
    *,
    cmd_type: int = CMD_TYPE_REQ,
    sender_type: int = SENDER_HOST,
) -> bytes:
    """Pack one Livox SDK2 control command frame."""
    total_len = LIVOX_HEADER_SIZE + len(payload)
    hdr18 = struct.pack(
        "<BBHIHBB6s",
        LIVOX_SOF,
        LIVOX_PROTO_VER,
        total_len,
        int(seq) & 0xFFFFFFFF,
        int(cmd_id) & 0xFFFF,
        int(cmd_type) & 0xFF,
        int(sender_type) & 0xFF,
        b"\x00" * 6,
    )
    c16 = crc16_ccitt_false(hdr18)
    c32 = crc32_ieee(payload)
    return hdr18 + struct.pack("<HI", c16, c32) + payload


def parse_livox_cmd(raw: bytes) -> dict | None:
    """Validate and unpack one Livox SDK2 control frame, or return None."""
    if not isinstance(raw, (bytes, bytearray)) or len(raw) < LIVOX_HEADER_SIZE:
        return None
    if raw[0] != LIVOX_SOF or raw[1] != LIVOX_PROTO_VER:
        return None
    total_len, seq, cmd_id, cmd_type, sender_type = struct.unpack_from("<HIHBB", raw, 2)
    if total_len < LIVOX_HEADER_SIZE or total_len > len(raw):
        return None
    crc16_pkt, crc32_pkt = struct.unpack_from("<HI", raw, 18)
    if crc16_ccitt_false(raw[:18]) != crc16_pkt:
        return None
    payload = bytes(raw[LIVOX_HEADER_SIZE:total_len])
    if crc32_ieee(payload) != crc32_pkt:
        return None
    return {
        "seq": seq,
        "cmd_id": cmd_id,
        "cmd_type": cmd_type,
        "sender_type": sender_type,
        "payload": payload,
    }


def parse_detection_ack(payload: bytes) -> dict | None:
    """Parse DetectionData payload from a Livox SDK2 discovery (0x0000) ACK."""
    if len(payload) < 24:
        return None
    ret_code, dev_type, sn_raw, ip_bytes, cmd_port = struct.unpack_from("<BB16s4sH", payload, 0)
    if ret_code != 0:
        return None
    sn = sn_raw.split(b"\x00", 1)[0].decode("ascii", errors="replace").strip()
    lidar_ip = ".".join(str(b) for b in ip_bytes)
    return {
        "dev_type": dev_type,
        "sn": sn,
        "lidar_ip": lidar_ip,
        "cmd_port": cmd_port or LIVOX_MID360_CMD_PORT,
    }


def build_get_param_payload(keys: list[int]) -> bytes:
    return struct.pack("<HH" + "H" * len(keys), len(keys), 0, *keys)


def parse_get_param_ack(payload: bytes) -> tuple[int, dict[int, bytes]] | None:
    if len(payload) < 3:
        return None
    ret_code, param_num = struct.unpack_from("<BH", payload, 0)
    values: dict[int, bytes] = {}
    off = 3
    for _ in range(param_num):
        if off + 4 > len(payload):
            break
        key, length = struct.unpack_from("<HH", payload, off)
        off += 4
        if off + length > len(payload):
            break
        values[key] = payload[off : off + length]
        off += length
    return ret_code, values


def build_set_param_payload(kv_pairs: list[tuple[int, bytes]]) -> bytes:
    parts = [struct.pack("<HH", len(kv_pairs), 0)]
    for key, val in kv_pairs:
        parts.append(struct.pack("<HH", key, len(val)))
        parts.append(val)
    return b"".join(parts)


def encode_host_ip_cfg(host_ip: str, host_port: int, lidar_port: int = LIVOX_MID360_POINT_PORT) -> bytes:
    ip_bytes = socket.inet_aton(host_ip)
    return ip_bytes + struct.pack("<HH", int(host_port) & 0xFFFF, int(lidar_port) & 0xFFFF)


def decode_host_ip_cfg(raw: bytes) -> tuple[str, int, int] | None:
    if not isinstance(raw, (bytes, bytearray)) or len(raw) != 8:
        return None
    host_ip = socket.inet_ntoa(bytes(raw[:4]))
    host_port, lidar_port = struct.unpack_from("<HH", raw, 4)
    return host_ip, host_port, lidar_port


def _validate_private_ipv4(ip_str: str) -> str:
    ip_str = str(ip_str or "").strip()
    if not ip_str:
        return ""
    try:
        addr = ipaddress.IPv4Address(ip_str)
    except ValueError as exc:
        raise ValueError(f"laser_scan.lidar_ip must be an IPv4 literal: {ip_str!r}") from exc
    if not (addr.is_private or addr.is_loopback or addr.is_link_local):
        raise ValueError(f"laser_scan.lidar_ip must be private/local: {ip_str!r}")
    return str(addr)


# ── Point-cloud decoding, base_link transform & sector projection ─────────────

def extract_pointcloud_payload(raw: bytes) -> tuple[int, bytes] | None:
    """Fast-path Livox Ethernet header check returning ``(data_type, payload_bytes)``."""
    if not isinstance(raw, (bytes, bytearray, memoryview)) or len(raw) < LIVOX_ETH_HEADER_SIZE:
        return None
    if raw[0] != 0:
        return None
    # Exact LivoxLidarEthernetPacket offsets:
    # 0: version (B), 1: length (H), 3: time_interval (H), 5: dot_num (H),
    # 7: udp_cnt (H), 9: frame_cnt (B), 10: data_type (B)
    pkt_len, _time_interval, dot_num, _udp_cnt, _frame_cnt, data_type = struct.unpack_from(
        "<HHHHBB", raw, 1
    )
    if dot_num <= 0:
        return None
    if data_type == PCL_TYPE_CARTESIAN_HIGH:
        needed = dot_num * _DTYPE_HIGH.itemsize
    elif data_type == PCL_TYPE_CARTESIAN_LOW:
        needed = dot_num * _DTYPE_LOW.itemsize
    else:
        return None
    end = LIVOX_ETH_HEADER_SIZE + needed
    if pkt_len > LIVOX_ETH_HEADER_SIZE and pkt_len < end:
        return None
    if end > len(raw):
        return None
    return data_type, bytes(raw[LIVOX_ETH_HEADER_SIZE:end])


def _decode_payload_buffer(buf: bytes | memoryview, dtype: np.dtype, scale: np.float32) -> np.ndarray:
    if not buf:
        return np.empty((0, 3), dtype=np.float32)
    arr = np.frombuffer(buf, dtype=dtype)
    # Keep normal-confidence primary returns only (spatial bits [1:0]==0,
    # intensity bits [3:2]==0, return-index bits [5:4]==0 -> tag & 0x3F == 0)
    # and drop zero-return sentinel points. Multi-return echoes (tag & 0x30 != 0)
    # produce near-field flying-pixel trails off dark/sharp edges on Mid-360.
    valid = ((arr["tag"] & 0x3F) == 0) & (
        (arr["x"] != 0) | (arr["y"] != 0) | (arr["z"] != 0)
    )
    if not np.any(valid):
        return np.empty((0, 3), dtype=np.float32)
    v = arr[valid]
    pts = np.empty((v.size, 3), dtype=np.float32)
    pts[:, 0] = v["x"]
    pts[:, 1] = v["y"]
    pts[:, 2] = v["z"]
    pts *= scale
    return pts


def decode_pointcloud_batch(raw_high: list[bytes], raw_low: list[bytes]) -> np.ndarray:
    """Vectorized batch decode of raw Mid-360 payloads into one (N, 3) float32 array."""
    parts = []
    if raw_high:
        pts_h = _decode_payload_buffer(b"".join(raw_high), _DTYPE_HIGH, np.float32(1e-3))
        if pts_h.shape[0] > 0:
            parts.append(pts_h)
    if raw_low:
        pts_l = _decode_payload_buffer(b"".join(raw_low), _DTYPE_LOW, np.float32(1e-2))
        if pts_l.shape[0] > 0:
            parts.append(pts_l)
    if not parts:
        return np.empty((0, 3), dtype=np.float32)
    return parts[0] if len(parts) == 1 else np.concatenate(parts, axis=0)


def decode_pointcloud_packet(raw: bytes) -> np.ndarray | None:
    """Decode one Livox Mid-360 UDP point-cloud datagram into (N, 3) float32 metres."""
    extracted = extract_pointcloud_payload(raw)
    if extracted is None:
        return None
    data_type, payload = extracted
    if data_type == PCL_TYPE_CARTESIAN_HIGH:
        return _decode_payload_buffer(payload, _DTYPE_HIGH, np.float32(1e-3))
    return _decode_payload_buffer(payload, _DTYPE_LOW, np.float32(1e-2))


def _rotation_matrix_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float32,
    )


def _thin_by_sector(base: np.ndarray, sector_count: int) -> np.ndarray:
    """Keep only the nearest obstacle point per azimuth sector in base_link."""
    if base.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float32)
    if sector_count and sector_count > 0 and base.shape[0] > 1:
        r2_kept = base[:, 0] * base[:, 0] + base[:, 1] * base[:, 1]
        angles = np.arctan2(base[:, 1], base[:, 0])
        bins = np.floor(((angles + np.pi) / (2.0 * np.pi)) * sector_count).astype(np.int32)
        bins = np.clip(bins, 0, sector_count - 1)
        # Sort by (bin, range^2) so the first occurrence of each bin is the
        # closest obstacle point in that azimuth sector.
        order = np.lexsort((r2_kept, bins))
        bins_sorted = bins[order]
        first = np.empty(bins_sorted.shape[0], dtype=bool)
        first[0] = True
        first[1:] = bins_sorted[1:] != bins_sorted[:-1]
        base = base[order[first]]
    return np.ascontiguousarray(base, dtype=np.float32)


def _filter_near_isolated(
    base: np.ndarray,
    *,
    range_m: float,
    cell_m: float,
    min_points: int,
) -> np.ndarray:
    """Drop isolated near-field flying pixels lacking local 2D cell support.

    Within ``range_m`` of ``base_link`` origin, solid obstacles return dense
    clusters on a Mid-360 even inside one 100 ms slice, whereas grazing/bloom
    strays appear as 1-2 isolated points that would otherwise dominate the
    per-sector minimum. Points at ``>= range_m`` are kept untouched.
    """
    if base.shape[0] == 0 or min_points <= 1 or range_m <= 0.0 or cell_m <= 0.0:
        return base
    r2 = base[:, 0] * base[:, 0] + base[:, 1] * base[:, 1]
    near = r2 < (range_m * range_m)
    if not np.any(near):
        return base
    near_pts = base[near]
    gx = np.floor(near_pts[:, 0] / cell_m).astype(np.int64).view(np.uint64)
    gy = np.floor(near_pts[:, 1] / cell_m).astype(np.int64).view(np.uint64)
    keys = (gx << np.uint64(32)) | (gy & np.uint64(0xFFFFFFFF))
    _, inv, counts = np.unique(keys, return_inverse=True, return_counts=True)
    keep_near = counts[inv] >= min_points
    if np.all(keep_near):
        return base
    keep = np.ones(base.shape[0], dtype=bool)
    keep[near] = keep_near
    return base[keep]


def transform_and_filter_points(
    pts_lidar: np.ndarray,
    mount_xyz: tuple[float, float, float],
    mount_rpy: tuple[float, float, float],
    *,
    z_min_m: float = DEFAULT_Z_MIN_M,
    z_max_m: float = DEFAULT_Z_MAX_M,
    min_range_m: float = DEFAULT_MIN_RANGE_M,
    max_range_m: float = DEFAULT_MAX_RANGE_M,
    self_filter_box: dict | None = None,
    sector_count: int = DEFAULT_SECTOR_COUNT,
    near_support_min_points: int = 1,
    near_support_cell_m: float = DEFAULT_NEAR_SUPPORT_CELL_M,
    near_support_range_m: float = DEFAULT_NEAR_SUPPORT_RANGE_M,
) -> np.ndarray:
    """Transform `lidar_link` points into `base_link`, filter floor/self/noise, and project."""
    if pts_lidar is None or pts_lidar.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    pts = np.asarray(pts_lidar, dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] != 3:
        return np.empty((0, 3), dtype=np.float32)

    finite = np.all(np.isfinite(pts), axis=1)
    if not np.all(finite):
        pts = pts[finite]
    if pts.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float32)

    # Apply min_range_m in lidar_link (where optical blind-zone halo returns
    # occur around the Mid-360 dome) before offsetting to base_link.
    if min_range_m > 0.0:
        lidar_r2 = (
            pts[:, 0] * pts[:, 0]
            + pts[:, 1] * pts[:, 1]
            + pts[:, 2] * pts[:, 2]
        )
        pts = pts[lidar_r2 >= min_range_m * min_range_m]
        if pts.shape[0] == 0:
            return np.empty((0, 3), dtype=np.float32)

    rot = _rotation_matrix_rpy(*mount_rpy)
    trans = np.asarray(mount_xyz, dtype=np.float32)
    base = pts @ rot.T + trans

    z = base[:, 2]
    x = base[:, 0]
    y = base[:, 1]
    r2 = x * x + y * y
    mask = (
        (z >= z_min_m)
        & (z <= z_max_m)
        & (r2 <= max_range_m * max_range_m)
    )
    if self_filter_box:
        front = float(self_filter_box.get("front", 0.0))
        rear = float(self_filter_box.get("rear", 0.0))
        half_w = float(self_filter_box.get("half_width", 0.0))
        inside_self = (
            (x >= -rear) & (x <= front) & (y >= -half_w) & (y <= half_w)
        )
        mask &= ~inside_self

    base = base[mask]
    base = _filter_near_isolated(
        base,
        range_m=near_support_range_m,
        cell_m=near_support_cell_m,
        min_points=near_support_min_points,
    )
    return _thin_by_sector(base, sector_count)


def pack_pointcloud(pts_xyz: np.ndarray) -> bytes:
    """Pack (N, 3) float32 base_link points into motus.scan/1 binary envelope."""
    arr = np.ascontiguousarray(pts_xyz, dtype="<f4")
    if arr.ndim != 2 or arr.shape[1] != 3:
        arr = np.empty((0, 3), dtype="<f4")
    return struct.pack("<II", 12, int(arr.shape[0])) + arr.tobytes()


def _detect_local_ip(target_ip: str, port: int = LIVOX_MID360_CMD_PORT) -> str:
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect((target_ip, port))
        return probe.getsockname()[0]
    finally:
        probe.close()


# ── Standalone zero-GIL Mid-360 worker (shared by subprocess & thread modes) ─

def _open_udp_data_socket(host_ip: str, host_point_port_cfg: int) -> tuple[socket.socket, int]:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, DEFAULT_UDP_RCVBUF_BYTES)
        except OSError:
            pass
        try:
            sock.bind((host_ip, host_point_port_cfg))
        except OSError:
            sock.bind((host_ip, 0))
        return sock, sock.getsockname()[1]
    except Exception:
        sock.close()
        raise


def _discover_mid360_udp(
    cmd_sock: socket.socket,
    next_seq,
    explicit_ip: str,
    broadcasts: tuple[str, ...],
    detection_port: int,
) -> dict | None:
    pkt = pack_livox_cmd(next_seq(), CMD_LIDAR_SEARCH)
    targets = [(explicit_ip, detection_port)] if explicit_ip else [(b, detection_port) for b in broadcasts]
    for target in targets:
        try:
            cmd_sock.sendto(pkt, target)
        except OSError:
            continue
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        cmd_sock.settimeout(max(0.05, deadline - time.monotonic()))
        try:
            raw, _addr = cmd_sock.recvfrom(2048)
        except (socket.timeout, OSError):
            break
        frame = parse_livox_cmd(raw)
        if not frame or frame["cmd_id"] != CMD_LIDAR_SEARCH or frame["cmd_type"] != CMD_TYPE_ACK:
            continue
        info = parse_detection_ack(frame["payload"])
        if info is None or info["dev_type"] not in MID360_DEV_TYPES:
            continue
        if explicit_ip and info["lidar_ip"] != explicit_ip:
            continue
        return info
    return None


def _query_host_point_cfg_udp(
    cmd_sock: socket.socket,
    next_seq,
    lidar_ip: str,
    cmd_port: int,
) -> bytes | None:
    payload = build_get_param_payload([KEY_POINT_DATA_HOST_IP_CFG])
    pkt = pack_livox_cmd(next_seq(), CMD_GET_PARAM, payload)
    cmd_sock.settimeout(1.0)
    cmd_sock.sendto(pkt, (lidar_ip, cmd_port))
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        cmd_sock.settimeout(max(0.05, deadline - time.monotonic()))
        try:
            raw, addr = cmd_sock.recvfrom(2048)
        except (socket.timeout, OSError):
            break
        if addr[0] != lidar_ip:
            continue
        frame = parse_livox_cmd(raw)
        if not frame or frame["cmd_id"] != CMD_GET_PARAM or frame["cmd_type"] != CMD_TYPE_ACK:
            continue
        parsed = parse_get_param_ack(frame["payload"])
        if parsed is None:
            continue
        ret_code, kvs = parsed
        if ret_code == 0 and KEY_POINT_DATA_HOST_IP_CFG in kvs and len(kvs[KEY_POINT_DATA_HOST_IP_CFG]) == 8:
            return kvs[KEY_POINT_DATA_HOST_IP_CFG]
    return None


def _send_set_param_udp(
    cmd_sock: socket.socket,
    next_seq,
    lidar_ip: str,
    cmd_port: int,
    kv_pairs: list[tuple[int, bytes]],
) -> bool:
    payload = build_set_param_payload(kv_pairs)
    pkt = pack_livox_cmd(next_seq(), CMD_SET_PARAM, payload)
    cmd_sock.sendto(pkt, (lidar_ip, cmd_port))
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        cmd_sock.settimeout(max(0.05, deadline - time.monotonic()))
        try:
            raw, addr = cmd_sock.recvfrom(2048)
        except (socket.timeout, OSError):
            break
        if addr[0] != lidar_ip:
            continue
        frame = parse_livox_cmd(raw)
        if not frame or frame["cmd_id"] != CMD_SET_PARAM or frame["cmd_type"] != CMD_TYPE_ACK:
            continue
        return len(frame["payload"]) >= 1 and frame["payload"][0] == 0
    return False


def _integrate_slice(
    merged: np.ndarray,
    scan_window: deque[tuple[float, np.ndarray]],
    *,
    ts: float,
    mount_xyz: tuple[float, float, float],
    mount_rpy: tuple[float, float, float],
    z_min_m: float,
    z_max_m: float,
    min_range_m: float,
    max_range_m: float,
    self_filter_box: dict,
    sector_count: int,
    near_support_min_points: int,
    near_support_cell_m: float,
    near_support_range_m: float,
    integration_window_s: float,
) -> np.ndarray:
    slice_pts = transform_and_filter_points(
        merged,
        mount_xyz,
        mount_rpy,
        z_min_m=z_min_m,
        z_max_m=z_max_m,
        min_range_m=min_range_m,
        max_range_m=max_range_m,
        self_filter_box=self_filter_box,
        sector_count=sector_count,
        near_support_min_points=near_support_min_points,
        near_support_cell_m=near_support_cell_m,
        near_support_range_m=near_support_range_m,
    )
    if integration_window_s <= 0.0:
        return slice_pts
    while scan_window and (
        ts - scan_window[0][0] > integration_window_s
        or ts < scan_window[0][0]
    ):
        scan_window.popleft()
    if slice_pts.shape[0] > 0:
        scan_window.append((ts, slice_pts))
    if not scan_window:
        return np.empty((0, 3), dtype=np.float32)
    if len(scan_window) == 1:
        return scan_window[0][1]
    return _thin_by_sector(np.concatenate([pts for _, pts in scan_window], axis=0), sector_count)


def _run_lidar_worker(
    cfg: dict,
    stop_event,
    *,
    on_scan,
    on_state,
    poll_cmd=None,
) -> None:
    """Zero-lag Mid-360 UDP reader + batch decoder loop (thread or subprocess)."""
    seq = 0

    def next_seq() -> int:
        nonlocal seq
        seq = (seq + 1) & 0xFFFFFFFF
        return seq

    explicit_ip = str(cfg["lidar_ip"])
    broadcasts = tuple(cfg["broadcasts"])
    host_point_port_cfg = int(cfg["host_point_port"])
    detection_port = int(cfg["detection_port"])
    publish_hz = float(cfg["publish_hz"])
    window_s = 1.0 / publish_hz
    integration_window_s = float(cfg["integration_window_s"])
    mount_xyz = tuple(cfg["mount_xyz"])
    mount_rpy = tuple(cfg["mount_rpy"])
    z_min_m = float(cfg["z_min_m"])
    z_max_m = float(cfg["z_max_m"])
    min_range_m = float(cfg["min_range_m"])
    max_range_m = float(cfg["max_range_m"])
    sector_count = int(cfg["sector_count"])
    self_filter_box = dict(cfg["self_filter_box"])
    near_support_min_points = int(cfg["near_support_min_points"])
    near_support_cell_m = float(cfg["near_support_cell_m"])
    near_support_range_m = float(cfg["near_support_range_m"])

    scan_window: deque[tuple[float, np.ndarray]] = deque()
    saved_host_cfg_raw: bytes | None = None
    active_lidar_ip = ""
    active_cmd_port = LIVOX_MID360_CMD_PORT
    backoff_idx = 0

    while not stop_event.is_set():
        cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        data_sock = None
        try:
            cmd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            cmd_sock.bind(("0.0.0.0", 0))
            dev = _discover_mid360_udp(cmd_sock, next_seq, explicit_ip, broadcasts, detection_port)
            if dev is None:
                on_state({
                    "lidar_connected": False,
                    "last_error": "Livox Mid-360 not discovered on LAN",
                })
                wait_s = _BACKOFF_SCHEDULE[min(backoff_idx, len(_BACKOFF_SCHEDULE) - 1)]
                backoff_idx += 1
                stop_event.wait(wait_s)
                continue

            lidar_ip = dev["lidar_ip"]
            cmd_port = dev["cmd_port"]
            host_ip = _detect_local_ip(lidar_ip, cmd_port)
            data_sock, host_port = _open_udp_data_socket(host_ip, host_point_port_cfg)

            prev_cfg = _query_host_point_cfg_udp(cmd_sock, next_seq, lidar_ip, cmd_port)
            if prev_cfg is not None:
                prev_decoded = decode_host_ip_cfg(prev_cfg)
                if prev_decoded and prev_decoded[:2] != (host_ip, host_port):
                    if saved_host_cfg_raw is None:
                        saved_host_cfg_raw = prev_cfg

            ok = _send_set_param_udp(
                cmd_sock,
                next_seq,
                lidar_ip,
                cmd_port,
                [
                    (KEY_PCL_DATA_TYPE, bytes([PCL_TYPE_CARTESIAN_HIGH])),
                    (KEY_POINT_DATA_HOST_IP_CFG, encode_host_ip_cfg(host_ip, host_port, LIVOX_MID360_POINT_PORT)),
                    (KEY_WORK_MODE, bytes([WORK_MODE_NORMAL])),
                ],
            )
            if not ok:
                on_state({
                    "lidar_connected": False,
                    "last_error": f"Livox Mid-360 ({lidar_ip}) rejected stream setup",
                })
                wait_s = _BACKOFF_SCHEDULE[min(backoff_idx, len(_BACKOFF_SCHEDULE) - 1)]
                backoff_idx += 1
                stop_event.wait(wait_s)
                continue

            backoff_idx = 0
            active_lidar_ip = lidar_ip
            active_cmd_port = cmd_port
            scan_window.clear()
            on_state({
                "lidar_connected": True,
                "active_lidar_ip": lidar_ip,
                "active_cmd_port": cmd_port,
                "lidar_sn": dev["sn"],
                "active_host_ip": host_ip,
                "active_host_port": host_port,
                "last_error": "",
            })
            print(
                f"[laser_scan] connected Livox Mid-360 sn={dev['sn']} "
                f"{lidar_ip}:{cmd_port} -> {host_ip}:{host_port} (pid={os.getpid()})",
                flush=True,
            )

            data_sock.setblocking(False)
            raw_high: list[bytes] = []
            raw_low: list[bytes] = []
            batch_pkts = 0
            dropped_stale = 0
            next_flush = time.monotonic() + window_s
            last_rx = time.monotonic()

            while not stop_event.is_set():
                if poll_cmd is not None:
                    while True:
                        cmd = poll_cmd()
                        if cmd is None:
                            break
                        if cmd[0] == "z_band":
                            z_min_m, z_max_m = float(cmd[1]), float(cmd[2])
                            scan_window.clear()

                wait_s = max(0.001, min(0.02, next_flush - time.monotonic()))
                try:
                    readable, _, _ = select.select([data_sock], [], [], wait_s)
                except (OSError, ValueError):
                    break

                now = time.monotonic()
                recv_err = False
                if readable:
                    for _ in range(256):
                        try:
                            raw, addr = data_sock.recvfrom(4096)
                        except BlockingIOError:
                            break
                        except OSError as exc:
                            on_state({"last_error": f"UDP receive error: {exc}"})
                            recv_err = True
                            break
                        if addr[0] != lidar_ip:
                            continue
                        extracted = extract_pointcloud_payload(raw)
                        if extracted is None:
                            continue
                        last_rx = now
                        batch_pkts += 1
                        dtype_id, payload = extracted
                        if dtype_id == PCL_TYPE_CARTESIAN_HIGH:
                            raw_high.append(payload)
                        else:
                            raw_low.append(payload)
                    if len(raw_high) > MAX_PAYLOADS_PER_FLUSH:
                        dropped_stale += len(raw_high) - MAX_PAYLOADS_PER_FLUSH
                        raw_high = raw_high[-MAX_PAYLOADS_PER_FLUSH:]
                    if len(raw_low) > MAX_PAYLOADS_PER_FLUSH:
                        dropped_stale += len(raw_low) - MAX_PAYLOADS_PER_FLUSH
                        raw_low = raw_low[-MAX_PAYLOADS_PER_FLUSH:]
                if recv_err:
                    break

                now = time.monotonic()
                if now >= next_flush:
                    if batch_pkts > 0:
                        merged = decode_pointcloud_batch(raw_high, raw_low)
                        raw_high.clear()
                        raw_low.clear()
                        filtered = _integrate_slice(
                            merged,
                            scan_window,
                            ts=now,
                            mount_xyz=mount_xyz,
                            mount_rpy=mount_rpy,
                            z_min_m=z_min_m,
                            z_max_m=z_max_m,
                            min_range_m=min_range_m,
                            max_range_m=max_range_m,
                            self_filter_box=self_filter_box,
                            sector_count=sector_count,
                            near_support_min_points=near_support_min_points,
                            near_support_cell_m=near_support_cell_m,
                            near_support_range_m=near_support_range_m,
                            integration_window_s=integration_window_s,
                        )
                        packed = pack_pointcloud(filtered)
                        on_scan(packed, int(filtered.shape[0]), batch_pkts, dropped_stale)
                        batch_pkts = 0
                        dropped_stale = 0
                    next_flush = now + window_s

                if now - last_rx >= _STREAM_TIMEOUT_S:
                    scan_window.clear()
                    on_state({
                        "lidar_connected": False,
                        "last_error": f"Livox Mid-360 ({lidar_ip}) stream timed out",
                    })
                    break
        except Exception as exc:
            on_state({
                "lidar_connected": False,
                "last_error": str(exc),
            })
            stop_event.wait(_BACKOFF_SCHEDULE[min(backoff_idx, len(_BACKOFF_SCHEDULE) - 1)])
            backoff_idx += 1
        finally:
            if data_sock is not None:
                try:
                    data_sock.close()
                except Exception:
                    pass
            try:
                cmd_sock.close()
            except Exception:
                pass

    # Restore original host_point_ipcfg politely before exiting.
    if saved_host_cfg_raw and active_lidar_ip:
        saved = saved_host_cfg_raw
        decoded = decode_host_ip_cfg(saved)
        if decoded is not None:
            hip, hp, lp = decoded
            saved = encode_host_ip_cfg(hip, hp, lp or LIVOX_MID360_POINT_PORT)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            restored = _send_set_param_udp(
                sock, next_seq, active_lidar_ip, active_cmd_port, [(KEY_POINT_DATA_HOST_IP_CFG, saved)]
            )
            if not restored:
                msg = f"failed to restore Mid-360 ({active_lidar_ip}) original host_point_ipcfg (no ACK)"
                print(f"[laser_scan] {msg}", flush=True)
                on_state({"restore_error": msg})
        except Exception as exc:
            msg = f"failed to restore Mid-360 ({active_lidar_ip}) original host_point_ipcfg: {exc}"
            print(f"[laser_scan] {msg}", flush=True)
            on_state({"restore_error": msg})
        finally:
            sock.close()
    on_state({"lidar_connected": False})


def _run_lidar_subprocess(cfg: dict, cmd_q, scan_q, state_q, stop_ev) -> None:
    """Subprocess entry point: isolates 2,083 pkt/s Mid-360 UDP drain from main.py GIL."""
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except ImportError as exc:
        sys.stderr.write(f"[laser_scan] logsafe unavailable ({exc}); stdout unprotected\n")

    def on_scan(packed: bytes, pts_count: int, batch_pkts: int, dropped_stale: int) -> None:
        item = (packed, pts_count, batch_pkts, dropped_stale)
        try:
            scan_q.put_nowait(item)
            return
        except queue.Full:
            pass
        try:
            scan_q.get_nowait()
        except queue.Empty:
            pass
        try:
            scan_q.put_nowait(item)
        except queue.Full:
            pass

    def on_state(update: dict) -> None:
        try:
            state_q.put_nowait(update)
        except queue.Full:
            pass

    def poll_cmd():
        try:
            return cmd_q.get_nowait()
        except queue.Empty:
            return None

    try:
        _run_lidar_worker(cfg, stop_ev, on_scan=on_scan, on_state=on_state, poll_cmd=poll_cmd)
    except KeyboardInterrupt:
        pass


# ── Plugin ────────────────────────────────────────────────────────────────────

class Plugin:
    """Livox Mid-360 obstacle scan card emitting `motus.scan/1` (`sensor/pointcloud`)."""

    def __init__(self, plugin_config, namespace, executor, client, *, use_subprocess: bool | None = None):
        del executor
        cfg = dict(plugin_config or {})
        self._client = client
        self._namespace = namespace
        self._topic = f"/{namespace}/state/laser_scan/points"
        # Isolate the 2,083 pkt/s Mid-360 UDP reader from main.py's rclpy GIL
        # in production Linux containers, while allowing in-process thread mode
        # when loaded dynamically in offline tests or explicitly requested.
        if use_subprocess is None:
            raw_sub = cfg.get("use_subprocess")
            if isinstance(raw_sub, bool):
                self._use_subprocess = raw_sub
            else:
                self._use_subprocess = (os.name != "nt" and __name__ == "laser_scan")
        else:
            self._use_subprocess = bool(use_subprocess)

        self._lidar_ip_cfg = _validate_private_ipv4(cfg.get("lidar_ip", ""))
        broadcasts = cfg.get("discovery_broadcasts", DEFAULT_BROADCASTS)
        self._broadcasts = tuple(str(b).strip() for b in (broadcasts or DEFAULT_BROADCASTS) if str(b).strip())
        self._host_point_port_cfg = int(cfg.get("host_point_port", LIVOX_DEFAULT_HOST_POINT_PORT))

        raw_hz = float(cfg.get("publish_hz", DEFAULT_PUBLISH_HZ))
        if not math.isfinite(raw_hz) or not 0.5 <= raw_hz <= 20.0:
            raise ValueError("laser_scan.publish_hz must be in [0.5, 20.0]")
        self._publish_hz = raw_hz

        raw_win = cfg.get("integration_window_s", DEFAULT_INTEGRATION_WINDOW_S)
        if isinstance(raw_win, bool) or not isinstance(raw_win, (int, float)):
            raise ValueError("laser_scan.integration_window_s must be in [0.0, 1.0]")
        win_s = float(raw_win)
        if not math.isfinite(win_s) or not 0.0 <= win_s <= 1.0:
            raise ValueError("laser_scan.integration_window_s must be in [0.0, 1.0]")
        self._integration_window_s = win_s
        self._scan_window: deque[tuple[float, np.ndarray]] = deque()

        raw_xyz = cfg.get("mount_xyz_m", DEFAULT_MOUNT_XYZ_M)
        raw_rpy = cfg.get("mount_rpy_rad", DEFAULT_MOUNT_RPY_RAD)
        if len(raw_xyz) != 3 or len(raw_rpy) != 3:
            raise ValueError("laser_scan mount_xyz_m and mount_rpy_rad must have 3 elements")
        self._mount_xyz = tuple(float(v) for v in raw_xyz)
        self._mount_rpy = tuple(float(v) for v in raw_rpy)
        if not all(math.isfinite(v) for v in (*self._mount_xyz, *self._mount_rpy)):
            raise ValueError("laser_scan mount coordinates must be finite")

        mount_source = str(cfg.get("mount_source", DEFAULT_MOUNT_SOURCE))
        if mount_source not in VALID_MOUNT_SOURCES:
            raise ValueError(f"laser_scan.mount_source must be one of {VALID_MOUNT_SOURCES}")
        self._mount_source = mount_source

        self._z_min_m = float(cfg.get("z_min_m", DEFAULT_Z_MIN_M))
        self._z_max_m = float(cfg.get("z_max_m", DEFAULT_Z_MAX_M))
        if not (math.isfinite(self._z_min_m) and math.isfinite(self._z_max_m) and self._z_min_m < self._z_max_m):
            raise ValueError("laser_scan z_min_m must be less than z_max_m")
        self._min_range_m = max(0.05, float(cfg.get("min_range_m", DEFAULT_MIN_RANGE_M)))
        self._max_range_m = max(self._min_range_m + 0.1, float(cfg.get("max_range_m", DEFAULT_MAX_RANGE_M)))
        self._sector_count = max(0, int(cfg.get("sector_count", DEFAULT_SECTOR_COUNT)))

        raw_ns_min = cfg.get("near_support_min_points", DEFAULT_NEAR_SUPPORT_MIN_POINTS)
        if isinstance(raw_ns_min, bool) or not isinstance(raw_ns_min, int) or not 1 <= raw_ns_min <= 20:
            raise ValueError("laser_scan.near_support_min_points must be an integer in [1, 20]")
        self._near_support_min_points = raw_ns_min

        raw_ns_cell = cfg.get("near_support_cell_m", DEFAULT_NEAR_SUPPORT_CELL_M)
        if isinstance(raw_ns_cell, bool) or not isinstance(raw_ns_cell, (int, float)):
            raise ValueError("laser_scan.near_support_cell_m must be in (0.0, 0.5]")
        ns_cell = float(raw_ns_cell)
        if not math.isfinite(ns_cell) or not 0.0 < ns_cell <= 0.5:
            raise ValueError("laser_scan.near_support_cell_m must be in (0.0, 0.5]")
        self._near_support_cell_m = ns_cell

        raw_ns_range = cfg.get("near_support_range_m", DEFAULT_NEAR_SUPPORT_RANGE_M)
        if isinstance(raw_ns_range, bool) or not isinstance(raw_ns_range, (int, float)):
            raise ValueError("laser_scan.near_support_range_m must be in [0.0, 5.0]")
        ns_range = float(raw_ns_range)
        if not math.isfinite(ns_range) or not 0.0 <= ns_range <= 5.0:
            raise ValueError("laser_scan.near_support_range_m must be in [0.0, 5.0]")
        self._near_support_range_m = ns_range

        box = dict(DEFAULT_SELF_FILTER_BOX)
        if isinstance(cfg.get("self_filter_box"), dict):
            for key in ("front", "rear", "half_width"):
                if key in cfg["self_filter_box"]:
                    val = float(cfg["self_filter_box"][key])
                    if not math.isfinite(val) or val < 0:
                        raise ValueError(f"laser_scan.self_filter_box.{key} must be non-negative")
                    box[key] = val
        self._self_filter_box = box

        self._lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self._running = False
        self._stop_event = None
        self._thread: threading.Thread | None = None
        self._proc = None
        self._cmd_q = None
        self._scan_q = None
        self._state_q = None
        self._seq = 0

        # Active device / restore state
        self._lidar_connected = False
        self._active_lidar_ip = ""
        self._active_cmd_port = LIVOX_MID360_CMD_PORT
        self._lidar_sn = ""
        self._active_host_ip = ""
        self._active_host_port = 0

        # Telemetry
        self._packets_received = 0
        self._dropped_stale_packets = 0
        self._scans_published = 0
        self._last_points_count = 0
        self._last_scan_mono: float | None = None
        self._publish_errors = 0
        self._restore_errors = 0
        self._last_error = ""

    def _scan_interface(self) -> dict:
        # Published points are already transformed into base_link using
        # self._mount_xyz / self._mount_rpy, so report an identity residual
        # mount_to_base preserving provenance (README_dev § LiDAR Scans).
        return {
            "schema": "motus.scan/1",
            "points_topic": self._topic,
            "frame_id": "base_link",
            "mount_to_base": {
                "x": 0.0,
                "y": 0.0,
                "yaw": 0.0,
                "source": self._mount_source,
            },
            "self_filter_box": dict(self._self_filter_box),
            "rate_hz": self._publish_hz,
        }

    def _topic_out(self) -> list[dict]:
        return [{
            "topic": self._topic,
            "format": "sensor/pointcloud",
            "desc": "base_link 坐标系障碍物点云（Livox Mid-360，motus.scan/1）",
        }]

    def get_tool(self) -> dict:
        config_props = {
            "lidar_ip": {
                "type": "string",
                "default": self._lidar_ip_cfg,
                "description": "Livox Mid-360 私有 IPv4 地址；留空则自动局域网发现。",
            },
            "z_min_m": {
                "type": "number",
                "default": self._z_min_m,
                "description": "base_link 障碍物高度切片下界（米，过滤地面）。",
            },
            "z_max_m": {
                "type": "number",
                "default": self._z_max_m,
                "description": "base_link 障碍物高度切片上界（米，过滤天花板）。",
            },
        }
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": (
                f"Q5 Livox Mid-360 激光雷达点云（{self._publish_hz:g} Hz，"
                f"base_link 障碍物切片 {self._z_min_m:g}~{self._z_max_m:g} m，"
                "motus.scan/1，sensor/pointcloud），可直接连接 ActuCore navi 避障融合。"
            ),
            "configSchema": {"type": "object", "properties": config_props},
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info", "config"]},
                    "lidar_ip": {"type": "string"},
                    "z_min_m": {"type": "number"},
                    "z_max_m": {"type": "number"},
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "连接 Livox Mid-360 并开始发布障碍物点云"},
                    "stop": {"params": [], "description": "停止采集并恢复雷达原主机指向"},
                    "info": {"params": [], "description": "查看雷达连接状态与 scan_interface 声明"},
                    "config": {"params": ["lidar_ip", "z_min_m", "z_max_m"], "description": "配置雷达 IP 或障碍物高度切片"},
                },
            },
            "topic_out": self._topic_out(),
        }

    def _apply_state_update(self, update: dict) -> None:
        with self._lock:
            if "lidar_connected" in update:
                self._lidar_connected = bool(update["lidar_connected"])
            if "active_lidar_ip" in update:
                self._active_lidar_ip = str(update["active_lidar_ip"])
            if "active_cmd_port" in update:
                self._active_cmd_port = int(update["active_cmd_port"])
            if "lidar_sn" in update:
                self._lidar_sn = str(update["lidar_sn"])
            if "active_host_ip" in update:
                self._active_host_ip = str(update["active_host_ip"])
            if "active_host_port" in update:
                self._active_host_port = int(update["active_host_port"])
            if "last_error" in update:
                self._last_error = str(update["last_error"])
            if "restore_error" in update:
                self._restore_errors += 1
                self._last_error = str(update["restore_error"])

    def _emit_packed_scan(
        self,
        packed: bytes,
        pts_count: int,
        batch_pkts: int = 0,
        dropped_stale: int = 0,
    ) -> None:
        if batch_pkts or dropped_stale:
            with self._lock:
                self._packets_received += int(batch_pkts)
                self._dropped_stale_packets += int(dropped_stale)
        publisher = getattr(self._client, "publish_laser_scan", None)
        if not callable(publisher):
            with self._lock:
                self._publish_errors += 1
                self._last_error = "q5_media_bridge unavailable for laser_scan"
            return
        try:
            ok = publisher(packed)
            if ok is False:
                raise RuntimeError("q5_media_bridge rejected laser_scan frame")
            with self._lock:
                self._scans_published += 1
                self._last_points_count = int(pts_count)
                self._last_scan_mono = time.monotonic()
                self._last_error = ""
        except Exception as exc:
            with self._lock:
                self._publish_errors += 1
                self._last_error = str(exc)

    def _publish_scan_window(self, chunks: list[np.ndarray], *, now_mono: float | None = None) -> None:
        if chunks:
            merged = np.concatenate(chunks, axis=0)
        else:
            merged = np.empty((0, 3), dtype=np.float32)
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            z_min, z_max = self._z_min_m, self._z_max_m
        slice_pts = transform_and_filter_points(
            merged,
            self._mount_xyz,
            self._mount_rpy,
            z_min_m=z_min,
            z_max_m=z_max,
            min_range_m=self._min_range_m,
            max_range_m=self._max_range_m,
            self_filter_box=self._self_filter_box,
            sector_count=self._sector_count,
            near_support_min_points=self._near_support_min_points,
            near_support_cell_m=self._near_support_cell_m,
            near_support_range_m=self._near_support_range_m,
        )
        if self._integration_window_s > 0.0:
            with self._lock:
                if (z_min, z_max) == (self._z_min_m, self._z_max_m):
                    while self._scan_window and (
                        ts - self._scan_window[0][0] > self._integration_window_s
                        or ts < self._scan_window[0][0]
                    ):
                        self._scan_window.popleft()
                    if slice_pts.shape[0] > 0:
                        self._scan_window.append((ts, slice_pts))
                    window_slices = [pts for _, pts in self._scan_window]
                else:
                    window_slices = [slice_pts] if slice_pts.shape[0] > 0 else []
            if not window_slices:
                filtered = np.empty((0, 3), dtype=np.float32)
            elif len(window_slices) == 1:
                filtered = window_slices[0]
            else:
                filtered = _thin_by_sector(np.concatenate(window_slices, axis=0), self._sector_count)
        else:
            filtered = slice_pts
        self._emit_packed_scan(pack_pointcloud(filtered), int(filtered.shape[0]))

    def _worker_cfg(self) -> dict:
        with self._lock:
            return {
                "lidar_ip": self._lidar_ip_cfg,
                "broadcasts": self._broadcasts,
                "host_point_port": self._host_point_port_cfg,
                "detection_port": LIVOX_DETECTION_PORT,
                "publish_hz": self._publish_hz,
                "integration_window_s": self._integration_window_s,
                "mount_xyz": self._mount_xyz,
                "mount_rpy": self._mount_rpy,
                "z_min_m": self._z_min_m,
                "z_max_m": self._z_max_m,
                "min_range_m": self._min_range_m,
                "max_range_m": self._max_range_m,
                "sector_count": self._sector_count,
                "self_filter_box": dict(self._self_filter_box),
                "near_support_min_points": self._near_support_min_points,
                "near_support_cell_m": self._near_support_cell_m,
                "near_support_range_m": self._near_support_range_m,
            }

    def _relay_loop(self, proc, scan_q, state_q, stop_ev) -> None:
        while not stop_ev.is_set() or proc.is_alive():
            while True:
                try:
                    update = state_q.get_nowait()
                except queue.Empty:
                    break
                except Exception:
                    break
                self._apply_state_update(update)

            try:
                item = scan_q.get(timeout=0.05)
            except queue.Empty:
                if not proc.is_alive() and not stop_ev.is_set():
                    self._apply_state_update({
                        "lidar_connected": False,
                        "last_error": f"laser_scan subprocess exited unexpectedly (code={proc.exitcode})",
                    })
                    break
                continue
            except Exception:
                break
            packed, pts_count, batch_pkts, dropped_stale = item
            self._emit_packed_scan(packed, pts_count, batch_pkts, dropped_stale)

        while True:
            try:
                self._apply_state_update(state_q.get_nowait())
            except Exception:
                break

    def start(self):
        with self._lifecycle_lock:
            if self._running and (
                (self._proc is not None and self._proc.is_alive())
                or (self._thread is not None and self._thread.is_alive())
            ):
                return
            worker_cfg = self._worker_cfg()
            self._running = True
            if self._use_subprocess:
                ctx = mp.get_context("spawn")
                stop_ev = ctx.Event()
                cmd_q = ctx.Queue(maxsize=16)
                scan_q = ctx.Queue(maxsize=2)
                state_q = ctx.Queue(maxsize=32)
                proc = ctx.Process(
                    target=_run_lidar_subprocess,
                    args=(worker_cfg, cmd_q, scan_q, state_q, stop_ev),
                    name="q5_laser_scan_worker",
                    daemon=True,
                )
                proc.start()
                self._stop_event = stop_ev
                self._cmd_q = cmd_q
                self._scan_q = scan_q
                self._state_q = state_q
                self._proc = proc
                self._thread = threading.Thread(
                    target=self._relay_loop,
                    args=(proc, scan_q, state_q, stop_ev),
                    name="q5_laser_scan_relay",
                    daemon=True,
                )
                self._thread.start()
            else:
                stop_ev = threading.Event()
                cmd_q = queue.Queue(maxsize=16)
                self._stop_event = stop_ev
                self._cmd_q = cmd_q
                self._proc = None

                def poll_cmd():
                    try:
                        return cmd_q.get_nowait()
                    except queue.Empty:
                        return None

                self._thread = threading.Thread(
                    target=_run_lidar_worker,
                    args=(worker_cfg, stop_ev),
                    kwargs={
                        "on_scan": self._emit_packed_scan,
                        "on_state": self._apply_state_update,
                        "poll_cmd": poll_cmd,
                    },
                    name="q5_laser_scan",
                    daemon=True,
                )
                self._thread.start()

    def stop(self):
        with self._lifecycle_lock:
            stop_ev = self._stop_event
            proc = self._proc
            thread = self._thread
            cmd_q = self._cmd_q
            scan_q = self._scan_q
            state_q = self._state_q
            self._running = False
            self._stop_event = None
            self._proc = None
            self._thread = None
            self._cmd_q = None
            self._scan_q = None
            self._state_q = None
        if stop_ev is not None:
            stop_ev.set()
        if proc is not None:
            proc.join(timeout=3.5)
            if proc.is_alive():
                proc.terminate()
                proc.join(timeout=1.5)
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=3.0)
        for q in (cmd_q, scan_q, state_q):
            if q is not None and hasattr(q, "close"):
                try:
                    q.close()
                except Exception:
                    pass
        with self._lock:
            self._scan_window.clear()
            self._lidar_connected = False

    def _configure(self, args: dict) -> None:
        unknown = set(args) - {"lidar_ip", "z_min_m", "z_max_m", "instance_id"}
        if unknown:
            raise ValueError(f"unsupported laser_scan config keys: {sorted(unknown)}")
        new_ip = self._lidar_ip_cfg
        if "lidar_ip" in args:
            new_ip = _validate_private_ipv4(args["lidar_ip"])
        new_z_min = self._z_min_m
        new_z_max = self._z_max_m
        if "z_min_m" in args:
            val = args["z_min_m"]
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
                raise ValueError("laser_scan.z_min_m must be finite")
            new_z_min = float(val)
        if "z_max_m" in args:
            val = args["z_max_m"]
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
                raise ValueError("laser_scan.z_max_m must be finite")
            new_z_max = float(val)
        if not new_z_min < new_z_max:
            raise ValueError("laser_scan.z_min_m must be less than z_max_m")

        ip_changed = False
        z_changed = False
        cmd_q = None
        with self._lock:
            ip_changed = new_ip != self._lidar_ip_cfg
            z_changed = (new_z_min != self._z_min_m) or (new_z_max != self._z_max_m)
            self._lidar_ip_cfg = new_ip
            self._z_min_m = new_z_min
            self._z_max_m = new_z_max
            if ip_changed or z_changed:
                self._scan_window.clear()
            cmd_q = self._cmd_q
        if ip_changed and self._running:
            self.stop()
            self.start()
        elif z_changed and cmd_q is not None:
            try:
                cmd_q.put_nowait(("z_band", new_z_min, new_z_max))
            except Exception:
                pass

    def dispatch(self, action, args):
        if action == "start":
            self.start()
        elif action == "stop":
            self.stop()
        elif action == "config":
            self._configure(args or {})
        elif action != "info":
            return None

        with self._lock:
            last_scan_age_ms = (
                max(0, int((time.monotonic() - self._last_scan_mono) * 1000))
                if self._last_scan_mono is not None else None
            )
            worker_pid = self._proc.pid if (self._proc is not None and self._proc.is_alive()) else None
            return {
                "state": "running" if self._running else "idle",
                "worker_mode": "subprocess" if self._use_subprocess else "thread",
                "worker_pid": worker_pid,
                "topic_out": self._topic_out(),
                "scan_interface": copy.deepcopy(self._scan_interface()),
                "lidar_connected": self._lidar_connected,
                "lidar_ip": self._active_lidar_ip or self._lidar_ip_cfg,
                "lidar_sn": self._lidar_sn,
                "host_ip": self._active_host_ip,
                "host_port": self._active_host_port,
                "mount_urdf_xyz_m": list(self._mount_xyz),
                "mount_urdf_rpy_rad": list(self._mount_rpy),
                "z_band_m": [self._z_min_m, self._z_max_m],
                "sector_count": self._sector_count,
                "integration_window_s": self._integration_window_s,
                "near_support": {
                    "min_points": self._near_support_min_points,
                    "cell_m": self._near_support_cell_m,
                    "range_m": self._near_support_range_m,
                },
                "packets_received": self._packets_received,
                "dropped_stale_packets": self._dropped_stale_packets,
                "scans_published": self._scans_published,
                "last_points_count": self._last_points_count,
                "last_scan_age_ms": last_scan_age_ms,
                "publish_errors": self._publish_errors,
                "restore_errors": self._restore_errors,
                "last_error": self._last_error,
            }


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)

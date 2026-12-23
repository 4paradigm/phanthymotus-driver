"""Loopback binary UDP client for Kuavo 5-W high-rate arm servoing.

Talks to `host/arm_fast_bridge.py` on 127.0.0.1 to bypass single-threaded
`rosbridge_websocket` JSON serialization on the 50-100+ Hz control hot path.
When the host fast bridge is not running, `alive` stays False and callers
seamlessly fall back to `rosbridge_client`.
"""
from __future__ import annotations

import math
import socket
import struct
import threading
import time

CMD_MAGIC = b'KARM'
SEN_MAGIC = b'KSEN'
PROTOCOL_VERSION = 1
FLAG_HAS_VELOCITY = 1
ARM_DOF = 14
SENSOR_DOF = 20
ARM_JOINT_OFFSET = 4

CMD_STRUCT = struct.Struct('<4sHHIQ14d14d')
SEN_STRUCT = struct.Struct('<4sHHQ20d20d')

DEFAULT_CMD_PORT = 15751
DEFAULT_SEN_PORT = 15752
DEFAULT_ALIVE_TIMEOUT_S = 1.0


def encode_cmd_packet(seq: int, pos_deg, vel_deg_s=None, stamp_ns: int | None = None) -> bytes:
    """Pack a 14-DoF arm command (deg + optional deg/s) into a 244-byte KARM packet."""
    if len(pos_deg) != ARM_DOF:
        raise ValueError(f'expected {ARM_DOF} positions, got {len(pos_deg)}')
    pos = [float(v) for v in pos_deg]
    if not all(math.isfinite(v) for v in pos):
        raise ValueError('non-finite arm position')
    flags = 0
    if vel_deg_s is not None:
        if len(vel_deg_s) != ARM_DOF:
            raise ValueError(f'expected {ARM_DOF} velocities, got {len(vel_deg_s)}')
        vel = [float(v) for v in vel_deg_s]
        if not all(math.isfinite(v) for v in vel):
            raise ValueError('non-finite arm velocity')
        flags |= FLAG_HAS_VELOCITY
    else:
        vel = [0.0] * ARM_DOF
    ts = time.time_ns() if stamp_ns is None else int(stamp_ns)
    return CMD_STRUCT.pack(CMD_MAGIC, PROTOCOL_VERSION, flags, int(seq) & 0xFFFFFFFF, ts, *pos, *vel)


def decode_sensor_packet(data: bytes):
    """Decode a 336-byte KSEN UDP packet into (stamp_ns, joint_q[20], joint_v[20])."""
    if len(data) != SEN_STRUCT.size:
        raise ValueError(f'invalid KSEN packet size: {len(data)}')
    fields = SEN_STRUCT.unpack(data)
    magic, version, dof, stamp_ns = fields[:4]
    if magic != SEN_MAGIC or version != PROTOCOL_VERSION or dof != SENSOR_DOF:
        raise ValueError('invalid KSEN header')
    q = fields[4:4 + SENSOR_DOF]
    v = fields[4 + SENSOR_DOF:4 + 2 * SENSOR_DOF]
    if not all(math.isfinite(x) for x in q) or not all(math.isfinite(x) for x in v):
        raise ValueError('non-finite KSEN values')
    return stamp_ns, q, v


class ArmFastBridgeClient:
    """Zero-JSON loopback UDP transport for `/kuavo_arm_traj` and `/sensors_data_raw`."""

    def __init__(
        self,
        *,
        host: str = '127.0.0.1',
        cmd_port: int = DEFAULT_CMD_PORT,
        sensor_port: int = DEFAULT_SEN_PORT,
        alive_timeout_s: float = DEFAULT_ALIVE_TIMEOUT_S,
        bind_sensor: bool = True,
    ):
        self._host = host
        self._cmd_addr = (host, int(cmd_port))
        self._sensor_port = int(sensor_port)
        self._alive_timeout_s = float(alive_timeout_s)
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._seq = 0
        self._last_rx_mono = 0.0
        self._last_stamp_ns = 0
        self._last_q: tuple[float, ...] | None = None
        self._last_v: tuple[float, ...] | None = None
        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock = None
        self._thread = None

        if bind_sensor:
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind((host, self._sensor_port))
                sock.settimeout(0.2)
                self._rx_sock = sock
                self._thread = threading.Thread(target=self._rx_loop, daemon=True, name='kuavo-arm-fast-rx')
                self._thread.start()
            except OSError:
                # Port already bound (e.g. unit test / secondary instance): stay gracefully inactive.
                self._rx_sock = None

    @property
    def alive(self) -> bool:
        with self._lock:
            return self._last_rx_mono > 0.0 and (time.monotonic() - self._last_rx_mono) <= self._alive_timeout_s

    def latest_arm_rad(self, max_age_s: float = 0.3) -> list[float] | None:
        with self._lock:
            if self._last_q is None or self._last_rx_mono <= 0.0:
                return None
            if (time.monotonic() - self._last_rx_mono) > max_age_s:
                return None
            return list(self._last_q[ARM_JOINT_OFFSET:ARM_JOINT_OFFSET + ARM_DOF])

    def publish_arm_deg(self, pos_deg, vel_deg_s=None) -> bool:
        if not self.alive:
            return False
        with self._lock:
            self._seq += 1
            seq = self._seq
        pkt = encode_cmd_packet(seq, pos_deg, vel_deg_s=vel_deg_s)
        try:
            self._tx_sock.sendto(pkt, self._cmd_addr)
            return True
        except OSError:
            return False

    def _rx_loop(self) -> None:
        sock = self._rx_sock
        while not self._closed.is_set() and sock is not None:
            try:
                data, _addr = sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                stamp_ns, q, v = decode_sensor_packet(data)
            except ValueError:
                continue
            now = time.monotonic()
            with self._lock:
                self._last_rx_mono = now
                self._last_stamp_ns = stamp_ns
                self._last_q = q
                self._last_v = v

    def close(self) -> None:
        self._closed.set()
        if self._rx_sock is not None:
            try:
                self._rx_sock.close()
            except OSError:
                pass
            self._rx_sock = None
        try:
            self._tx_sock.close()
        except OSError:
            pass
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)

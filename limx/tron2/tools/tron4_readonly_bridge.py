#!/usr/bin/env python3
"""Strictly read-only ROS 2 Foxy -> TCP bridge for TRON2 body node (10.192.1.4).

Design guarantees:
- STRICTLY READ-ONLY: only creates ROS 2 subscriptions (never publishes, never modifies
  factory RealSense align_depth, mrosbridger, FastDDS config, or Tron2_ros2.py).
- IDLE-SAFE (NEAR-ZERO IDLE CPU): dynamically subscribes to the 6 high-bandwidth
  RealSense RGB/Depth topics ONLY while at least one TCP client has requested
  `mode=stream`, and destroys those subscriptions + clears buffers as soon as 0
  stream clients remain. Telemetry callbacks also early-return when 0 TCP clients
  are connected, preventing idle CPU burn on 10.192.1.4.
- SAME-SOURCE RGB <-> DEPTH SYNC (< 40 ms): buffers recent 30 Hz RGB & Depth frames per
  camera and emits hardware-timestamp-paired (RGB JPEG + 640x480 INTER_NEAREST u16 mm
  zlib depth) packets at 15 Hz, skipping any all-invalid (all 0 or 65535) depth frame.
- 100 Hz BODY TELEMETRY & FIRMWARE IK TARGETS: forwards /joint_states, /joint_command,
  /gripper_state, /gripper_command, /left_arm/ee_pose[_cmd], /right_arm/ee_pose[_cmd]
  at 30 Hz plus camera_info (with proportionally scaled K for resized D405 depth) and
  depth_to_color extrinsics.

Wire protocol (TCP, default 0.0.0.0:19400):
- Client -> Server (newline-delimited JSON commands):
    {"cmd": "mode", "mode": "stream" | "telemetry"}
    {"cmd": "ping"}
- Server -> Client (binary framed packets):
    Header: >4sBBBBIQ  (magic=b"RUA1", msg_type:u8, cam_id:u8, flags:u8, reserved:u8, payload_len:u32, bridge_ts_ns:u64)
      * msg_type=1: UTF-8 JSON metadata (camera_info, extrinsics, bridge stats)
      * msg_type=2: UTF-8 JSON telemetry (16-axis joint_states/command, grippers, dual ee_pose/_cmd)
      * msg_type=3: Paired RGB+Depth frame for cam_id (0=head, 1=left_wrist, 2=right_wrist):
          Subheader: >QQHHII  (rgb_stamp_ns:u64, depth_stamp_ns:u64, rgb_w:u16, rgb_h:u16, rgb_len:u32, depth_len:u32)
          Body: rgb_jpeg_bytes + depth_zlib_bytes
      * msg_type=4: UTF-8 JSON pong / heartbeat
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import logging
import signal
import socket
import struct
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple
import zlib

LOG = logging.getLogger('tron4_readonly_bridge')

WIRE_MAGIC = b'RUA1'
PACKET_HEADER = struct.Struct('>4sBBBBIQ')      # 20 bytes
CAMERA_PAIR_HEADER = struct.Struct('>QQHHII')   # 28 bytes

MSG_META = 1
MSG_TELEMETRY = 2
MSG_CAMERA_PAIR = 3
MSG_PONG = 4

DEPTH_TARGET_W = 640
DEPTH_TARGET_H = 480
DEPTH_EXPECTED_BYTES = DEPTH_TARGET_W * DEPTH_TARGET_H * 2  # 614,400 bytes

CAMERA_SPECS: Tuple[Dict[str, Any], ...] = (
    {
        'cam_id': 0,
        'name': 'head',
        'rs_name': 'top',
        'serial_number': '262822305529',
        'rgb_topic': '/camera/top/color/image_raw/compressed',
        'depth_topic': '/camera/top/depth/image_rect_raw',
        'rgb_info_topic': '/camera/top/color/camera_info',
        'depth_info_topic': '/camera/top/depth/camera_info',
        'extrinsics_topic': '/camera/top/extrinsics/depth_to_color',
        'rgb_frame_id': 'tron2_head_camera',
        'depth_frame_id': 'top_depth_optical_frame',
    },
    {
        'cam_id': 1,
        'name': 'left_wrist',
        'rs_name': 'left',
        'serial_number': '262422274532',
        'rgb_topic': '/camera/left/color/image_rect_raw/compressed',
        'depth_topic': '/camera/left/depth/image_rect_raw',
        'rgb_info_topic': '/camera/left/color/camera_info',
        'depth_info_topic': '/camera/left/depth/camera_info',
        'extrinsics_topic': '/camera/left/extrinsics/depth_to_color',
        'rgb_frame_id': 'tron2_left_wrist_camera',
        'depth_frame_id': 'left_depth_optical_frame',
    },
    {
        'cam_id': 2,
        'name': 'right_wrist',
        'rs_name': 'right',
        'serial_number': '262422271706',
        'rgb_topic': '/camera/right/color/image_rect_raw/compressed',
        'depth_topic': '/camera/right/depth/image_rect_raw',
        'rgb_info_topic': '/camera/right/color/camera_info',
        'depth_info_topic': '/camera/right/depth/camera_info',
        'extrinsics_topic': '/camera/right/extrinsics/depth_to_color',
        'rgb_frame_id': 'tron2_right_wrist_camera',
        'depth_frame_id': 'right_depth_optical_frame',
    },
)


def _stamp_to_ns(stamp: Any) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _align4(pos: int) -> int:
    r = pos & 3
    return pos + (4 - r) if r else pos


def _decode_cdr_compressed_image(raw: bytes) -> Optional[Tuple[int, bytes]]:
    """Zero-copy CDR decoder for sensor_msgs/msg/CompressedImage -> (stamp_ns, jpeg_bytes)."""
    if len(raw) < 24:
        return None
    endian = '<' if raw[1] == 1 else '>'
    mv = memoryview(raw)[4:]
    n = len(mv)
    sec, nsec = struct.unpack_from(endian + 'iI', mv, 0)
    pos = 8
    if pos + 4 > n:
        return None
    slen = struct.unpack_from(endian + 'I', mv, pos)[0]
    pos = _align4(pos + 4 + slen)
    if pos + 4 > n:
        return None
    flen = struct.unpack_from(endian + 'I', mv, pos)[0]
    pos = _align4(pos + 4 + flen)
    if pos + 4 > n:
        return None
    dlen = struct.unpack_from(endian + 'I', mv, pos)[0]
    pos += 4
    if pos + dlen > n:
        return None
    return int(sec) * 1_000_000_000 + int(nsec), bytes(mv[pos : pos + dlen])


def _decode_cdr_image_16uc1(raw: bytes) -> Optional[Tuple[int, int, int, bytes]]:
    """Zero-copy CDR decoder for sensor_msgs/msg/Image (16UC1) -> (stamp_ns, width, height, raw_bytes)."""
    if len(raw) < 36:
        return None
    endian = '<' if raw[1] == 1 else '>'
    mv = memoryview(raw)[4:]
    n = len(mv)
    sec, nsec = struct.unpack_from(endian + 'iI', mv, 0)
    pos = 8
    if pos + 4 > n:
        return None
    slen = struct.unpack_from(endian + 'I', mv, pos)[0]
    pos = _align4(pos + 4 + slen)
    if pos + 8 > n:
        return None
    height, width = struct.unpack_from(endian + 'II', mv, pos)
    pos += 8
    if pos + 4 > n:
        return None
    elen = struct.unpack_from(endian + 'I', mv, pos)[0]
    pos += 4
    if pos + elen > n or elen == 0:
        return None
    enc = bytes(mv[pos : pos + elen - 1]).decode('ascii', errors='ignore')
    if enc != '16UC1':
        return None
    pos += elen
    if pos + 1 > n:
        return None
    pos = _align4(pos + 1)
    if pos + 8 > n:
        return None
    _step, dlen = struct.unpack_from(endian + 'II', mv, pos)
    pos += 8
    if dlen != width * height * 2 or pos + dlen > n:
        return None
    return int(sec) * 1_000_000_000 + int(nsec), int(width), int(height), bytes(mv[pos : pos + dlen])


def _parse_jpeg_dims(data: bytes) -> Tuple[int, int]:
    n = len(data)
    if n < 4 or data[0] != 0xFF or data[1] != 0xD8:
        return (0, 0)
    pos = 2
    while pos < n - 2:
        if data[pos] != 0xFF:
            return (0, 0)
        while pos < n and data[pos] == 0xFF:
            pos += 1
        if pos >= n:
            break
        marker = data[pos]
        pos += 1
        if marker in (0xD8, 0xD9, 0x00) or 0xD0 <= marker <= 0xD7:
            continue
        if pos + 2 > n:
            break
        length = (data[pos] << 8) | data[pos + 1]
        if length < 2 or pos + length > n:
            break
        if marker in (0xC0, 0xC1, 0xC2) and length >= 8:
            h = (data[pos + 3] << 8) | data[pos + 4]
            w = (data[pos + 5] << 8) | data[pos + 6]
            return (w, h)
        if marker == 0xDA:
            break
        pos += length
    return (0, 0)


def scale_camera_matrix(k_9: List[float], src_w: int, src_h: int, dst_w: int, dst_h: int) -> List[float]:
    if len(k_9) != 9 or src_w <= 0 or src_h <= 0:
        return list(k_9)
    sx = float(dst_w) / float(src_w)
    sy = float(dst_h) / float(src_h)
    k = [float(v) for v in k_9]
    return [
        k[0] * sx, k[1] * sx, k[2] * sx,
        k[3] * sy, k[4] * sy, k[5] * sy,
        k[6], k[7], k[8],
    ]


def _pack_packet(msg_type: int, payload: bytes, *, cam_id: int = 0, flags: int = 0, ts_ns: Optional[int] = None) -> bytes:
    stamp = time.time_ns() if ts_ns is None else int(ts_ns)
    return PACKET_HEADER.pack(WIRE_MAGIC, msg_type, cam_id, flags, 0, len(payload), stamp) + payload


def select_camera_pair(
    d_buf: List[Tuple[int, int, int, int, int, bytes]],
    r_buf: List[Tuple[int, int, int, int, int, bytes]],
    *,
    last_sent_depth_seq: int,
    last_sent_rgb_seq: int,
    now_ns: int,
    max_age_ns: int = 1_000_000_000,
    max_skew_ns: int = 22_000_000,
) -> Optional[Tuple[Tuple[int, int, int, int, int, bytes], Tuple[int, int, int, int, int, bytes]]]:
    """Select one fresh, unused (depth, rgb) pair strictly within max_skew_ns.

    Distinguishes receive freshness (index 2: recv_ns vs now_ns) from capture
    timestamp pairing (index 1: capture_stamp_ns). Rejects stale capture
    timestamps (when in epoch clock domain) as well as stale/reused/out-of-tol frames.
    """
    WALL_EPOCH_MIN_NS = 1_577_836_800_000_000_000  # 2020-01-01T00:00:00Z

    def _capture_fresh(cap_ns: int, recv_ns: int) -> bool:
        if cap_ns <= 0:
            return False
        if cap_ns >= WALL_EPOCH_MIN_NS:
            # Wall-clock epoch capture timestamp: strictly enforce freshness (50ms future tolerance, never >60s old).
            return (
                -50_000_000 <= (recv_ns - cap_ns) <= max_age_ns
                and -50_000_000 <= (now_ns - cap_ns) <= max_age_ns
            )
        # Non-wall-clock monotonic/hardware sensor clock domain: receive freshness is already bounded.
        return True

    fresh_depths = [
        d for d in d_buf
        if d[0] > last_sent_depth_seq and 0 <= (now_ns - d[2]) < max_age_ns and _capture_fresh(d[1], d[2])
    ]
    fresh_rgbs = [
        r for r in r_buf
        if r[0] > last_sent_rgb_seq and 0 <= (now_ns - r[2]) < max_age_ns and _capture_fresh(r[1], r[2])
    ]
    if not fresh_depths or not fresh_rgbs:
        return None
    for d_cand in reversed(fresh_depths[-3:]):
        best_r = min(fresh_rgbs, key=lambda r: abs(r[1] - d_cand[1]))
        if abs(best_r[1] - d_cand[1]) <= max_skew_ns:
            return d_cand, best_r
    return None


class ClientConnection:
    """Single TCP client with bounded non-blocking send queue."""

    def __init__(self, conn: socket.socket, addr: Tuple[str, int]) -> None:
        self.conn = conn
        self.addr = addr
        self.mode = 'telemetry'
        self.alive = True
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._queue: Deque[bytes] = deque(maxlen=96)
        self.dropped = 0
        self.sent_packets = 0
        self._tx_thread = threading.Thread(target=self._tx_loop, name=f'bridge_tx_{addr[1]}', daemon=True)
        self._rx_thread = threading.Thread(target=self._rx_loop, name=f'bridge_rx_{addr[1]}', daemon=True)

    def start(self) -> None:
        self.conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.conn.settimeout(2.0)
        self._tx_thread.start()
        self._rx_thread.start()

    def enqueue(self, packet: bytes) -> None:
        if not self.alive:
            return
        with self._cond:
            if len(self._queue) >= self._queue.maxlen:
                self._queue.popleft()
                self.dropped += 1
            self._queue.append(packet)
            self._cond.notify()

    def close(self) -> None:
        with self._cond:
            self.alive = False
            self._cond.notify_all()
        try:
            self.conn.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.conn.close()
        except OSError:
            pass

    def _tx_loop(self) -> None:
        while self.alive:
            with self._cond:
                while self.alive and not self._queue:
                    self._cond.wait(timeout=1.0)
                if not self.alive:
                    break
                pkt = self._queue.popleft()
            try:
                self.conn.sendall(pkt)
                self.sent_packets += 1
            except OSError:
                self.close()
                break

    def _rx_loop(self) -> None:
        buf = bytearray()
        while self.alive:
            try:
                chunk = self.conn.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                break
            buf.extend(chunk)
            while b'\n' in buf:
                line, _, rest = buf.partition(b'\n')
                buf = bytearray(rest)
                self._handle_cmd(line)
        self.close()

    def _handle_cmd(self, raw_line: bytes) -> None:
        try:
            msg = json.loads(raw_line.decode('utf-8'))
        except Exception:
            return
        if not isinstance(msg, dict):
            return
        cmd = msg.get('cmd')
        if cmd == 'mode':
            new_mode = str(msg.get('mode') or '').strip().lower()
            if new_mode in ('telemetry', 'stream'):
                if new_mode != self.mode:
                    LOG.info('Client %s switched mode: %s -> %s', self.addr, self.mode, new_mode)
                self.mode = new_mode
        elif cmd == 'ping':
            pong = json.dumps({'pong': True, 'mode': self.mode, 'bridge_ts_ns': time.time_ns()}).encode('utf-8')
            self.enqueue(_pack_packet(MSG_PONG, pong))


def _run_bridge_node(args: argparse.Namespace) -> None:
    import cv2
    import numpy as np
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from realsense2_camera_msgs.msg import Extrinsics
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState

    class Tron4ReadOnlyBridgeNode(Node):
        """Subscribes read-only to TRON2 RealSense RGB/Depth + camera_info/extrinsics + 100 Hz body state.

        Idle-safe: camera RGB/Depth subscriptions are dynamically created only while
        at least one TCP client requests `mode=stream`, and destroyed when 0 stream
        clients remain.
        """

        def __init__(self, *, camera_hz: float = 15.0, telemetry_hz: float = 30.0) -> None:
            super().__init__('rua_readonly_vla_bridge')
            self.camera_hz = float(camera_hz)
            self.telemetry_hz = float(telemetry_hz)

            self._lock = threading.Lock()
            self._clients_lock = threading.Lock()
            self._clients: List[ClientConnection] = []
            self._stopping = threading.Event()
            self._stream_active = False
            self._any_clients_active = False
            self._camera_subs: List[Any] = []

            self._rgb_buf: Dict[str, Deque[Tuple[int, int, int, int, int, bytes]]] = {
                spec['name']: deque(maxlen=8) for spec in CAMERA_SPECS
            }
            self._depth_buf: Dict[str, Deque[Tuple[int, int, int, int, int, bytes]]] = {
                spec['name']: deque(maxlen=8) for spec in CAMERA_SPECS
            }
            self._rgb_seq: Dict[str, int] = {spec['name']: 0 for spec in CAMERA_SPECS}
            self._depth_seq: Dict[str, int] = {spec['name']: 0 for spec in CAMERA_SPECS}
            self._last_sent_depth_seq: Dict[str, int] = {spec['name']: 0 for spec in CAMERA_SPECS}
            self._last_sent_rgb_seq: Dict[str, int] = {spec['name']: 0 for spec in CAMERA_SPECS}

            self._rgb_info: Dict[str, Dict[str, Any]] = {}
            self._depth_info: Dict[str, Dict[str, Any]] = {}
            self._extrinsics: Dict[str, Dict[str, Any]] = {}
            self._info_subs: Dict[Tuple[str, str], Any] = {}

            self._telemetry: Dict[str, Any] = {
                'joint_states': None,
                'joint_command': None,
                'gripper_state': None,
                'gripper_command': None,
                'left_ee_pose': None,
                'left_ee_pose_cmd': None,
                'right_ee_pose': None,
                'right_ee_pose_cmd': None,
            }
            self._stats: Dict[str, Any] = {
                'started_at': time.time(),
                'bad_depth_skipped': {spec['name']: 0 for spec in CAMERA_SPECS},
                'pairs_emitted': {spec['name']: 0 for spec in CAMERA_SPECS},
                'telemetry_emitted': 0,
                'last_src_skew_ms': {spec['name']: None for spec in CAMERA_SPECS},
            }

            self._qos_sensor = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            qos_latched = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )

            # One-shot camera_info + latched extrinsics at startup; high-rate camera
            # image subscriptions are created lazily only when a stream client connects.
            for spec in CAMERA_SPECS:
                cam_name = spec['name']
                self._info_subs[(cam_name, 'rgb')] = self.create_subscription(
                    CameraInfo,
                    spec['rgb_info_topic'],
                    lambda msg, n=cam_name: self._on_camera_info(n, 'rgb', msg),
                    self._qos_sensor,
                )
                self._info_subs[(cam_name, 'depth')] = self.create_subscription(
                    CameraInfo,
                    spec['depth_info_topic'],
                    lambda msg, n=cam_name: self._on_camera_info(n, 'depth', msg),
                    self._qos_sensor,
                )
                self.create_subscription(
                    Extrinsics,
                    spec['extrinsics_topic'],
                    lambda msg, n=cam_name: self._on_extrinsics(n, msg),
                    qos_latched,
                )

            # Lightweight body telemetry subscriptions (early-return when 0 clients connected).
            self.create_subscription(JointState, '/joint_states', lambda m: self._on_joint('joint_states', m), self._qos_sensor)
            self.create_subscription(JointState, '/joint_command', lambda m: self._on_joint('joint_command', m), self._qos_sensor)
            self.create_subscription(JointState, '/gripper_state', lambda m: self._on_joint('gripper_state', m), self._qos_sensor)
            self.create_subscription(JointState, '/gripper_command', lambda m: self._on_joint('gripper_command', m), self._qos_sensor)
            self.create_subscription(PoseStamped, '/left_arm/ee_pose', lambda m: self._on_pose('left_ee_pose', m), self._qos_sensor)
            self.create_subscription(PoseStamped, '/left_arm/ee_pose_cmd', lambda m: self._on_pose('left_ee_pose_cmd', m), self._qos_sensor)
            self.create_subscription(PoseStamped, '/right_arm/ee_pose', lambda m: self._on_pose('right_ee_pose', m), self._qos_sensor)
            self.create_subscription(PoseStamped, '/right_arm/ee_pose_cmd', lambda m: self._on_pose('right_ee_pose_cmd', m), self._qos_sensor)

        def _has_stream_clients(self) -> bool:
            with self._clients_lock:
                self._clients = [c for c in self._clients if c.alive]
                any_c = bool(self._clients)
                active = any(c.mode == 'stream' for c in self._clients)
            self._any_clients_active = any_c
            self._stream_active = active
            return active

        def _has_any_clients(self) -> bool:
            with self._clients_lock:
                self._clients = [c for c in self._clients if c.alive]
                any_c = bool(self._clients)
            self._any_clients_active = any_c
            return any_c

        def sync_camera_subscriptions(self) -> None:
            """Called on the main executor thread to pause/resume high-bandwidth DDS camera subs."""
            want_stream = self._has_stream_clients()
            if want_stream and not self._camera_subs:
                for spec in CAMERA_SPECS:
                    cam_name = spec['name']
                    self._camera_subs.append(
                        self.create_subscription(
                            CompressedImage,
                            spec['rgb_topic'],
                            lambda raw, n=cam_name: self._on_rgb_raw(n, raw),
                            self._qos_sensor,
                            raw=True,
                        )
                    )
                    self._camera_subs.append(
                        self.create_subscription(
                            Image,
                            spec['depth_topic'],
                            lambda raw, n=cam_name: self._on_depth_raw(n, raw),
                            self._qos_sensor,
                            raw=True,
                        )
                    )
                LOG.info('Activated 6 read-only RealSense RGB+Depth subscriptions (stream client connected)')
            elif not want_stream and self._camera_subs:
                for sub in self._camera_subs:
                    try:
                        self.destroy_subscription(sub)
                    except Exception:
                        pass
                self._camera_subs.clear()
                with self._lock:
                    for name in self._rgb_buf:
                        self._rgb_buf[name].clear()
                        self._depth_buf[name].clear()
                LOG.info('Paused 6 RealSense RGB+Depth subscriptions (0 active stream clients)')

        def add_client(self, client: ClientConnection) -> None:
            with self._clients_lock:
                self._clients = [c for c in self._clients if c.alive]
                self._clients.append(client)
                self._any_clients_active = True
            meta_bytes = json.dumps(self.build_meta_payload(), ensure_ascii=False).encode('utf-8')
            client.enqueue(_pack_packet(MSG_META, meta_bytes))

        def _broadcast(self, packet: bytes, *, stream_only: bool = False) -> None:
            with self._clients_lock:
                alive_clients: List[ClientConnection] = []
                for c in self._clients:
                    if not c.alive:
                        continue
                    alive_clients.append(c)
                    if not stream_only or c.mode == 'stream':
                        c.enqueue(packet)
                self._clients = alive_clients
                self._any_clients_active = bool(alive_clients)

        def _on_rgb_raw(self, cam_name: str, raw: bytes) -> None:
            if not self._stream_active:
                return
            parsed = _decode_cdr_compressed_image(raw)
            if parsed is None:
                return
            stamp_ns, data = parsed
            if len(data) < 16 or data[0] != 0xFF or data[1] != 0xD8:
                return
            recv_ns = time.time_ns()
            w, h = _parse_jpeg_dims(data)
            with self._lock:
                seq = self._rgb_seq[cam_name] + 1
                self._rgb_seq[cam_name] = seq
                self._rgb_buf[cam_name].append((seq, stamp_ns, recv_ns, w, h, data))

        def _on_depth_raw(self, cam_name: str, raw: bytes) -> None:
            if not self._stream_active:
                return
            parsed = _decode_cdr_image_16uc1(raw)
            if parsed is None:
                return
            stamp_ns, width, height, img_bytes = parsed
            recv_ns = time.time_ns()
            with self._lock:
                seq = self._depth_seq[cam_name] + 1
                self._depth_seq[cam_name] = seq
                self._depth_buf[cam_name].append((seq, stamp_ns, recv_ns, width, height, img_bytes))

        def _on_camera_info(self, cam_name: str, stream_kind: str, msg: CameraInfo) -> None:
            target = self._rgb_info if stream_kind == 'rgb' else self._depth_info
            info = {
                'width': int(msg.width),
                'height': int(msg.height),
                'distortion_model': str(msg.distortion_model or 'unknown'),
                'K': [round(float(v), 6) for v in msg.k],
                'D': [round(float(v), 6) for v in msg.d],
                'frame_id': str(msg.header.frame_id or ''),
            }
            with self._lock:
                target[cam_name] = info
            sub = self._info_subs.pop((cam_name, stream_kind), None)
            if sub is not None:
                try:
                    self.destroy_subscription(sub)
                except Exception:
                    pass

        def _on_extrinsics(self, cam_name: str, msg: Extrinsics) -> None:
            rot_flat = [round(float(v), 8) for v in msg.rotation]
            rot_3x3 = [rot_flat[0:3], rot_flat[3:6], rot_flat[6:9]] if len(rot_flat) == 9 else None
            trans = [round(float(v), 8) for v in msg.translation]
            with self._lock:
                self._extrinsics[cam_name] = {
                    'rotation': rot_3x3,
                    'rotation_flat': rot_flat,
                    'translation': trans,
                }

        def _on_joint(self, key: str, msg: JointState) -> None:
            if not self._any_clients_active:
                return
            now_ns = time.time_ns()
            payload = {
                'stamp_ns': _stamp_to_ns(msg.header.stamp),
                'recv_ns': now_ns,
                'name': list(msg.name),
                'position': [float(v) for v in msg.position],
                'velocity': [float(v) for v in msg.velocity],
                'effort': [float(v) for v in msg.effort],
            }
            with self._lock:
                self._telemetry[key] = payload

        def _on_pose(self, key: str, msg: PoseStamped) -> None:
            if not self._any_clients_active:
                return
            now_ns = time.time_ns()
            p = msg.pose.position
            q = msg.pose.orientation
            payload = {
                'stamp_ns': _stamp_to_ns(msg.header.stamp),
                'recv_ns': now_ns,
                'frame_id': str(msg.header.frame_id or 'base_link'),
                'pose': [float(p.x), float(p.y), float(p.z), float(q.x), float(q.y), float(q.z), float(q.w)],
            }
            with self._lock:
                self._telemetry[key] = payload

        def build_meta_payload(self) -> Dict[str, Any]:
            with self._lock:
                cameras_meta: Dict[str, Any] = {}
                for spec in CAMERA_SPECS:
                    name = spec['name']
                    rgb_i = dict(self._rgb_info.get(name) or {})
                    dep_i = dict(self._depth_info.get(name) or {})
                    ext = dict(self._extrinsics.get(name) or {}) if name in self._extrinsics else None

                    scaled_dep_i: Optional[Dict[str, Any]] = None
                    if dep_i:
                        src_w = int(dep_i.get('width') or 0)
                        src_h = int(dep_i.get('height') or 0)
                        native_k = list(dep_i.get('K') or [])
                        scaled_k = (
                            scale_camera_matrix(native_k, src_w, src_h, DEPTH_TARGET_W, DEPTH_TARGET_H)
                            if (src_w != DEPTH_TARGET_W or src_h != DEPTH_TARGET_H)
                            else native_k
                        )
                        scaled_dep_i = {
                            'width': DEPTH_TARGET_W,
                            'height': DEPTH_TARGET_H,
                            'native_width': src_w,
                            'native_height': src_h,
                            'resize_interpolation': 'INTER_NEAREST' if (src_w != DEPTH_TARGET_W or src_h != DEPTH_TARGET_H) else 'none',
                            'distortion_model': dep_i.get('distortion_model', 'unknown'),
                            'K': [round(float(v), 6) for v in scaled_k],
                            'native_K': native_k,
                            'D': list(dep_i.get('D') or []),
                            'frame_id': dep_i.get('frame_id', spec['depth_frame_id']),
                        }

                    cameras_meta[name] = {
                        'cam_id': spec['cam_id'],
                        'rs_name': spec['rs_name'],
                        'serial_number': spec['serial_number'],
                        'rgb_frame_id': spec['rgb_frame_id'],
                        'depth_frame_id': spec['depth_frame_id'],
                        'rgb_intrinsics': rgb_i or None,
                        'depth_intrinsics': scaled_dep_i,
                        'depth_to_color': ext,
                        'depth_aligned_to_rgb': False,
                        'depth_scale_m': 0.001,
                        'depth_unit': 'mm',
                        'invalid_depth_values': [0, 65535],
                    }
                stats_copy = {
                    'uptime_s': round(time.time() - self._stats['started_at'], 1),
                    'bad_depth_skipped': dict(self._stats['bad_depth_skipped']),
                    'pairs_emitted': dict(self._stats['pairs_emitted']),
                    'telemetry_emitted': self._stats['telemetry_emitted'],
                    'last_src_skew_ms': dict(self._stats['last_src_skew_ms']),
                }
            return {
                'bridge_version': 2,
                'camera_hz': self.camera_hz,
                'telemetry_hz': self.telemetry_hz,
                'cameras': cameras_meta,
                'stats': stats_copy,
            }

        @staticmethod
        def _encode_depth_frame(width: int, height: int, raw: bytes) -> Optional[bytes]:
            arr = np.frombuffer(raw, dtype='<u2').reshape((height, width))
            if width != DEPTH_TARGET_W or height != DEPTH_TARGET_H:
                arr = cv2.resize(arr, (DEPTH_TARGET_W, DEPTH_TARGET_H), interpolation=cv2.INTER_NEAREST)
            arr_le = np.ascontiguousarray(arr, dtype='<u2')
            if not bool(np.any((arr_le != 0) & (arr_le != 65535))):
                return None
            raw_bytes = arr_le.tobytes()
            if len(raw_bytes) != DEPTH_EXPECTED_BYTES:
                return None
            return zlib.compress(raw_bytes, level=1)

        def _emit_camera_tick(self) -> None:
            if not self._has_stream_clients():
                return
            now_ns = time.time_ns()
            for spec in CAMERA_SPECS:
                name = spec['name']
                cam_id = spec['cam_id']
                with self._lock:
                    d_buf = list(self._depth_buf[name])
                    r_buf = list(self._rgb_buf[name])
                    last_d_seq = self._last_sent_depth_seq[name]
                    last_r_seq = self._last_sent_rgb_seq[name]

                pair = select_camera_pair(
                    d_buf,
                    r_buf,
                    last_sent_depth_seq=last_d_seq,
                    last_sent_rgb_seq=last_r_seq,
                    now_ns=now_ns,
                )
                if pair is None:
                    continue
                chosen_depth, chosen_rgb = pair

                d_seq, d_stamp_ns, _d_recv_ns, d_w, d_h, d_raw = chosen_depth
                depth_zlib = self._encode_depth_frame(d_w, d_h, d_raw)
                if depth_zlib is None:
                    with self._lock:
                        self._last_sent_depth_seq[name] = d_seq
                        self._stats['bad_depth_skipped'][name] += 1
                    continue

                r_seq, r_stamp_ns, _r_recv_ns, r_w, r_h, r_jpeg = chosen_rgb
                skew_ms = round(abs(r_stamp_ns - d_stamp_ns) / 1e6, 2)

                with self._lock:
                    self._last_sent_depth_seq[name] = d_seq
                    self._last_sent_rgb_seq[name] = r_seq
                    self._stats['pairs_emitted'][name] += 1
                    self._stats['last_src_skew_ms'][name] = skew_ms

                body = CAMERA_PAIR_HEADER.pack(
                    r_stamp_ns,
                    d_stamp_ns,
                    r_w,
                    r_h,
                    len(r_jpeg),
                    len(depth_zlib),
                ) + r_jpeg + depth_zlib
                pkt = _pack_packet(MSG_CAMERA_PAIR, body, cam_id=cam_id, ts_ns=time.time_ns())
                self._broadcast(pkt, stream_only=True)

        def _emit_telemetry_tick(self) -> None:
            if not self._has_any_clients():
                return
            with self._lock:
                snap = dict(self._telemetry)
                self._stats['telemetry_emitted'] += 1
            snap['bridge_ts_ns'] = time.time_ns()
            payload = json.dumps(snap, separators=(',', ':'), ensure_ascii=False).encode('utf-8')
            self._broadcast(_pack_packet(MSG_TELEMETRY, payload), stream_only=False)

        def _emit_meta_tick(self) -> None:
            if not self._has_any_clients():
                return
            payload = json.dumps(self.build_meta_payload(), separators=(',', ':'), ensure_ascii=False).encode('utf-8')
            self._broadcast(_pack_packet(MSG_META, payload), stream_only=False)

        def run_emitters(self) -> List[threading.Thread]:
            def _loop(hz: float, fn) -> None:
                period = 1.0 / hz
                next_t = time.monotonic()
                while not self._stopping.is_set():
                    try:
                        fn()
                    except Exception as exc:
                        LOG.warning('Emitter %s error: %s', fn.__name__, exc)
                    next_t += period
                    now = time.monotonic()
                    if next_t < now - period:
                        next_t = now
                    sleep_s = next_t - now
                    if sleep_s > 0:
                        self._stopping.wait(sleep_s)

            threads = [
                threading.Thread(target=_loop, args=(self.camera_hz, self._emit_camera_tick), name='cam_15hz', daemon=True),
                threading.Thread(target=_loop, args=(self.telemetry_hz, self._emit_telemetry_tick), name='tel_30hz', daemon=True),
                threading.Thread(target=_loop, args=(0.5, self._emit_meta_tick), name='meta_0.5hz', daemon=True),
            ]
            for t in threads:
                t.start()
            return threads

        def stop(self) -> None:
            self._stopping.set()
            with self._clients_lock:
                for c in list(self._clients):
                    c.close()
                self._clients.clear()
                self._any_clients_active = False
                self._stream_active = False

    def serve_tcp(node: Tron4ReadOnlyBridgeNode, host: str, port: int) -> threading.Thread:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, port))
        srv.listen(8)
        srv.settimeout(1.0)
        LOG.info('TRON4 read-only VLA bridge listening on %s:%d', host, port)

        def _accept_loop() -> None:
            try:
                while not node._stopping.is_set():
                    try:
                        conn, addr = srv.accept()
                    except socket.timeout:
                        continue
                    except OSError:
                        break
                    LOG.info('Client connected from %s:%d', addr[0], addr[1])
                    client = ClientConnection(conn, addr)
                    client.start()
                    node.add_client(client)
            finally:
                try:
                    srv.close()
                except OSError:
                    pass

        t = threading.Thread(target=_accept_loop, name='bridge_tcp_accept', daemon=True)
        t.start()
        return t

    rclpy.init()
    node = Tron4ReadOnlyBridgeNode(camera_hz=args.camera_hz, telemetry_hz=args.telemetry_hz)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _handle_sig(_signum, _frame):
        LOG.info('Shutting down tron4_readonly_bridge...')
        node.stop()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    serve_tcp(node, args.host, args.port)
    node.run_emitters()

    try:
        while not node._stopping.is_set() and rclpy.ok():
            node.sync_camera_subscriptions()
            executor.spin_once(timeout_sec=0.05)
    finally:
        node.stop()
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description='TRON2 (10.192.1.4) strictly read-only RGB+Depth+Telemetry bridge')
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=19400)
    parser.add_argument('--camera-hz', type=float, default=15.0)
    parser.add_argument('--telemetry-hz', type=float, default=30.0)
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s %(levelname)s [%(name)s] %(message)s',
    )
    _run_bridge_node(args)


if __name__ == '__main__':
    main()

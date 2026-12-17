"""Ref-counted, strictly read-only TCP client for the TRON2 10.192.1.4 RUA1 bridge.

Wire protocol (server -> client):
  Header: >4sBBBBIQ  (magic=b"RUA1", msg_type:u8, cam_id:u8, flags:u8, reserved:u8, payload_len:u32, bridge_ts_ns:u64)
    MSG_META        = 1: UTF-8 JSON camera intrinsics/extrinsics & bridge stats
    MSG_TELEMETRY   = 2: UTF-8 JSON 16-axis joint_states/command, grippers, dual ee_pose/_cmd
    MSG_CAMERA_PAIR = 3: Subheader >QQHHII (rgb_ts_ns, depth_ts_ns, rgb_w, rgb_h, rgb_len, depth_len)
                         followed by rgb_jpeg_bytes + depth_zlib_bytes
    MSG_PONG        = 4: UTF-8 JSON heartbeat
"""

from __future__ import annotations

import asyncio
from collections import deque
import json
import logging
import os
import socket
import struct
import threading
import time
from typing import Any, Callable, Deque, Dict, Optional, Tuple

LOG = logging.getLogger('tron2.bridge_client')

DEFAULT_BRIDGE_HOST = '10.192.1.4'
DEFAULT_BRIDGE_PORT = 19400

WIRE_MAGIC = b'RUA1'
PACKET_HEADER = struct.Struct('>4sBBBBIQ')       # 20 bytes
CAMERA_PAIR_HEADER = struct.Struct('>QQHHII')    # 28 bytes

MSG_META = 1
MSG_TELEMETRY = 2
MSG_CAMERA_PAIR = 3
MSG_PONG = 4

CAM_ID_TO_NAME: Dict[int, str] = {
    0: 'head',
    1: 'left_wrist',
    2: 'right_wrist',
}

# Mapping between driver card names and RUA1 bridge camera names.
RGB_CARD_TO_BRIDGE_CAM: Dict[str, str] = {
    'camera': 'head',
    'camera_left': 'left_wrist',
    'camera_right': 'right_wrist',
}

DEPTH_CARD_TO_BRIDGE_CAM: Dict[str, str] = {
    'camera_depth': 'head',
    'camera_left_depth': 'left_wrist',
    'camera_right_depth': 'right_wrist',
}

CameraPairCallback = Callable[[str, int, int, int, int, bytes, bytes, int], None]


def resolve_bridge_config(config_bridge: Optional[Dict[str, Any]] = None) -> Tuple[str, int, bool]:
    """Resolve bridge host, port, and enabled flag from env vars and config.yaml."""
    cfg = config_bridge if isinstance(config_bridge, dict) else {}
    host = os.environ.get('TRON2_BRIDGE_HOST') or cfg.get('host') or DEFAULT_BRIDGE_HOST
    if not isinstance(host, str) or not host.strip():
        raise ValueError('Invalid TRON2 bridge host')
    host = host.strip()

    raw_port = os.environ.get('TRON2_BRIDGE_PORT')
    if raw_port is None or raw_port == '':
        raw_port = cfg.get('port', DEFAULT_BRIDGE_PORT)
    if isinstance(raw_port, bool):
        raise ValueError('Invalid TRON2 bridge port')
    try:
        port = int(raw_port)
    except (TypeError, ValueError) as exc:
        raise ValueError('Invalid TRON2 bridge port') from exc
    if not 1 <= port <= 65535:
        raise ValueError('TRON2 bridge port must be in 1..65535')

    enabled = cfg.get('enabled', True)
    if type(enabled) is not bool:
        raise ValueError('TRON2 bridge enabled must be boolean')
    return host, port, enabled


def _recv_exact(
    sock: socket.socket,
    n: int,
    stop_evt: threading.Event,
    *,
    deadline_mono: Optional[float] = None,
) -> Optional[bytes]:
    buf = bytearray()
    while len(buf) < n:
        if stop_evt.is_set():
            return None
        if deadline_mono is not None and time.monotonic() >= deadline_mono:
            return None
        try:
            chunk = sock.recv(n - len(buf))
        except socket.timeout:
            if deadline_mono is not None and time.monotonic() >= deadline_mono:
                return None
            continue
        except OSError:
            return None
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


class Tron4BridgeClient:
    """Ref-counted threaded TCP receiver for TRON2 10.192.1.4 read-only bridge."""

    def __init__(
        self,
        host: str = DEFAULT_BRIDGE_HOST,
        port: int = DEFAULT_BRIDGE_PORT,
        *,
        enabled: bool = True,
        reconnect_delay_s: float = 2.0,
        connect_timeout_s: float = 3.0,
        read_idle_timeout_s: float = 10.0,
    ) -> None:
        self.host = str(host)
        self.port = int(port)
        self.enabled = bool(enabled)
        self._reconnect_delay_s = float(reconnect_delay_s)
        self._connect_timeout_s = float(connect_timeout_s)
        self._read_idle_timeout_s = float(read_idle_timeout_s)

        self._lifecycle_lock = threading.Lock()
        self._consumers: Dict[str, bool] = {}  # consumer_id -> need_stream
        self._stop_evt: Optional[threading.Event] = None
        self._thread: Optional[threading.Thread] = None

        self._sock_lock = threading.Lock()
        self._sock: Optional[socket.socket] = None
        self._sent_mode: Optional[str] = None

        self._data_lock = threading.Lock()
        self._connected = False
        self._last_error: Optional[str] = None
        self._connected_at: Optional[float] = None
        self._meta: Optional[Dict[str, Any]] = None
        self._meta_at: Optional[float] = None
        self._telemetry: Optional[Dict[str, Any]] = None
        self._telemetry_at: Optional[float] = None
        self._telemetry_times: Deque[float] = deque(maxlen=120)

        self._latest_rgb: Dict[str, Tuple[int, int, int, bytes, float]] = {}
        self._latest_depth: Dict[str, Tuple[int, bytes, float]] = {}
        self._wrist_depth = {name: deque(maxlen=3) for name in ('left_wrist', 'right_wrist')}
        self._cam_times: Dict[str, Deque[float]] = {name: deque(maxlen=60) for name in CAM_ID_TO_NAME.values()}
        self._cam_hw_skews_ms: Dict[str, Deque[float]] = {name: deque(maxlen=60) for name in CAM_ID_TO_NAME.values()}
        self._cam_pairs_total: Dict[str, int] = {name: 0 for name in CAM_ID_TO_NAME.values()}

        self._cb_lock = threading.Lock()
        self._pair_listeners: Dict[str, CameraPairCallback] = {}

    @property
    def connected(self) -> bool:
        with self._data_lock:
            return self._connected

    @property
    def ref_count(self) -> int:
        with self._lifecycle_lock:
            return len(self._consumers)

    def acquire(self, consumer_id: str, *, need_stream: bool = False) -> None:
        """Increment ref-count for consumer_id and start TCP loop if first consumer."""
        if not self.enabled:
            return
        with self._lifecycle_lock:
            self._consumers[str(consumer_id)] = bool(need_stream)
            if self._thread is None or not self._thread.is_alive():
                stop_evt = threading.Event()
                self._stop_evt = stop_evt
                self._thread = threading.Thread(
                    target=self._run_loop, args=(stop_evt,), name='tron4_bridge_client', daemon=True
                )
                self._thread.start()
        self._sync_mode_now()

    def release(self, consumer_id: str) -> None:
        """Decrement ref-count for consumer_id and stop TCP loop when 0 consumers remain."""
        stop_thread: Optional[threading.Thread] = None
        with self._lifecycle_lock:
            self._consumers.pop(str(consumer_id), None)
            if not self._consumers:
                if self._stop_evt is not None:
                    self._stop_evt.set()
                    self._stop_evt = None
                self._close_socket()
                stop_thread = self._thread
                self._thread = None
        if stop_thread is not None:
            if stop_thread is not threading.current_thread() and stop_thread.is_alive():
                stop_thread.join(timeout=3.0)
            with self._lifecycle_lock:
                if self._thread is None:
                    with self._data_lock:
                        self._connected = False
        else:
            self._sync_mode_now()

    async def release_async(self, consumer_id: str) -> None:
        """Non-blocking async teardown wrapper that joins the worker off the event loop."""
        await asyncio.to_thread(self.release, consumer_id)

    def close(self) -> None:
        """Force-release all consumers and stop the background thread."""
        with self._lifecycle_lock:
            self._consumers.clear()
            if self._stop_evt is not None:
                self._stop_evt.set()
                self._stop_evt = None
            self._close_socket()
            stop_thread = self._thread
            self._thread = None
        if stop_thread is not None and stop_thread is not threading.current_thread() and stop_thread.is_alive():
            stop_thread.join(timeout=3.0)
        with self._lifecycle_lock:
            if self._thread is None:
                with self._data_lock:
                    self._connected = False

    async def close_async(self) -> None:
        """Non-blocking async close wrapper."""
        await asyncio.to_thread(self.close)

    def add_pair_listener(self, listener_id: str, cb: CameraPairCallback) -> None:
        with self._cb_lock:
            self._pair_listeners[str(listener_id)] = cb

    def remove_pair_listener(self, listener_id: str) -> None:
        with self._cb_lock:
            self._pair_listeners.pop(str(listener_id), None)

    def _desired_mode(self) -> str:
        with self._lifecycle_lock:
            return 'stream' if any(self._consumers.values()) else 'telemetry'

    def _close_socket(self) -> None:
        with self._sock_lock:
            sock = self._sock
            self._sock = None
            self._sent_mode = None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    def _sync_mode_now(self) -> None:
        want = self._desired_mode()
        with self._sock_lock:
            sock = self._sock
            if sock is None or want == self._sent_mode:
                return
            try:
                msg = (json.dumps({'cmd': 'mode', 'mode': want}) + '\n').encode('utf-8')
                sock.sendall(msg)
                self._sent_mode = want
            except OSError:
                pass

    def _run_loop(self, stop_evt: threading.Event) -> None:
        while not stop_evt.is_set():
            sock: Optional[socket.socket] = None
            try:
                sock = socket.create_connection((self.host, self.port), timeout=self._connect_timeout_s)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(min(0.5, max(0.05, self._read_idle_timeout_s / 4.0)))
                with self._sock_lock:
                    if stop_evt.is_set():
                        sock.close()
                        return
                    self._sock = sock
                    self._sent_mode = None
                with self._data_lock:
                    for history in self._wrist_depth.values():
                        history.clear()
                    self._telemetry = None
                    self._connected = True
                    self._connected_at = time.time()
                    self._last_error = None
                LOG.info('Connected to TRON4 read-only bridge at %s:%d', self.host, self.port)
                self._sync_mode_now()

                last_mode_check = time.monotonic()
                last_rx_mono = last_mode_check
                while not stop_evt.is_set():
                    now_m = time.monotonic()
                    if now_m - last_mode_check >= 1.0:
                        self._sync_mode_now()
                        last_mode_check = now_m

                    deadline = last_rx_mono + self._read_idle_timeout_s
                    hdr = _recv_exact(sock, PACKET_HEADER.size, stop_evt, deadline_mono=deadline)
                    if hdr is None:
                        if not stop_evt.is_set() and time.monotonic() >= deadline:
                            raise TimeoutError('Bridge TCP read idle timeout (half-open connection)')
                        break
                    magic, mtype, cam_id, _flags, _res, plen, _bts = PACKET_HEADER.unpack(hdr)
                    if magic != WIRE_MAGIC or plen > 16 * 1024 * 1024:
                        raise ValueError(f'Invalid TRON4 bridge packet header: magic={magic!r} len={plen}')
                    payload = _recv_exact(sock, plen, stop_evt, deadline_mono=time.monotonic() + self._read_idle_timeout_s)
                    if payload is None:
                        if not stop_evt.is_set():
                            raise TimeoutError('Bridge TCP payload read timed out or closed')
                        break
                    last_rx_mono = time.monotonic()
                    self._handle_packet(mtype, cam_id, payload)
            except Exception as exc:
                msg = f'{type(exc).__name__}: {exc}' if str(exc) else type(exc).__name__
                with self._data_lock:
                    self._last_error = msg
                LOG.debug('TRON4 bridge connection error (%s:%d): %s', self.host, self.port, msg)
            finally:
                with self._sock_lock:
                    if self._sock is sock:
                        self._sock = None
                    self._sent_mode = None
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
                with self._lifecycle_lock:
                    if self._stop_evt is stop_evt:
                        with self._data_lock:
                            self._connected = False

            if not stop_evt.is_set():
                stop_evt.wait(self._reconnect_delay_s)

    def _handle_packet(self, mtype: int, cam_id: int, payload: bytes) -> None:
        now_mono = time.monotonic()
        recv_ns = time.time_ns()
        if mtype == MSG_META:
            try:
                doc = json.loads(payload.decode('utf-8'))
            except Exception:
                return
            if isinstance(doc, dict):
                with self._data_lock:
                    self._meta = doc
                    self._meta_at = now_mono
        elif mtype == MSG_TELEMETRY:
            try:
                doc = json.loads(payload.decode('utf-8'))
            except Exception:
                return
            if isinstance(doc, dict):
                with self._data_lock:
                    self._telemetry = doc
                    self._telemetry_at = now_mono
                    self._telemetry_times.append(now_mono)
        elif mtype == MSG_CAMERA_PAIR:
            cam_name = CAM_ID_TO_NAME.get(cam_id)
            if cam_name is None or len(payload) < CAMERA_PAIR_HEADER.size:
                return
            r_ts, d_ts, rw, rh, rlen, dlen = CAMERA_PAIR_HEADER.unpack_from(payload, 0)
            off = CAMERA_PAIR_HEADER.size
            if off + rlen + dlen > len(payload):
                return
            rgb_jpeg = payload[off : off + rlen]
            depth_zlib = payload[off + rlen : off + rlen + dlen]
            skew_ms = abs(r_ts - d_ts) / 1e6

            with self._data_lock:
                self._latest_rgb[cam_name] = (r_ts, rw, rh, rgb_jpeg, now_mono)
                self._latest_depth[cam_name] = (d_ts, depth_zlib, now_mono)
                if cam_name in self._wrist_depth:
                    history = self._wrist_depth[cam_name]
                    if not r_ts or not d_ts or skew_ms > 50:
                        history.clear()
                    else:
                        if history and d_ts <= history[-1][0]:
                            history.clear()
                        history.append(self._latest_depth[cam_name])
                self._cam_times[cam_name].append(now_mono)
                self._cam_hw_skews_ms[cam_name].append(skew_ms)
                self._cam_pairs_total[cam_name] += 1

            with self._cb_lock:
                listeners = list(self._pair_listeners.values())
            for cb in listeners:
                try:
                    cb(cam_name, r_ts, d_ts, rw, rh, rgb_jpeg, depth_zlib, recv_ns)
                except Exception as exc:
                    LOG.warning('Camera pair listener failed (%s): %s', cam_name, exc)
        elif mtype == MSG_PONG:
            return

    def get_latest_telemetry(self, *, max_age_s: float = 2.0) -> Optional[Dict[str, Any]]:
        with self._data_lock:
            if self._telemetry is None or self._telemetry_at is None:
                return None
            if (time.monotonic() - self._telemetry_at) > max_age_s:
                return None
            return dict(self._telemetry)

    def get_metadata(self) -> Optional[Dict[str, Any]]:
        with self._data_lock:
            return dict(self._meta) if isinstance(self._meta, dict) else None

    def get_camera_meta(self, cam_name: str) -> Optional[Dict[str, Any]]:
        with self._data_lock:
            if not isinstance(self._meta, dict):
                return None
            cams = self._meta.get('cameras')
            if not isinstance(cams, dict):
                return None
            entry = cams.get(cam_name)
            return dict(entry) if isinstance(entry, dict) else None

    def get_latest_rgb(self, cam_name: str, *, max_age_s: float = 2.0) -> Optional[Tuple[int, int, int, bytes, float]]:
        with self._data_lock:
            entry = self._latest_rgb.get(cam_name)
            if entry is None:
                return None
            if (time.monotonic() - entry[4]) > max_age_s:
                return None
            return entry

    def wrist_snapshot(self, cam_name, jpeg):
        """Only match the exact packet handed to CameraStream, never MJPEG or a newer pair."""
        with self._data_lock:
            rgb = self._latest_rgb.get(cam_name)
            history = self._wrist_depth.get(cam_name)
            if self._connected and rgb and rgb[3] is jpeg and history:
                return rgb[0], tuple(history)
            return None

    def get_latest_depth_zlib(self, cam_name: str, *, max_age_s: float = 2.0) -> Optional[Tuple[int, bytes, float]]:
        with self._data_lock:
            entry = self._latest_depth.get(cam_name)
            if entry is None:
                return None
            if (time.monotonic() - entry[2]) > max_age_s:
                return None
            return entry

    @staticmethod
    def _calc_hz(times: Deque[float], now: float, window_s: float = 2.5) -> float:
        recent = [t for t in times if now - t <= window_s]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        if span <= 0.05:
            return 0.0
        return round((len(recent) - 1) / span, 1)

    def status(self) -> Dict[str, Any]:
        # Enforce global lock order: snapshot lifecycle state BEFORE acquiring _data_lock
        # (never acquire _lifecycle_lock inside _data_lock).
        ref_count = self.ref_count
        mode = self._desired_mode()
        now = time.monotonic()
        with self._data_lock:
            tel_hz = self._calc_hz(self._telemetry_times, now)
            tel_age = None if self._telemetry_at is None else round(max(0.0, now - self._telemetry_at), 3)
            cams: Dict[str, Any] = {}
            for name in ('head', 'left_wrist', 'right_wrist'):
                hz = self._calc_hz(self._cam_times[name], now)
                skews = list(self._cam_hw_skews_ms[name])
                dep_entry = self._latest_depth.get(name)
                rgb_entry = self._latest_rgb.get(name)
                age_s = None if dep_entry is None else round(max(0.0, now - dep_entry[2]), 3)
                cam_meta = (self._meta.get('cameras') or {}).get(name) if isinstance(self._meta, dict) else None
                cams[name] = {
                    'streaming': age_s is not None and age_s < 1.5,
                    'hz': hz,
                    'age_s': age_s,
                    'rgb_size': [rgb_entry[1], rgb_entry[2]] if rgb_entry is not None else None,
                    'depth_size': [640, 480],
                    'pairs_total': self._cam_pairs_total[name],
                    'hw_skew_avg_ms': round(sum(skews) / len(skews), 2) if skews else None,
                    'hw_skew_max_ms': round(max(skews), 2) if skews else None,
                    'has_intrinsics': bool(isinstance(cam_meta, dict) and cam_meta.get('depth_intrinsics') is not None),
                    'has_extrinsics': bool(isinstance(cam_meta, dict) and cam_meta.get('depth_to_color') is not None),
                }
            return {
                'enabled': self.enabled,
                'endpoint': f'{self.host}:{self.port}',
                'connected': self._connected,
                'ref_count': ref_count,
                'mode': mode,
                'last_error': self._last_error,
                'telemetry_hz': tel_hz,
                'telemetry_age_s': tel_age,
                'cameras': cams,
                'has_joint_command': bool(isinstance(self._telemetry, dict) and self._telemetry.get('joint_command')),
            }

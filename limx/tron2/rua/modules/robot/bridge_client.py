"""Persistent threaded TCP client to TRON2 read-only RGB-D & telemetry bridge."""

from __future__ import annotations

from collections import deque
import json
import logging
import socket
import struct
import threading
import time
from typing import Any, Callable, Deque, Dict, Optional, Tuple

LOG = logging.getLogger("rua.robot.bridge_client")

WIRE_MAGIC = b"RUA1"
PACKET_HEADER = struct.Struct(">4sBBBBIQ")      # 20 bytes
CAMERA_PAIR_HEADER = struct.Struct(">QQHHII")   # 28 bytes

MSG_META = 1
MSG_TELEMETRY = 2
MSG_CAMERA_PAIR = 3
MSG_PONG = 4

CAM_ID_TO_NAME = {
    0: "head",
    1: "left_wrist",
    2: "right_wrist",
}

CameraPairCallback = Callable[[str, int, int, int, int, bytes, bytes, int], None]


def _recv_exact(sock: socket.socket, n: int, stop_evt: threading.Event) -> Optional[bytes]:
    buf = bytearray()
    while len(buf) < n:
        if stop_evt.is_set():
            return None
        try:
            chunk = sock.recv(n - len(buf))
        except socket.timeout:
            continue
        except OSError:
            return None
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


class Tron4BridgeClient:
    """Thread-isolated TCP receiver for RGB+Depth pairs, camera_info, and 100Hz telemetry."""

    def __init__(self, host: str = "10.192.1.4", port: int = 19400, *, enabled: bool = True) -> None:
        self.host = host
        self.port = int(port)
        self.enabled = bool(enabled)

        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._sock_lock = threading.Lock()
        self._sock: Optional[socket.socket] = None

        # Stream mode leases: active recording OR recent Web UI monitor poll
        self._lease_lock = threading.Lock()
        self._recording_lease = False
        self._monitor_until_mono = 0.0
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
        self._cam_times: Dict[str, Deque[float]] = {name: deque(maxlen=60) for name in CAM_ID_TO_NAME.values()}
        self._cam_hw_skews_ms: Dict[str, Deque[float]] = {name: deque(maxlen=60) for name in CAM_ID_TO_NAME.values()}
        self._cam_pairs_total: Dict[str, int] = {name: 0 for name in CAM_ID_TO_NAME.values()}

        self._cb_lock = threading.Lock()
        self._pair_callback: Optional[CameraPairCallback] = None

    def start(self) -> None:
        if not self.enabled:
            return
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run_loop, name="tron4_bridge_client", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        with self._sock_lock:
            if self._sock is not None:
                try:
                    self._sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    self._sock.close()
                except OSError:
                    pass
                self._sock = None
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        self._thread = None

    def set_pair_callback(self, cb: Optional[CameraPairCallback]) -> None:
        with self._cb_lock:
            self._pair_callback = cb

    def set_recording_lease(self, active: bool) -> None:
        with self._lease_lock:
            self._recording_lease = bool(active)
        self._sync_mode_now()

    def touch_monitor_lease(self, ttl_s: float = 15.0) -> None:
        with self._lease_lock:
            self._monitor_until_mono = max(self._monitor_until_mono, time.monotonic() + float(ttl_s))
        self._sync_mode_now()

    def _desired_mode(self) -> str:
        with self._lease_lock:
            if self._recording_lease or time.monotonic() < self._monitor_until_mono:
                return "stream"
            return "telemetry"

    def _sync_mode_now(self) -> None:
        want = self._desired_mode()
        with self._sock_lock:
            sock = self._sock
            if sock is None or want == self._sent_mode:
                return
            try:
                msg = (json.dumps({"cmd": "mode", "mode": want}) + "\n").encode("utf-8")
                sock.sendall(msg)
                self._sent_mode = want
            except OSError:
                pass

    def _run_loop(self) -> None:
        while not self._stop.is_set():
            sock: Optional[socket.socket] = None
            try:
                sock = socket.create_connection((self.host, self.port), timeout=3.0)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(1.0)
                with self._sock_lock:
                    self._sock = sock
                    self._sent_mode = None
                with self._data_lock:
                    self._connected = True
                    self._connected_at = time.time()
                    self._last_error = None
                LOG.info("Connected to TRON4 read-only bridge at %s:%d", self.host, self.port)
                self._sync_mode_now()

                last_mode_check = time.monotonic()
                while not self._stop.is_set():
                    if time.monotonic() - last_mode_check >= 1.0:
                        self._sync_mode_now()
                        last_mode_check = time.monotonic()

                    hdr = _recv_exact(sock, PACKET_HEADER.size, self._stop)
                    if hdr is None:
                        break
                    magic, mtype, cam_id, _flags, _res, plen, _bts = PACKET_HEADER.unpack(hdr)
                    if magic != WIRE_MAGIC or plen > 16 * 1024 * 1024:
                        raise ValueError(f"Invalid TRON4 bridge packet header: magic={magic!r} len={plen}")
                    payload = _recv_exact(sock, plen, self._stop)
                    if payload is None:
                        break
                    self._handle_packet(mtype, cam_id, payload)
            except Exception as exc:
                msg = f"{type(exc).__name__}: {exc}" if str(exc) else type(exc).__name__
                with self._data_lock:
                    self._last_error = msg
                LOG.debug("TRON4 bridge connection error (%s:%d): %s", self.host, self.port, msg)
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
                with self._data_lock:
                    self._connected = False

            if not self._stop.is_set():
                self._stop.wait(2.0)

    def _handle_packet(self, mtype: int, cam_id: int, payload: bytes) -> None:
        now_mono = time.monotonic()
        recv_ns = time.time_ns()
        if mtype == MSG_META:
            try:
                doc = json.loads(payload.decode("utf-8"))
            except Exception:
                return
            with self._data_lock:
                self._meta = doc
                self._meta_at = now_mono
        elif mtype == MSG_TELEMETRY:
            try:
                doc = json.loads(payload.decode("utf-8"))
            except Exception:
                return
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
                self._cam_times[cam_name].append(now_mono)
                self._cam_hw_skews_ms[cam_name].append(skew_ms)
                self._cam_pairs_total[cam_name] += 1

            with self._cb_lock:
                cb = self._pair_callback
            if cb is not None:
                try:
                    cb(cam_name, r_ts, d_ts, rw, rh, rgb_jpeg, depth_zlib, recv_ns)
                except Exception as exc:
                    LOG.warning("Camera pair callback failed (%s): %s", cam_name, exc)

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

    def get_latest_depth_zlib(self, cam_name: str, *, max_age_s: float = 5.0) -> Optional[bytes]:
        with self._data_lock:
            entry = self._latest_depth.get(cam_name)
            if entry is None:
                return None
            if (time.monotonic() - entry[2]) > max_age_s:
                return None
            return entry[1]

    def wait_stream_ready(self, timeout_s: float = 2.0) -> bool:
        """Wait until all 3 cameras have delivered a fresh paired RGB+Depth frame."""
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline:
            now = time.monotonic()
            with self._data_lock:
                ok = all(
                    (cam in self._latest_depth) and ((now - self._latest_depth[cam][2]) < 1.0)
                    for cam in CAM_ID_TO_NAME.values()
                )
            if ok:
                return True
            time.sleep(0.05)
        return False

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
        now = time.monotonic()
        with self._data_lock:
            tel_hz = self._calc_hz(self._telemetry_times, now)
            tel_age = None if self._telemetry_at is None else round(max(0.0, now - self._telemetry_at), 3)
            cams: Dict[str, Any] = {}
            for name in ("head", "left_wrist", "right_wrist"):
                hz = self._calc_hz(self._cam_times[name], now)
                skews = list(self._cam_hw_skews_ms[name])
                dep_entry = self._latest_depth.get(name)
                rgb_entry = self._latest_rgb.get(name)
                age_s = None if dep_entry is None else round(max(0.0, now - dep_entry[2]), 3)
                cams[name] = {
                    "streaming": age_s is not None and age_s < 1.5,
                    "hz": hz,
                    "age_s": age_s,
                    "rgb_size": [rgb_entry[1], rgb_entry[2]] if rgb_entry is not None else None,
                    "depth_size": [640, 480],
                    "pairs_total": self._cam_pairs_total[name],
                    "hw_skew_avg_ms": round(sum(skews) / len(skews), 2) if skews else None,
                    "hw_skew_max_ms": round(max(skews), 2) if skews else None,
                    "has_intrinsics": bool(
                        isinstance(self._meta, dict)
                        and isinstance((self._meta.get("cameras") or {}).get(name), dict)
                        and (self._meta["cameras"][name].get("depth_intrinsics") is not None)
                    ),
                    "has_extrinsics": bool(
                        isinstance(self._meta, dict)
                        and isinstance((self._meta.get("cameras") or {}).get(name), dict)
                        and (self._meta["cameras"][name].get("depth_to_color") is not None)
                    ),
                }
            return {
                "enabled": self.enabled,
                "endpoint": f"{self.host}:{self.port}",
                "connected": self._connected,
                "mode": self._desired_mode(),
                "last_error": self._last_error,
                "telemetry_hz": tel_hz,
                "telemetry_age_s": tel_age,
                "cameras": cams,
                "all_cameras_ready": all(c["streaming"] for c in cams.values()),
                "has_joint_command": bool(isinstance(self._telemetry, dict) and self._telemetry.get("joint_command")),
            }

    def latest_pair(self, name: str, max_age: float = 1.0):
        """Both buffers are published under the same lock in _handle_packet."""
        with self._data_lock:
            rgb = self._latest_rgb.get(name)
            depth = self._latest_depth.get(name)
            if not self._connected or not rgb or not depth or time.monotonic() - depth[2] > max_age:
                return None
            return rgb, depth

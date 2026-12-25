"""Multi-instance ``ext_camera`` sensor card for NVIDIA Jetson Orin.

Supports both:
- Generic USB UVC cameras (``channel=rgb``, ``image/jpeg``), and
- Intel RealSense USB cameras (``channel=rgb | depth | infrared``), sharing a
  single spawned child process per physical serial number so concurrent RGB,
  depth (``image/depth-zlib``), and infrared instances never contend on USB.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
import glob
import hashlib
import logging
import multiprocessing as mp
import os
from pathlib import Path
import queue
import re
import subprocess
import threading
import time
from typing import Any, Callable
import zlib

import numpy as np

from common.camera_contract import optical_frame_id, stream_semantics
from common.camera_info import build as build_camera_info

log = logging.getLogger(__name__)

CHANNELS = ("rgb", "depth", "infrared")
TOPIC_FORMATS = {
    "rgb": "image/jpeg",
    "depth": "image/depth-zlib",
    "infrared": "image/jpeg",
}
DEPTH_WIDTH, DEPTH_HEIGHT = 640, 480
DEPTH_ENCODING = "16UC1; compressedDepth zlib"
RGB_USB3_WIDTH, RGB_USB3_HEIGHT = 1280, 720
RGB_USB2_WIDTH, RGB_USB2_HEIGHT = 640, 480
STARTUP_SECONDS = 10.0
STALE_SECONDS = 3.0
ENUM_CACHE_TTL_S = 10.0
_FOURCC_PRIORITY = ("MJPG", "H264", "YUYV")
_INSTANCE_ID_RE = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9_-]{0,127}$")
_RESOLUTION_RE = re.compile(r"^[1-9][0-9]{1,4}x[1-9][0-9]{1,4}$")

_last_rs_enum_error: str | None = None


def encode_depth(raw: np.ndarray, scale: float) -> bytes:
    """Encode a 640x480 Z16 depth frame into zlib-compressed uint16 millimetres."""
    if raw.shape != (DEPTH_HEIGHT, DEPTH_WIDTH) or raw.dtype != np.uint16:
        raise ValueError(f"Expected a {DEPTH_WIDTH}x{DEPTH_HEIGHT} uint16 depth frame, got {raw.shape} {raw.dtype}")
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError(f"Invalid depth scale: {scale!r}")
    if scale == 0.001:
        return zlib.compress(raw.astype("<u2", copy=False).tobytes(), 1)
    mm = np.rint(raw.astype(np.float64) * scale * 1000.0)
    mm[(mm < 1) | (mm > 65535)] = 0
    return zlib.compress(mm.astype("<u2").tobytes(), 1)


def _extract_realsense_intrinsics(video_profile: Any) -> dict[str, Any]:
    intr = video_profile.get_intrinsics()
    fx, fy, ppx, ppy = float(intr.fx), float(intr.fy), float(intr.ppx), float(intr.ppy)
    coeffs = [float(c) for c in (intr.coeffs or [])]
    if fx <= 0 or fy <= 0 or not all(np.isfinite([fx, fy, ppx, ppy, *coeffs])):
        return {}
    # common.camera_info accepts ("pinhole", "fisheye", "equidistant", "unknown").
    # Map RealSense distortion enum the same way as agilex/piper/camera_depth.py
    # and preserve the native SDK name in vendor metadata.
    raw_model = str(getattr(intr, "model", "unknown")).rsplit(".", 1)[-1]
    return {
        "width": int(intr.width),
        "height": int(intr.height),
        "K": [fx, 0.0, ppx, 0.0, fy, ppy, 0.0, 0.0, 1.0],
        "D": coeffs,
        "distortion_model": "pinhole" if raw_model == "none" else "unknown",
        "vendor": {"realsense_distortion_model": raw_model},
    }


def _terminate_process(proc: Any, *, grace_s: float = 3.0) -> Any:
    if proc is None:
        return None
    proc.join(timeout=grace_s)
    if proc.is_alive():
        proc.terminate()
        proc.join(timeout=1.0)
    if proc.is_alive() and hasattr(proc, "kill"):
        proc.kill()
        proc.join(timeout=1.0)
    if proc.is_alive():
        log.error("[ext_camera] worker process %s still alive after kill", proc.pid)
        return proc
    if hasattr(proc, "close"):
        try:
            proc.close()
        except Exception:
            pass
    return None


def _close_ipc(proc: Any, *queues: Any, grace_s: float = 3.0) -> Any:
    pending = _terminate_process(proc, grace_s=grace_s)
    for q in queues:
        if q is not None:
            try:
                q.cancel_join_thread()
            except Exception:
                pass
            try:
                q.close()
            except Exception:
                pass
    return pending


def _push_latest(status_queue: Any, payload: dict[str, Any]) -> None:
    snap = copy.deepcopy(payload)
    try:
        status_queue.put_nowait(snap)
    except queue.Full:
        try:
            status_queue.get_nowait()
        except queue.Empty:
            pass
        try:
            status_queue.put_nowait(snap)
        except queue.Full:
            pass


# ── Device Enumeration ────────────────────────────────────────────────────────


def _enumerate_realsense_in_child(result_queue: Any) -> None:
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except Exception:
        pass
    try:
        import pyrealsense2 as rs
    except (ImportError, OSError) as exc:
        result_queue.put({"devices": [], "error": f"pyrealsense2 unavailable: {exc}"})
        return
    devices: dict[str, dict[str, Any]] = {}
    try:
        ctx = rs.context()
        for dev in ctx.query_devices():
            if not dev.supports(rs.camera_info.serial_number):
                continue
            serial = str(dev.get_info(rs.camera_info.serial_number)).strip()
            if not serial or serial in devices:
                continue
            name = (
                str(dev.get_info(rs.camera_info.name)).strip()
                if dev.supports(rs.camera_info.name)
                else "Intel RealSense"
            )
            usb_type = (
                str(dev.get_info(rs.camera_info.usb_type_descriptor)).strip()
                if dev.supports(rs.camera_info.usb_type_descriptor)
                else "unknown"
            )
            devices[serial] = {
                "path": f"realsense://{serial}",
                "kind": "realsense",
                "serial_number": serial,
                "name": name,
                "usb_type": usb_type,
                "channels": list(CHANNELS),
                "formats": ["BGR8"],
                "resolutions": ["1280x720", "640x480"],
            }
        result_queue.put({"devices": [devices[s] for s in sorted(devices)], "error": None})
    except Exception as exc:
        result_queue.put({"devices": [], "error": str(exc)})


def enumerate_realsense_devices(*, timeout_s: float = 5.0) -> list[dict[str, Any]]:
    """Enumerate Intel RealSense USB cameras in an isolated child process."""
    global _last_rs_enum_error
    ctx = mp.get_context("spawn")
    q = ctx.Queue(maxsize=1)
    proc = ctx.Process(
        target=_enumerate_realsense_in_child,
        args=(q,),
        name="jetson-realsense-enum",
        daemon=True,
    )
    grace_s = 0.2
    try:
        proc.start()
        try:
            payload = q.get(timeout=timeout_s)
        except queue.Empty:
            grace_s = 0.0
            payload = {
                "error": (
                    f"RealSense USB scan timed out after {timeout_s:g}s"
                    if proc.is_alive()
                    else f"RealSense USB scan exited with code {proc.exitcode}"
                )
            }
    finally:
        _close_ipc(proc if proc.pid is not None else None, q, grace_s=grace_s)

    err = payload.get("error")
    if err:
        err = " ".join(str(err).splitlines())[:300]
        if err != _last_rs_enum_error:
            _last_rs_enum_error = err
            log.warning("[ext_camera] RealSense enumeration note: %s", err)
        return []
    _last_rs_enum_error = None
    return list(payload.get("devices") or [])


def _v4l2_usb_identity(video_path: str) -> str:
    """Return a stable USB sysfs path identifier for a V4L2 node, if backed by USB."""
    dev_link = Path("/sys/class/video4linux") / Path(video_path).name / "device"
    try:
        resolved = dev_link.resolve(strict=True)
        for parent in (resolved, *resolved.parents):
            if (parent / "idVendor").is_file() and (parent / "idProduct").is_file():
                # Stable physical USB port topology name, e.g. "2-1.3".
                return parent.name
    except OSError:
        return ""
    return ""


def parse_v4l2_formats(fmt_out: str) -> tuple[list[str], list[str]]:
    """Parse ``v4l2-ctl --list-formats-ext`` output into (fourcc_formats, resolutions)."""
    formats = list(dict.fromkeys(f.rstrip() for f in re.findall(r"\[\d+\]:\s*'([^']{1,4})'", fmt_out)))
    resolutions: list[str] = []
    for line in fmt_out.splitlines():
        m = re.search(r"Size:\s*Discrete\s+(\d+x\d+)", line)
        if m and m.group(1) not in resolutions:
            resolutions.append(m.group(1))
    return formats, resolutions


def enumerate_uvc_devices() -> list[dict[str, Any]]:
    """Enumerate generic USB UVC cameras, excluding RealSense nodes and Tegra internal nodes."""
    devices: list[dict[str, Any]] = []
    seen_usb_nodes: set[str] = set()

    for path in sorted(glob.glob("/dev/video*")):
        try:
            info = subprocess.check_output(
                ["v4l2-ctl", "-d", path, "--info"],
                text=True,
                timeout=2,
                stderr=subprocess.DEVNULL,
                env={**os.environ, "LC_ALL": "C"},
            )
        except Exception:
            continue

        lower_info = info.lower()
        # RealSense cameras are handled through pyrealsense2 (supporting RGB + depth + IR).
        if "realsense" in lower_info:
            continue
        # Skip Tegra internal camera/video engines that are not USB UVC devices.
        if "tegra-camrtc" in lower_info or "vi-output" in lower_info:
            continue

        caps = info.split("Device Caps", 1)[-1].split("Media Driver Info", 1)[0]
        if "Video Capture" not in caps:
            continue

        name = "USB Camera"
        bus_info = ""
        for line in info.splitlines():
            if "Card type" in line:
                name = line.split(":", 1)[-1].strip() or name
            elif "Bus info" in line:
                bus_info = line.split(":", 1)[-1].strip()

        formats: list[str] = []
        resolutions: list[str] = []
        fmt_probe_ok = False
        try:
            fmt_out = subprocess.check_output(
                ["v4l2-ctl", "-d", path, "--list-formats-ext"],
                text=True,
                timeout=2,
                stderr=subprocess.DEVNULL,
                env={**os.environ, "LC_ALL": "C"},
            )
            fmt_probe_ok = True
            formats, resolutions = parse_v4l2_formats(fmt_out)
        except Exception:
            pass

        if fmt_probe_ok and not formats:
            continue

        usb_port = _v4l2_usb_identity(path)
        stable_id = f"uvc://{usb_port}" if usb_port else path
        if stable_id in seen_usb_nodes:
            # Some UVC webcams expose a second capture node on the same USB port; keep primary.
            continue
        seen_usb_nodes.add(stable_id)

        devices.append(
            {
                "path": stable_id,
                "video_node": path,
                "kind": "uvc",
                "name": name,
                "bus_info": bus_info,
                "usb_port": usb_port,
                "channels": ["rgb"],
                "formats": formats,
                "resolutions": resolutions or ["1280x720", "640x480"],
            }
        )
    return devices


def enumerate_cameras(*, realsense_timeout_s: float = 5.0) -> list[dict[str, Any]]:
    """Return all available USB cameras: Intel RealSense first, then generic USB UVC."""
    return [
        *enumerate_realsense_devices(timeout_s=realsense_timeout_s),
        *enumerate_uvc_devices(),
    ]


# ── RealSense Shared Child Process ────────────────────────────────────────────


@dataclass
class _Route:
    channel: str
    requested: float
    generation: int = 0
    frames: int = 0
    last_frame: float | None = None

    def timeout(self, now: float) -> str | None:
        if self.last_frame is None:
            if now - self.requested >= STARTUP_SECONDS:
                return f"{self.channel} startup timed out"
        elif now - self.last_frame >= STALE_SECONDS:
            return f"{self.channel} stream stalled"
        return None


def _build_rs_status(routes: dict[str, _Route], state: dict[str, Any], error: str | None) -> dict[str, Any]:
    return {
        "routes": {
            k: {"channel": r.channel, "frames": r.frames, "generation": r.generation, "last_frame": r.last_frame}
            for k, r in routes.items()
        },
        "metadata": state.get("metadata", {}),
        "profiles": state.get("profiles", {}),
        "device_name": state.get("device_name"),
        "usb_type": state.get("usb_type"),
        "depth_scale_m": state.get("depth_scale_m"),
        "error": error,
        "reported_at": time.monotonic(),
    }


def _drain_rs_commands(commands: Any, routes: dict[str, _Route]) -> None:
    while True:
        try:
            updated = commands.get_nowait()
        except queue.Empty:
            break
        now = time.monotonic()
        for key in list(routes):
            if key not in updated:
                del routes[key]
        for key, route in updated.items():
            if key not in routes or routes[key].generation != route.generation:
                routes[key] = _Route(route.channel, now, route.generation)


def _select_realsense_by_serial(rs: Any, context: Any, serial_number: str) -> Any:
    matches = [
        dev
        for dev in context.query_devices()
        if dev.supports(rs.camera_info.serial_number)
        and str(dev.get_info(rs.camera_info.serial_number)).strip() == serial_number
    ]
    if len(matches) != 1:
        raise RuntimeError(f"RealSense 相机 ({serial_number}) 当前不可用（找到 {len(matches)} 台匹配设备）")
    return matches[0]


def _realsense_capture_once(
    namespace: str,
    serial_number: str,
    routes: dict[str, _Route],
    commands: Any,
    quit_event: Any,
    status_queue: Any,
    *,
    domain_id: int | None,
    jpeg_quality: int,
    last_state: dict[str, Any],
) -> None:
    import cv2
    import pyrealsense2 as rs
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    ctx = rs.context()
    dev = _select_realsense_by_serial(rs, ctx, serial_number)
    device_name = (
        str(dev.get_info(rs.camera_info.name)).strip()
        if dev.supports(rs.camera_info.name)
        else "Intel RealSense"
    )
    usb_type = (
        str(dev.get_info(rs.camera_info.usb_type_descriptor)).strip()
        if dev.supports(rs.camera_info.usb_type_descriptor)
        else "unknown"
    )
    usb3 = usb_type.startswith("3")
    fps = 15 if usb3 else 6
    rgb_w = RGB_USB3_WIDTH if usb3 else RGB_USB2_WIDTH
    rgb_h = RGB_USB3_HEIGHT if usb3 else RGB_USB2_HEIGHT
    scale = float(dev.first_depth_sensor().get_depth_scale())
    if not np.isfinite(scale) or scale <= 0:
        raise RuntimeError("RealSense 返回了无效的深度比例因子 (depth_scale)")

    profiles = {
        "rgb": {"width": rgb_w, "height": rgb_h, "fps": fps},
        "depth": {"width": DEPTH_WIDTH, "height": DEPTH_HEIGHT, "fps": fps},
        "infrared": {"width": DEPTH_WIDTH, "height": DEPTH_HEIGHT, "fps": fps},
    }
    cfg = rs.config()
    cfg.enable_device(serial_number)
    cfg.enable_stream(rs.stream.color, rgb_w, rgb_h, rs.format.bgr8, fps)
    cfg.enable_stream(rs.stream.depth, DEPTH_WIDTH, DEPTH_HEIGHT, rs.format.z16, fps)
    cfg.enable_stream(rs.stream.infrared, 1, DEPTH_WIDTH, DEPTH_HEIGHT, rs.format.y8, fps)

    pipeline = rs.pipeline(ctx)
    ros_node = None
    publishers: dict[str, tuple[str, Any]] = {}
    rclpy_started = False
    try:
        profile = pipeline.start(cfg)
        metadata: dict[str, dict[str, Any]] = {}
        for ch, spec in (("rgb", (rs.stream.color,)), ("depth", (rs.stream.depth,)), ("infrared", (rs.stream.infrared, 1))):
            try:
                metadata[ch] = _extract_realsense_intrinsics(profile.get_stream(*spec).as_video_stream_profile())
            except Exception:
                metadata[ch] = {}

        last_state.update(
            metadata=metadata,
            profiles=profiles,
            device_name=device_name,
            usb_type=usb_type,
            depth_scale_m=scale,
        )

        rclpy.init(domain_id=domain_id)
        rclpy_started = True
        suffix = hashlib.sha256(serial_number.encode()).hexdigest()[:12]
        ros_node = rclpy.create_node(f"{namespace}_ext_cam_{suffix}")

        now_mono = time.monotonic()
        for r in routes.values():
            r.requested = now_mono
        last_report = 0.0
        _push_latest(status_queue, _build_rs_status(routes, last_state, None))

        while not quit_event.is_set():
            _drain_rs_commands(commands, routes)
            if not routes:
                break
            for key in list(publishers):
                if key not in routes or publishers[key][0] != routes[key].channel:
                    ros_node.destroy_publisher(publishers.pop(key)[1])
            for key, route in routes.items():
                if key not in publishers:
                    topic = f"/{namespace}/ext_camera/{key.replace('-', '_')}/{route.channel}"
                    publishers[key] = (
                        route.channel,
                        ros_node.create_publisher(CompressedImage, topic, qos_profile_sensor_data),
                    )

            try:
                frameset = pipeline.wait_for_frames(200)
            except RuntimeError:
                frameset = None

            now_mono = time.monotonic()
            for route in routes.values():
                err = route.timeout(now_mono)
                if err:
                    raise RuntimeError(err)

            if frameset is not None:
                now_wall = time.time()
                sec = int(now_wall)
                nsec = int((now_wall - sec) * 1e9)
                encoded: dict[str, tuple[str, bytes]] = {}
                needed = {r.channel for r in routes.values()}

                if "rgb" in needed:
                    cf = frameset.get_color_frame()
                    if cf:
                        arr = np.asanyarray(cf.get_data())
                        if arr.ndim == 3 and arr.shape == (rgb_h, rgb_w, 3) and arr.dtype == np.uint8:
                            ok, jpg = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_quality])
                            if ok:
                                encoded["rgb"] = ("jpeg", jpg.tobytes())
                if "depth" in needed:
                    df = frameset.get_depth_frame()
                    if df:
                        encoded["depth"] = (DEPTH_ENCODING, encode_depth(np.asanyarray(df.get_data()), scale))
                if "infrared" in needed:
                    irf = frameset.get_infrared_frame(1)
                    if irf:
                        arr = np.asanyarray(irf.get_data())
                        if arr.ndim == 2 and arr.shape == (DEPTH_HEIGHT, DEPTH_WIDTH) and arr.dtype == np.uint8:
                            ok, jpg = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_quality])
                            if ok:
                                encoded["infrared"] = ("jpeg", jpg.tobytes())

                for key, route in routes.items():
                    if route.channel not in encoded or key not in publishers:
                        continue
                    fmt, payload = encoded[route.channel]
                    msg = CompressedImage()
                    msg.header.stamp.sec = sec
                    msg.header.stamp.nanosec = nsec
                    msg.header.frame_id = optical_frame_id(namespace, serial_number, route.channel)
                    msg.format = fmt
                    msg.data = payload
                    publishers[key][1].publish(msg)
                    route.frames += 1
                    route.last_frame = time.monotonic()

            if now_mono - last_report >= 0.2:
                _push_latest(status_queue, _build_rs_status(routes, last_state, None))
                last_report = now_mono
    finally:
        if ros_node is not None:
            try:
                ros_node.destroy_node()
            except Exception:
                pass
        if rclpy_started:
            try:
                rclpy.shutdown()
            except Exception:
                pass
        try:
            pipeline.stop()
        except Exception:
            pass


def _realsense_worker(
    namespace: str,
    serial_number: str,
    routes: dict[str, _Route],
    commands: Any,
    quit_event: Any,
    status_queue: Any,
    domain_id: int | None,
    jpeg_quality: int,
) -> None:
    from common import logsafe

    logsafe.install(check_fd=False)
    last_state: dict[str, Any] = {
        "metadata": {},
        "profiles": {},
        "device_name": None,
        "usb_type": None,
        "depth_scale_m": None,
    }
    while not quit_event.is_set():
        _drain_rs_commands(commands, routes)
        if not routes:
            break
        try:
            _realsense_capture_once(
                namespace,
                serial_number,
                routes,
                commands,
                quit_event,
                status_queue,
                domain_id=domain_id,
                jpeg_quality=jpeg_quality,
                last_state=last_state,
            )
            if not routes:
                break
        except Exception as exc:
            for r in routes.values():
                r.last_frame = None
            _push_latest(status_queue, _build_rs_status(routes, last_state, str(exc)))
            if quit_event.wait(2.0):
                break


class SharedRealSenseSession:
    """Owns one spawned ``pyrealsense2`` child process per physical serial number."""

    def __init__(
        self,
        namespace: str,
        serial_number: str,
        *,
        domain_id: int | None = 42,
        jpeg_quality: int = 82,
    ) -> None:
        self.namespace = namespace
        self.serial_number = serial_number
        self.domain_id = domain_id
        self.jpeg_quality = jpeg_quality
        self._ctx = mp.get_context("spawn")
        self._lock = threading.RLock()
        self._routes: dict[str, _Route] = {}
        self._generation = 0
        self._proc: Any = None
        self._commands: Any = None
        self._quit: Any = None
        self._status_q: Any = None
        self._poller: threading.Thread | None = None
        self._status: dict[str, Any] = {}
        self._pending: Any = None

    def _usb_busy(self) -> bool:
        if self._pending is None:
            return False
        if self._pending.is_alive():
            return True
        try:
            self._pending.close()
        except Exception:
            pass
        self._pending = None
        return False

    def is_empty(self) -> bool:
        with self._lock:
            return not self._routes and self._proc is None and not self._usb_busy()

    def _poll_status(self, status_q: Any, quit_ev: Any) -> None:
        while not quit_ev.is_set():
            try:
                snap = status_q.get(timeout=0.25)
            except queue.Empty:
                continue
            except Exception:
                break
            with self._lock:
                self._status = snap

    def start(self, instance_id: str, channel: str) -> dict[str, Any]:
        with self._lock:
            if self._usb_busy():
                raise RuntimeError(f"RealSense {self.serial_number} 上一次采集进程仍在释放 USB")
            cur = self._routes.get(instance_id)
            if cur is None or cur.channel != channel:
                self._generation += 1
                self._routes[instance_id] = _Route(channel=channel, requested=time.monotonic(), generation=self._generation)
            if self._proc is None or not self._proc.is_alive():
                self._shutdown_worker_locked()
                self._commands = self._ctx.Queue()
                self._quit = self._ctx.Event()
                self._status_q = self._ctx.Queue(maxsize=4)
                self._status = {}
                self._proc = self._ctx.Process(
                    target=_realsense_worker,
                    args=(
                        self.namespace,
                        self.serial_number,
                        copy.deepcopy(self._routes),
                        self._commands,
                        self._quit,
                        self._status_q,
                        self.domain_id,
                        self.jpeg_quality,
                    ),
                    name=f"jetson-rs-{self.serial_number[-8:]}",
                    daemon=True,
                )
                self._proc.start()
                self._poller = threading.Thread(
                    target=self._poll_status,
                    args=(self._status_q, self._quit),
                    name=f"jetson-rs-poll-{self.serial_number[-8:]}",
                    daemon=True,
                )
                self._poller.start()
            else:
                self._commands.put(copy.deepcopy(self._routes))
            return self.info(instance_id, channel)

    def stop(self, instance_id: str) -> None:
        with self._lock:
            self._routes.pop(instance_id, None)
            if not self._routes:
                self._shutdown_worker_locked()
            elif self._commands is not None and self._proc is not None and self._proc.is_alive():
                self._commands.put(copy.deepcopy(self._routes))

    def shutdown(self) -> None:
        with self._lock:
            self._routes.clear()
            self._shutdown_worker_locked()

    def _shutdown_worker_locked(self) -> None:
        if self._quit is not None:
            self._quit.set()
        proc, commands, status_q, poller = self._proc, self._commands, self._status_q, self._poller
        self._proc = self._commands = self._quit = self._status_q = self._poller = None
        if proc is not None:
            self._pending = _close_ipc(proc, commands, status_q, grace_s=3.0)
        if poller is not None:
            poller.join(timeout=1.0)

    def info(self, instance_id: str, channel: str) -> dict[str, Any]:
        with self._lock:
            active = instance_id in self._routes
            alive = self._proc is not None and self._proc.is_alive()
            snap = copy.deepcopy(self._status)

        route_info = (snap.get("routes") or {}).get(instance_id) or {}
        err = snap.get("error")
        frames = int(route_info.get("frames", 0))
        last_frame = route_info.get("last_frame")
        fresh = last_frame is not None and (time.monotonic() - float(last_frame)) < STALE_SECONDS

        if not active:
            state = "idle"
        elif err:
            state = "error"
        elif not alive:
            state = "error"
            err = f"RealSense 采集进程已退出 ({self.serial_number})"
        elif fresh and frames > 0:
            state = "running"
        else:
            state = "starting"

        topic = f"/{self.namespace}/ext_camera/{instance_id.replace('-', '_')}/{channel}"
        prof = (snap.get("profiles") or {}).get(channel) or {}
        intr = (snap.get("metadata") or {}).get(channel) or {}
        vendor_meta = {"serial_number": self.serial_number, "device_name": snap.get("device_name") or ""}
        vendor_meta.update(intr.get("vendor") or {})
        cam_info = build_camera_info(
            topic=topic,
            id=f"nvidia/jetson_orin/ext_camera/{self.serial_number}/{channel}",
            format=TOPIC_FORMATS[channel],
            width=intr.get("width") or prof.get("width"),
            height=intr.get("height") or prof.get("height"),
            distortion_model=intr.get("distortion_model", "unknown"),
            D=intr.get("D"),
            K=intr.get("K"),
            source="vendor-spec" if intr.get("K") else "unknown",
            pipeline=("nvidia/jetson_orin/ext_camera",),
            vendor=vendor_meta,
        )
        result: dict[str, Any] = {
            "state": state,
            "fresh": fresh,
            "frames": frames,
            "channel": channel,
            "device_kind": "realsense",
            "device_name": snap.get("device_name") or f"Intel RealSense ({self.serial_number})",
            "serial_number": self.serial_number,
            "usb_type": snap.get("usb_type"),
            "depth_scale_m": snap.get("depth_scale_m"),
            "profile": prof,
            "semantics": stream_semantics(self.namespace, self.serial_number, channel),
            "camera_info": [cam_info],
            "topic_in": [],
            "topic_out": [{"topic": topic, "format": TOPIC_FORMATS[channel], "desc": f"RealSense {channel}"}],
        }
        if err:
            result["error"] = err
        return result


# ── Generic USB UVC Child Process ─────────────────────────────────────────────


def _uvc_capture_worker(
    video_node: str,
    device_id: str,
    namespace: str,
    instance_id: str,
    fps: int,
    width: int,
    height: int,
    pixel_format: str,
    available_formats: list[str],
    jpeg_quality: int,
    domain_id: int | None,
    quit_event: Any,
    status_queue: Any,
) -> None:
    from common import logsafe

    logsafe.install(check_fd=False)
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    status: dict[str, Any] = {"frames": 0, "last_frame": None, "error": None, "fourcc": "", "width": width, "height": height}
    cap = None
    node = None
    rclpy_started = False
    try:
        cap = cv2.VideoCapture(video_node, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap = cv2.VideoCapture(video_node)
        if not cap.isOpened():
            raise RuntimeError(f"无法打开 USB 相机节点: {video_node}")

        chosen_fourcc = None
        if pixel_format == "auto":
            for cand in _FOURCC_PRIORITY:
                if cand in available_formats:
                    chosen_fourcc = cand
                    break
        else:
            chosen_fourcc = pixel_format
        if chosen_fourcc:
            try:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*chosen_fourcc))
            except Exception:
                pass

        actual_i = int(cap.get(cv2.CAP_PROP_FOURCC))
        actual_str = "".join(chr((actual_i >> (8 * i)) & 0xFF) for i in range(4))
        mjpg_passthrough = actual_str == "MJPG"
        if mjpg_passthrough:
            cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        status["fourcc"] = actual_str
        status["width"] = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or width)
        status["height"] = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or height)

        rclpy.init(domain_id=domain_id)
        rclpy_started = True
        node_name = re.sub(r"[^a-zA-Z0-9_]", "_", f"{namespace}_uvc_{instance_id}")[:64]
        node = rclpy.create_node(node_name)
        topic = f"/{namespace}/ext_camera/{instance_id.replace('-', '_')}/rgb"
        pub = node.create_publisher(CompressedImage, topic, qos_profile_sensor_data)

        started_at = time.monotonic()
        last_report = 0.0
        _push_latest(status_queue, status)

        while not quit_event.is_set() and rclpy.ok():
            ok, frame = cap.read()
            now = time.monotonic()
            if not ok or frame is None:
                if status["last_frame"] is None and (now - started_at) >= STARTUP_SECONDS:
                    raise RuntimeError("USB 相机启动超时，未收到图像帧")
                if status["last_frame"] is not None and (now - status["last_frame"]) >= STALE_SECONDS:
                    raise RuntimeError("USB 相机画面中断（设备可能已断开）")
                time.sleep(0.05)
                continue

            if mjpg_passthrough:
                jpeg_bytes = frame.tobytes()
            else:
                enc_ok, jpg = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_quality])
                if not enc_ok:
                    continue
                jpeg_bytes = jpg.tobytes()

            msg = CompressedImage()
            now_wall = time.time()
            msg.header.stamp.sec = int(now_wall)
            msg.header.stamp.nanosec = int((now_wall - int(now_wall)) * 1e9)
            msg.header.frame_id = optical_frame_id(namespace, device_id, "rgb") or f"{namespace}_uvc_rgb_optical"
            msg.format = "jpeg"
            msg.data = jpeg_bytes
            pub.publish(msg)

            status["frames"] += 1
            status["last_frame"] = now
            if now - last_report >= 0.2:
                _push_latest(status_queue, status)
                last_report = now
    except Exception as exc:
        status["error"] = str(exc)
        _push_latest(status_queue, status)
    finally:
        if cap is not None:
            try:
                cap.release()
            except Exception:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if rclpy_started:
            try:
                rclpy.shutdown()
            except Exception:
                pass


class _UvcCameraHandle:
    def __init__(
        self,
        device: dict[str, Any],
        namespace: str,
        instance_id: str,
        *,
        fps: int,
        width: int,
        height: int,
        pixel_format: str,
        jpeg_quality: int,
        domain_id: int | None,
    ) -> None:
        self.device = device
        self.namespace = namespace
        self.instance_id = instance_id
        self.fps = fps
        self.width = width
        self.height = height
        self.pixel_format = pixel_format
        self.jpeg_quality = jpeg_quality
        self.domain_id = domain_id
        self._ctx = mp.get_context("spawn")
        self._lock = threading.RLock()
        self._proc: Any = None
        self._quit: Any = None
        self._status_q: Any = None
        self._poller: threading.Thread | None = None
        self._status: dict[str, Any] = {}
        self._started = False

    def _poll(self, q: Any, quit_ev: Any) -> None:
        while not quit_ev.is_set():
            try:
                snap = q.get(timeout=0.25)
            except queue.Empty:
                continue
            except Exception:
                break
            with self._lock:
                self._status = snap

    def start(self) -> dict[str, Any]:
        with self._lock:
            if self._proc is not None and self._proc.is_alive():
                return self.info()
            self._quit = self._ctx.Event()
            self._status_q = self._ctx.Queue(maxsize=4)
            self._status = {}
            self._proc = self._ctx.Process(
                target=_uvc_capture_worker,
                args=(
                    self.device.get("video_node", self.device["path"]),
                    self.device["path"],
                    self.namespace,
                    self.instance_id,
                    self.fps,
                    self.width,
                    self.height,
                    self.pixel_format,
                    list(self.device.get("formats") or []),
                    self.jpeg_quality,
                    self.domain_id,
                    self._quit,
                    self._status_q,
                ),
                name=f"jetson-uvc-{self.instance_id}",
                daemon=True,
            )
            self._proc.start()
            self._poller = threading.Thread(
                target=self._poll,
                args=(self._status_q, self._quit),
                name=f"jetson-uvc-poll-{self.instance_id}",
                daemon=True,
            )
            self._poller.start()
            self._started = True
            return self.info()

    def stop(self) -> None:
        with self._lock:
            self._started = False
            if self._quit is not None:
                self._quit.set()
            proc, status_q, poller = self._proc, self._status_q, self._poller
            self._proc = self._quit = self._status_q = self._poller = None
        if proc is not None:
            _close_ipc(proc, status_q, grace_s=3.0)
        if poller is not None:
            poller.join(timeout=1.0)

    def info(self) -> dict[str, Any]:
        with self._lock:
            started = self._started
            alive = self._proc is not None and self._proc.is_alive()
            snap = dict(self._status)

        frames = int(snap.get("frames", 0))
        last_frame = snap.get("last_frame")
        fresh = last_frame is not None and (time.monotonic() - float(last_frame)) < STALE_SECONDS
        err = snap.get("error")

        if not started:
            state = "idle"
        elif err:
            state = "error"
        elif not alive:
            state = "error"
            err = "USB 相机采集进程已退出"
        elif fresh and frames > 0:
            state = "running"
        else:
            state = "starting"

        topic = f"/{self.namespace}/ext_camera/{self.instance_id.replace('-', '_')}/rgb"
        dev_ident = re.sub(r"[^A-Za-z0-9_.-]", "_", str(self.device.get("usb_port") or self.device["path"]))
        cam_info = build_camera_info(
            topic=topic,
            id=f"nvidia/jetson_orin/ext_camera/{dev_ident}/rgb",
            format="image/jpeg",
            width=int(snap.get("width") or self.width),
            height=int(snap.get("height") or self.height),
            source="unknown",
            pipeline=("nvidia/jetson_orin/ext_camera",),
            vendor={"device_name": self.device.get("name", ""), "device_path": self.device["path"]},
        )
        result: dict[str, Any] = {
            "state": state,
            "fresh": fresh,
            "frames": frames,
            "channel": "rgb",
            "device_kind": "uvc",
            "device_name": self.device.get("name", ""),
            "video_node": self.device.get("video_node", self.device["path"]),
            "profile": {"width": int(snap.get("width") or self.width), "height": int(snap.get("height") or self.height), "fps": self.fps},
            "camera_info": [cam_info],
            "topic_in": [],
            "topic_out": [{"topic": topic, "format": "image/jpeg", "desc": "USB UVC RGB"}],
        }
        if err:
            result["error"] = err
        return result


class _RealSenseHandle:
    def __init__(self, session: SharedRealSenseSession, instance_id: str, channel: str) -> None:
        self.session = session
        self.instance_id = instance_id
        self.channel = channel

    def start(self) -> dict[str, Any]:
        return self.session.start(self.instance_id, self.channel)

    def stop(self) -> None:
        self.session.stop(self.instance_id)

    def info(self) -> dict[str, Any]:
        return self.session.info(self.instance_id, self.channel)


# ── ExtCameraPlugin ───────────────────────────────────────────────────────────


def _usb_video_fingerprint() -> tuple[tuple[str, ...], tuple[str, ...]]:
    """Cheap (<1 ms) snapshot of V4L2 nodes and USB vendor/product IDs for hotplug detection."""
    videos = tuple(sorted(glob.glob("/dev/video*")))
    usb_ids: list[str] = []
    for dev_dir in sorted(glob.glob("/sys/bus/usb/devices/*")):
        vid_path = Path(dev_dir) / "idVendor"
        pid_path = Path(dev_dir) / "idProduct"
        if vid_path.is_file() and pid_path.is_file():
            try:
                vid = vid_path.read_text(encoding="utf-8", errors="ignore").strip()
                pid = pid_path.read_text(encoding="utf-8", errors="ignore").strip()
                usb_ids.append(f"{Path(dev_dir).name}:{vid}:{pid}")
            except OSError:
                continue
    return videos, tuple(usb_ids)


class ExtCameraPlugin:
    """Multi-instance external USB camera card (UVC RGB + Intel RealSense RGB/Depth/IR)."""

    PREFIX = "ext_camera"

    def __init__(
        self,
        config: dict[str, Any],
        namespace: str,
        *,
        domain_id: int | None = 42,
        enumerator: Callable[[], list[dict[str, Any]]] | None = None,
        realsense_session_factory: Callable[[str], SharedRealSenseSession] | None = None,
        uvc_handle_factory: Callable[..., Any] | None = None,
        refresh_event: threading.Event | None = None,
        fingerprint_fn: Callable[[], Any] | None = None,
    ) -> None:
        cfg = config or {}
        self._namespace = namespace
        self._domain_id = domain_id
        self._jpeg_quality = int(cfg.get("jpeg_quality", 82))
        self._default_fps = int(cfg.get("default_fps", 15))
        self._default_resolution = str(cfg.get("default_resolution", "1280x720"))
        self._rs_enum_timeout_s = float(cfg.get("realsense_enum_timeout_s", 5.0))
        self._hotplug_poll_s = float(cfg.get("hotplug_poll_s", 2.0))
        self._enumerator = enumerator or (lambda: enumerate_cameras(realsense_timeout_s=self._rs_enum_timeout_s))
        self._rs_session_factory = realsense_session_factory or (
            lambda serial: SharedRealSenseSession(
                self._namespace,
                serial,
                domain_id=self._domain_id,
                jpeg_quality=self._jpeg_quality,
            )
        )
        self._uvc_handle_factory = uvc_handle_factory or self._default_uvc_factory
        self._refresh_event = refresh_event
        self._fingerprint_fn = fingerprint_fn or _usb_video_fingerprint
        self._lock = threading.RLock()
        self._devices: list[dict[str, Any]] = []
        self._next_refresh = 0.0
        self._help_text = "支持通用 USB UVC 相机（RGB）与 Intel RealSense 深度相机（RGB / 深度 / 红外）；插入 USB 相机后自动刷新。"
        self._instance_cfg: dict[str, dict[str, Any]] = {}
        self._handles: dict[str, Any] = {}
        self._rs_sessions: dict[str, SharedRealSenseSession] = {}
        self._device_locks: dict[str, threading.Lock] = {}
        self._watch_stop = threading.Event()
        self._watch_thread: threading.Thread | None = None
        self._last_fingerprint: Any = None

    def _device_lock(self, device_path: str) -> threading.Lock:
        with self._lock:
            lock = self._device_locks.get(device_path)
            if lock is None:
                lock = threading.Lock()
                self._device_locks[device_path] = lock
            return lock

    def _default_uvc_factory(self, device: dict[str, Any], instance_id: str, cfg: dict[str, Any]) -> _UvcCameraHandle:
        w, h = map(int, cfg["resolution"].split("x"))
        return _UvcCameraHandle(
            device,
            self._namespace,
            instance_id,
            fps=int(cfg["fps"]),
            width=w,
            height=h,
            pixel_format=str(cfg["pixel_format"]),
            jpeg_quality=self._jpeg_quality,
            domain_id=self._domain_id,
        )

    def _watch_hotplug(self) -> None:
        while not self._watch_stop.wait(self._hotplug_poll_s):
            try:
                fp = self._fingerprint_fn()
            except Exception:
                continue
            if fp == self._last_fingerprint:
                continue
            self._last_fingerprint = fp
            # Wait briefly for V4L2/RealSense interfaces to finish binding after USB attach.
            if self._watch_stop.wait(0.8):
                break
            try:
                self._refresh_devices(force=True)
            except Exception as exc:
                log.debug("[ext_camera] hotplug refresh failed: %s", exc)

    def start(self) -> None:
        self._watch_stop.clear()
        try:
            self._last_fingerprint = self._fingerprint_fn()
        except Exception:
            self._last_fingerprint = None
        self._refresh_devices(force=True)
        if self._hotplug_poll_s > 0 and (self._watch_thread is None or not self._watch_thread.is_alive()):
            self._watch_thread = threading.Thread(
                target=self._watch_hotplug,
                name="jetson-ext-camera-watch",
                daemon=True,
            )
            self._watch_thread.start()

    def _stop_all_handles(self) -> None:
        with self._lock:
            handles = list(self._handles.values())
            sessions = list(self._rs_sessions.values())
            self._handles.clear()
            self._rs_sessions.clear()
        for h in handles:
            try:
                h.stop()
            except Exception:
                pass
        for sess in sessions:
            try:
                sess.shutdown()
            except Exception:
                pass

    def stop(self) -> None:
        self._watch_stop.set()
        watch = self._watch_thread
        self._watch_thread = None
        if watch is not None and watch.is_alive():
            watch.join(timeout=2.0)
        self._stop_all_handles()

    def _refresh_devices(self, *, force: bool = False) -> list[dict[str, Any]]:
        with self._lock:
            if not force and time.monotonic() < self._next_refresh:
                return list(self._devices)
        devices = self._enumerator()
        rs_n = sum(1 for d in devices if d.get("kind") == "realsense")
        uvc_n = sum(1 for d in devices if d.get("kind") != "realsense")
        help_text = f"已检测到 {rs_n} 台 RealSense 深度相机、{uvc_n} 台 USB UVC 相机（插入 USB 相机后自动刷新）。"
        refreshed_at = time.monotonic()
        with self._lock:
            old_sig = [(d.get("path"), d.get("video_node"), d.get("name")) for d in self._devices]
            new_sig = [(d.get("path"), d.get("video_node"), d.get("name")) for d in devices]
            changed = old_sig != new_sig
            self._devices = list(devices)
            self._help_text = help_text
            self._next_refresh = refreshed_at + ENUM_CACHE_TTL_S
        if changed and self._refresh_event is not None:
            self._refresh_event.set()
        return list(devices)

    def _camera_options(self, devices: list[dict[str, Any]], selected: str = "") -> list[dict[str, str]]:
        opts = []
        for d in devices:
            tag = "RealSense·RGB/深度" if d.get("kind") == "realsense" else "USB UVC·RGB"
            opts.append({"const": d["path"], "title": f"[{tag}] {d['name']} ({d['path']})"})
        if selected and not any(o["const"] == selected for o in opts):
            opts.append({"const": selected, "title": f"已选相机（当前离线）: {selected}"})
        return opts or [{"const": "", "title": "未检测到 USB 相机（请接入 Jetson USB-A 口，数秒内自动刷新）"}]

    def get_tool(self) -> dict[str, Any]:
        with self._lock:
            devices = list(self._devices)
            help_text = self._help_text
        resolutions = list(dict.fromkeys(r for d in devices for r in d.get("resolutions", []))) or [
            "1280x720",
            "640x480",
        ]
        formats = ["auto"] + list(
            dict.fromkeys(f for d in devices if d.get("kind") != "realsense" for f in d.get("formats", []))
        )
        return {
            "name": self.PREFIX,
            "type": "sensor",
            "multiInstance": True,
            "description": (
                "Jetson Orin 外接 USB 相机（通用 UVC 输出 RGB；Intel RealSense 支持 RGB、640x480 深度图与左近红外，"
                "同一 RealSense 多实例共享采集子进程）。"
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {"action": {"type": "string", "enum": ["start", "stop", "info"]}},
            },
            "configSchema": {
                "type": "object",
                "properties": {
                    "device_path": {
                        "type": "string",
                        "title": "相机设备（USB）",
                        "scope": "instance",
                        "oneOf": self._camera_options(devices),
                        "description": help_text,
                        "x-options-action": "detect",
                    },
                    "channel": {
                        "type": "string",
                        "title": "输出通道",
                        "scope": "instance",
                        "enum": list(CHANNELS),
                        "default": "rgb",
                        "description": "rgb 彩色图（image/jpeg）；depth 深度图（image/depth-zlib，仅 RealSense）；infrared 左近红外（仅 RealSense）",
                    },
                    "resolution": {
                        "type": "string",
                        "title": "RGB 分辨率",
                        "scope": "instance",
                        "enum": resolutions,
                        "default": self._default_resolution if self._default_resolution in resolutions else resolutions[0],
                        "description": "仅对 UVC RGB 生效；RealSense 深度/红外固定 640x480。",
                    },
                    "fps": {
                        "type": "integer",
                        "title": "RGB 帧率",
                        "scope": "instance",
                        "default": self._default_fps,
                        "minimum": 1,
                        "maximum": 60,
                        "description": "仅对 UVC RGB 生效；RealSense 按 USB3/USB2 自动选 15/6 fps。",
                    },
                    "pixel_format": {
                        "type": "string",
                        "title": "UVC 像素格式",
                        "scope": "instance",
                        "enum": formats,
                        "default": "auto",
                        "description": "仅对 UVC RGB 生效；auto 优先 MJPG 透传。",
                    },
                },
            },
            "topic_in": [],
            "topic_out": [{
                "desc": (
                    "外接相机当前通道视频流；因多实例可分别选择 rgb/infrared (image/jpeg) 或 depth (image/depth-zlib)，"
                    "工具级不写死单一 format，Agent Core 运行时按实例 info 返回的 topic 与 format 渲染。"
                )
            }],
        }

    def _topic_entry(self, instance_id: str, channel: str) -> list[dict[str, str]]:
        if not instance_id:
            return []
        topic = f"/{self._namespace}/{self.PREFIX}/{instance_id.replace('-', '_')}/{channel}"
        return [{"topic": topic, "format": TOPIC_FORMATS.get(channel, "image/jpeg")}]

    def _info(self, instance_id: str) -> dict[str, Any]:
        with self._lock:
            cfg = dict(self._instance_cfg.get(instance_id, {}))
            handle = self._handles.get(instance_id)
            devices = list(self._devices)
        channel = cfg.get("channel", "rgb")
        base = handle.info() if handle is not None else {"state": "idle"}
        return {
            **base,
            "channel": channel,
            "device_path": cfg.get("device_path", ""),
            "topic_in": [],
            "topic_out": base.get("topic_out") or self._topic_entry(instance_id, channel),
            "available_devices": devices,
            "active_instances": list(self._handles.keys()),
        }

    def _validate(self, cfg: dict[str, Any]) -> tuple[dict[str, Any], dict[str, Any]]:
        merged = dict(cfg)
        channel = str(merged.setdefault("channel", "rgb")).strip().lower()
        if channel not in CHANNELS:
            raise ValueError("channel 必须是 rgb、depth 或 infrared")
        merged["channel"] = channel

        # Reuse the background-refreshed device cache on the hot MCP path;
        # only trigger a synchronous re-scan when cache is empty or target is absent.
        with self._lock:
            devices = list(self._devices)
        path = str(merged.get("device_path") or "").strip()
        device = next((d for d in devices if d["path"] == path or d.get("video_node") == path), None) if path else (devices[0] if devices else None)
        if device is None:
            devices = self._refresh_devices(force=True)
            if not path and devices:
                path = devices[0]["path"]
            device = next((d for d in devices if d["path"] == path or d.get("video_node") == path), None)
        if device is None:
            raise ValueError(f"所选相机当前不可用 ({path or '未选择'})，请检查 USB 连接后重试")
        merged["device_path"] = device["path"]

        if channel != "rgb" and device.get("kind") != "realsense":
            raise ValueError("depth / infrared 通道需要 Intel RealSense 深度相机，当前所选设备为普通 USB UVC 相机")

        if device.get("kind") != "realsense":
            fps = self._default_fps if merged.get("fps") is None else merged["fps"]
            merged["fps"] = fps
            if isinstance(fps, bool) or not isinstance(fps, int) or not 1 <= fps <= 60:
                raise ValueError("RGB fps 必须是 1 到 60 之间的整数")
            avail_res = device.get("resolutions") or []
            default_res = self._default_resolution if self._default_resolution in avail_res else (avail_res[0] if avail_res else "1280x720")
            res = str(default_res if merged.get("resolution") is None else merged["resolution"])
            merged["resolution"] = res
            if not _RESOLUTION_RE.fullmatch(res):
                raise ValueError("RGB 分辨率格式必须为 WIDTHxHEIGHT")
            if avail_res and res not in avail_res:
                raise ValueError(f"所选相机不支持分辨率 {res}")
            fmt = str("auto" if merged.get("pixel_format") is None else merged["pixel_format"])
            merged["pixel_format"] = fmt
            if fmt != "auto" and device.get("formats") and fmt not in device["formats"]:
                raise ValueError(f"所选相机不支持像素格式 {fmt}")
        return merged, device

    def _make_handle(self, instance_id: str, cfg: dict[str, Any], device: dict[str, Any]) -> Any:
        if device.get("kind") == "realsense":
            serial = str(device["serial_number"])
            session = self._rs_sessions.get(serial)
            if session is None:
                session = self._rs_session_factory(serial)
                self._rs_sessions[serial] = session
            return _RealSenseHandle(session, instance_id, cfg["channel"])

        # Generic UVC node has one owner per physical device.
        for other_id in self._handles:
            other_cfg = self._instance_cfg.get(other_id, {})
            if other_id != instance_id and other_cfg.get("device_path") == cfg["device_path"]:
                raise ValueError("该 USB UVC 相机已被其他实例占用，请选择不同相机或先停止原实例")
        return self._uvc_handle_factory(device, instance_id, cfg)

    def _prune_empty_rs_sessions(self) -> None:
        for serial, sess in list(self._rs_sessions.items()):
            if sess.is_empty():
                self._rs_sessions.pop(serial, None)

    def _handle_detect(self, args: dict[str, Any]) -> dict[str, Any]:
        instance_id = str(args.get("instance_id") or "").strip()
        with self._lock:
            saved = dict(self._instance_cfg.get(instance_id, {}))
        selected = str(args.get("device_path", saved.get("device_path", "")) or "").strip()
        # Serve from the background-refreshed cache when warm so MCP detect stays fast.
        devices = self._refresh_devices(force=False)
        with self._lock:
            help_text = self._help_text
        return {
            "options": {"device_path": self._camera_options(devices, selected)},
            "help": {"device_path": help_text},
        }

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any] | None:
        if action == "detect":
            return self._handle_detect(args)

        instance_id = str(args.get("instance_id") or "").strip()

        if action == "info":
            if not instance_id:
                self._refresh_devices(force=False)
            return self._info(instance_id)

        if action == "stop":
            if instance_id:
                with self._lock:
                    handle = self._handles.pop(instance_id, None)
                if handle is not None:
                    handle.stop()
                with self._lock:
                    self._prune_empty_rs_sessions()
                return self._info(instance_id)
            self._stop_all_handles()
            return {"state": "idle", "topic_in": [], "topic_out": []}

        if action == "config":
            iid = instance_id or "default"
            if not _INSTANCE_ID_RE.fullmatch(iid):
                raise ValueError(f"无效的 instance_id: {iid!r}")
            with self._lock:
                previous = dict(self._instance_cfg.get(iid, {}))
            supplied = {
                k: args[k]
                for k in ("device_path", "channel", "resolution", "fps", "pixel_format")
                if k in args and args[k] is not None
            }
            merged_raw = {**previous, **supplied}
            # Allow saving empty device_path before a camera is selected (adapter_ok stays True).
            if not merged_raw.get("device_path"):
                with self._lock:
                    self._instance_cfg[iid] = merged_raw
                return {"status": "ok", "adapter_ok": True, **self._info(iid)}

            # Device enumeration and validation happen outside self._lock so other cards never stall.
            cfg, device = self._validate(merged_raw)
            changed = cfg != previous
            # Serialize handle swaps per physical device so concurrent UVC claims cannot race.
            with self._device_lock(cfg["device_path"]):
                old_handle = None
                new_handle = None
                with self._lock:
                    existing = self._handles.get(iid)
                    if existing is not None and changed:
                        new_handle = self._make_handle(iid, cfg, device)
                        old_handle = existing
                        self._handles[iid] = new_handle
                        self._instance_cfg[iid] = cfg
                    else:
                        self._instance_cfg[iid] = cfg
                if old_handle is not None:
                    old_handle.stop()
                if new_handle is not None:
                    new_handle.start()
                    with self._lock:
                        self._prune_empty_rs_sessions()
            return {"status": "ok", "adapter_ok": True, **self._info(iid)}

        if action == "start":
            if not _INSTANCE_ID_RE.fullmatch(instance_id):
                raise ValueError("multiInstance 卡片启动时必须提供有效的 instance_id")
            with self._lock:
                if any(
                    k != instance_id and k.replace("-", "_") == instance_id.replace("-", "_")
                    for k in self._instance_cfg
                ):
                    raise ValueError("instance_id 归一化后与已有实例 ROS topic 冲突")
                previous = dict(self._instance_cfg.get(instance_id, {}))
            supplied = {
                k: args[k]
                for k in ("device_path", "channel", "resolution", "fps", "pixel_format")
                if k in args and args[k] is not None
            }
            # Validate & enumerate cameras outside self._lock.
            cfg, device = self._validate({**previous, **supplied})
            changed = cfg != previous
            with self._device_lock(cfg["device_path"]):
                old_handle = None
                start_handle = None
                with self._lock:
                    existing = self._handles.get(instance_id)
                    if existing is not None and changed:
                        start_handle = self._make_handle(instance_id, cfg, device)
                        old_handle = existing
                        self._handles[instance_id] = start_handle
                        self._instance_cfg[instance_id] = cfg
                    else:
                        self._instance_cfg[instance_id] = cfg
                        if existing is None:
                            existing = self._make_handle(instance_id, cfg, device)
                            self._handles[instance_id] = existing
                        start_handle = existing
                if old_handle is not None:
                    old_handle.stop()
                if start_handle is not None:
                    start_handle.start()
                with self._lock:
                    self._prune_empty_rs_sessions()
            result = self._info(instance_id)
            if result["state"] in ("starting", "running"):
                result["readiness"] = result["state"]
                result["state"] = "running"
            return result

        return None

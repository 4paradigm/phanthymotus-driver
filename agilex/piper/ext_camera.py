"""Franka FR3-aligned multi-instance ext_camera card for AgileX PiPER.

Isolates librealsense in a spawned child process per USB serial (matching
franka/fr3, realman/rm75_6f_v, and agilex/piper/camera_worker.py) so a USB
stall or SDK abort can never take down the PiPER CAN arm driver. Reuses
common.camera_contract and agilex.piper.camera_depth's depth encoder and
factory intrinsics extractor.
"""
from __future__ import annotations

import copy
from dataclasses import dataclass
import hashlib
import logging
import multiprocessing as mp
import queue
import re
import threading
import time
from typing import Any, Callable

import numpy as np

from agilex.piper.camera_depth import (
    HEIGHT as DEPTH_HEIGHT,
    WIDTH as DEPTH_WIDTH,
    PiperCameraDepth,
    encode_depth,
    intrinsics as extract_intrinsics,
)
from common.camera_info import build as build_camera_info

log = logging.getLogger(__name__)

CHANNELS = ("rgb", "depth", "infrared")
TOPIC_FORMATS = {
    "rgb": "image/jpeg",
    "depth": "image/depth-zlib",
    "infrared": "image/jpeg",
}
DEPTH_ENCODING = PiperCameraDepth.ENCODING  # "16UC1; compressedDepth zlib"
RGB_USB3_WIDTH, RGB_USB3_HEIGHT = 1280, 720
RGB_USB2_WIDTH, RGB_USB2_HEIGHT = 640, 480
STARTUP_SECONDS = 10.0
STALE_SECONDS = 3.0
ENUM_CACHE_TTL_S = 2.0

_last_enum_error: str | None = None


def _frame_id(namespace: str, serial: str, channel: str) -> str | None:
    if not serial:
        return None
    identity = f"serial_{serial}" if serial.isascii() and serial.isalnum() else f"hex_{serial.encode('utf-8').hex()}"
    return f"{namespace}_{identity}_{channel}_optical"


def _channel_metadata(namespace: str, serial: str, channel: str) -> dict[str, Any]:
    semantics = {
        "rgb": "color",
        "depth": "native_depth_distance",
        "infrared": "left_near_infrared_intensity_not_temperature",
    }[channel]
    info: dict[str, Any] = {
        "frame_id": _frame_id(namespace, serial, channel),
        "timestamp_source": "publication_clock",
        "hardware_capture_timestamp_available": False,
        "image_semantics": semantics,
    }
    if channel == "depth":
        info.update(depth_aligned_to_rgb=False, depth_unit="mm", invalid_depth_value=0)
    return info


def _enumerate_in_child(result_queue: Any) -> None:
    """Run pyrealsense2 USB enumeration inside a spawned child process."""
    try:
        import pyrealsense2 as rs
    except (ImportError, OSError) as exc:
        result_queue.put({"devices": [], "error": f"pyrealsense2 unavailable: {exc}"})
        return
    devices: dict[str, dict[str, str]] = {}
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
            devices[serial] = {
                "path": f"realsense://{serial}",
                "serial_number": serial,
                "name": name,
            }
        result_queue.put({"devices": [devices[s] for s in sorted(devices)], "error": None})
    except Exception as exc:
        result_queue.put({"devices": [], "error": str(exc)})


def enumerate_realsense_devices(timeout_s: float = 3.0) -> list[dict[str, str]]:
    """Return connected Intel RealSense devices via a spawned child so libusb never runs in the CAN process."""
    global _last_enum_error
    ctx = mp.get_context("spawn")
    q = ctx.Queue(maxsize=1)
    proc = ctx.Process(target=_enumerate_in_child, args=(q,), name="piper-realsense-enum", daemon=True)
    proc.start()
    proc.join(timeout=timeout_s)
    if proc.is_alive():
        _terminate_process(proc)
        err = f"RealSense USB enumeration timed out after {timeout_s:g}s"
        if err != _last_enum_error:
            _last_enum_error = err
            log.warning("%s", err)
        return []
    try:
        payload = q.get_nowait()
    except queue.Empty:
        err = f"RealSense enumeration child exited with code {proc.exitcode}"
        if err != _last_enum_error:
            _last_enum_error = err
            log.warning("%s", err)
        return []
    err = payload.get("error")
    if err:
        if err != _last_enum_error:
            _last_enum_error = err
            log.warning("RealSense enumeration failed (check /dev mount and USB cgroup rules): %s", err)
        return []
    _last_enum_error = None
    return list(payload.get("devices") or [])


@dataclass
class _Route:
    channel: str
    requested: float
    frames: int = 0
    last_frame: float | None = None

    def timeout(self, now: float) -> str | None:
        if self.last_frame is None:
            if now - self.requested >= STARTUP_SECONDS:
                return f"{self.channel} startup timed out"
        elif now - self.last_frame >= STALE_SECONDS:
            return f"{self.channel} stream stalled"
        return None


def _select_realsense_by_serial(rs: Any, context: Any, serial_number: str) -> Any:
    matches = [
        dev
        for dev in context.query_devices()
        if dev.supports(rs.camera_info.serial_number)
        and str(dev.get_info(rs.camera_info.serial_number)).strip() == serial_number
    ]
    if len(matches) != 1:
        raise RuntimeError(
            f"Selected RealSense camera ({serial_number}) is unavailable "
            f"(found {len(matches)} matching device(s))"
        )
    return matches[0]


def _push_status(status_queue: Any, payload: dict[str, Any]) -> None:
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


def _capture_worker(
    namespace: str,
    serial_number: str,
    initial_routes: dict[str, str],
    commands: Any,
    quit_event: Any,
    status_queue: Any,
    domain_id: int | None = None,
) -> None:
    """Spawned child-process loop owning one librealsense pipeline per serial."""
    from common import logsafe

    logsafe.install(check_fd=False)
    routes = {k: _Route(ch, time.monotonic()) for k, ch in initial_routes.items()}
    last_state: dict[str, Any] = {
        "metadata": {},
        "profiles": {},
        "device_name": None,
        "usb_type": None,
        "depth_scale_m": None,
    }
    while not quit_event.is_set():
        _drain_commands(commands, routes)
        if not routes:
            break
        try:
            _capture_once(
                namespace, serial_number, routes, commands, quit_event, status_queue,
                domain_id=domain_id, last_state=last_state,
            )
            if not routes:
                break
        except Exception as exc:
            for r in routes.values():
                r.last_frame = None
            _push_status(
                status_queue,
                _build_worker_status(
                    routes,
                    last_state["metadata"],
                    last_state["profiles"],
                    str(exc),
                    device_name=last_state["device_name"],
                    usb_type=last_state["usb_type"],
                    depth_scale_m=last_state["depth_scale_m"],
                ),
            )
            if quit_event.wait(2.0):
                break


def _build_worker_status(
    routes: dict[str, _Route],
    metadata: dict[str, dict[str, Any]],
    profiles: dict[str, dict[str, int]],
    error: str | None,
    *,
    device_name: str | None = None,
    usb_type: str | None = None,
    depth_scale_m: float | None = None,
) -> dict[str, Any]:
    now = time.monotonic()
    return {
        "routes": {
            k: {
                "channel": r.channel,
                "frames": r.frames,
                "age_s": None if r.last_frame is None else round(max(0.0, now - r.last_frame), 3),
                "timeout_error": r.timeout(now),
            }
            for k, r in routes.items()
        },
        "metadata": metadata,
        "profiles": profiles,
        "device_name": device_name,
        "usb_type": usb_type,
        "depth_scale_m": depth_scale_m,
        "error": error,
        "reported_at": time.time(),
    }


def _drain_commands(commands: Any, routes: dict[str, _Route]) -> None:
    while True:
        try:
            updated = commands.get_nowait()
        except queue.Empty:
            break
        now = time.monotonic()
        for key in list(routes):
            if key not in updated:
                del routes[key]
        for key, ch in updated.items():
            cur = routes.get(key)
            if cur is None or cur.channel != ch:
                routes[key] = _Route(ch, now)


def _capture_once(
    namespace: str,
    serial_number: str,
    routes: dict[str, _Route],
    commands: Any,
    quit_event: Any,
    status_queue: Any,
    *,
    domain_id: int | None = None,
    last_state: dict[str, Any] | None = None,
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
        raise RuntimeError("RealSense reported an invalid depth scale")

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
                metadata[ch] = extract_intrinsics(profile.get_stream(*spec).as_video_stream_profile())
            except Exception:
                metadata[ch] = {}

        if last_state is not None:
            last_state["metadata"] = metadata
            last_state["profiles"] = profiles
            last_state["device_name"] = device_name
            last_state["usb_type"] = usb_type
            last_state["depth_scale_m"] = scale

        rclpy.init(domain_id=domain_id)
        rclpy_started = True
        suffix = hashlib.sha256(serial_number.encode()).hexdigest()[:12]
        ros_node = rclpy.create_node(f"{namespace}_ext_cam_{suffix}")

        now_mono = time.monotonic()
        for r in routes.values():
            r.requested = now_mono
        last_report = 0.0
        _push_status(
            status_queue,
            _build_worker_status(
                routes, metadata, profiles, None,
                device_name=device_name, usb_type=usb_type, depth_scale_m=scale,
            ),
        )

        while not quit_event.is_set():
            _drain_commands(commands, routes)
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
                now = time.time()
                sec = int(now)
                nsec = int((now - sec) * 1e9)
                encoded: dict[str, tuple[str, bytes]] = {}
                needed = {r.channel for r in routes.values()}

                if "rgb" in needed:
                    cf = frameset.get_color_frame()
                    if cf:
                        arr = np.asanyarray(cf.get_data())
                        if arr.ndim == 3 and arr.shape == (rgb_h, rgb_w, 3) and arr.dtype == np.uint8:
                            ok, jpg = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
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
                            ok, jpg = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
                            if ok:
                                encoded["infrared"] = ("jpeg", jpg.tobytes())

                for key, route in routes.items():
                    if route.channel not in encoded or key not in publishers:
                        continue
                    fmt, payload = encoded[route.channel]
                    msg = CompressedImage()
                    msg.header.stamp.sec = sec
                    msg.header.stamp.nanosec = nsec
                    msg.header.frame_id = _frame_id(namespace, serial_number, route.channel)
                    msg.format = fmt
                    msg.data = payload
                    publishers[key][1].publish(msg)
                    route.frames += 1
                    route.last_frame = time.monotonic()

            if now_mono - last_report >= 0.2:
                _push_status(
                    status_queue,
                    _build_worker_status(
                        routes, metadata, profiles, None,
                        device_name=device_name, usb_type=usb_type, depth_scale_m=scale,
                    ),
                )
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


def _terminate_process(proc: Any) -> None:
    """Stop a spawned capture worker cleanly, escalating to terminate/kill on USB stall."""
    if proc is None:
        return
    proc.join(timeout=3.0)
    if proc.is_alive():
        proc.terminate()
        proc.join(timeout=1.0)
    if proc.is_alive() and hasattr(proc, "kill"):
        proc.kill()
        proc.join(timeout=1.0)
    if hasattr(proc, "close"):
        try:
            proc.close()
        except Exception:
            pass


def _close_ipc(proc: Any, *queues: Any) -> None:
    """Reap a worker process and close all associated multiprocessing queues without leaking."""
    _terminate_process(proc)
    for pipe_queue in queues:
        if pipe_queue is not None:
            try:
                pipe_queue.cancel_join_thread()
            except Exception:
                pass
            try:
                pipe_queue.close()
            except Exception:
                pass


class SharedRealSenseSession:
    """Parent-side handle to one spawned librealsense child process per USB serial."""

    RESTART_BACKOFF_S = 2.0

    def __init__(self, namespace: str, serial_number: str, domain_id: int | None = None) -> None:
        self.namespace = namespace
        self.serial_number = serial_number
        self.domain_id = domain_id
        self._ctx = mp.get_context("spawn")
        self._lock = threading.RLock()
        self._routes: dict[str, str] = {}
        self._commands: Any = None
        self._quit: Any = None
        self._status_queue: Any = None
        self._proc: Any = None
        self._last_spawn_mono: float = 0.0
        self._status: dict[str, Any] = {"routes": {}, "metadata": {}, "profiles": {}, "error": None}

    def is_empty(self) -> bool:
        with self._lock:
            return not self._routes and not (self._proc is not None and self._proc.is_alive())

    def _drain_status(self) -> None:
        if self._status_queue is None:
            return
        while True:
            try:
                self._status = self._status_queue.get_nowait()
            except queue.Empty:
                break

    def _detach_handles(self) -> tuple[Any, Any, Any]:
        proc, cmds, sq = self._proc, self._commands, self._status_queue
        self._proc = self._commands = self._status_queue = self._quit = None
        return proc, cmds, sq

    def _spawn_locked(self) -> None:
        self._commands = self._ctx.Queue()
        self._quit = self._ctx.Event()
        self._status_queue = self._ctx.Queue(maxsize=4)
        self._status = {"routes": {}, "metadata": {}, "profiles": {}, "error": None}
        self._last_spawn_mono = time.monotonic()
        self._proc = self._ctx.Process(
            target=_capture_worker,
            args=(
                self.namespace,
                self.serial_number,
                dict(self._routes),
                self._commands,
                self._quit,
                self._status_queue,
                self.domain_id,
            ),
            name=f"piper-realsense-{self.serial_number}",
            daemon=True,
        )
        self._proc.start()

    def register(self, instance_id: str, channel: str) -> None:
        old_handles = None
        with self._lock:
            alive = self._proc is not None and self._proc.is_alive()
            if alive and self._quit is not None and self._quit.is_set():
                raise RuntimeError("Previous RealSense capture is still stopping")
            self._routes[instance_id] = channel
            if not alive:
                old_handles = self._detach_handles()
                self._spawn_locked()
            else:
                self._commands.put(dict(self._routes))
        if old_handles is not None and any(h is not None for h in old_handles):
            _close_ipc(*old_handles)

    def unregister(self, instance_id: str) -> tuple[Any, Any, Any] | None:
        with self._lock:
            self._routes.pop(instance_id, None)
            if self._commands is not None and self._proc is not None and self._proc.is_alive():
                try:
                    self._commands.put(dict(self._routes))
                except Exception:
                    pass
            if not self._routes and self._proc is not None:
                if self._quit is not None:
                    self._quit.set()
                return self._detach_handles()
        return None

    def status_for(self, instance_id: str) -> dict[str, Any]:
        old_handles = None
        with self._lock:
            self._drain_status()
            channel = self._routes.get(instance_id)
            active = channel is not None
            worker_alive = self._proc is not None and self._proc.is_alive()
            # Auto-restart after an unexpected child crash (e.g. librealsense segfault) with backoff.
            if active and not worker_alive and (self._quit is None or not self._quit.is_set()):
                if time.monotonic() - self._last_spawn_mono >= self.RESTART_BACKOFF_S:
                    old_handles = self._detach_handles()
                    self._spawn_locked()
                    worker_alive = True

            rstat = (self._status.get("routes") or {}).get(instance_id)
            if rstat is not None and rstat.get("channel") != channel:
                rstat = None
            meta = dict((self._status.get("metadata") or {}).get(channel, {})) if channel else {}
            prof = (self._status.get("profiles") or {}).get(channel, {}) if channel else {}
            err = None
            if active:
                err = self._status.get("error") or (rstat or {}).get("timeout_error")
                if not err and not worker_alive:
                    err = "RealSense capture worker exited"
            frames = int((rstat or {}).get("frames", 0)) if active else 0
            age = (rstat or {}).get("age_s") if active else None
            reported_at = self._status.get("reported_at")
            if age is not None and reported_at is not None:
                age = round(max(0.0, age + (time.time() - reported_at)), 3)
            fresh = bool(active and age is not None and age <= STALE_SECONDS and not err)
            device_name = self._status.get("device_name")
            usb_type = self._status.get("usb_type")
            depth_scale_m = self._status.get("depth_scale_m") if channel == "depth" else None
        if old_handles is not None and any(h is not None for h in old_handles):
            _close_ipc(*old_handles)

        if not active:
            state = "idle"
        elif err:
            state = "error"
        else:
            state = "running" if fresh else "starting"
        return {
            "state": state,
            "fresh": fresh,
            "age_s": age,
            "frames_published": frames,
            "width": prof.get("width", DEPTH_WIDTH),
            "height": prof.get("height", DEPTH_HEIGHT),
            "fps": prof.get("fps", 0) if fresh else 0,
            "device_name": device_name,
            "serial_number": self.serial_number,
            "usb_type": usb_type,
            "depth_scale_m": depth_scale_m,
            "metadata": meta,
            "error": err,
        }

    def close(self) -> None:
        with self._lock:
            self._routes.clear()
            if self._quit is not None:
                self._quit.set()
            handles = self._detach_handles()
        _close_ipc(*handles)


class PiperExtCameraPlugin:
    """Multi-instance RealSense sensor card mirroring Franka FR3's ext_camera."""

    PREFIX = "ext_camera"

    def __init__(
        self,
        namespace: str = "piper",
        domain_id: int | None = None,
        *,
        enumerator: Callable[[], list[dict[str, str]]] = enumerate_realsense_devices,
        session_factory: Callable[[str, str, int | None], Any] = SharedRealSenseSession,
        enum_cache_ttl_s: float = ENUM_CACHE_TTL_S,
    ) -> None:
        self._namespace = namespace.strip("/") or "piper"
        self._domain_id = domain_id
        self._enumerator = enumerator
        self._session_factory = session_factory
        self._enum_cache_ttl_s = max(0.0, float(enum_cache_ttl_s))
        self._lock = threading.RLock()
        self._instance_configs: dict[str, dict[str, str]] = {}
        self._active: dict[str, str] = {}
        self._sessions: dict[str, Any] = {}
        self._available_devices: list[dict[str, str]] = []
        self._last_enum_mono = -self._enum_cache_ttl_s - 1.0
        self._enum_inflight = False
        self._started = False
        self._closed = False

    def start(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._started = True
        self._trigger_async_enum()

    def stop(self) -> None:
        with self._lock:
            self._closed = True
            sessions = list(self._sessions.values())
            self._sessions.clear()
            self._active.clear()
        for session in sessions:
            session.close()

    def _trigger_async_enum(self) -> None:
        with self._lock:
            if self._closed or self._enum_inflight:
                return
            self._enum_inflight = True

        def _scan() -> None:
            try:
                devices = list(self._enumerator())
            except Exception:
                devices = []
            with self._lock:
                if not self._closed:
                    self._available_devices = devices
                    self._last_enum_mono = time.monotonic()
                self._enum_inflight = False

        threading.Thread(target=_scan, name="piper-realsense-enum-bg", daemon=True).start()

    def _refresh_devices(self, *, force: bool = False) -> list[dict[str, str]]:
        now = time.monotonic()
        with self._lock:
            cached = list(self._available_devices)
            stale = force or (now - self._last_enum_mono) >= self._enum_cache_ttl_s
            should_scan = self._started and stale and not self._enum_inflight and not self._closed
        if should_scan:
            # Refresh asynchronously so DriverBundle.dispatch / tools/list never blocks on a spawned child.
            self._trigger_async_enum()
        return cached

    def get_tools(self) -> list[dict[str, Any]]:
        devices = self._refresh_devices()
        options = {
            dev["path"]: f"{dev['name']} ({dev['serial_number']})" for dev in devices
        }
        with self._lock:
            for cfg in self._instance_configs.values():
                path = cfg["device_path"]
                options.setdefault(
                    path, f"Configured: {path.removeprefix('realsense://')} (currently unavailable)"
                )
        selection = {
            "type": "string",
            "title": "Camera",
            "scope": "instance",
            "x-sensitive": True,
            "description": "Select a camera by serial number. Multiple cards can share a camera with different channels.",
            "oneOf": [{"const": path, "title": title} for path, title in sorted(options.items())]
            or [{"const": "", "title": "No RealSense camera available"}],
        }
        channel = {
            "type": "string",
            "title": "Channel",
            "scope": "instance",
            "default": "rgb",
            "enum": list(CHANNELS),
            "description": "Depth is in millimeters (0 is invalid; not aligned to RGB). Infrared is grayscale.",
            "oneOf": [
                {"const": "rgb", "title": "Color (RGB)"},
                {"const": "depth", "title": "Depth (distance)"},
                {"const": "infrared", "title": "Near infrared (grayscale, not thermal)"},
            ],
        }
        return [
            {
                "name": self.PREFIX,
                "type": "sensor",
                "multiInstance": True,
                "description": "External RealSense camera: select a device and RGB, depth or infrared channel per card.",
                "inputSchema": {"type": "object", "properties": {}},
                "configSchema": {
                    "type": "object",
                    "required": ["device_path"],
                    "properties": {"device_path": selection, "channel": channel},
                },
                "topic_in": [],
                "topic_out": [{"desc": "Current channel; instance info supplies the topic and format"}],
            }
        ]

    @staticmethod
    def _instance_id(args: dict[str, Any]) -> str:
        value = args.get("instance_id", "")
        if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]{0,127}", value):
            raise ValueError("A valid instance_id is required")
        return value

    def _validate(self, cfg: dict[str, Any]) -> tuple[dict[str, str], str]:
        channel = cfg.get("channel", "rgb")
        if not isinstance(channel, str) or channel not in CHANNELS:
            raise ValueError("channel must be rgb, depth or infrared")
        path = cfg.get("device_path", "")
        if not isinstance(path, str) or not re.fullmatch(
            r"realsense://[A-Za-z0-9][A-Za-z0-9_.-]{0,127}", path
        ):
            raise ValueError("Select a camera in this card's configuration (device_path is required)")
        serial = path.removeprefix("realsense://")
        return {"device_path": path, "channel": channel}, serial

    def _topic(self, instance_id: str, channel: str) -> list[dict[str, str]]:
        topic = f"/{self._namespace}/ext_camera/{instance_id.replace('-', '_')}/{channel}"
        return [{"topic": topic, "format": TOPIC_FORMATS[channel]}]

    def _info(self, instance_id: str) -> dict[str, Any]:
        cfg = self._instance_configs.get(instance_id, {})
        channel = cfg.get("channel", "rgb")
        serial = self._active.get(instance_id)
        status = (
            self._sessions[serial].status_for(instance_id)
            if serial and serial in self._sessions
            else {"state": "idle", "fresh": False, "frames_published": 0}
        )
        metadata = dict(status.pop("metadata", None) or {})
        topic_out = self._topic(instance_id, channel)
        out = topic_out[0]
        return {
            **status,
            **_channel_metadata(self._namespace, cfg.get("device_path", "").removeprefix("realsense://"), channel),
            "channel": channel,
            "device_path": cfg.get("device_path", ""),
            "topic_in": [],
            "topic_out": topic_out,
            "available_devices": list(self._available_devices),
            "active_instances": list(self._active),
            "camera_info": [
                build_camera_info(
                    topic=out["topic"],
                    id=f"intel/realsense/{channel}",
                    format=out["format"],
                    width=status.get("width") if status.get("fps") else None,
                    height=status.get("height") if status.get("fps") else None,
                    source="derived-from-K" if metadata.get("K") else "unknown",
                    pipeline=("agilex/piper/ext_camera",),
                    **metadata,
                )
            ],
        }

    def _finish_detach(self, serial: str, session: Any, handles: Any) -> None:
        # Route removal is atomic with _active. Terminate/join/close IPC outside the plugin lock.
        if isinstance(handles, tuple):
            _close_ipc(*handles)
        else:
            _terminate_process(handles)
        with self._lock:
            if self._sessions.get(serial) is session and session.is_empty():
                del self._sessions[serial]

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any] | None:
        if args.get("_tool_name", self.PREFIX) != self.PREFIX:
            return None
        if action not in ("config", "start", "stop", "info"):
            return None
        instance_id = self._instance_id(args)

        if action == "stop":
            with self._lock:
                serial = self._active.pop(instance_id, None)
                if serial is None:
                    return self._info(instance_id)
                session = self._sessions[serial]
                proc = session.unregister(instance_id)
            self._finish_detach(serial, session, proc)
            with self._lock:
                return self._info(instance_id)

        detached = None
        with self._lock:
            if action == "info":
                return self._info(instance_id)
            if self._closed:
                raise RuntimeError("Driver is shutting down")
            for other_id in self._instance_configs:
                if other_id != instance_id and other_id.replace("-", "_") == instance_id.replace("-", "_"):
                    raise ValueError("instance_id collides with an existing ROS topic")

            previous = dict(self._instance_configs.get(instance_id, {}))
            supplied = {k: args[k] for k in ("device_path", "channel") if k in args}
            cfg, serial = self._validate({**previous, **supplied})
            old_serial = self._active.get(instance_id)
            restart = old_serial is not None and cfg != self._instance_configs.get(instance_id)
            if action == "start" or restart:
                if serial not in self._sessions:
                    self._sessions[serial] = self._session_factory(self._namespace, serial, self._domain_id)
                self._sessions[serial].register(instance_id, cfg["channel"])
                if old_serial and old_serial != serial:
                    old = self._sessions[old_serial]
                    detached = (old_serial, old, old.unregister(instance_id))
                self._active[instance_id] = serial
            self._instance_configs[instance_id] = cfg
            result = self._info(instance_id)
            if action == "start" and result["state"] in ("starting", "running"):
                result["readiness"] = result["state"]
                result["state"] = "running"

        if detached:
            self._finish_detach(*detached)
        return result

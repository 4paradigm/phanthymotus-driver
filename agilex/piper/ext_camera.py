"""Franka FR3-aligned multi-instance ext_camera card for AgileX PiPER.

Isolates camera SDKs in a spawned child process per USB serial (matching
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

from agilex.piper import dabai
from agilex.piper.camera_depth import (
    HEIGHT as DEPTH_HEIGHT,
    WIDTH as DEPTH_WIDTH,
    PiperCameraDepth,
    encode_depth,
    intrinsics as extract_intrinsics,
)
from common.camera_contract import optical_frame_id, stream_semantics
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
ENUM_CACHE_TTL_S = 30.0

_last_enum_error: str | None = None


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


def enumerate_realsense_devices(timeout_s: float = 5.0) -> list[dict[str, str]]:
    """Return connected Intel RealSense devices via a spawned child so libusb never runs in the CAN process.

    The budget covers a fresh interpreter, `import numpy` + `import pyrealsense2`
    and the libusb scan. It runs on a background thread (`_trigger_async_enum`),
    so a generous value costs no request latency; 3 s was tight on a loaded ARM64.
    """
    global _last_enum_error
    ctx = mp.get_context("spawn")
    q = ctx.Queue(maxsize=1)
    proc = ctx.Process(target=_enumerate_in_child, args=(q,), name="piper-realsense-enum", daemon=True)
    grace_s = 0.2
    try:
        proc.start()
        try:
            payload = q.get(timeout=timeout_s)
        except queue.Empty:
            grace_s = 0.0
            payload = {"error": (f"USB scan timed out after {timeout_s:g}s" if proc.is_alive()
                                 else f"USB scan exited with code {proc.exitcode}")}
    finally:
        _close_ipc(proc if proc.pid is not None else None, q, grace_s=grace_s)
    err = payload.get("error")
    if err:
        err = " ".join(str(err).splitlines())[:300]
        if err != _last_enum_error:
            _last_enum_error = err
            log.warning("RealSense enumeration failed: %s", err)
        return []
    _last_enum_error = None
    return list(payload.get("devices") or [])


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
    routes: dict[str, _Route],
    commands: Any,
    quit_event: Any,
    status_queue: Any,
    domain_id: int | None = None,
    preview_pairs: bool = False,
) -> None:
    """Spawned child-process loop owning one camera per device identity."""
    from common import logsafe

    logsafe.install(check_fd=False)
    last_state: dict[str, Any] = {
        "preview_pairs": preview_pairs,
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
            _push_status(status_queue, _build_worker_status(routes, last_state, str(exc)))
            if quit_event.wait(2.0):
                break


def _build_worker_status(
    routes: dict[str, _Route],
    state: dict[str, Any],
    error: str | None,
) -> dict[str, Any]:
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
        for key, route in updated.items():
            if key not in routes or routes[key].generation != route.generation:
                routes[key] = _Route(route.channel, now, route.generation)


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
    state = last_state if last_state is not None else {}
    if serial_number.startswith(dabai.PREFIX):
        with dabai.capture(serial_number.removeprefix(dabai.PREFIX)) as read:
            profiles = {ch: {"width": 640, "height": 480, "fps": dabai.FPS} for ch in ("rgb", "depth")}
            state.update(profiles=profiles, device_name="Orbbec Dabai DC1", depth_scale_m=0.001)
            _publish_streams(namespace, serial_number, routes, commands, quit_event, status_queue,
                             domain_id, state, read, wrist=True)
        return

    import pyrealsense2 as rs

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

    try:
        profile = pipeline.start(cfg)
        metadata: dict[str, dict[str, Any]] = {}
        for ch, spec in (("rgb", (rs.stream.color,)), ("depth", (rs.stream.depth,)), ("infrared", (rs.stream.infrared, 1))):
            try:
                metadata[ch] = extract_intrinsics(profile.get_stream(*spec).as_video_stream_profile())
            except Exception:
                metadata[ch] = {}

        state.update(metadata=metadata, profiles=profiles, device_name=device_name, usb_type=usb_type, depth_scale_m=scale)

        def read():
            try:
                return pipeline.wait_for_frames(200)
            except RuntimeError:
                return None

        _publish_streams(namespace, serial_number, routes, commands, quit_event, status_queue,
                         domain_id, state, read)
    finally:
        try:
            pipeline.stop()
        except Exception:
            pass


def _publish_streams(namespace, serial_number, routes, commands, quit_event, status_queue,
                     domain_id, state, read, *, wrist=False):
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    rgb = state["profiles"]["rgb"]
    rgb_w, rgb_h = rgb["width"], rgb["height"]
    scale = state["depth_scale_m"]
    ros_node = None
    publishers = {}
    rclpy_started = False
    try:
        rclpy.init(domain_id=domain_id)
        rclpy_started = True
        suffix = hashlib.sha256(serial_number.encode()).hexdigest()[:12]
        ros_node = rclpy.create_node(f"{namespace}_ext_cam_{suffix}")

        now_mono = time.monotonic()
        for r in routes.values():
            r.requested = now_mono
        last_report = 0.0
        aligner = None
        stream_id = time.monotonic_ns()
        last_pair = None
        _push_status(status_queue, _build_worker_status(routes, state, None))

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

            frameset = read()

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
                    cf = None if wrist else frameset.get_color_frame()
                    if wrist or cf:
                        arr = frameset[0] if wrist else np.asanyarray(cf.get_data())
                        if arr.ndim == 3 and arr.shape == (rgb_h, rgb_w, 3) and arr.dtype == np.uint8:
                            ok, jpg = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
                            if ok:
                                encoded["rgb"] = ("jpeg", jpg.tobytes())
                if "depth" in needed:
                    df = None if wrist else frameset.get_depth_frame()
                    if wrist or df:
                        depth = frameset[1] if wrist else np.asanyarray(df.get_data())
                        encoded["depth"] = (DEPTH_ENCODING, encode_depth(depth, scale))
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
                    msg.header.frame_id = optical_frame_id(namespace, serial_number, route.channel)
                    msg.format = fmt
                    msg.data = payload
                    publishers[key][1].publish(msg)
                    route.frames += 1
                    route.last_frame = time.monotonic()

            if now_mono - last_report >= 0.2:
                report = _build_worker_status(routes, state, None)
                if wrist and {"rgb", "depth"} <= encoded.keys():
                    color, padded, params, rgb_ns, depth_ns = frameset
                    report["wrist"] = dict(
                        bgr=color, native=padded[40:-40], factory=params, stream=stream_id,
                        received=now_mono, stamp_ns=rgb_ns, frames=(rgb_ns, depth_ns),
                        skew_ms=(depth_ns - rgb_ns) / 1e6,
                    )
                elif state.get("preview_pairs") and frameset is not None and {"rgb", "depth"} <= encoded.keys():
                    try:
                        from agilex.piper.grasp_anything.capture import aligned_pair

                        if aligner is None:
                            import pyrealsense2 as rs
                            aligner = rs.align(rs.stream.color)
                        pair = aligned_pair(frameset, aligner, scale, stream_id, now_mono, sec * 10**9 + nsec)
                        if last_pair is not None and any(n <= old for n, old in zip(pair["frames"], last_pair)):
                            raise ValueError("STALE_FRAME_NUMBER")
                        last_pair = pair["frames"]
                        report["aligned"] = pair
                    except Exception as exc:
                        # Preview failure must not interrupt native camera streams.
                        report["alignment_error"] = str(exc)
                _push_status(status_queue, report)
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


def _terminate_process(proc: Any, *, grace_s: float = 3.0) -> Any:
    """Stop a spawned capture worker cleanly, escalating to terminate/kill on USB stall."""
    if proc is None:
        return
    proc.join(timeout=grace_s)
    if proc.is_alive():
        proc.terminate()
        proc.join(timeout=1.0)
    if proc.is_alive() and hasattr(proc, "kill"):
        proc.kill()
        proc.join(timeout=1.0)
    if proc.is_alive():
        # SIGKILL may be pending in a kernel USB wait. Retain the handle
        # without blocking shutdown or reopening the device prematurely.
        log.error("Camera process %s still alive after kill", proc.pid)
        return proc
    if hasattr(proc, "close"):
        try:
            proc.close()
        except Exception:
            pass


def _close_ipc(proc: Any, *queues: Any, grace_s: float = 3.0) -> Any:
    """Reap a worker process and close all associated multiprocessing queues without leaking."""
    pending = _terminate_process(proc, grace_s=grace_s)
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
    return pending


class SharedRealSenseSession:
    """Parent-side handle to one spawned librealsense child process per USB serial."""

    RESTART_BACKOFF_S = 2.0

    def __init__(self, namespace: str, serial_number: str, domain_id: int | None = None) -> None:
        self.namespace = namespace
        self.serial_number = serial_number
        self.preview_pairs = False
        self.domain_id = domain_id
        self._ctx = mp.get_context("spawn")
        self._lock = threading.RLock()
        self._routes: dict[str, _Route] = {}
        self._generation = 0
        self._stop = threading.Event()
        self._monitor: threading.Thread | None = None
        self._status: dict[str, Any] = {}
        self._error: str | None = None
        self._pending = None

    def _usb_busy(self) -> bool:
        # Called with the session lock held, including on a later start.
        if self._pending is None:
            return False
        if self._pending.is_alive():
            return True
        self._pending.close()
        self._pending = None
        return False

    def is_empty(self) -> bool:
        with self._lock:
            return not self._routes and not (self._monitor and self._monitor.is_alive()) and not self._usb_busy()

    def register(self, instance_id: str, channel: str) -> None:
        with self._lock:
            if self._usb_busy():
                raise RuntimeError(f"Camera {self.serial_number} worker {self._pending.pid} still holds USB after kill")
            if self._stop.is_set():
                raise RuntimeError("Previous camera capture is still stopping")
            current = self._routes.get(instance_id)
            if current is None or current.channel != channel:
                self._generation += 1
                self._routes[instance_id] = _Route(channel, time.monotonic(), self._generation)
            if self._monitor is None:
                self._monitor = threading.Thread(
                    target=self._supervise, name=f"piper-camera-{self.serial_number}", daemon=True
                )
                try:
                    self._monitor.start()
                except Exception:
                    self._monitor = None
                    self._routes.pop(instance_id, None)
                    raise

    def unregister(self, instance_id: str) -> threading.Thread | None:
        with self._lock:
            if self._routes.pop(instance_id, None) is not None:
                self._generation += 1
            if not self._routes:
                self._stop.set()
                return self._monitor
        return None

    def _snapshot(self) -> dict[str, _Route]:
        # Queue serialization is asynchronous. Never share mutable frame stats.
        return {key: _Route(r.channel, r.requested, r.generation) for key, r in self._routes.items()}

    def _observe(self, report: dict[str, Any]) -> None:
        self._status = report
        for key, route in self._routes.items():
            sample = report.get("routes", {}).get(key)
            if sample and sample["generation"] == route.generation and sample["channel"] == route.channel:
                route.last_frame = sample["last_frame"]
                route.frames = sample["frames"]
                if report.get("error"):
                    route.requested = report["reported_at"]

    def _watchdog(self, now: float, started: float) -> str | None:
        # A disconnected camera reports errors during its own retry loop. Only
        # replace that worker if it too stops reporting (e.g. stuck in start).
        if self._status.get("error"):
            if now - self._status["reported_at"] >= STARTUP_SECONDS:
                return "Camera reconnect stalled"
            return None
        for route in self._routes.values():
            error = route.timeout(now)
            if error:
                return error
        if now - self._status.get("reported_at", started) >= STARTUP_SECONDS:
            return "Camera worker stopped reporting"
        return None

    def _supervise(self) -> None:
        # Only this thread owns the process and queues. No joins in dispatch,
        # and no replacement until the previous USB owner has been reaped.
        last_logged: str | None = None
        repeat_count = 0
        while not self._stop.is_set():
            try:
                with self._lock:
                    busy = self._usb_busy()
                if not busy:
                    self._run_worker()
                    last_logged = None
                    repeat_count = 0
            except Exception as exc:
                msg = " ".join(str(exc).splitlines())[:300]
                with self._lock:
                    self._error = str(exc)
                if not self._stop.is_set():
                    if msg != last_logged:
                        last_logged = msg
                        repeat_count = 1
                        log.warning("Camera worker: %s", msg)
                    else:
                        repeat_count += 1
                        if repeat_count % 12 == 0:
                            log.warning("Camera worker (repeated %dx): %s", repeat_count, msg)
            if self._stop.wait(self.RESTART_BACKOFF_S):
                return

    def _run_worker(self) -> None:
        started = time.monotonic()
        with self._lock:
            if not self._routes:
                return
            self._status = {}
            self._error = None
            for route in self._routes.values():
                route.requested, route.last_frame, route.frames = started, None, 0
            generation, initial = self._generation, self._snapshot()
        commands = self._ctx.Queue()
        statuses = self._ctx.Queue(maxsize=4)
        quit_event = self._ctx.Event()
        proc = self._ctx.Process(
            target=_capture_worker,
            args=(self.namespace, self.serial_number, initial, commands, quit_event, statuses, self.domain_id),
            kwargs={"preview_pairs": self.preview_pairs},
            name=f"piper-camera-{self.serial_number}", daemon=True,
        )
        try:
            proc.start()
            while not self._stop.is_set():
                if not proc.is_alive():
                    raise RuntimeError(f"Camera capture worker exited ({proc.exitcode})")
                with self._lock:
                    if generation != self._generation:
                        generation, update = self._generation, self._snapshot()
                        commands.put_nowait(update)
                try:
                    report = statuses.get(timeout=0.1)
                except queue.Empty:
                    report = None
                with self._lock:
                    if report is not None:
                        self._observe(report)
                    error = self._watchdog(time.monotonic(), started)
                    if error:
                        raise RuntimeError(error)
        except Exception as exc:
            with self._lock:
                self._error = str(exc)
            raise
        finally:
            quit_event.set()
            pending = _close_ipc(proc if proc.pid is not None else None, commands, statuses)
            if pending is not None:
                with self._lock:
                    self._pending = pending
                raise RuntimeError(f"Camera {self.serial_number} worker {pending.pid} still holds USB after kill")

    def aligned_snapshot(self, rgb_id, depth_id):
        with self._lock:
            for key, channel in ((rgb_id, "rgb"), (depth_id, "depth")):
                route = self._routes.get(key)
                sample = self._status.get("routes", {}).get(key, {})
                if (not route or route.channel != channel or sample.get("generation") != route.generation
                        or not self.status_for(key)["fresh"]):
                    raise ValueError("CAMERA_ROUTE_CHANGED")
            pair = self._status.get("wrist" if self.serial_number.startswith(dabai.PREFIX) else "aligned")
            if not pair:
                raise ValueError(self._status.get("alignment_error", "NO_ALIGNED_PAIR"))
            return dict(pair, generation=(self._routes[rgb_id].generation, self._routes[depth_id].generation))

    def status_for(self, instance_id: str) -> dict[str, Any]:
        with self._lock:
            route = self._routes.get(instance_id)
            channel = route.channel if route else None
            now = time.monotonic()
            err = None
            if route:
                err = self._error or self._status.get("error") or route.timeout(now)
                if not err and not (self._monitor and self._monitor.is_alive()):
                    err = "Camera supervisor exited"
            last = route.last_frame if route else None
            fresh = last is not None and not err
            if not route:
                state = "idle"
            elif err:
                state = "error"
            else:
                state = "running" if fresh else "starting"
            age = None if last is None else round(max(0.0, now - last), 3)
            prof = self._status.get("profiles", {}).get(channel, {})
            default_w = RGB_USB3_WIDTH if channel == "rgb" else DEPTH_WIDTH
            default_h = RGB_USB3_HEIGHT if channel == "rgb" else DEPTH_HEIGHT
            return {
                "state": state,
                "fresh": fresh,
                "last_frame_age_s": age,
                "frames_published": route.frames if route else 0,
                "width": prof.get("width", default_w),
                "height": prof.get("height", default_h),
                "fps": prof.get("fps", 0) if fresh else 0,
                "device_name": self._status.get("device_name"),
                "serial_number": self.serial_number.removeprefix(dabai.PREFIX),
                "usb_type": self._status.get("usb_type"),
                "depth_scale_m": self._status.get("depth_scale_m") if channel == "depth" else None,
                "metadata": dict(self._status.get("metadata", {}).get(channel, {})),
                "error": err,
            }

    def close(self) -> None:
        with self._lock:
            self._routes.clear()
            self._stop.set()
            monitor = self._monitor
        if monitor:
            monitor.join(timeout=6.0)


class PiperExtCameraPlugin:
    """Multi-instance RGB-D sensor card mirroring Franka FR3's ext_camera."""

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
        self.preview_serial = None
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
                devices.extend({"path": dabai.PREFIX + sn, "serial_number": sn, "name": "Orbbec Dabai DC1"}
                               for sn in dabai.devices())
            except Exception:
                devices = []
            with self._lock:
                if not self._closed:
                    self._available_devices = devices
                    self._last_enum_mono = time.monotonic()
                self._enum_inflight = False

        threading.Thread(target=_scan, name="piper-realsense-enum-bg", daemon=True).start()

    def _refresh_devices(self) -> list[dict[str, str]]:
        now = time.monotonic()
        with self._lock:
            cached = list(self._available_devices)
            ttl = self._enum_cache_ttl_s * (1 if cached else 2)
            stale = (now - self._last_enum_mono) >= ttl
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
            or [{"const": "", "title": "No compatible camera available"}],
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
                "description": "RealSense or Dabai DC1. Select RGB or native depth per card. Infrared is RealSense only.",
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
            r"(?:realsense://[A-Za-z0-9][A-Za-z0-9_.-]{0,127}|dabai://[A-Za-z0-9]{1,128})", path
        ):
            raise ValueError("Select a camera in this card's configuration (device_path is required)")
        if path.startswith(dabai.PREFIX) and channel == "infrared":
            raise ValueError("Dabai DC1 supports RGB and depth only")
        serial = path.removeprefix("realsense://")
        return {"device_path": path, "channel": channel}, serial

    def _topic(self, instance_id: str, channel: str) -> list[dict[str, str]]:
        topic = f"/{self._namespace}/ext_camera/{instance_id.replace('-', '_')}/{channel}"
        return [{"topic": topic, "format": TOPIC_FORMATS[channel]}]

    def is_preview_topic(self, topic, channel):
        prefix = f"/{self._namespace}/ext_camera/"
        return topic.startswith(prefix) and bool(re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*/" + channel, topic[len(prefix):]))

    def resolve_preview_topics(self, topics, *, allow_wrist=False):
        """Resolve exact published topics, including normalized instance names."""
        with self._lock:
            ids = []
            for channel, topic in zip(("rgb", "depth"), topics, strict=True):
                matches = [key for key, serial in self._active.items()
                           if self._instance_configs[key]["channel"] == channel
                           and self._topic(key, channel)[0]["topic"] == topic]
                if len(matches) != 1:
                    raise ValueError("CAMERA_ROUTE_CHANGED")
                ids.append(matches[0])
            serial = self._active[ids[0]]
            if self._active[ids[1]] != serial:
                raise ValueError("CAMERA_SOURCE_MISMATCH")
            if serial.startswith(dabai.PREFIX) and not allow_wrist:
                raise ValueError("WRIST_CAMERA_REQUIRES_EYE_IN_HAND_CALIBRATION")
            return serial, *ids

    def aligned_snapshot(self, serial, rgb_id, depth_id):
        with self._lock:
            if not serial or any(self._active.get(key) != serial for key in (rgb_id, depth_id)):
                raise ValueError("CAMERA_SOURCE_MISMATCH")
            return self._sessions[serial].aligned_snapshot(rgb_id, depth_id)

    def _info(self, instance_id: str) -> dict[str, Any]:
        cfg = self._instance_configs.get(instance_id, {})
        channel = cfg.get("channel", "rgb")
        serial = self._active.get(instance_id)
        status = (
            self._sessions[serial].status_for(instance_id)
            if serial and serial in self._sessions
            else {"state": "idle", "fresh": False, "last_frame_age_s": None, "frames_published": 0}
        )
        metadata = dict(status.pop("metadata", None) or {})
        topic_out = self._topic(instance_id, channel)
        out = topic_out[0]
        return {
            **status,
            **stream_semantics(self._namespace, cfg.get("device_path", "").removeprefix("realsense://"), channel),
            "channel": channel,
            "device_path": cfg.get("device_path", ""),
            "topic_in": [],
            "topic_out": topic_out,
            "available_devices": list(self._available_devices),
            "active_instances": list(self._active),
            "camera_info": [
                build_camera_info(
                    topic=out["topic"],
                    id=(f"orbbec/dabai_dc1/{channel}" if cfg.get("device_path", "").startswith(dabai.PREFIX)
                        else f"intel/realsense/{channel}"),
                    format=out["format"],
                    width=status.get("width") if status.get("fps") else None,
                    height=status.get("height") if status.get("fps") else None,
                    source="derived-from-K" if metadata.get("K") else "unknown",
                    pipeline=("agilex/piper/ext_camera",),
                    **metadata,
                )
            ],
        }

    def _finish_detach(self, serial: str, session: Any, monitor: threading.Thread | None) -> None:
        # Route removal is atomic with _active. Terminate/join/close IPC outside the plugin lock.
        if monitor is not None:
            monitor.join(timeout=6.0)
            if monitor.is_alive():
                raise RuntimeError("Camera supervisor did not stop")
        with self._lock:
            if self._sessions.get(serial) is session:
                if session.is_empty():
                    del self._sessions[serial]
                elif monitor is not None:
                    raise RuntimeError(f"Camera {serial} worker still holds USB after kill; retry after release")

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
                monitor = session.unregister(instance_id)
            self._finish_detach(serial, session, monitor)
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
                if serial not in self._sessions or self._sessions[serial].is_empty():
                    self._sessions[serial] = self._session_factory(self._namespace, serial, self._domain_id)
                    if serial == self.preview_serial:
                        self._sessions[serial].preview_pairs = True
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

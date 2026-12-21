"""Franka FR3-aligned multi-instance ext_camera card for AgileX PiPER.

Mirrors franka/fr3/camera.py (ExtCameraPlugin) and realman/rm75_6f_v/realsense.py,
while reusing agilex.piper.camera_depth's depth encoder, device selector and
factory intrinsics extractor:
- Multi-instance sensor card (`ext_camera`, multiInstance=True)
- Per-card `device_path` (`realsense://<serial>`) and `channel` (`rgb`, `depth`, `infrared`)
- One shared pyrealsense2 pipeline per USB serial fanning out to all active cards
- Topic contract: `/{namespace}/ext_camera/{instance_id}/{channel}`
  - rgb: image/jpeg (CompressedImage.format = "jpeg")
  - depth: image/depth-zlib (CompressedImage.format = "16UC1; compressedDepth zlib")
  - infrared: image/jpeg (CompressedImage.format = "jpeg", left Y8 grayscale)
- Reconnects only the configured serial after USB unplug/re-enumeration.
"""
from __future__ import annotations

from dataclasses import dataclass
import logging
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
    select_device,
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
RGB_WIDTH, RGB_HEIGHT = 640, 480
STARTUP_SECONDS = 10.0
STALE_SECONDS = 3.0
ENUM_CACHE_TTL_S = 2.0

_last_enum_error: str | None = None


def enumerate_realsense_devices() -> list[dict[str, str]]:
    """Return connected Intel RealSense devices sorted by serial number."""
    global _last_enum_error
    try:
        import pyrealsense2 as rs
    except ImportError:
        return []
    devices: list[dict[str, str]] = []
    try:
        ctx = rs.context()
        for dev in ctx.query_devices():
            if not dev.supports(rs.camera_info.serial_number):
                continue
            serial = str(dev.get_info(rs.camera_info.serial_number)).strip()
            if not serial:
                continue
            name = (
                str(dev.get_info(rs.camera_info.name)).strip()
                if dev.supports(rs.camera_info.name)
                else "Intel RealSense"
            )
            devices.append(
                {
                    "path": f"realsense://{serial}",
                    "serial_number": serial,
                    "name": name,
                }
            )
        _last_enum_error = None
    except Exception as exc:
        err = str(exc)
        if err != _last_enum_error:
            _last_enum_error = err
            log.warning("RealSense enumeration failed (check /dev mount and USB cgroup rules): %s", err)
        return []
    devices.sort(key=lambda item: item["serial_number"])
    return devices


# Match the FR3 wire contract without requiring the Franka driver image.
def optical_frame_id(namespace, serial, channel):
    if channel not in ("rgb", "depth", "infrared"):
        raise ValueError("Unsupported camera channel")
    if not serial:
        return None
    # Distinct encodings prevent punctuation-normalization collisions.
    identity = "serial_" + serial if serial.isascii() and serial.isalnum() else "hex_" + serial.encode("utf-8").hex()
    return f"{namespace}_{identity}_{channel}_optical"


def stream_semantics(namespace, serial, channel):
    result = {
        "frame_id": optical_frame_id(namespace, serial, channel),
        "timestamp_source": "publication_clock",
        "hardware_capture_timestamp_available": False,
        "image_semantics": {
            "rgb": "color", "depth": "native_depth_distance",
            "infrared": "left_near_infrared_intensity_not_temperature",
        }[channel],
    }
    if channel == "depth":
        result.update(depth_aligned_to_rgb=False, depth_unit="mm", invalid_depth_value=0)
    return result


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


class SharedRealSenseSession:
    """Owns one pyrealsense2 pipeline per serial and fans frames out to card routes."""

    def __init__(self, namespace: str, serial_number: str, ros: Any = None) -> None:
        self.namespace = namespace
        self.serial_number = serial_number
        self.ros = ros
        self._lock = threading.RLock()
        self._routes: dict[str, _Route] = {}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._metadata: dict[str, dict[str, Any]] = {}
        self._error: str | None = None
        self._width = RGB_WIDTH
        self._height = RGB_HEIGHT
        self._fps = 15

    def is_empty(self) -> bool:
        with self._lock:
            return not self._routes and not (self._thread and self._thread.is_alive())

    def register(self, instance_id: str, channel: str) -> None:
        with self._lock:
            alive = self._thread is not None and self._thread.is_alive()
            if alive and self._stop.is_set():
                raise RuntimeError("Previous RealSense capture is still stopping")
            current = self._routes.get(instance_id)
            if not alive or current is None or current.channel != channel:
                self._routes[instance_id] = _Route(channel, time.monotonic())
            if not alive:
                self._stop.clear()
                self._error = None
                self._thread = threading.Thread(
                    target=self._run, name=f"piper-realsense-{self.serial_number}", daemon=True
                )
                try:
                    self._thread.start()
                except Exception:
                    self.unregister(instance_id)
                    raise

    def unregister(self, instance_id: str) -> threading.Thread | None:
        thread = None
        with self._lock:
            self._routes.pop(instance_id, None)
            if not self._routes and self._thread is not None:
                self._stop.set()
                thread = self._thread
        return thread

    def status_for(self, instance_id: str) -> dict[str, Any]:
        with self._lock:
            route = self._routes.get(instance_id)
            active = route is not None
            channel = route.channel if route else None
            count = route.frames if route else 0
            last = route.last_frame if route else None
            meta = dict(self._metadata.get(channel, {})) if channel else {}
            now = time.monotonic()
            err = None
            if route:
                err = self._error or route.timeout(now)
                if not err and not (self._thread and self._thread.is_alive()):
                    err = "RealSense capture thread exited"
        age = None if last is None else round(max(0.0, now - last), 3)
        fresh = bool(active and last is not None and not err)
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
            "frames_published": count,
            "width": self._width,
            "height": self._height,
            "fps": self._fps if fresh else 0,
            "metadata": meta,
            "error": err,
        }

    def close(self) -> None:
        with self._lock:
            self._routes.clear()
            self._stop.set()
            thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=3.0)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._capture_once()
            except Exception as exc:
                with self._lock:
                    self._error = str(exc)
                    for route in self._routes.values():
                        route.last_frame = None
                if self._stop.wait(2.0):
                    break

    def _capture_once(self) -> None:
        import cv2
        import pyrealsense2 as rs

        dev = select_device(rs, self.serial_number)
        usb_type = (
            str(dev.get_info(rs.camera_info.usb_type_descriptor)).strip()
            if dev.supports(rs.camera_info.usb_type_descriptor)
            else "unknown"
        )
        fps = 15 if usb_type.startswith("3") else 6
        scale = float(dev.first_depth_sensor().get_depth_scale())
        self._fps = fps

        cfg = rs.config()
        cfg.enable_device(self.serial_number)
        cfg.enable_stream(rs.stream.color, RGB_WIDTH, RGB_HEIGHT, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, DEPTH_WIDTH, DEPTH_HEIGHT, rs.format.z16, fps)
        cfg.enable_stream(rs.stream.infrared, 1, DEPTH_WIDTH, DEPTH_HEIGHT, rs.format.y8, fps)

        pipeline = rs.pipeline()
        profile = pipeline.start(cfg)
        try:
            self._publish(pipeline, profile, rs, cv2, scale)
        finally:
            pipeline.stop()

    def _publish(self, pipeline, profile, rs, cv2, scale) -> None:

        metadata: dict[str, dict[str, Any]] = {}
        stream_specs = (
            ("rgb", (rs.stream.color,)),
            ("depth", (rs.stream.depth,)),
            ("infrared", (rs.stream.infrared, 1)),
        )
        for ch, spec in stream_specs:
            try:
                vprof = profile.get_stream(*spec).as_video_stream_profile()
                metadata[ch] = extract_intrinsics(vprof)
            except Exception:
                metadata[ch] = {}

        ros_node = CompressedImage = qos_profile_sensor_data = None
        publishers: dict[str, tuple[str, Any]] = {}
        if self.ros is not None:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data as _qos
            from sensor_msgs.msg import CompressedImage as _CompressedImage

            CompressedImage = _CompressedImage
            qos_profile_sensor_data = _qos
            ros_ctx = getattr(self.ros, "ctx_core", None) or getattr(self.ros, "ctx_robot", None)
            ros_node = rclpy.create_node(
                f"{self.namespace}_ext_cam_{self.serial_number[-6:]}", context=ros_ctx
            )
        try:
            with self._lock:
                self._error = None
                self._metadata = metadata
                for route in self._routes.values():
                    route.requested = time.monotonic()
            while not self._stop.is_set():
                with self._lock:
                    routes = dict(self._routes)
                if not routes:
                    break
                if ros_node is not None and CompressedImage is not None:
                    for key in list(publishers):
                        if key not in routes or publishers[key][0] != routes[key].channel:
                            ros_node.destroy_publisher(publishers.pop(key)[1])
                    for key, route in routes.items():
                        channel = route.channel
                        if key not in publishers:
                            topic = f"/{self.namespace}/ext_camera/{key.replace('-', '_')}/{channel}"
                            publishers[key] = (
                                channel,
                                ros_node.create_publisher(CompressedImage, topic, qos_profile_sensor_data),
                            )

                try:
                    frameset = pipeline.wait_for_frames(200)
                except RuntimeError:
                    frameset = None

                with self._lock:
                    for route in self._routes.values():
                        error = route.timeout(time.monotonic())
                        if error:
                            raise RuntimeError(error)
                if frameset is None:
                    continue

                now = time.time()
                sec = int(now)
                nsec = int((now - sec) * 1e9)
                encoded: dict[str, tuple[str, bytes]] = {}
                needed = {route.channel for route in routes.values()}

                if "rgb" in needed:
                    cf = frameset.get_color_frame()
                    if cf:
                        ok, jpg = cv2.imencode(
                            ".jpg", np.asanyarray(cf.get_data()), [int(cv2.IMWRITE_JPEG_QUALITY), 82]
                        )
                        if ok:
                            encoded["rgb"] = ("jpeg", jpg.tobytes())
                if "depth" in needed:
                    df = frameset.get_depth_frame()
                    if df:
                        encoded["depth"] = (DEPTH_ENCODING, encode_depth(np.asanyarray(df.get_data()), scale))
                if "infrared" in needed:
                    irf = frameset.get_infrared_frame(1)
                    if irf:
                        ok, jpg = cv2.imencode(
                            ".jpg", np.asanyarray(irf.get_data()), [int(cv2.IMWRITE_JPEG_QUALITY), 82]
                        )
                        if ok:
                            encoded["infrared"] = ("jpeg", jpg.tobytes())

                for key, route in routes.items():
                    channel = route.channel
                    if channel not in encoded:
                        continue
                    fmt, payload = encoded[channel]
                    with self._lock:
                        if self._routes.get(key) is not route:
                            continue
                        if ros_node is not None:
                            if key not in publishers:
                                continue
                            msg = CompressedImage()
                            msg.header.stamp.sec = sec
                            msg.header.stamp.nanosec = nsec
                            msg.header.frame_id = optical_frame_id(self.namespace, self.serial_number, channel)
                            msg.format = fmt
                            msg.data = payload
                            publishers[key][1].publish(msg)
                        route.frames += 1
                        route.last_frame = time.monotonic()
        finally:
            if ros_node is not None:
                try:
                    ros_node.destroy_node()
                except Exception:
                    pass


class PiperExtCameraPlugin:
    """Multi-instance RealSense sensor card mirroring Franka FR3's ext_camera."""

    PREFIX = "ext_camera"

    def __init__(
        self,
        namespace: str = "piper",
        ros: Any = None,
        *,
        enumerator: Callable[[], list[dict[str, str]]] = enumerate_realsense_devices,
        session_factory: Callable[[str, str, Any], Any] = SharedRealSenseSession,
        enum_cache_ttl_s: float = ENUM_CACHE_TTL_S,
    ) -> None:
        self._namespace = namespace.strip("/") or "piper"
        self._ros = ros
        self._enumerator = enumerator
        self._session_factory = session_factory
        self._enum_cache_ttl_s = max(0.0, float(enum_cache_ttl_s))
        self._lock = threading.RLock()
        self._instance_configs: dict[str, dict[str, str]] = {}
        self._active: dict[str, str] = {}
        self._sessions: dict[str, Any] = {}
        self._available_devices = self._enumerator()
        self._last_enum_mono = time.monotonic()
        self._closed = False

    def start(self) -> None:
        pass

    def stop(self) -> None:
        with self._lock:
            self._closed = True
            sessions = list(self._sessions.values())
            self._sessions.clear()
            self._active.clear()
        for session in sessions:
            session.close()

    def _refresh_devices(self, *, force: bool = False) -> list[dict[str, str]]:
        now = time.monotonic()
        if not force and (now - self._last_enum_mono) < self._enum_cache_ttl_s:
            return self._available_devices
        devices = self._enumerator()
        self._available_devices = devices
        self._last_enum_mono = now
        return devices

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
            **stream_semantics(self._namespace, cfg.get("device_path", "").removeprefix("realsense://"), channel),
            "channel": channel,
            "device_path": cfg.get("device_path", ""),
            "topic_in": [],
            "topic_out": topic_out,
            "available_devices": self._available_devices,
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

    def _finish_detach(self, serial, session, thread) -> None:
        # Route removal is atomic with _active. Never join under the plugin lock.
        if thread is not None:
            thread.join(timeout=3.0)
            if thread.is_alive():
                raise RuntimeError(f"RealSense capture for {serial} did not stop within 3 seconds")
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
                thread = session.unregister(instance_id)
            self._finish_detach(serial, session, thread)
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
                    self._sessions[serial] = self._session_factory(self._namespace, serial, self._ros)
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

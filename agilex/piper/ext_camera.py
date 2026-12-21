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


class SharedRealSenseSession:
    """Owns one pyrealsense2 pipeline per serial and fans frames out to card routes."""

    def __init__(self, namespace: str, serial_number: str, ros: Any = None) -> None:
        self.namespace = namespace
        self.serial_number = serial_number
        self.ros = ros
        self._lock = threading.RLock()
        self._routes: dict[str, str] = {}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._frames: dict[str, int] = {}
        self._last_frame: dict[str, float] = {}
        self._metadata: dict[str, dict[str, Any]] = {}
        self._error: str | None = None
        self._width = RGB_WIDTH
        self._height = RGB_HEIGHT
        self._fps = 15

    def is_empty(self) -> bool:
        with self._lock:
            return not self._routes

    def register(self, instance_id: str, channel: str) -> None:
        with self._lock:
            self._routes[instance_id] = channel
            self._frames.setdefault(instance_id, 0)
            if self._thread is None or not self._thread.is_alive():
                self._stop.clear()
                self._thread = threading.Thread(
                    target=self._run, name=f"piper-realsense-{self.serial_number}", daemon=True
                )
                self._thread.start()

    def unregister(self, instance_id: str) -> None:
        thread = None
        with self._lock:
            self._routes.pop(instance_id, None)
            self._frames.pop(instance_id, None)
            self._last_frame.pop(instance_id, None)
            if not self._routes and self._thread is not None:
                self._stop.set()
                thread = self._thread
                self._thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=3.0)

    def status_for(self, instance_id: str) -> dict[str, Any]:
        with self._lock:
            active = instance_id in self._routes
            channel = self._routes.get(instance_id)
            count = self._frames.get(instance_id, 0)
            last = self._last_frame.get(instance_id)
            meta = dict(self._metadata.get(channel, {})) if channel else {}
            err = self._error
        age = None if last is None else round(max(0.0, time.time() - last), 3)
        fresh = bool(active and age is not None and age <= STALE_SECONDS)
        if not active:
            state = "idle"
        elif fresh:
            state = "running"
        elif err:
            state = "error"
        else:
            state = "starting"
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
            self._thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=3.0)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._capture_once()
            except Exception as exc:
                with self._lock:
                    self._error = str(exc)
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
            started_at = time.monotonic()
            last_frame_mono: float | None = None
            while not self._stop.is_set():
                with self._lock:
                    routes = dict(self._routes)
                if not routes:
                    break
                if ros_node is not None and CompressedImage is not None:
                    for key in list(publishers):
                        if key not in routes or publishers[key][0] != routes[key]:
                            ros_node.destroy_publisher(publishers.pop(key)[1])
                    for key, channel in routes.items():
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

                now_mono = time.monotonic()
                if frameset is None:
                    if last_frame_mono is None and now_mono - started_at >= STARTUP_SECONDS:
                        raise RuntimeError("RealSense RGB/depth/infrared startup timed out")
                    if last_frame_mono is not None and now_mono - last_frame_mono >= STALE_SECONDS:
                        raise RuntimeError("RealSense frame stream stalled")
                    continue

                last_frame_mono = now_mono
                now = time.time()
                sec = int(now)
                nsec = int((now - sec) * 1e9)
                encoded: dict[str, tuple[str, bytes]] = {}
                needed = set(routes.values())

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

                for key, channel in routes.items():
                    if channel not in encoded:
                        continue
                    fmt, payload = encoded[channel]
                    if key in publishers and CompressedImage is not None:
                        msg = CompressedImage()
                        msg.header.stamp.sec = sec
                        msg.header.stamp.nanosec = nsec
                        msg.header.frame_id = f"{self.namespace}_{self.serial_number}_{channel}_optical_frame"
                        msg.format = fmt
                        msg.data = payload
                        publishers[key][1].publish(msg)
                    with self._lock:
                        self._frames[key] = self._frames.get(key, 0) + 1
                        self._last_frame[key] = now
        finally:
            if ros_node is not None:
                try:
                    ros_node.destroy_node()
                except Exception:
                    pass
            try:
                pipeline.stop()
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

    def _prune_session(self, serial: str, session: Any) -> None:
        if hasattr(session, "is_empty") and session.is_empty():
            with self._lock:
                if self._sessions.get(serial) is session and session.is_empty():
                    self._sessions.pop(serial, None)

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any] | None:
        if args.get("_tool_name", self.PREFIX) != self.PREFIX:
            return None
        if action not in ("config", "start", "stop", "info"):
            return None
        instance_id = self._instance_id(args)

        if action == "stop":
            session_to_stop = None
            old_serial = None
            with self._lock:
                old_serial = self._active.pop(instance_id, None)
                if old_serial and old_serial in self._sessions:
                    session_to_stop = self._sessions[old_serial]
            # Unregister / join capture thread outside self._lock so sibling cards are not blocked.
            if session_to_stop is not None:
                session_to_stop.unregister(instance_id)
                self._prune_session(old_serial, session_to_stop)
            with self._lock:
                return self._info(instance_id)

        old_session_to_detach = None
        old_serial_to_detach = None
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
            self._instance_configs[instance_id] = cfg

            if restart and old_serial != serial and old_serial in self._sessions:
                old_session_to_detach = self._sessions[old_serial]
                old_serial_to_detach = old_serial
                self._active.pop(instance_id, None)

            if action == "start" or restart:
                if serial not in self._sessions:
                    self._sessions[serial] = self._session_factory(self._namespace, serial, self._ros)
                self._sessions[serial].register(instance_id, cfg["channel"])
                self._active[instance_id] = serial

            result = self._info(instance_id)
            if action == "start" and result["state"] in ("starting", "running"):
                result["readiness"] = result["state"]
                result["state"] = "running"

        if old_session_to_detach is not None:
            old_session_to_detach.unregister(instance_id)
            self._prune_session(old_serial_to_detach, old_session_to_detach)

        return result

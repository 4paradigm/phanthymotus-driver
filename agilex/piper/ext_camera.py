"""Franka FR3-aligned multi-instance ext_camera card for AgileX PiPER.

Mirrors franka/fr3/camera.py (ExtCameraPlugin) and realman/rm75_6f_v/realsense.py:
- Multi-instance sensor card (`ext_camera`, multiInstance=True)
- Per-card `device_path` (`realsense://<serial>`) and `channel` (`rgb`, `depth`, `infrared`)
- One shared pyrealsense2 pipeline per USB serial fanning out to all active cards
- Topic contract: `/{namespace}/ext_camera/{instance_id}/{channel}`
  - rgb: image/jpeg
  - depth: image/depth-zlib (640x480 little-endian uint16 mm, 0=invalid)
  - infrared: image/jpeg (left Y8 grayscale)
- Reconnects only the configured serial after USB unplug/re-enumeration.
"""
from __future__ import annotations

import re
import threading
import time
import zlib
from typing import Any, Callable

import numpy as np

from common.camera_info import build as build_camera_info

CHANNELS = ("rgb", "depth", "infrared")
TOPIC_FORMATS = {
    "rgb": "image/jpeg",
    "depth": "image/depth-zlib",
    "infrared": "image/jpeg",
}
DEPTH_WIDTH, DEPTH_HEIGHT = 640, 480
RGB_WIDTH, RGB_HEIGHT = 640, 480
STARTUP_SECONDS = 10.0
STALE_SECONDS = 3.0


def encode_depth_zlib(raw: np.ndarray, scale: float) -> bytes:
    """Renderer contract: zlib of 640x480 little-endian uint16 millimetres."""
    if raw.shape != (DEPTH_HEIGHT, DEPTH_WIDTH) or raw.dtype != np.uint16:
        raise ValueError("Expected a 640x480 Z16 depth frame")
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("Invalid RealSense depth scale")
    mm = np.rint(raw.astype(np.float64) * scale * 1000.0)
    mm[(mm < 1) | (mm > 65535)] = 0
    return zlib.compress(mm.astype("<u2").tobytes(), 1)


def enumerate_realsense_devices() -> list[dict[str, str]]:
    """Return connected Intel RealSense devices sorted by serial number."""
    try:
        import pyrealsense2 as rs
    except Exception:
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
    except Exception:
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
        self._error: str | None = None
        self._width = RGB_WIDTH
        self._height = RGB_HEIGHT
        self._fps = 15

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
            count = self._frames.get(instance_id, 0)
            last = self._last_frame.get(instance_id)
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

        ctx = rs.context()
        matches = [
            dev
            for dev in ctx.query_devices()
            if dev.supports(rs.camera_info.serial_number)
            and str(dev.get_info(rs.camera_info.serial_number)).strip() == self.serial_number
        ]
        if len(matches) != 1:
            raise RuntimeError(f"Selected RealSense camera ({self.serial_number}) is unavailable")
        dev = matches[0]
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

        pipeline = rs.pipeline(ctx)
        pipeline.start(cfg)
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
                        encoded["depth"] = ("depth-zlib", encode_depth_zlib(np.asanyarray(df.get_data()), scale))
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
    ) -> None:
        self._namespace = namespace.strip("/") or "piper"
        self._ros = ros
        self._enumerator = enumerator
        self._session_factory = session_factory
        self._lock = threading.RLock()
        self._instance_configs: dict[str, dict[str, str]] = {}
        self._active: dict[str, str] = {}
        self._sessions: dict[str, Any] = {}
        self._available_devices = self._enumerator()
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

    def get_tools(self) -> list[dict[str, Any]]:
        self._available_devices = self._enumerator()
        options = {
            dev["path"]: f"{dev['name']} ({dev['serial_number']})" for dev in self._available_devices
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
                    source="unknown",
                    pipeline=("agilex/piper/ext_camera",),
                )
            ],
        }

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any] | None:
        if args.get("_tool_name", self.PREFIX) != self.PREFIX:
            return None
        if action not in ("config", "start", "stop", "info"):
            return None
        instance_id = self._instance_id(args)
        with self._lock:
            if action == "info":
                return self._info(instance_id)
            if action == "stop":
                serial = self._active.pop(instance_id, None)
                if serial and serial in self._sessions:
                    self._sessions[serial].unregister(instance_id)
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
                self._sessions[old_serial].unregister(instance_id)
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
            return result

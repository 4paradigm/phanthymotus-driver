"""Dobot CRA ext_camera. The controller, feedback and motion stack are not used."""

from __future__ import annotations

from array import array
import re
import threading
import time

from common.camera_contract import optical_frame_id, stream_semantics
from common.camera_info import build as build_camera_info

if __package__:
    from .camera_codec import DEPTH_HEIGHT, DEPTH_WIDTH
    from .camera_session import CameraSession, Subscription, camera_error
    from .camera_worker import HikrobotSDK
    from .hikrobot_camera import MODEL, CameraError, Device
else:
    from camera_codec import DEPTH_HEIGHT, DEPTH_WIDTH
    from camera_session import CameraSession, Subscription, camera_error
    from camera_worker import HikrobotSDK
    from hikrobot_camera import MODEL, CameraError, Device


FORMATS = {"rgb": "image/jpeg", "depth": "image/depth-zlib"}
MESSAGE_FORMATS = {"rgb": "jpeg", "depth": "16UC1; compressedDepth zlib"}
PENDING_STOP = {"STOPPING", "STOP_TIMEOUT"}


def _camera_info(topic, channel, status):
    if not topic:
        return []  # A bundle-level query has no instance output to describe.
    if channel == "depth":
        width, height = DEPTH_WIDTH, DEPTH_HEIGHT
    else:
        width, height = status["width"], status["height"]
    return [build_camera_info(
        topic=topic, id=f"hikrobot/{MODEL}/{channel}", format=FORMATS[channel],
        width=width, height=height, half_fov_rad=None, source="unknown",
        pipeline=("dobot/cra/camera.py",),
    )]


class _Publisher:
    """Publisher-only node in the existing Agent Core ROS domain."""

    def __init__(self, ros2, topic, channel, frame_id):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage

        self._msg = CompressedImage
        self._format = MESSAGE_FORMATS[channel]
        self._frame_id = frame_id
        self._node = Node("cra_camera_" + topic.split("/")[-2], context=ros2.ctx_core)
        try:
            self._pub = self._node.create_publisher(CompressedImage, topic, qos_profile_sensor_data)
        except Exception:
            self.close()
            raise

    def publish(self, data):
        msg = self._msg()
        msg.header.frame_id = self._frame_id
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.format = self._format
        # ROS 2 accepts its native uint8 sequence directly. Assigning bytes
        # makes the generated setter validate each byte in Python.
        msg.data = array("B", data)
        self._pub.publish(msg)

    def close(self):
        self._node.destroy_node()


class _Catalog:
    """One bounded, asynchronous scan. MCP list, info and stop never wait for USB."""

    def __init__(self, sdk):
        self._sdk = sdk
        self._lock = threading.Lock()
        self._work = None
        self._expires = 0
        self._devices = {}
        self._error = None

    def _scan(self):
        try:
            found = self._sdk.enumerate()
            devices = {device.path: device for device in found}
            if len(devices) != len(found) or any(not d.serial_number for d in found):
                raise CameraError("ENUM_FAILED", "相机缺少唯一设备标识")
            error = None
        except (Exception, SystemExit) as exc:
            devices, error = {}, camera_error(exc, "ENUM_FAILED")
        with self._lock:
            self._devices, self._error = devices, error
            self._expires = time.monotonic() + 2

    def refresh(self):
        with self._lock:
            if time.monotonic() >= self._expires and not (self._work and self._work.is_alive()):
                self._work = threading.Thread(target=self._scan, name="cra-camera-enum", daemon=True)
                self._work.start()

    def wait(self, timeout):
        with self._lock:
            work = self._work
        if work:
            work.join(timeout)

    def snapshot(self, *, require_complete=False):
        with self._lock:
            if self._work and self._work.is_alive() and time.monotonic() >= self._expires:
                if require_complete:
                    return {}, CameraError("ENUM_TIMEOUT", "相机枚举尚未完成，请稍后重试")
                return self._devices, CameraError("DISCOVERING", "相机枚举尚未完成")
            return self._devices, self._error


class ExtCameraPlugin:
    PREFIX = "ext_camera"

    def __init__(self, config, namespace, executor, *, sdk=None, publisher_factory=None,
                 clock=time.monotonic, startup_s=10., stale_s=3., retry_s=2., stop_s=2.):
        self._sdk = sdk if sdk is not None else HikrobotSDK(config.get("ext_camera") or {})
        self._catalog = _Catalog(self._sdk)
        self._namespace = namespace.strip("/") or "dobot_cra"
        self._make_publisher = publisher_factory or (lambda *args: _Publisher(executor, *args))
        self._clock, self._startup_s, self._stale_s = clock, startup_s, stale_s
        self._retry_s, self._stop_s = retry_s, stop_s
        self._lock = threading.RLock()
        self._configs = {}  # instance -> (Device or None, channel)
        self._sessions = {}  # serial -> CameraSession
        self._blocked = {}  # serial-derived device path -> (Device, release error)
        self._routes = {}
        self._retiring = {}
        self._errors = {}
        self._generation = {}
        self._shutdown = False

    def _refresh_catalog(self):
        # Under the same lock as _subscribe. Even tools/call looks up tools,
        # so never schedule background USB scans while a handle may be live.
        if not self._shutdown and not self._sessions:
            self._catalog.refresh()

    def _available(self, *, require_complete=False):
        devices, error = self._catalog.snapshot(require_complete=require_complete)
        return {p: d for p, d in devices.items() if p not in self._blocked}, error

    def start(self):
        # Warm the first tools/list without delaying registration on an absent SDK.
        with self._lock:
            self._refresh_catalog()
        self._catalog.wait(0.25)

    def stop(self):
        with self._lock:
            self._shutdown = True
        self._stop("")

    def get_tools(self):
        with self._lock:
            self._reap()
            self._refresh_catalog()
            devices, discovery = self._available()
            choices = {path: f"{d.name} ({d.serial_number})" for path, d in devices.items()}
            for key, (device, _) in self._configs.items():
                if not device:
                    continue
                route = self._routes.get(key)
                offline = route and route.status()["error_code"] == "DEVICE_OFFLINE"
                if device.path in self._blocked:
                    choices[device.path] = f"{device.name} ({device.serial_number}) · 关闭失败"
                elif offline or device.path not in choices:
                    suffix = " · 离线" if offline or not route else ""
                    choices[device.path] = f"{device.name} ({device.serial_number}){suffix}"
        options = [{"const": path, "title": title} for path, title in choices.items()]
        if not options:
            options.append({"const": "", "title": str(discovery) if discovery else "无可用海康设备"})
        return [{
            "name": self.PREFIX, "type": "sensor", "multiInstance": True,
            "description": "海康机器人 MV-DB02SNU，每个实例输出一路图像。",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_in": [], "topic_out": [{"format": FORMATS["rgb"], "desc": "单路图像"}],
            "configSchema": {"type": "object", "properties": {
                "device_path": {"type": "string", "scope": "instance",
                                "description": "海康相机（按序列号选择）",
                                "oneOf": options},
                "channel": {"type": "string", "scope": "instance", "title": "channel",
                            "enum": list(FORMATS), "default": "rgb",
                            "description": "rgb 彩色，depth 深度（毫米）。近红外待验证。"},
            }},
        }]

    def _topic(self, key, channel):
        return f"/{self._namespace}/ext_camera/{key.replace('-', '_')}/{channel}" if key else ""

    def _info(self, key, *, starting=False):
        device, channel = self._configs.get(key, (None, "rgb"))
        serial = device.serial_number if device else None
        topic = self._topic(key, channel)
        devices, discovery = self._available()
        # The same serial may report a different USB protocol after a rescan.
        current = devices.get(device.path) if device else None
        route = self._routes.get(key)
        error = self._errors.get(key)
        if device and device.path in self._blocked and key not in self._retiring:
            error = self._blocked[device.path][1]
        if not key:
            # Report a failed stop after its worker drains, just as the
            # instance does. Other serials may still be stopping.
            error = next((self._blocked[d.path][1] for d, _ in self._configs.values()
                          if d and d.path in self._blocked and d.serial_number not in self._sessions), None)
            if not error and self._retiring:
                error = self._errors[next(iter(self._retiring))]
        status = {"state": "idle", "fresh": False, "frames_published": 0,
                  "last_frame_age_s": None, "width": None, "height": None, "fps": None,
                  "error": None, "error_code": None}
        if route:
            status.update(route.status())
        elif (not starting and error and error.code in PENDING_STOP
              and (key in self._retiring or not key)):
            # Core keeps polling info for a pending stop. A rejected start on
            # this or a different card must still be reported as a failure.
            status.update(state="stopping", error_code=error.code, message=str(error))
        elif error:
            status.update(state="error", error_code=error.code, error=str(error))
        if status["error"]:
            status["message"] = status["error"]
        return {
            **status, "readiness": status["state"], "instance_id": key,
            "generation": self._generation.get(key, 0),
            "channel": channel, "device_path": device.path if device else "",
            "serial_number": serial, "device_name": device.name if device else None,
            "usb_type": current.usb_type if current else None,
            "available_devices": [d.describe() for d in devices.values()],
            "discovery_error": discovery.code if discovery else (None if devices else "NO_DEVICE"),
            "discovery_message": str(discovery) if discovery else (None if devices else "未检测到可用海康相机"),
            "active_instances": sorted(self._routes),
            **stream_semantics(self._namespace, serial, channel),
            "camera_info": _camera_info(topic, channel, status),
            "topic_in": [], "topic_out": [{"topic": topic, "format": FORMATS[channel]}],
        }

    def _reap(self):
        for key, (route, session) in list(self._retiring.items()):
            if route.thread.is_alive() or (session and session.thread.is_alive()):
                continue
            if session and not session.close_error:
                del self._sessions[self._configs[key][0].serial_number]
            self._retiring.pop(key)
            self._errors.pop(key, None)
        # Cleanup can also fail during open or a disconnect, before any stop.
        # Exclude the serial immediately, even while the encoder is draining.
        # Keep scans paused until the worker exits, then retain no traceback.
        for serial, session in list(self._sessions.items()):
            error = session.close_error
            if not error:
                continue
            device = Device(serial)
            if device.path not in self._blocked:
                self._blocked[device.path] = device, CameraError(error.code, str(error))
            if not session.thread.is_alive():
                del self._sessions[serial]

    def _stop(self, key):
        with self._lock:
            if key and key not in self._generation:
                return self._info(key)  # Idempotent stop of an unknown instance.
            keys = [key] if key else list(self._generation)
            retiring = []
            for name in keys:
                self._generation[name] += 1
                route = self._routes.pop(name, None)
                if route:
                    route.cancel()
                    device, _ = self._configs[name]
                    session = self._sessions.get(device.serial_number)
                    last = session is not None and session.remove(route)
                    self._retiring[name] = route, session if last else None
                if name in self._retiring:
                    retiring.append(self._retiring[name])
                    self._errors[name] = CameraError("STOPPING", "正在关闭相机")
                else:
                    self._errors.pop(name, None)
        # Never join an SDK worker while holding the MCP registry lock.
        deadline = time.monotonic() + self._stop_s
        for route, session in retiring:
            for owner in (route, session):
                if owner:
                    owner.thread.join(max(0., deadline - time.monotonic()))
        with self._lock:
            self._reap()
            for name in keys:
                if name in self._retiring and self._errors[name].code == "STOPPING":
                    self._errors[name] = CameraError("STOP_TIMEOUT", "相机尚未确认关闭")
            return self._info(key)

    def _subscribe(self, key, device, channel):
        serial = device.serial_number
        session = self._sessions.get(serial)
        if session and session.close_error:
            raise CameraError(session.close_error.code, str(session.close_error))
        if session and any(s is session for _, s in self._retiring.values()):
            raise CameraError("STOPPING", "仍在等待上次设备会话关闭")
        publisher = self._make_publisher(self._topic(key, channel), channel,
                                         optical_frame_id(self._namespace, serial, channel))
        route = Subscription(channel, publisher, self._clock, self._startup_s, self._stale_s)
        try:
            if not session:
                session = CameraSession(self._sdk, serial, self._clock, self._retry_s)
                session.add(route)
                session.thread.start()
                self._sessions[serial] = session
            else:
                session.add(route)
            self._routes[key] = route
        except Exception:
            route.cancel()
            raise

    def dispatch(self, action, args):
        if action not in ("config", "start", "info", "stop"):
            return None
        key = args.get("instance_id", "")
        optional = action in ("info", "stop") and key == ""
        if not isinstance(key, str) or (not optional and not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]{0,127}", key)):
            raise ValueError("A valid instance_id is required")
        if action == "stop":
            return self._stop(key)
        with self._lock:
            self._reap()
            if action == "info":
                return self._info(key)
            if self._shutdown:
                raise ValueError("Camera plugin is shutting down")
            previous, old_channel = self._configs.get(key, (None, "rgb"))
            channel = args.get("channel", old_channel)
            path = args.get("device_path", "")
            if not isinstance(channel, str) or channel not in FORMATS or not isinstance(path, str):
                raise ValueError("Expected a device_path string and channel rgb or depth")
            if key in self._retiring:
                if action == "config":
                    raise ValueError("相机尚未关闭，无法保存配置")
                return self._info(key, starting=True)
            if key in self._routes:
                if channel != old_channel or path and path != previous.path:
                    raise ValueError("停止智能控制后再修改相机配置")
                return self._receipt(key, action)
            generation = self._generation.setdefault(key, 0)
            needs_scan = action == "start" or bool(path and (not previous or previous.path != path))
            if needs_scan:
                self._refresh_catalog()

        if needs_scan:
            # Give a new gear-dialog binding more time on slow USB buses.
            # Start still has to fit within the canvas startup deadline.
            self._catalog.wait(1.5 if action == "config" else 0.75)
        with self._lock:
            self._reap()  # Another session may have failed while we waited.
            if self._shutdown or key in self._retiring:
                raise ValueError("相机正在关闭")
            if generation != self._generation[key]:
                # A save and Canvas's start-time replay may commit the same values.
                current, selected = self._configs.get(key, (None, None))
                if (action == "config" or key in self._routes) and selected == channel and (
                        not path or current and current.path == path):
                    return self._receipt(key, action)
                raise ValueError("相机状态已变更，请重新确认配置")
            # Check after discovery, atomically with reserving the normalized name.
            if any(other != key and other.replace("-", "_") == key.replace("-", "_")
                   for other in self._configs):
                raise ValueError("instance_id collides with an existing ROS topic")
            # Recheck the current snapshot under the registry lock so a new
            # background scan cannot race the decision to open a first handle.
            devices, discovery = self._available(require_complete=needs_scan)
            # Exclusive backends may omit an open device from the next discovery.
            # The exact live serial is still available for another instance.
            for name, route in self._routes.items():
                shared = self._configs[name][0]
                if shared.path not in self._blocked and route.status()["fresh"]:
                    devices.setdefault(shared.path, shared)
            device = previous
            if path and (not previous or path != previous.path):
                if path in self._blocked:
                    device = self._blocked[path][0]
                elif path in devices:
                    device = devices[path]
                else:
                    raise ValueError(str(discovery) if discovery else "未找到所选海康相机")
            if not device and action == "start":
                device = next(iter(devices.values()), None)
            self._generation[key] += 1
            self._configs[key] = (device, channel)
            self._errors.pop(key, None)
            if action == "start" and not (device and device.path in self._blocked):
                try:
                    # An exclusive SDK may omit an already open device from a scan.
                    if discovery and (not device or device.serial_number not in self._sessions):
                        raise discovery
                    if device is None:
                        raise CameraError("NO_DEVICE", "未检测到可用海康相机")
                    if device.path not in devices and device.serial_number not in self._sessions:
                        raise CameraError("DEVICE_OFFLINE", "已选设备离线，保留原绑定")
                    self._subscribe(key, device, channel)
                except Exception as exc:
                    self._errors[key] = camera_error(exc, "PUBLISHER_FAILED")
            return self._receipt(key, action)

    def _receipt(self, key, action):
        info = self._info(key)
        if action == "start" and info["state"] == "starting":
            info["state"] = "running"  # Match RM75. Only fresh=true confirms publication.
        return info

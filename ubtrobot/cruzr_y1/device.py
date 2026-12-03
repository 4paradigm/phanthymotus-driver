"""Cruzr Y1 cards backed by an isolated read-only ROS reader or a ROSA worker.

Only the optional SDK worker imports vendor modules. Cards use the same local
RPC boundary in both modes; external ROS exposes only supported sensor cards.
"""

from __future__ import annotations

import json
import math
import os
import ssl
import threading
import time
import base64
import zlib
from io import BytesIO
from urllib.error import HTTPError, URLError
from urllib.parse import urlparse
from urllib.request import Request, urlopen
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from telemetry import source_timing, camera_timing, set_message_stamp


class WorkerError(RuntimeError):
    """The board-side ROSA worker rejected or could not complete a request."""


class WorkerClient:
    def __init__(self, base_url: str, timeout_s: float = 5.0, transport=None):
        parsed = urlparse(base_url)
        if parsed.scheme != "http" or parsed.hostname not in ("127.0.0.1", "localhost", "::1"):
            raise ValueError("worker_url must be an http loopback URL")
        if not math.isfinite(float(timeout_s)) or float(timeout_s) <= 0:
            raise ValueError("worker timeout_s must be positive")
        self.base_url = base_url.rstrip("/")
        self.timeout_s = float(timeout_s)
        self._transport = transport or self._http_transport
        self._request_id = 0
        self._request_id_lock = threading.Lock()

    def _http_transport(self, path: str, payload: dict | None):
        body = None if payload is None else json.dumps(payload).encode("utf-8")
        request = Request(
            self.base_url + path,
            data=body,
            headers={"Content-Type": "application/json"} if body is not None else {},
            method="POST" if body is not None else "GET",
        )
        try:
            with urlopen(request, timeout=self.timeout_s) as response:
                return json.loads(response.read().decode("utf-8"))
        except HTTPError as exc:
            detail = exc.read(4096).decode("utf-8", errors="replace")
            raise WorkerError(f"worker_http_{exc.code}: {detail[:300]}") from None
        except (URLError, TimeoutError, OSError, json.JSONDecodeError) as exc:
            raise WorkerError(f"worker_unavailable: {type(exc).__name__}") from None

    def health(self) -> dict:
        return self._transport("/health", None)

    def call(self, method: str, **params) -> dict:
        with self._request_id_lock:
            self._request_id += 1
            request_id = self._request_id
        response = self._transport("/rpc", {
            "id": request_id,
            "method": method,
            "params": params,
        })
        if not isinstance(response, dict) or response.get("id") != request_id:
            raise WorkerError("worker_protocol_error: mismatched response id")
        if response.get("error"):
            error = response["error"]
            raise WorkerError(f"{error.get('code', 'worker_error')}: {error.get('message', '')}")
        result = response.get("result")
        if not isinstance(result, dict):
            raise WorkerError("worker_protocol_error: result must be an object")
        if result.get("source_state") in ("loading", "stale"):
            # Missing telemetry is normal during discovery/link loss. Keep it out
            # of the worker's unthrottled RPC-error access log while refusing to
            # publish it as a fresh measurement.
            raise WorkerError(f"robot_source_{result['source_state']}: {result.get('source', 'unknown')}")
        return result


def _failure(exc: Exception) -> dict:
    return {"state": "error", "error": str(exc)}


def _finite_number(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return value


def _require_confirmation(args: dict) -> None:
    if args.get("confirm_motion") is not True:
        raise ValueError("confirm_motion=true is required for physical motion")


def _acp_notify(action_id: str, status: str, result: dict, tool_name: str) -> None:
    """Complete a long-running arm action at Agent Core."""
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    payload = json.dumps({"action_id": action_id, "status": status,
                          "result": result, "tool": tool_name,
                          "ts": time.time()}, ensure_ascii=False).encode("utf-8")
    context = ssl.create_default_context()
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE
    request = Request(url + "/api/acp/complete", data=payload,
                      headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urlopen(request, timeout=5, context=context):
            pass
    except Exception as exc:
        print(f"[ACP] arm completion failed ({type(exc).__name__})", flush=True)


class LocoPlugin:
    PREFIX = "loco"

    def __init__(self, config: dict, worker: WorkerClient):
        self._config = config
        self._worker = worker
        self._max_linear = float(config.get("max_linear_speed_mps", 0.1))
        self._max_angular = float(config.get("max_angular_speed_rad_s", 0.2))
        self._watchdog_ms = int(config.get("watchdog_ms", 100))
        for key, value in (("max_linear_speed_mps", self._max_linear),
                           ("max_angular_speed_rad_s", self._max_angular)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{key} must be positive")
        if not 20 <= self._watchdog_ms <= 1000:
            raise ValueError("watchdog_ms must be between 20 and 1000")

    def get_tool(self):
        actions = {
            "drive": (["vx", "vy", "wz", "confirm_motion"],
                      "以受限速度驱动全向底盘一次；看门狗到期后自动停止。需要显式确认运动。"),
            "brake": ([], "平稳停止底盘。"),
            "park": ([], "在底盘静止后抱闸停车。"),
            "enter_free_drive": (["confirm_motion"], "释放底盘制动进入自由推行模式。需要显式确认。"),
            "info": ([], "读取底盘 worker 连接状态和官方设备信息。"),
        }
        props = {
            "vx": {"type": "number", "description": "前进速度 (m/s)，正值向前。"},
            "vy": {"type": "number", "description": "横移速度 (m/s)，正值向左。"},
            "wz": {"type": "number", "description": "偏航角速度 (rad/s)，正值逆时针。"},
            "confirm_motion": {"type": "boolean", "description": "确认清空 1.5 m 危险区并准备好急停。"},
        }
        schema = action_schema(actions, props)
        schema.update({"x-resource": "base", "x-is-dangerous": True})
        return tool("loco", "actuator", "Cruzr Y1 全向底盘控制；速度仅在保守软件上限内接受。", schema)

    def start(self):
        return None

    def stop(self):
        # Do not issue an unsolicited brake or mode transition from a canvas
        # lifecycle callback. Explicit `brake` is available as a tool action.
        return None

    def dispatch(self, action: str, args: dict):
        try:
            if action == "start":
                return {"state": "ready"}
            if action == "stop":
                return {"state": "idle"}
            if action == "info":
                return {"state": "ready", "worker": self._worker.health(),
                        "chassis": self._worker.call("chassis.info"),
                        "limits": {"max_linear_speed_mps": self._max_linear,
                                   "max_angular_speed_rad_s": self._max_angular,
                                   "watchdog_ms": self._watchdog_ms}}
            if action == "drive":
                _require_confirmation(args)
                velocity = {axis: _finite_number(args.get(axis), axis)
                            for axis in ("vx", "vy", "wz")}
                if abs(velocity["vx"]) > self._max_linear or abs(velocity["vy"]) > self._max_linear:
                    raise ValueError("linear velocity exceeds configured driver cap")
                if abs(velocity["wz"]) > self._max_angular:
                    raise ValueError("angular velocity exceeds configured driver cap")
                result = self._worker.call("chassis.drive", **velocity,
                                           watchdog_ms=self._watchdog_ms)
                return {"state": "accepted", "watchdog_ms": self._watchdog_ms, **result}
            if action == "brake":
                return {"state": "stopped", **self._worker.call("chassis.stop")}
            if action == "park":
                return {"state": "accepted", **self._worker.call("chassis.park")}
            if action == "enter_free_drive":
                _require_confirmation(args)
                return {"state": "free_drive", **self._worker.call("chassis.enter_free_drive")}
            return {"error": f"unknown action: {action}"}
        except (ValueError, WorkerError) as exc:
            return _failure(exc)


_ARM_JOINTS = {
    "left": [f"joint-l-{name}" for name in (
        "shoulder-pitch", "shoulder-roll", "shoulder-yaw", "elbow-roll",
        "elbow-yaw", "wrist-roll", "wrist-pitch")],
    "right": [f"joint-r-{name}" for name in (
        "shoulder-pitch", "shoulder-roll", "shoulder-yaw", "elbow-roll",
        "elbow-yaw", "wrist-roll", "wrist-pitch")],
}
_ARM_LIMITS_DEG = ((-168, 168), (-7, 167), (-175, 145), (-74, 128),
                   (-134, 134), (-60, 60), (-87, 87))


def _validate_arm_positions(side: str, positions) -> list[float]:
    if side not in _ARM_JOINTS:
        raise ValueError("side must be left or right")
    if not isinstance(positions, (list, tuple)) or len(positions) != 7:
        raise ValueError(f"{side}_positions_deg must contain seven joint angles")
    values = [_finite_number(value, f"{side}_positions_deg[{i}]")
              for i, value in enumerate(positions)]
    for i, (value, (low, high)) in enumerate(zip(values, _ARM_LIMITS_DEG)):
        if not low <= value <= high:
            raise ValueError(f"{side}_positions_deg[{i}] outside [{low}, {high}] degrees")
    return values


class ArmPlugin:
    PREFIX = "arm"

    def __init__(self, worker: WorkerClient, notify=None):
        self._worker = worker
        self._notify = notify or _acp_notify
        self._dispatch_lock = threading.Lock()
        self._active_action = None

    def get_tool(self):
        actions = {
            "enable": (["confirm_motion"], "使能双臂关节。机械臂会抱持当前位置，需要显式确认。"),
            "disable": ([], "去使能双臂关节；产品规格说明去使能后抱闸。"),
            "set_positions": (["left_positions_deg", "right_positions_deg", "confirm_motion"],
                              "向指定手臂下发绝对关节角度并等待关节状态反馈到达容差，顺序为肩 pitch/roll/yaw、肘 roll/yaw、腕 roll/pitch。需要显式确认。"),
            "info": ([], "读取双臂关节组 ID 和 worker 状态。"),
        }
        array_schema = {"type": "array", "minItems": 7, "maxItems": 7,
                        "items": {"type": "number"},
                        "description": "七个角度，单位度；未指定的一侧保持不变。"}
        props = {
            "left_positions_deg": array_schema,
            "right_positions_deg": array_schema,
            "confirm_motion": {"type": "boolean", "description": "确认手臂运动范围内无人且急停可用。"},
        }
        schema = action_schema(actions, props)
        schema.update({"x-resource": ["arm_l", "arm_r"], "x-is-dangerous": True})
        schema["properties"]["action"]["enum"].append("move_pos")
        schema["properties"].update(left_positions=array_schema, right_positions=array_schema)
        schema["x-action-params"]["move_pos"] = {
            "params": ["left_positions", "right_positions", "confirm_motion"],
            "description": "绝对关节位置（度）；顺序以本机产品关节定义为准。"}
        schema["x-completion"] = {"actions": ["set_positions", "move_pos"], "timeout": 60}
        return tool("arm", "actuator", "Cruzr Y1 双臂 14 关节控制；位置以度输入，按产品关节顺序映射。", schema)

    def start(self):
        return None

    def stop(self):
        return None

    def dispatch(self, action: str, args: dict):
        if action == "move_pos":
            args = dict(args)
            for side in ("left", "right"):
                if side + "_positions" in args:
                    args[side + "_positions_deg"] = args[side + "_positions"]
            action = "set_positions"
        with self._dispatch_lock:
            return self._dispatch(action, args)

    def _dispatch(self, action: str, args: dict):
        try:
            if action == "start":
                return {"state": "ready"}
            if action == "stop":
                return {"state": "idle"}
            if action == "info":
                return {"state": "ready", "worker": self._worker.health(),
                        "joint_group": self._worker.call("arm.info")}
            if action == "enable":
                _require_confirmation(args)
                return {"state": "enabled", **self._worker.call("arm.enable")}
            if action == "disable":
                return {"state": "disabled", **self._worker.call("arm.disable")}
            if action == "set_positions":
                if self._active_action is not None:
                    raise ValueError("arm_action_active:" + self._active_action)
                _require_confirmation(args)
                positions = {}
                for side in ("left", "right"):
                    raw = args.get(f"{side}_positions_deg")
                    if raw is not None:
                        positions[side] = _validate_arm_positions(side, raw)
                if not positions:
                    raise ValueError("provide left_positions_deg or right_positions_deg")
                action_id = f"cruzr_arm_{uuid4().hex}"
                self._active_action = action_id
                threading.Thread(target=self._complete_positions,
                                 args=(action_id, positions), daemon=True,
                                 name="cruzr-arm-action").start()
                return {"state": "moving", "action_id": action_id,
                        "feedback_expected": True}
            return {"error": f"unknown action: {action}"}
        except (ValueError, WorkerError) as exc:
            return _failure(exc)

    def _complete_positions(self, action_id: str, positions: dict) -> None:
        try:
            result = self._worker.call("arm.set_positions", positions_deg=positions)
            self._notify(action_id, "completed", result, "arm")
        except Exception as exc:
            self._notify(action_id, "error", {"error": str(exc)}, "arm")
        finally:
            with self._dispatch_lock:
                self._active_action = None


class LightPlugin:
    PREFIX = "light"
    _EFFECTS = ("cyan_breathe", "off")

    def __init__(self, worker: WorkerClient):
        self._worker = worker

    def get_tool(self):
        actions = {
            "set_effect": (["effect"], "设置底盘状态灯的受支持灯效。"),
            "turn_off": ([], "关闭底盘状态灯。"),
            "info": ([], "检查 ROSA worker 连通状态。"),
        }
        schema = action_schema(actions, {
            "effect": {"type": "string", "enum": list(self._EFFECTS)},
        })
        schema["x-resource"] = "light"
        return tool("light", "actuator", "Cruzr Y1 底盘四个状态指示灯控制。", schema)

    def start(self):
        return None

    def stop(self):
        return None

    def dispatch(self, action: str, args: dict):
        try:
            if action == "start":
                return {"state": "ready"}
            if action == "stop":
                return {"state": "idle"}
            if action == "info":
                return {"state": "ready", "worker": self._worker.health()}
            if action == "turn_off":
                return {"state": "completed", **self._worker.call("light.turn_off")}
            if action == "set_effect":
                effect = args.get("effect")
                if effect not in self._EFFECTS:
                    raise ValueError("unsupported light effect")
                if effect == "off":
                    return {"state": "completed", **self._worker.call("light.turn_off")}
                return {"state": "completed", **self._worker.call("light.set_effect", effect=effect)}
            return {"error": f"unknown action: {action}"}
        except (ValueError, WorkerError) as exc:
            return _failure(exc)


def _sensor_ack(snapshot: dict, state: str) -> dict:
    """Lifecycle acknowledgement is separate from measured data readiness."""
    return {**snapshot, "data_state": snapshot["state"], "state": state}


class CameraPlugin:
    """Publish the documented Cruzr Y1 head RGB stream as an Agent Core sensor."""

    def __init__(self, config: dict, namespace: str, worker: WorkerClient, ros2):
        self._config = config
        self._namespace = namespace
        self._worker = worker
        self._ros2 = ros2
        self._name = str(config.get("name", "camera_head"))
        self._camera_id = str(config.get("camera_id", "camera-head-rgbd"))
        self._stream_id = config.get("stream_id")
        self._stream_type = config.get("stream_type", "color")
        self._viewpoint = config.get("viewpoint")
        self._topic = f"/{namespace}/camera/{self._name.removeprefix('camera_')}"
        self._hz = max(1.0, min(float(config.get("hz", 5.0)), 15.0))
        self._running = False
        self._stop_event = threading.Event()
        self._thread = None
        self._lifecycle_lock = threading.RLock()
        self._publisher = None
        self._node = None
        self._frames = 0
        self._frame_received_at = None
        self._last_error = ""
        self._metadata = {}
        self._last_capture_key = None

    def get_tool(self):
        return tool(
            self._name,
            "sensor",
            f"Cruzr Y1 {self._camera_id} 彩色图像流；按设备能力查询实际流 ID，输出 JPEG。",
            {"type": "object", "properties": {}},
            topic_out=[{"topic": self._topic, "format": "image/jpeg"}],
        )

    def _ensure_ros(self):
        if self._ros2 is None or self._ros2.ctx_core is None:
            raise RuntimeError("camera_core_ros_context_unavailable")
        if self._publisher is not None:
            return
        from rclpy.node import Node
        from sensor_msgs.msg import CompressedImage

        self._node = Node(f"cruzr_y1_{self._name}", namespace=self._namespace,
                          context=self._ros2.ctx_core)
        self._ros2.executor_core.add_node(self._node)
        self._publisher = self._node.create_publisher(CompressedImage, self._topic, 1)

    def start(self):
        with self._lifecycle_lock:
            if self._running:
                return _sensor_ack(self._state(), "running")
            self._ensure_ros()
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("previous_sensor_worker_still_stopping")
            self._camera_started = False
            if not self._config.get('native'):
                self._start_camera()
            self._stop_event = threading.Event()
            self._running = True
            self._frame_received_at = None
            self._last_capture_key = None
            self._last_error = ""
            self._thread = threading.Thread(target=self._capture_loop,
                                            name="cruzr-y1-camera-head", daemon=True)
            self._thread.start()
            return _sensor_ack(self._state(), "running")

    def stop(self):
        with self._lifecycle_lock:
            self._running = False
            self._stop_event.set()
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        try:
            if self._stream_id:
                self._worker.call("camera.stop_streams", camera_id=self._camera_id, streams=[self._stream_id])
        except WorkerError as exc:
            self._last_error = str(exc)
        return _sensor_ack(self._state(), "idle")

    def _start_camera(self):
        response = self._worker.call("camera.start", camera_id=self._camera_id,
                                     streams=[self._stream_id] if self._stream_id else None,
                                     stream_type=self._stream_type, viewpoint=self._viewpoint)
        self._stream_id = response["streams"][0]
        self._camera_started = True

    def _capture_loop(self):
        interval = 1.0 / self._hz
        while not self._stop_event.is_set():
            started = time.monotonic()
            try:
                if not self._camera_started:
                    self._start_camera()
                frame = self._worker.call("camera.capture_frame", camera_id=self._camera_id,
                                          stream_id=self._stream_id, timeout_ms=1000)
                if not self._stop_event.is_set():
                    self._publish_frame(frame)
            except Exception as exc:
                self._last_error = str(exc)[:256]
            self._stop_event.wait(max(0.0, interval - (time.monotonic() - started)))

    def _publish_frame(self, frame: dict):
        from std_msgs.msg import Header
        from sensor_msgs.msg import CompressedImage
        try:
            key = (frame.get('stream_id'), frame.get('source_stamp_ns', frame.get('timestamp')))
            if key[1] is not None and key == self._last_capture_key:
                return
            width = int(frame.get("width", 0))
            height = int(frame.get("height", 0))
            step = int(frame.get("step", 0))
            encoding = str(frame.get("encoding", ""))
            raw = base64.b64decode(frame["data_b64"], validate=True)
            if width <= 0 or height <= 0 or step <= 0 or not raw:
                raise ValueError("camera_frame_geometry_invalid")
            jpeg = self._jpeg(raw, width, height, step, encoding)
            msg = CompressedImage()
            msg.header = Header()
            now = time.time()
            timing, computation = camera_timing(frame)
            set_message_stamp(msg.header, timing)
            msg.header.frame_id = str(frame.get("frame_id") or self._camera_id)
            msg.format = "jpeg"
            msg.data = jpeg
            self._publisher.publish(msg)
            self._metadata = {key: frame.get(key) for key in
                              ("stream_id", "frame_id", "timestamp", "width", "height",
                               "encoding", "step")}
            self._metadata.update(timing=timing, computation=computation,
                                  camera_info_raw=frame.get('camera_info_raw'))
            self._last_capture_key = key
            self._frames += 1
            self._frame_received_at = time.monotonic()
            self._last_error = ""
        except Exception as exc:
            self._last_error = str(exc)[:256]

    @staticmethod
    def _jpeg(raw: bytes, width: int, height: int, step: int, encoding: str) -> bytes:
        from PIL import Image

        encoding = encoding.lower()
        if encoding in ("yuv422_yuy2", "yuyv", "yuy2"):
            import numpy as np
            packed = np.frombuffer(raw, dtype=np.uint8).reshape(height, step)[:, :width*2]
            pairs = packed.reshape(height, width//2, 4).astype(np.float32)
            y = np.empty((height, width), dtype=np.float32)
            y[:, 0::2], y[:, 1::2] = pairs[:, :, 0], pairs[:, :, 2]
            u, v = np.repeat(pairs[:, :, 1]-128, 2, axis=1), np.repeat(pairs[:, :, 3]-128, 2, axis=1)
            y = 1.164 * (y-16)
            rgb = np.stack((y+1.596*v, y-.392*u-.813*v, y+2.017*u), axis=-1)
            raw = np.clip(rgb, 0, 255).astype(np.uint8).tobytes()
            step, encoding = width*3, 'rgb8'
        if encoding == "rgb8":
            mode, raw_mode = "RGB", "RGB"
        elif encoding == "bgr8":
            mode, raw_mode = "RGB", "BGR"
        elif encoding in ("mono8", "8uc1"):
            mode, raw_mode = "L", "L"
        else:
            raise ValueError(f"camera_color_encoding_unsupported:{encoding}")
        image = Image.frombytes(mode, (width, height), raw, "raw", raw_mode, step, 1)
        output = BytesIO()
        image.save(output, format="JPEG", quality=85, optimize=False)
        return output.getvalue()

    def _camera_info(self):
        raw = self._metadata.get('camera_info_raw') or {}
        if not raw:
            return []
        width, height = raw.get('width'), raw.get('height')
        k = raw.get('k') or raw.get('K')
        if not isinstance(k, list) or len(k) != 9 or not width or not height:
            return []
        transform = self._metadata.get('geometry_transform') or {}
        sx, sy = transform.get('scale_x', 1), transform.get('scale_y', 1)
        k = list(k)
        k[0], k[2] = k[0]*sx, k[2]*sx+transform.get('offset_x', 0)
        k[4], k[5] = k[4]*sy, k[5]*sy+transform.get('offset_y', 0)
        from common.camera_info import build
        model = raw.get('distortion_model', 'unknown')
        canonical_model = model if model in ('pinhole', 'fisheye', 'equidistant') else 'unknown'
        declaration = build(topic=self._topic, id='ubtrobot/cruzr_y1/'+self._name,
                            format='image/depth-zlib' if self._stream_type == 'depth' else 'image/jpeg',
                            width=transform.get('output_width', width), height=transform.get('output_height', height),
                            K=k, D=raw.get('d') or raw.get('D'), distortion_model=canonical_model,
                            source='derived-from-K', vendor={
                                'native_distortion_model': model, 'rectified': False,
                                'frame_id': (raw.get('header') or {}).get('frame_id') or raw.get('frame_id'),
                                'geometry_transform': transform, 'registered_rgbd_validated': False})
        return [declaration]

    def _state(self):
        age = None if self._frame_received_at is None else time.monotonic() - self._frame_received_at
        state = "error" if self._last_error else "idle"
        if self._running and not self._last_error:
            state = "loading" if age is None else "stale" if age > 3 else "running"
        result = {"state": state, "age_s": age,
                  "topic_out": [{"topic": self._topic, "format": "image/jpeg"}],
                  "frames_published": self._frames,
                  "metadata": dict(self._metadata), "camera_info": self._camera_info()}
        if self._last_error:
            result["message"] = self._last_error
        return result

    def dispatch(self, action: str, args: dict):
        del args
        try:
            if action == "start":
                return self.start()
            if action == "stop":
                return self.stop()
            if action in ("info", "read"):
                return self._state()
            return {"error": f"unknown action: {action}"}
        except (ValueError, WorkerError, RuntimeError) as exc:
            return _failure(exc)


class DepthCameraPlugin(CameraPlugin):
    """Publish a documented RGB-D camera depth stream as compressed 16UC1."""

    def __init__(self, config: dict, namespace: str, worker: WorkerClient, ros2):
        depth_config = dict(config)
        depth_config["stream_id"] = config.get("depth_stream_id")
        depth_config["stream_type"] = "depth"
        depth_config["name"] = ("camera_depth" if config.get("name", "camera_head") == "camera_head"
                                else f"{config['name']}_depth")
        super().__init__(depth_config, namespace, worker, ros2)
        self._topic = f"/{namespace}/camera/{config.get('name', 'camera_head').removeprefix('camera_')}/depth"

    def get_tool(self):
        return tool(self._name, "sensor",
                    f"Cruzr Y1 {self._camera_id} 的 depth 深度图，输出压缩 16UC1。",
                    {"type": "object", "properties": {}},
                    topic_out=[{"topic": self._topic, "format": "image/depth-zlib"}])

    def _publish_frame(self, frame: dict):
        from std_msgs.msg import Header
        from sensor_msgs.msg import CompressedImage
        try:
            key = (frame.get('stream_id'), frame.get('source_stamp_ns', frame.get('timestamp')))
            if key[1] is not None and key == self._last_capture_key:
                return
            width = int(frame.get("width", 0))
            height = int(frame.get("height", 0))
            step = int(frame.get("step", 0))
            encoding = str(frame.get("encoding", ""))
            if encoding.upper() not in ("16UC1", "MONO16") or width <= 0 or height <= 0 or step < width * 2:
                raise ValueError("camera_depth_requires_16UC1")
            if (width, height) != (640, 480) and not self._config.get('native'):
                raise ValueError("camera_depth_requires_640x480_16UC1")
            raw = base64.b64decode(frame["data_b64"], validate=True)
            if len(raw) < step * height:
                raise ValueError("camera_depth_frame_truncated")
            pixels = b"".join(raw[row * step:row * step + width * 2]
                               for row in range(height))
            if bool(frame.get("is_big_endian")):
                swapped = bytearray(pixels)
                swapped[0::2], swapped[1::2] = swapped[1::2], swapped[0::2]
                pixels = bytes(swapped)
            msg = CompressedImage()
            msg.header = Header()
            now = time.time()
            timing, computation = camera_timing(frame)
            set_message_stamp(msg.header, timing)
            msg.header.frame_id = str(frame.get("frame_id") or self._camera_id)
            transform = {'source_width': width, 'source_height': height, 'output_width': 640, 'output_height': 480}
            if (width, height) != (640, 480):
                from PIL import Image
                image = Image.frombytes('I;16', (width, height), pixels)
                if width <= 640 and height <= 480:
                    padded = Image.new('I;16', (640, 480), 0)
                    left, top = (640-width)//2, (480-height)//2
                    padded.paste(image, (left, top))
                    image = padded
                    transform.update(scale_x=1., scale_y=1., offset_x=left, offset_y=top)
                else:
                    image = image.resize((640, 480), Image.Resampling.NEAREST)
                    transform.update(scale_x=640/width, scale_y=480/height, offset_x=0, offset_y=0)
                pixels = image.tobytes()
            msg.format = "16UC1; compressedDepth zlib"
            msg.data = zlib.compress(pixels, level=1)
            self._publisher.publish(msg)
            self._metadata = {key: frame.get(key) for key in
                              ("stream_id", "frame_id", "timestamp", "width", "height",
                               "encoding", "step", "is_big_endian")}
            self._metadata.update(timing=timing, computation=computation,
                                  camera_info_raw=frame.get('camera_info_raw'))
            self._metadata["geometry_transform"] = transform
            self._last_capture_key = key
            self._frames += 1
            self._frame_received_at = time.monotonic()
            self._last_error = ""
        except Exception as exc:
            self._last_error = str(exc)[:256]

    def _state(self):
        age = None if self._frame_received_at is None else time.monotonic() - self._frame_received_at
        state = "error" if self._last_error else "idle"
        if self._running and not self._last_error:
            state = "loading" if age is None else "stale" if age > 3 else "running"
        result = {"state": state, "age_s": age,
                  "topic_out": [{"topic": self._topic, "format": "image/depth-zlib"}],
                  "frames_published": self._frames,
                  "metadata": dict(self._metadata), "camera_info": self._camera_info()}
        if self._last_error:
            result["message"] = self._last_error
        return result


class _JsonSensorPlugin:
    FORMAT = "data/json"
    """Poll a documented ROSA sensor and publish its latest snapshot as JSON."""

    def __init__(self, config: dict, namespace: str, worker: WorkerClient, ros2):
        self._config = config
        self._namespace = namespace
        self._worker = worker
        self._ros2 = ros2
        self._hz = max(1.0, min(float(config.get("hz", 10.0)), 50.0))
        self._running = False
        self._stop_event = threading.Event()
        self._thread = None
        self._publisher = None
        self._node = None
        self._topic = ""
        self._last = {}
        self._last_error = ""
        self._samples = 0
        self._received_at = None
        self._lock = threading.RLock()

    def _ensure_ros(self):
        if self._ros2 is None or self._ros2.ctx_core is None:
            raise RuntimeError(f"{self.PREFIX}_core_ros_context_unavailable")
        if self._publisher is not None:
            return
        from rclpy.node import Node
        from std_msgs.msg import String

        self._node = Node(f"cruzr_y1_{self.PREFIX}", namespace=self._namespace,
                          context=self._ros2.ctx_core)
        self._ros2.executor_core.add_node(self._node)
        self._publisher = self._node.create_publisher(String, self._topic, 10)

    def get_tool(self):
        return tool(self.PREFIX, "sensor", self.DESCRIPTION,
                    {"type": "object", "properties": {}},
                    topic_out=[{"topic": self._topic, "format": self.FORMAT}])

    def start(self):
        with self._lock:
            if self._running:
                return _sensor_ack(self._state(), "running")
            self._ensure_ros()
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("previous_sensor_worker_still_stopping")
            self._stop_event = threading.Event()
            self._running = True
            self._received_at = None
            self._last_error = ""
            self._thread = threading.Thread(target=self._poll_loop,
                                            name=f"cruzr-y1-{self.PREFIX}", daemon=True)
            self._thread.start()
            return _sensor_ack(self._state(), "running")

    def stop(self):
        with self._lock:
            self._running = False
            self._stop_event.set()
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        return _sensor_ack(self._state(), "idle")

    def _poll_loop(self):
        interval = 1.0 / self._hz
        while not self._stop_event.is_set():
            started = time.monotonic()
            try:
                payload = self._read()
                if payload is not None and not self._stop_event.is_set():
                    msg = self._make_message(payload)
                    self._publisher.publish(msg)
                    self._last = payload
                    self._samples += 1
                    self._received_at = time.monotonic()
                    self._last_error = ""
            except Exception as exc:
                self._last_error = str(exc)[:256]
            self._stop_event.wait(max(0.0, interval - (time.monotonic() - started)))

    def _make_message(self, payload):
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        return msg

    def _state(self):
        age = None if self._received_at is None else time.monotonic() - self._received_at
        state = "idle"
        if self._running:
            state = "error" if self._last_error else "loading" if age is None else "stale" if age > 3 else "running"
        elif self._last_error:
            state = "error"
        result = {"state": state, "age_s": age,
                  "topic_out": [{"topic": self._topic, "format": self.FORMAT}],
                  "samples_published": self._samples,
                  "latest": self._last}
        if self._last_error:
            result["message"] = self._last_error
        return result

    def dispatch(self, action: str, args: dict):
        del args
        try:
            if action == "start":
                return self.start()
            if action == "stop":
                return self.stop()
            if action in ("info", "read"):
                return self._state()
            return {"error": f"unknown action: {action}"}
        except (ValueError, WorkerError, RuntimeError) as exc:
            return _failure(exc)

    def _read(self):
        raise NotImplementedError


class JointsSensorPlugin(_JsonSensorPlugin):
    PREFIX = "joints"
    DESCRIPTION = "Y1 实测关节双输出：JointState JSON 与基于真实 URDF 的关节图；角度 rad、升降 m。"

    def __init__(self, config, namespace, worker, ros2, model=None):
        super().__init__(config, namespace, worker, ros2)
        self._model = model
        self._source_joint_stamp = None
        self._subscribed = False
        self._topic = f"/{namespace}/state/joint_state"
        self._skeleton_topic = f"/{namespace}/state/joints"
        self._skeleton_publisher = None
        self._skeleton_error = ""

    def _topics(self):
        return [{"topic": self._topic, "format": "data/json", "desc": "实测 JointState，保留实际名称和源时间"},
                {"topic": self._skeleton_topic, "format": "sensor/skeleton", "desc": "URDF 关节图，同一次采集的实际位置"}]

    def get_tool(self):
        out = super().get_tool()
        out['topic_out'] = self._topics()
        return out

    def _ensure_ros(self):
        super()._ensure_ros()
        if self._skeleton_publisher is None:
            from std_msgs.msg import String
            self._skeleton_publisher = self._node.create_publisher(String, self._skeleton_topic, 1)

    def _state(self):
        out = super()._state()
        out.update(topic_out=self._topics(), coverage=self._last.get('coverage'),
                   skeleton_available=bool(self._model and self._model.urdf and not self._skeleton_error))
        if self._skeleton_error or not (self._model and self._model.urdf):
            out['degraded'] = self._skeleton_error or 'urdf_unavailable; raw JointState remains available'
        return out

    def stop(self):
        result = super().stop()
        if self._config.get('native'):
            try:
                self._worker.call('joints.stop')
                self._subscribed = False
            except WorkerError as exc:
                return {'state': 'error', 'error': str(exc), 'physical_state': 'subscription_stop_unconfirmed'}
        result['topic_out'] = self._topics()
        return result

    def _read(self):
        if self._config.get('native') and not self._subscribed:
            self._worker.call('joints.start')
            self._subscribed = True
        try:
            raw = self._worker.call("joints.latest")
        except WorkerError:
            self._subscribed = False  # read-only subscription can be re-established
            raise
        timing = source_timing(raw)
        stamp = timing.get('source_stamp_ns')
        if stamp is not None and stamp == self._source_joint_stamp:
            return None
        if stamp is not None:
            self._source_joint_stamp = stamp
        states = raw.get("states", [])
        joints = []
        for state in states:
            joint = {"name": state['joint_id'], "q": state['position']}
            for source, target in (('velocity','dq'), ('effort','tau')):
                if state.get(source) is not None: joint[target] = state[source]
            joints.append(joint)
        names = [j['name'] for j in joints]
        missing = set(names) - self._model.joint_names if self._model and self._model.urdf else set()
        self._skeleton_error = 'URDF joint name mismatch: '+','.join(sorted(missing)) if missing else ''
        state = {'header': raw.get('header'), 'name': names, 'position': [j['q'] for j in joints],
                 'velocity': [j.get('dq') for j in joints], 'effort': [j.get('tau') for j in joints],
                 'units': {'revolute_position': 'rad', 'prismatic_position': 'm'},
                 'timing': timing, 'timestamp_ms': timing['stamp_ns']//1_000_000}
        return {"joints": joints, "joint_state": state, "sequence": raw.get("sequence"),
                "timestamp_ms": state['timestamp_ms'], "timing": timing, "coverage": raw.get("coverage"),
                "all_joints": raw.get("all_joints", False)}

    def _make_message(self, payload):
        from std_msgs.msg import String
        if self._model and self._model.urdf and not self._skeleton_error:
            skeleton = String()
            skeleton.data = json.dumps({k:v for k,v in payload.items() if k != 'joint_state'}, separators=(',', ':'))
            self._skeleton_publisher.publish(skeleton)
        return super()._make_message(payload['joint_state'])


class ImuSensorPlugin(_JsonSensorPlugin):
    PREFIX = "imu"
    DESCRIPTION = "Cruzr Y1 底盘 IMU 原始测量与源时间，展示最高 30Hz；不冒充相机 IMU。"

    def __init__(self, config, namespace, worker, ros2):
        super().__init__(config, namespace, worker, ros2)
        self._hz = min(self._hz, 30.0)
        self._topic = f"/{namespace}/state/imu"
        self._source_stamp = None

    def _read(self):
        raw = self._worker.call("imu.latest")
        measurement = raw.get("measurement") if isinstance(raw, dict) else None
        if measurement is None:
            return {"available": False, "sensor_id": "imu-chassis-front"}
        timing = source_timing(raw if raw.get('timing') else measurement)
        stamp = timing.get('source_stamp_ns')
        if stamp is not None and self._source_stamp is not None and stamp <= self._source_stamp:
            return None
        if stamp is not None:
            self._source_stamp = stamp
        return {"available": True, "sensor_id": "imu-chassis-front", "measurement": measurement,
                "timestamp_ms": timing['stamp_ns'] // 1_000_000, "timing": timing,
                "computation": {"available": False,
                                "reason": "body_imu_camera_rotation_and_sensor_origins_not_verified"}}

    def _state(self):
        out = super()._state()
        out['display_rate_hz'] = self._hz
        out['camera_imu'] = {'available': False,
                             'reason': 'no_verified_camera_from_body_imu_rotation_or_sensor_origins'}
        return out


class EstopSensorPlugin(_JsonSensorPlugin):
    PREFIX = "estop"
    DESCRIPTION = "Cruzr Y1 底盘及双臂急停/故障反馈；未观测部分明确标为未知。"

    def __init__(self, config, namespace, worker, ros2):
        super().__init__(config, namespace, worker, ros2)
        self._topic = f"/{namespace}/state/estop"

    def _read(self):
        if self._config.get('native'):
            return self._worker.call('estop.latest')
        sources, errors = {}, {}
        for name, method in (("chassis", "chassis.status"), ("joints", "joints.status")):
            try:
                sources[name] = self._worker.call(method)
            except WorkerError as exc:
                errors[name] = str(exc)
        statuses = sources.get("joints", {}).get("statuses", [])
        flags = [s.get("estop") for s in statuses if isinstance(s, dict)]
        chassis_flag = sources.get("chassis", {}).get("estop")
        known = [v for v in flags + [chassis_flag] if type(v) is bool]
        complete = chassis_flag is not None and bool(flags) and not errors
        # Missing feedback never means that the emergency stop is released.
        active = True if True in known else False if complete else None
        return {"estop": active, "available": complete, "sources": sources,
                "errors": errors, "coverage": {"chassis": "chassis", "joints": sources.get("joints", {}).get("coverage")},
                "timestamp_ms": int(time.time() * 1000)}


class LidarSensorPlugin:
    PREFIX = "laser_scan"
    DESCRIPTION = "Cruzr Y1 底盘前侧 2D 激光雷达 LaserScan。"

    def __init__(self, config, namespace, worker, ros2):
        self._config = config
        self._namespace = namespace
        self._worker = worker
        self._ros2 = ros2
        self._hz = max(1.0, min(float(config.get("hz", 10.0)), 30.0))
        self._topic = f"/{namespace}/scan"
        self._json_topic = f"/{namespace}/state/laser_scan"
        self._points_topic = f"/{namespace}/state/laser_scan/points"
        self._json_publisher = self._points_publisher = None
        self._running = False
        self._stop_event = threading.Event()
        self._thread = None
        self._publisher = None
        self._node = None
        self._last_error = ""
        self._scans = 0
        self._received_at = None
        self._last = {}
        self._lock = threading.RLock()

    def get_tool(self):
        return tool(self.PREFIX, "sensor", self.DESCRIPTION,
                    {"type": "object", "properties": {}},
                    topic_out=self._topics())

    def _topics(self):
        return [{"topic": self._points_topic, "format": "sensor/pointcloud",
                 "desc": "二维雷达扫描转 XYZ 点云，z=0；laser 坐标系，非三维雷达"},
                {"topic": self._json_topic, "format": "data/json", "desc": "原始测距与角度，米/弧度"}]

    def _ensure_ros(self):
        if self._ros2 is None or self._ros2.ctx_core is None:
            raise RuntimeError("lidar_core_ros_context_unavailable")
        if self._publisher is not None:
            return
        from rclpy.node import Node
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String, UInt8MultiArray
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self._node = Node("cruzr_y1_lidar", namespace=self._namespace,
                          context=self._ros2.ctx_core)
        self._ros2.executor_core.add_node(self._node)
        self._publisher = self._node.create_publisher(LaserScan, self._topic, 1)
        self._json_publisher = self._node.create_publisher(String, self._json_topic, 1)
        self._points_publisher = self._node.create_publisher(
            UInt8MultiArray, self._points_topic, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def start(self):
        with self._lock:
            if self._running:
                return _sensor_ack(self._state(), "running")
            self._ensure_ros()
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("previous_sensor_worker_still_stopping")
            # Startup races the independent reader. Retry acquisition from the
            # polling thread rather than leaving this card permanently idle.
            self._source_started = False
            self._stop_event = threading.Event()
            self._running = True
            self._received_at = None
            self._last_error = ""
            self._thread = threading.Thread(target=self._poll_loop,
                                            name="cruzr-y1-lidar", daemon=True)
            self._thread.start()
            return _sensor_ack(self._state(), "running")

    def stop(self):
        with self._lock:
            self._running = False
            self._stop_event.set()
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        try:
            self._worker.call("lidar.stop")
        except WorkerError as exc:
            self._last_error = str(exc)
        return _sensor_ack(self._state(), "idle")

    def _poll_loop(self):
        interval = 1.0 / self._hz
        while not self._stop_event.is_set():
            started = time.monotonic()
            try:
                if not self._source_started:
                    self._worker.call("lidar.start")
                    self._source_started = True
                raw = self._worker.call("lidar.latest")
                scan = raw.get("scan") if isinstance(raw, dict) else None
                if scan is not None and not self._stop_event.is_set():
                    self._publish(scan)
            except Exception as exc:
                self._last_error = str(exc)[:256]
            self._stop_event.wait(max(0.0, interval - (time.monotonic() - started)))

    def _publish(self, scan):
        from std_msgs.msg import Header
        from sensor_msgs.msg import LaserScan
        if not isinstance(scan, dict):
            raise ValueError("lidar_scan_invalid")
        msg = LaserScan()
        msg.header = Header()
        now = time.time()
        set_message_stamp(msg.header, source_timing(scan))
        msg.header.frame_id = str(scan.get("frame_id") or "lidar-chassis-front")
        for field in ("angle_min", "angle_max", "angle_increment", "time_increment",
                      "scan_time", "range_min", "range_max"):
            if scan.get(field) is not None:
                setattr(msg, field, float(scan[field]))
        msg.ranges = [float("inf") if value is None else float(value)
                      for value in (scan.get("ranges") or [])]
        if scan.get("intensities"):
            msg.intensities = [float("nan") if value is None else float(value)
                               for value in scan["intensities"]]
        payload = self.scan_payload(scan)
        self._publisher.publish(msg)
        # Agent Core's sensor/data formats subscribe to String, not LaserScan.
        # Keep native /scan for ROS consumers and declare matching preview topics.
        if self._json_publisher is not None:
            from std_msgs.msg import String
            raw = String()
            raw.data = json.dumps({k: v for k, v in payload.items() if k != "points"},
                                  allow_nan=False, separators=(",", ":"))
            self._json_publisher.publish(raw)
        if self._points_publisher is not None:
            from std_msgs.msg import UInt8MultiArray
            from array import array
            cloud = UInt8MultiArray()
            cloud.data = array('B', self.pointcloud_bytes(payload))
            self._points_publisher.publish(cloud)
        self._last = {"frame_id": msg.header.frame_id, "ranges": len(msg.ranges),
                      "timestamp_ms": int(now * 1000)}
        self._scans += 1
        self._received_at = time.monotonic()
        self._last_error = ""

    @staticmethod
    def scan_payload(scan):
        ranges_in = scan.get("ranges")
        fields = [scan.get(k) for k in ("angle_min", "angle_increment", "range_min", "range_max")]
        if (not isinstance(ranges_in, list) or not 1 <= len(ranges_in) <= 20000 or
                not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                        for v in fields) or fields[1] <= 0 or not 0 <= fields[2] < fields[3] or
                abs(fields[0]) > 2 * math.pi or fields[1] * (len(ranges_in)-1) > 4*math.pi):
            raise ValueError("lidar_scan_invalid")
        minimum, maximum = scan.get("range_min"), scan.get("range_max")
        low = float(minimum) if minimum is not None else 0.0
        high = float(maximum) if maximum is not None else float("inf")
        angle_min = float(scan.get("angle_min") or 0)
        increment = float(scan.get("angle_increment") or 0)
        points = []
        ranges = []
        for index, value in enumerate(scan.get("ranges") or []):
            valid = (isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and
                     value > 0 and low <= value <= high)
            ranges.append(float(value) if valid else None)
            if valid:
                angle = angle_min + index * increment
                points.append({"x": value * math.cos(angle), "y": value * math.sin(angle)})
        return {"valid": True, "units": {"range": "m", "angle": "rad"},
                "header": scan.get('header'), "timing": source_timing(scan),
                "frame_id": scan.get("frame_id", "laser"), "angle_min": angle_min,
                "angle_increment": increment, "range_min": minimum, "range_max": maximum,
                "ranges": ranges, "points": points, "valid_points": len(points)}

    @staticmethod
    def pointcloud_bytes(payload):
        # Same native envelope as kuavo5-w: uint32 step/count, then float32
        # x/y/z/intensity. Distances stay in the actual laser frame, z=0.
        import struct
        points = payload["points"]
        return struct.pack('<II', 16, len(points)) + b''.join(
            struct.pack('<ffff', p["x"], p["y"], 0., 0.) for p in points)

    def _state(self):
        age = None if self._received_at is None else time.monotonic() - self._received_at
        state = "error" if self._last_error else "idle"
        if self._running and not self._last_error:
            state = "loading" if age is None else "stale" if age > 3 else "running"
        result = {"state": state, "age_s": age,
                  "topic_out": self._topics(),
                  "native_topic": {"topic": self._topic, "type": "sensor_msgs/msg/LaserScan"},
                  "scans_published": self._scans, "latest": self._last}
        if self._last_error:
            result["message"] = self._last_error
        return result

    def dispatch(self, action: str, args: dict):
        del args
        try:
            if action == "start":
                return self.start()
            if action == "stop":
                return self.stop()
            if action in ("info", "read"):
                return self._state()
            return {"error": f"unknown action: {action}"}
        except (ValueError, WorkerError, RuntimeError) as exc:
            return _failure(exc)


class BatterySensorPlugin(_JsonSensorPlugin):
    PREFIX = 'battery'
    DESCRIPTION = 'Cruzr Y1 整机电池：实测电量/充电状态与厂商原始字段；不使用交互板 Android 伪电池值。'

    def __init__(self, config, namespace, worker, ros2):
        super().__init__({**config, 'hz': min(float(config.get('hz', 1)), 1)}, namespace, worker, ros2)
        self._topic = f'/{namespace}/state/battery'

    def _read(self):
        return self._worker.call('battery.latest')


class UnavailableCard:
    """Advertise the card and its real status without issuing SDK RPCs."""
    def __init__(self, card):
        self._tool = card.get_tool()
        self.reason = ("external_ros 模式未接通此能力；当前原厂 container 模式与文档高层 ROSA SDK 不兼容。"
                       "需完成专用桥接或提供兼容 SDK 后切换 rosa_rpc。")
        self._tool = {**self._tool, "available": False,
                      "description": "[未接通] " + self._tool.get("description", "") + " " + self.reason}

    def get_tool(self):
        return self._tool

    def start(self):
        return {"state": "error", "available": False, "error": self.reason}

    def stop(self):
        return {"state": "idle", "available": False}

    def dispatch(self, action, args):
        if action == "stop":
            return self.stop()
        return {"state": "unavailable" if action in ("info", "read") else "error",
                "available": False, "error": self.reason, "backend": "external_ros_readonly"}


def build_plugins(config: dict, _namespace: str, _ros2):
    worker_config = config.get("worker", {})
    worker = WorkerClient(
        os.environ.get("CRUZR_Y1_WORKER_URL", worker_config.get("url", "http://127.0.0.1:18748")),
        float(worker_config.get("timeout_s", 5.0)),
    )
    from cards import (ModelPlugin, MotionGate, TimedLocoPlugin, LocoStatePlugin,
                       ChassisStatePlugin, BuiltinSkillPlugin, FactoryMotionPlugin)
    plugins = {name: dict(value) for name, value in config.get("plugins", {}).items()}
    backend = os.environ.get('CRUZR_Y1_BACKEND', worker_config.get('backend', 'external_ros'))
    native = config.get('native_factory', False) and backend == 'external_ros'
    if native:
        for value in plugins.values():
            value['native'] = True
    if backend not in ("external_ros", "rosa_rpc"):
        raise ValueError("unknown Cruzr Y1 backend")
    result = []
    model = ModelPlugin(plugins.get("model", {}))
    gate = MotionGate()
    for name, cls in (("loco", TimedLocoPlugin), ("arm", ArmPlugin), ("light", LightPlugin)):
        if plugins.get(name, {}).get("enabled", True):
            if name == 'arm' and native:
                result.append(FactoryMotionPlugin(plugins.get(name, {}), worker, gate))
            else:
                result.append(cls(plugins.get(name, {}), worker, gate) if name == "loco" else cls(worker))
    for camera_name in ("camera_head", "camera_left_arm", "camera_right_arm", "camera_front", "camera_rear"):
        if plugins.get(camera_name, {}).get("enabled", False):
            camera_config = dict(plugins[camera_name])
            camera_config.setdefault("name", camera_name)
            result.append(CameraPlugin(camera_config, _namespace, worker, _ros2))
            depth_name = "camera_depth" if camera_name == "camera_head" else f"{camera_name}_depth"
            if plugins.get(depth_name, {}).get("enabled", False):
                depth_config = {**camera_config, **plugins[depth_name]}
                result.append(DepthCameraPlugin(depth_config, _namespace, worker, _ros2))
    for name in ("camera_left_depth", "camera_right_depth"):
        if plugins.get(name, {}).get("enabled", False):
            cfg = dict(plugins[name])
            cfg["name"] = name.removesuffix("_depth")
            result.append(DepthCameraPlugin(cfg, _namespace, worker, _ros2))
    if plugins.get("joints", {}).get("enabled", False):
        result.append(JointsSensorPlugin(plugins["joints"], _namespace, worker, _ros2, model))
    if plugins.get("imu", {}).get("enabled", False):
        result.append(ImuSensorPlugin(plugins["imu"], _namespace, worker, _ros2))
    if plugins.get("estop", {}).get("enabled", False):
        result.append(EstopSensorPlugin(plugins["estop"], _namespace, worker, _ros2))
    if plugins.get("laser_scan", {}).get("enabled", False):
        result.append(LidarSensorPlugin(plugins["laser_scan"], _namespace, worker, _ros2))
    for name, cls in (("loco_state", LocoStatePlugin), ("chassis_state", ChassisStatePlugin)):
        if plugins.get(name, {}).get("enabled", False):
            result.append(cls(plugins[name], _namespace, worker, _ros2))
    for name, skill, resource in (("nav", "Navigation", "base"),
                                  ("localization", "Localization", "base"),
                                  ("lift", "Lift", "torso")):
        if plugins.get(name, {}).get("enabled", False):
            if name == 'lift' and native:
                from lift import LiftPlugin
                result.append(LiftPlugin(plugins[name], worker, gate))
            else:
                result.append(BuiltinSkillPlugin(plugins[name], worker, name, skill, resource,
                                                gate=gate if resource == "base" else None))
    if plugins.get("model", {}).get("enabled", False):
        result.append(model)
    if plugins.get('battery', {}).get('enabled', False):
        result.append(BatterySensorPlugin(plugins['battery'], _namespace, worker, _ros2))
    if backend == "external_ros":
        supported = {"imu", "laser_scan", "loco_state", "model"}
        if native:
            supported.update(('loco', 'arm', 'nav', 'localization', 'lift', 'joints', 'battery', 'estop', 'chassis_state',
                              'camera_head', 'camera_depth', 'camera_left_arm', 'camera_left_arm_depth',
                              'camera_right_arm', 'camera_right_arm_depth', 'camera_front', 'camera_rear',
                              'camera_left_depth', 'camera_right_depth'))
        result = [card if card.get_tool()["name"] in supported else UnavailableCard(card)
                  for card in result]
    if native and plugins.get('speaker', {}).get('enabled', False):
        from interaction import SpeakerPlugin
        result.append(SpeakerPlugin(_namespace, _ros2))
    if native and plugins.get('mic', {}).get('enabled', False):
        from interaction import MicPlugin
        result.append(MicPlugin(_namespace, _ros2))
    return result

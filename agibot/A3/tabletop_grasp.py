"""Select a VOP target and localize it with the A3 chest depth camera."""

import json
import math
import threading
import time
import zlib
from collections import deque
from io import BytesIO
from uuid import uuid4

from common.vendor_runtime import action_schema, tool


FRAME_MAX_AGE_S = 1.0
DEPTH_SKEW_S = 0.12
INPUTS = (
    {"format": "data/json", "desc": "VOP 物体检测结果"},
    {"format": "image/depth-zlib", "desc": "胸前 D457 深度图"},
    {"format": "image/jpeg", "desc": "同一 D457 RGB 稳定性检查"},
)


def _number(value):
    try:
        return type(value) in (float, int) and math.isfinite(value)
    except OverflowError:
        return False


def _camera(calibration, key):
    width, height = calibration[key]["size"]
    fx, fy, cx, cy = calibration[key]["intrinsics"]
    if (type(width) is not int or type(height) is not int
            or not (1 <= width <= 4096 and 1 <= height <= 4096)
            or not all(_number(value) for value in (fx, fy, cx, cy))
            or fx <= 0 or fy <= 0 or not (0 <= cx <= width and 0 <= cy <= height)):
        raise ValueError(f"无效的 {key} 相机内参或尺寸")
    return width, height, fx, fy, cx, cy


def _rigid(values):
    import numpy as np

    matrix = np.asarray(values, dtype=float)
    if (matrix.shape != (3, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[:, :3].T @ matrix[:, :3], np.eye(3), atol=1e-4)
            or not np.isclose(np.linalg.det(matrix[:, :3]), 1.0, atol=1e-4)):
        raise ValueError("相机外参必须是 3×4 刚体变换")
    return matrix


def _project(detection, compressed_depth, calibration):
    import numpy as np

    dw, dh, dfx, dfy, dcx, dcy = _camera(calibration, "depth")
    rw, rh, rfx, rfy, rcx, rcy = _camera(calibration, "rgb")
    scale = calibration["depth"]["scale_m"]
    if not _number(scale) or not 0 < scale <= 0.01:
        raise ValueError("无效的深度单位")
    depth_to_rgb = _rigid(calibration["depth_to_rgb"])
    rgb_to_torso = _rigid(calibration["rgb_to_torso"])

    expected = dw * dh * 2
    decoder = zlib.decompressobj()
    raw = decoder.decompress(compressed_depth, expected + 1)
    if len(raw) != expected or not decoder.eof or decoder.unused_data:
        raise ValueError("深度帧与标定尺寸不匹配")

    depth = np.frombuffer(raw, dtype="<u2").reshape(dh, dw) * scale
    rows, cols = np.nonzero((depth >= 0.1) & (depth <= 2.0))
    z = depth[rows, cols]
    points = np.stack(((cols - dcx) * z / dfx, (rows - dcy) * z / dfy, z), axis=1)
    rgb = points @ depth_to_rgb[:, :3].T + depth_to_rgb[:, 3]
    rgb = rgb[rgb[:, 2] > 0.1]
    u = rfx * rgb[:, 0] / rgb[:, 2] + rcx
    v = rfy * rgb[:, 1] / rgb[:, 2] + rcy

    vx, vy = detection["position"]
    target_u, target_v = (vx + 1) * rw / 2, (vy + 1) * rh / 2
    radius = max(2, min(rw, rh) * 0.01)
    samples = rgb[(abs(u - target_u) <= radius) & (abs(v - target_v) <= radius), 2]
    if len(samples) < 3:
        return {"state": "depth_unavailable"}
    low, high = np.quantile(samples, (0.25, 0.75))
    if high - low > 0.05:
        return {"state": "depth_ambiguous"}
    z = float(np.median(samples))
    point = np.array([(target_u - rcx) * z / rfx, (target_v - rcy) * z / rfy, z])
    torso = rgb_to_torso[:, :3] @ point + rgb_to_torso[:, 3]
    return {"state": "localized", "point_rgb_m": point.tolist(), "point_torso_m": torso.tolist()}


class TabletopGraspPlugin:
    def __init__(self, detections=None, *, nodes=None, config=None, motion=None, notify=None):
        self.nodes = nodes
        self.calibration = (config or {}).get("calibration")
        self.motion = motion
        self.notify = notify
        self._lock = threading.Lock()
        self._lifecycle = threading.Lock()
        self._publish_lock = threading.Lock()
        self._subscriptions = []
        self._topics = ()
        self._generation = 0
        self._depth = deque(maxlen=20)
        self._rgb = deque(maxlen=20)
        self._observation = (time.monotonic(), None, detections) if detections is not None else None
        self._action_id = None
        self._cancel = None
        self._worker = None
        self._last_result = None

    def get_tool(self):
        schema = action_schema(
            {
                "preview": (["target"], "查找物体并预览三维位置"),
                "grasp": (["target", "confirm_motion"], "从当前画面定位并抓取物体"),
                "cancel": ([], "请求停止当前抓取"),
            },
            {
                "target": {"type": "string", "description": "VOP 物体类别，例如 bottle"},
                "confirm_motion": {"type": "boolean", "default": False,
                                   "description": "经过使用者确认后执行手臂和 O10Hand 动作"},
            },
        )
        schema["x-resource"] = ["base", "waist", "arm_l", "arm_r", "hand_l", "hand_r"]
        schema["x-completion"] = {"actions": ["grasp"], "timeout": 60}
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "cancel"},
                             "on_interrupt_all": {"action": "cancel"}}
        schema["x-is-dangerous"] = True
        return tool("tabletop_grasp", "actuator", "A3 Ultra 桌面视觉抓取", schema,
                    topic_in=[dict(port) for port in INPUTS])

    def start(self):
        # Canvas start supplies input topics after the process has started.
        pass

    def stop(self):
        with self._lifecycle:
            with self._lock:
                worker = self._worker
            self._stop_inputs()
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=6.0)
            if worker.is_alive():
                return {"state": "cancelling"}
        return {"state": "idle"}

    def _request_cancel(self):
        with self._publish_lock, self._lock:
            if self._cancel is None:
                return {"state": "idle"}
            self._cancel.set()
            return {"state": "cancelling", "action_id": self._action_id}

    def _stop_inputs(self):
        self._request_cancel()
        with self._lock:
            self._generation += 1
            self._topics = ()
            self._observation = None
            self._depth.clear()
            self._rgb.clear()
            subscriptions, self._subscriptions = self._subscriptions, []
        for subscription in subscriptions:
            self.nodes.core.destroy_subscription(subscription)

    def _start_inputs(self, args):
        supplied = args.get("input_topics") or ([args["input_topic"]] if args.get("input_topic") else [])
        if not supplied:
            return self._info()
        if self.nodes is None or not isinstance(supplied, list) or any(not isinstance(x, str) for x in supplied):
            raise ValueError("需要 A3 胸前相机和 VOP 的数据连线")
        rgb = self.nodes.streams.get("camera_chest_front_d457_rgb", {}).get("topic")
        depth = self.nodes.streams.get("camera_chest_front_d457_depth", {}).get("topic")
        if not rgb or not depth or len(supplied) != 3 or set(supplied) != {rgb + "/objects", depth, rgb}:
            raise ValueError("请把胸前 D457 RGB 同时接到 VOP 和抓取卡，再接 VOP 输出和同一台相机的深度")

        topics = (rgb + "/objects", depth, rgb)
        with self._lifecycle:
            with self._lock:
                same_topics = self._topics == topics
                busy = self._action_id is not None
            if same_topics:
                return self._info()
            if busy:
                return {"state": "busy"}
            self._stop_inputs()
            generation = self._generation
            try:
                for topic, message_type, receive in (
                    (topics[0], self.nodes._String, self._on_vop_message),
                    (topics[1], self.nodes._CompressedImage, self._on_depth_message),
                    (topics[2], self.nodes._CompressedImage, self._on_rgb_message),
                ):
                    callback = lambda msg, receive=receive: receive(msg, generation)
                    self._subscriptions.append(self.nodes.core.create_subscription(
                        message_type, topic, callback, self.nodes.sensor_qos,
                    ))
            except Exception:
                self._stop_inputs()
                raise
            with self._lock:
                self._topics = topics
            return self._info()

    def _info(self):
        with self._lock:
            bound = [{**port, "topic": topic} for port, topic in zip(INPUTS, self._topics)]
            return {"state": "ready", "topic_in": bound or [dict(port) for port in INPUTS],
                    "inputs_bound": bool(bound), "calibration_configured": bool(self.calibration),
                    "motion_configured": self.motion is not None,
                    "action_id": self._action_id, "last_result": self._last_result}

    def _on_vop_message(self, msg, generation=None):
        observation = None
        if len(msg.data) <= 256 * 1024:
            try:
                payload = json.loads(msg.data)
            except (ValueError, RecursionError):
                payload = None
            objects = (payload.get("objects") if isinstance(payload, dict)
                       and payload.get("available") is not False and payload.get("ok") is not False
                       and not payload.get("error") else None)
            if isinstance(objects, list) and len(objects) <= 1000 and all(
                isinstance(item, dict) and isinstance(item.get("name"), str) for item in objects
            ):
                stamp = payload.get("timestamp")
                latency = payload.get("latency_ms")
                captured = (stamp - latency / 1000 if _number(stamp) and _number(latency)
                            and 0 <= latency <= 1000 else None)
                valid = [obj for obj in objects if generation is None or (
                    _number(obj.get("confidence")) and 0 < obj["confidence"] <= 1
                )]
                observation = (time.monotonic(), captured, valid)
        with self._lock:
            if generation is None or self._generation == generation:
                self._observation = observation

    def _on_depth_message(self, msg, generation):
        if msg.format != "16UC1; compressedDepth zlib" or not 0 < len(msg.data) <= 8 * 1024 * 1024:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if not 0 <= time.time() - stamp <= FRAME_MAX_AGE_S:
            return
        data = bytes(msg.data)
        with self._lock:
            if self._generation == generation:
                self._depth.append((stamp, data))

    def _on_rgb_message(self, msg, generation):
        if "jpeg" not in msg.format.lower() or not 0 < len(msg.data) <= 8 * 1024 * 1024:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if not 0 <= time.time() - stamp <= FRAME_MAX_AGE_S:
            return
        frame = bytes(msg.data)
        with self._lock:
            if self._generation == generation:
                self._rgb.append((stamp, frame))

    @staticmethod
    def _stationary(captured, frames):
        if captured is None:
            return False
        window = sorted((stamp, image) for stamp, image in frames if captured - 0.6 <= stamp <= captured + 0.1)
        if (len(window) < 3 or window[-1][0] - window[0][0] < 0.3
                or abs(captured - window[-1][0]) > 0.1
                or any(b[0] - a[0] > 0.24 for a, b in zip(window, window[1:]))):
            return False
        import numpy as np
        from PIL import Image

        baseline = None
        for _, jpeg in window:
            try:
                with Image.open(BytesIO(jpeg)) as image:
                    if image.format != "JPEG" or max(image.size) > 4096:
                        return False
                    sample = np.asarray(image.convert("RGB").resize((48, 36)), dtype=np.int16)
            except (OSError, ValueError, Image.DecompressionBombError):
                return False
            if baseline is None:
                baseline = sample
            delta = np.abs(sample - baseline)
            if delta.mean() > 3 or delta.max() > 30:
                return False
        return True

    def _preview(self, label, *, for_motion=False):
        with self._lock:
            observation = self._observation
            depth_frames = tuple(self._depth)
            rgb_frames = tuple(self._rgb)
        if observation is None or time.monotonic() - observation[0] > FRAME_MAX_AGE_S:
            return {"state": "vision_unavailable"}
        _, captured, objects = observation
        if captured is not None and not -0.05 <= time.time() - captured <= FRAME_MAX_AGE_S:
            return {"state": "vision_unavailable"}
        matches = [item for item in objects if item["name"].casefold() == label]
        if not matches:
            return {"state": "target_not_found", "target": label}
        if len(matches) > 1:
            return {"state": "target_ambiguous", "target": label, "count": len(matches)}
        detection = matches[0]
        if for_motion and not self._stationary(captured, rgb_frames):
            return {"state": "scene_unstable", "message": "请让机器人、相机和目标保持静止后重试"}
        return {"state": "target_found", "detection": detection,
                "localization": self._localize(detection, captured, depth_frames)}

    def _localize(self, detection, captured, frames):
        if not self.calibration:
            return {"state": "calibration_unconfigured"}
        position = detection.get("position")
        if (not isinstance(position, list) or len(position) != 2
                or not all(_number(x) and -1 <= x <= 1 for x in position)):
            return {"state": "position_invalid"}
        if captured is None or not frames:
            return {"state": "depth_unsynchronized"}
        stamp, data = min(frames, key=lambda frame: abs(frame[0] - captured))
        if abs(stamp - captured) > DEPTH_SKEW_S or time.time() - stamp > FRAME_MAX_AGE_S:
            return {"state": "depth_unsynchronized"}
        try:
            return _project(detection, data, self.calibration)
        except (ValueError, TypeError, KeyError, zlib.error, ImportError) as error:
            return {"state": "localization_error", "message": str(error)}

    def dispatch(self, action, args):
        if action == "start":
            return self._start_inputs(args)
        if action == "stop":
            return self.stop()
        if action == "info":
            return self._info()
        if action == "cancel":
            return self._request_cancel()
        if action not in ("preview", "grasp"):
            raise ValueError(f"tabletop_grasp: 不支持的动作 {action!r}")
        target = args.get("target")
        if not isinstance(target, str) or not target.strip():
            raise ValueError("请填写目标物体 target")
        label = target.strip().casefold()
        if action == "preview":
            return self._preview(label)
        if args.get("confirm_motion") is not True:
            return {"state": "confirmation_required"}
        if self.motion is None:
            return {"state": "motion_unconfigured"}
        with self._lifecycle:
            with self._lock:
                if self._action_id is not None:
                    return {"state": "busy"}
            if not self._topics:
                return {"state": "vision_unavailable"}
            cancel = threading.Event()
            action_id = "grasp-" + uuid4().hex
            worker = threading.Thread(target=self._grasp, args=(action_id, label, cancel), daemon=True)
            with self._lock:
                self._action_id, self._cancel, self._worker = action_id, cancel, worker
            try:
                worker.start()
            except RuntimeError:
                with self._lock:
                    self._action_id = self._cancel = self._worker = None
                raise
            return {"state": "running", "action_id": action_id, "target": label, "cancel_action": "cancel"}

    def _grasp(self, action_id, label, cancel):
        try:
            # Refresh target after planning, before the first physical command.
            refresh = lambda: self._preview(label, for_motion=True)
            result = {"state": "cancelled"}
            if not cancel.is_set():
                target = refresh()
                if not cancel.is_set():
                    location = target.get("localization", {})
                    result = target
                    if location.get("state") == "localized":
                        result = self.motion.run(label, location["point_torso_m"], cancel, refresh,
                                                 self._publish_lock)
                    elif target["state"] == "target_found":
                        result = {**target, "state": location["state"]}
        except Exception as error:
            result = {"state": "failed", "message": str(error)}
        status = {"motion_completed": "completed", "cancelled": "cancelled"}.get(result["state"], "error")
        with self._lock:
            self._last_result = {"action_id": action_id, "target": label, **result}
        try:
            if self.notify is not None:
                self.notify(action_id, status, result, "tabletop_grasp")
        finally:
            with self._lock:
                self._action_id = self._cancel = self._worker = None

"""PiPER garment processor. No motion commands and no direct camera access.

Migrated from the Franka FR3 garment card. It consumes the existing PiPER live
color topic (``<namespace>/piper/camera/live``) and publishes review-only
landmarks. When the sibling depth card is streaming, the RealSense factory
depth-to-color calibration is used to add optical millimetres; an optional
operator-provided camera-to-base file adds base coordinates. No plan is ever
sent to the arm.
"""
import hashlib
import json
import threading
import time
import zlib
from pathlib import Path

from common.vendor_runtime import action_schema, tool

MODEL_SHA256 = "c319c15e86443ea61f70b40620909d737c47ff2a39381536503ac5c54772f8ac"


def load_detector(weights):
    """Validate operator-provided weights before loading a PyTorch checkpoint."""
    if not weights or not Path(weights).is_file():
        raise ValueError("Missing garment weights. Check the read-only /opt/models mount")
    digest = hashlib.sha256()
    with Path(weights).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    if digest.hexdigest() != MODEL_SHA256:
        raise ValueError("Garment weights SHA256 mismatch. Check the mounted model")
    from agilex.piper.garment_detection import GarmentDetector
    return GarmentDetector(weights)


def stamp_ns(msg):
    t = msg.header.stamp
    return t.sec * 10**9 + t.nanosec


class GarmentPlugin:
    NAME = "garment_detection"

    def __init__(self, runtime, ros2=None, weights=None, detector=None, stage="flat",
                 depth=None, extrinsics=None, base_frame="base_link", table_calibration=None,
                 input_topic=None):
        self.runtime = runtime
        self.ros2 = ros2
        self.base = runtime.topic.rsplit("/", 1)[0]
        self.camera_topic = input_topic or self.base + "/camera/live"
        self.depth_topic = self.base + "/camera/depth"
        self.output = self.base + "/garment_detection/result"
        self.weights = weights
        self.detector = detector
        self.stage = stage
        self.depth = depth if self.camera_topic == self.base + '/camera/live' else None
        self.extrinsics = extrinsics
        self.base_frame = base_frame
        self.table_calibration = table_calibration
        self._table = None
        self._matrix = self._matrix_serial = None
        self.lock = threading.RLock()
        self.quit = threading.Event()
        self.worker = None
        self.topic = None
        self.latest = None
        self.error = None

    def get_tools(self):
        schema = action_schema({
            "start": (["input_topic", "stage"],
                      "Subscribe to the PiPER live color topic and start detection; no arm motion"),
            "stop": ([], "Stop detection and release the subscriptions"),
            "info": ([], "Read detection state and the latest result"),
        }, {
            "input_topic": {
                "type": "string", "default": self.camera_topic, "title": "Input image topic",
                "description": "Only this driver's live color topic is accepted; empty uses the default.",
            },
            "stage": {
                "type": "string", "enum": ["flat", "video_flat", "right_in", "left_in", "both_in"], "default": self.stage,
                "title": "Preview fold stage",
                "description": "Selects the preview only; every fold step must re-image the garment.",
            },
        })
        schema["additionalProperties"] = False
        schema["x-manual-execution"] = True
        definition = tool(
            self.NAME, "processor",
            "Detect one flat short-sleeved shirt. With the sibling depth card it reports optical millimetres; "
            "a camera-to-base file or a checkerboard table calibration adds base coordinates. "
            "Every plan is review-only and no arm command is sent.",
            schema,
            topic_in=[{"topic": self.camera_topic, "format": "image/jpeg",
                       "desc": "PiPER live color frame"}],
            topic_out=[{"topic": self.output, "format": "data/json",
                        "desc": "Pixel landmarks, optional optical/base millimetres and a review-only fold preview."}],
        )
        definition["title"] = "Garment detection"
        return [definition]

    def start(self):
        # Bundle startup must not load the model or subscribe before wiring.
        pass

    def stop(self):
        with self.lock:
            self.quit.set()
            if self.worker:
                self.worker.join(timeout=10)
                if self.worker.is_alive():
                    raise RuntimeError("Garment worker is still stopping")
            self.worker = self.topic = self.latest = self.error = None

    def _check_topic(self, topic):
        if topic != self.camera_topic:
            raise ValueError("请连接本驱动的实时彩色画面（" + self.camera_topic + "）")

    def dispatch(self, action, args):
        unknown = set(args) - {"action", "instance_id", "_tool_name", "input_topic", "stage"}
        if unknown:
            raise ValueError("衣物识别不接受参数: " + ", ".join(sorted(unknown)))
        action = args.get('action', 'info' if action == self.NAME else action)
        if action == "stop":
            self.stop()
        elif action == "start":
            topic = args.get("input_topic") or self.camera_topic
            stage = args.get("stage") or self.stage
            self._start(topic, stage)
        elif action != "info":
            raise ValueError("Unknown garment action")
        return self.info()

    def _start(self, topic, stage):
        from agilex.piper.garment_fold2d import STAGES
        if stage not in STAGES:
            raise ValueError("未知的预览折叠阶段")
        self._check_topic(topic)
        with self.lock:
            if self.worker and self.worker.is_alive():
                if self.topic != topic or self.quit.is_set():
                    raise RuntimeError("Stop the current subscription first")
                self.stage = stage
                return
            # Load only after every argument has been validated.
            if self.detector is None:
                self.detector = load_detector(self.weights)
            self.topic, self.stage = topic, stage
            self.error = self.latest = None
            self.quit.clear()
            self.worker = threading.Thread(target=self._run, daemon=True,
                                           name="piper-garment-detection")
            self.worker.start()

    def info(self):
        with self.lock:
            state = "error" if self.error else "stopped"
            result = None
            if self.worker and self.worker.is_alive() and not self.error:
                state = "waiting_for_frame"
                if self.latest and time.monotonic() - self.latest[0] < 3:
                    state, result = "running", self.latest[1]
            calibration = self.depth.calibration() if self.depth is not None else None
            depth_ready = bool(calibration and calibration.get("color")
                               and calibration.get("depth_to_color"))
            definition = self.get_tools()[0]
            return {
                "state": state, "error": self.error, "result": result,
                "camera_topic": self.camera_topic, "depth_topic": self.depth_topic,
                "depth_available": self.depth is not None, "depth_calibrated": depth_ready,
                "extrinsics_configured": bool(self.extrinsics),
                "table_calibration_configured": bool(self.table_calibration),
                "table_calibration_loaded": self._table is not None,
                "base_frame": self.base_frame, "fold_stage": self.stage,
                "executable": False,
                "topic_in": definition.get("topic_in", []),
                "topic_out": definition.get("topic_out", []),
            }

    def to_robot_base(self, serial, points):
        """Apply the operator camera-to-base file when present, otherwise None."""
        if not self.extrinsics or not points:
            return None
        from agilex.piper.garment_frame import load_extrinsics, to_base
        if self._matrix_serial != serial:
            self._matrix = load_extrinsics(self.extrinsics, serial)
            self._matrix_serial = serial
        return to_base(points, self._matrix)

    def fold_snapshot(self):
        with self.lock:
            latest = self.latest
            if (self.worker and self.worker.is_alive() and not self.error and latest
                    and len(latest) == 3 and time.monotonic() - latest[0] < 3
                    and latest[2] and latest[1].get("stamp_ns")):
                return latest[1]["stamp_ns"], latest[2][0]
        return None

    def analyze(self, jpeg, stamp, depth_payload=None, calibration=None, smoother=None,
                snapshot=None):
        """Decode one JPEG and return landmarks plus optional depth/base results."""
        import cv2
        import numpy as np

        if not 0 < len(jpeg) <= 5 * 1024 * 1024:
            raise ValueError("Invalid frame size")
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("Invalid camera frame")
        data = self.detector.detect(image)
        if snapshot is not None:
            snapshot.append(data)
        result = {key: data[key] for key in (
            "status", "image_size", "candidates_px", "references_px",
            "collar_px", "rotation_deg")} | {
            "source": self.topic, "stamp_ns": stamp,
            "units": "px", "frame_id": "piper_camera_color_optical_frame",
            "review_only": True, "executable": False,
            "objects": [{k: obj[k] for k in ("category", "confidence", "bbox_xyxy")}
                        for obj in data["objects"]],
        }
        keys = ("left_cuff_corner", "left_shoulder", "right_shoulder",
                "right_cuff_corner", "left_armpit", "right_armpit",
                "left_hem", "right_hem", "hem_center")
        pixels = data["references_px"] | data["candidates_px"]
        result["fold_landmarks_px"] = {
            key: pixels.get(key) if data["status"] == "review_candidates" else None
            for key in keys}
        if data.get("outline_px") and data["status"] == "review_candidates":
            from agilex.piper.garment_fold2d import plan_from_outline
            try:
                result["fold_plan"] = plan_from_outline(
                    data["outline_px"], data["candidates_px"], data["image_size"],
                    stage=self.stage)
            except (ValueError, KeyError, IndexError) as exc:
                result["fold_plan"] = {"executable": False, "review_only": True,
                                       "stage_assumed": self.stage, "error": str(exc)}
            # Keep the selected single step when calibration adds a full 3D plan.
            result["fold_step_px"] = result["fold_plan"]
        if depth_payload is not None and calibration is not None:
            self._add_depth(result, data, depth_payload, calibration, stamp, smoother)
        if not result.get("depth_calibrated") and self.table_calibration:
            try:
                if self._table is None:
                    from agilex.piper.garment_table import load as load_table
                    self._table = load_table(self.table_calibration)
                if self._table.get('size', data['image_size']) != data['image_size']:
                    raise ValueError('Camera resolution differs from table calibration')
                self._add_table(result, data)
            except (ValueError, OSError) as exc:
                result["table_error"] = str(exc)
        return result

    def _add_depth(self, result, data, depth_payload, calibration, stamp, smoother):
        from agilex.piper.garment_depth import Stability, measure
        from agilex.piper.garment_fold import plan_folds

        try:
            pixels, raw = measure(data, depth_payload, calibration)
            stable = (smoother or Stability()).update(stamp, raw)
        except (ValueError, KeyError, IndexError, zlib.error) as exc:
            result["depth_error"] = str(exc)
            return
        result.update(camera_points_px=pixels, camera_points_mm=raw, raw_mm=raw,
                      stable_mm=stable, units="mm", depth_calibrated=True,
                      base_xyz=None, calibrated=False, review_only=True)
        base = self.to_robot_base(calibration.get("serial"), stable or raw)
        if base is not None:
            result.update(base_xyz=base, calibrated=True, base_frame=self.base_frame)
        try:
            result["fold_plan"] = plan_folds(
                base or stable or raw,
                frame=self.base_frame if base else result["frame_id"])
        except (ValueError, KeyError) as exc:
            result["fold_plan"] = {"executable": False, "review_only": True,
                                   "error": str(exc)}

    def _add_table(self, result, data):
        """Monocular fallback: map pixel landmarks onto the calibrated table plane."""
        from agilex.piper.garment_fold import plan_folds
        from agilex.piper.garment_table import pixel_to_base

        points = {**data.get("references_px", {}), **data.get("candidates_px", {})}
        if data.get("collar_px") is not None:
            points["collar"] = data["collar_px"]
        base = pixel_to_base(self._table, points)
        if not base:
            result["table_error"] = "no mappable landmarks"
            return
        result.update(base_xyz=base, calibrated=True, base_frame=self.base_frame,
                      units="mm", calibration_source="table_homography",
                      table_z_mm=self._table.get("table_z_mm"))
        try:
            result["fold_plan"] = plan_folds(base, frame=self.base_frame)
        except (ValueError, KeyError) as exc:
            result["fold_plan"] = {"executable": False, "review_only": True,
                                   "error": str(exc)}

    def _run(self):
        node = executor = None
        try:
            from collections import deque
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import CompressedImage
            from std_msgs.msg import String

            if self.ros2 is None or not hasattr(self.ros2, "ctx_core"):
                raise RuntimeError("没有 ROS 通道，无法订阅实时相机")
            from agilex.piper.garment_depth import SKEW_NS, Stability

            node = Node("piper_garment_detection", context=self.ros2.ctx_core)
            executor = SingleThreadedExecutor(context=self.ros2.ctx_core)
            frames, depths = deque(maxlen=1), deque(maxlen=1)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            node.create_subscription(CompressedImage, self.topic, frames.append, qos)
            if self.depth is not None:
                node.create_subscription(CompressedImage, self.depth_topic, depths.append, qos)
            pub = node.create_publisher(String, self.output, 1)
            executor.add_node(node)
            calibration, smoother = None, Stability()
            while not self.quit.is_set():
                executor.spin_once(timeout_sec=.1)
                if not frames:
                    continue
                msg = frames.pop()
                frames.clear()
                current = self.depth.calibration() if self.depth is not None else None
                if current != calibration:
                    calibration, smoother = current, Stability()
                depth_msg = depth = None
                if self.depth is not None and depths:
                    depth_msg = depths.pop()
                    depths.clear()
                    if abs(stamp_ns(depth_msg) - stamp_ns(msg)) <= SKEW_NS:
                        depth = depth_msg.data
                    else:
                        depth_msg = None
                snapshot = []
                try:
                    result = self.analyze(msg.data, stamp_ns(msg), depth,
                                          calibration, smoother, snapshot)
                except (ValueError, KeyError) as exc:
                    result = {"status": "invalid_frame", "error": str(exc),
                              "review_only": True, "executable": False}
                if depth_msg is None and self.depth is not None:
                    result.setdefault("depth_error", "depth calibration unavailable"
                                      if calibration is None else "no synchronised depth frame")
                age = (time.time_ns() - stamp_ns(msg)) / 1e9
                if not self.quit.is_set() and 0 <= age < 3:
                    pub.publish(String(data=json.dumps(result, allow_nan=False)))
                    self.latest = (time.monotonic() - age, result, snapshot)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
        finally:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()

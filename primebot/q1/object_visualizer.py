"""Draw persistent object boxes and visual IDs over the Q1 camera stream.

The card deliberately does not change VOP.  It consumes the camera JPEG and
VOP's JSON detection stream, then publishes an annotated JPEG.  When VOP
provides an id (``id``, ``track_id`` or ``object_id``), that id is preferred.
For detections without one, a small local tracker associates boxes by class,
IoU and motion.  A track is retained for a short grace period so a temporary
occlusion does not make its number jump.
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass
from typing import Any

from common.vendor_runtime import action_schema, tool


JPEG = "image/jpeg"
JSON = "data/json"
DEFAULT_MAX_MISSING_S = 1.5
DEFAULT_DETECTION_STALE_S = 0.8
DEFAULT_MATCH_DISTANCE = 0.22
DEFAULT_IOU_THRESHOLD = 0.08
MAX_JPEG_BYTES = 8 * 1024 * 1024


def _as_box(value: Any) -> tuple[float, float, float, float] | None:
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        return None
    try:
        x1, y1, x2, y2 = (float(v) for v in value)
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (x1, y1, x2, y2)):
        return None
    if x2 <= x1 or y2 <= y1:
        return None
    return x1, y1, x2, y2


def _iou(a, b) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if not inter:
        return 0.0
    area_a = max(1.0, (ax2 - ax1) * (ay2 - ay1))
    area_b = max(1.0, (bx2 - bx1) * (by2 - by1))
    return inter / (area_a + area_b - inter)


def _center(box):
    return ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0)


def _center_distance(a, b, width, height) -> float:
    ax, ay = _center(a)
    bx, by = _center(b)
    scale = max(1.0, math.hypot(float(width), float(height)))
    return math.hypot(ax - bx, ay - by) / scale


def _external_id(obj: dict) -> str | None:
    for key in ("track_id", "object_id", "id"):
        value = obj.get(key)
        if value is not None and str(value).strip():
            return str(value)
    return None


def _topic_kind(topic: str) -> str | None:
    lowered = str(topic or "").lower().rstrip("/")
    if lowered.endswith("/objects") or "vop" in lowered and "object" in lowered:
        return "detections"
    return "image"


@dataclass
class _Detection:
    name: str
    box: tuple[float, float, float, float]
    confidence: float
    external_id: str | None = None


@dataclass
class _Track:
    visual_id: int
    name: str
    box: tuple[float, float, float, float]
    confidence: float
    last_seen: float
    last_update: float
    external_key: str | None = None
    vx: float = 0.0
    vy: float = 0.0
    missed: bool = False

    def predicted_box(self, now: float) -> tuple[float, float, float, float]:
        dt = max(0.0, now - self.last_update)
        dx, dy = self.vx * dt, self.vy * dt
        return self.box[0] + dx, self.box[1] + dy, self.box[2] + dx, self.box[3] + dy


class ObjectVisualizerCard:
    PREFIX = "object_visualizer"

    def __init__(self, namespace, ros, config):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        self.namespace = namespace
        self.ros = ros
        self.config = config or {}
        self.max_missing_s = max(0.2, float(self.config.get("max_missing_s", DEFAULT_MAX_MISSING_S)))
        self.match_distance = max(0.03, float(self.config.get("match_distance", DEFAULT_MATCH_DISTANCE)))
        self.detection_stale_s = max(0.2, float(self.config.get("detection_stale_s", DEFAULT_DETECTION_STALE_S)))
        self.iou_threshold = max(0.0, min(1.0, float(self.config.get("iou_threshold", DEFAULT_IOU_THRESHOLD))))
        self.topic = f"/{namespace}/{self.PREFIX}"
        self.output = [{"topic": self.topic, "format": JPEG}]
        self.node = Node("primebot_q1_object_visualizer", context=ros.ctx_core)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.publisher = self.node.create_publisher(CompressedImage, self.topic, qos)
        self.image_type = CompressedImage
        self.json_type = String
        self.executor = ros.executor_core
        self.executor.add_node(self.node)
        self.lock = threading.RLock()
        self.image_topic = ""
        self.detection_topic = ""
        self.image_sub = None
        self.detection_sub = None
        self.running = False
        self.closed = False
        self.error = None
        self.last_frame_at = 0.0
        self.last_detection_at = 0.0
        self.frames_published = 0
        self.detection_messages = 0
        self._latest_detections: list[_Detection] = []
        self._tracks: dict[int, _Track] = {}
        self._external_to_visual: dict[str, int] = {}
        self._next_visual_id = 1

    def get_tool(self):
        schema = action_schema(
            {"info": ([], "Show visualizer status"),
             "start": (["input_topic", "input_topics"], "Subscribe to camera and VOP streams"),
             "stop": ([], "Stop annotated image output")},
            {"input_topic": {"type": "string", "description": "Optional first input topic"},
             "input_topics": {"type": "array", "items": {"type": "string"},
                              "description": "Camera JPEG and VOP JSON topics"}},
        )
        return tool(
            self.PREFIX, "processor",
            "Draw persistent bounding boxes and visual IDs from Q1 camera + VOP detections. "
            "Keeps IDs during short occlusions and publishes an annotated JPEG stream.",
            schema,
            topic_in=[{"format": JPEG, "desc": "Q1 camera JPEG"},
                      {"format": JSON, "desc": "VOP detection JSON"}],
            topic_out=self.output,
        )

    def start(self):
        # The actual subscriptions are created by dispatch(start), after the
        # canvas has supplied its connected topic names.
        return self._status()

    def stop(self):
        with self.lock:
            self._destroy_subscriptions()
            self.running = False
            self._latest_detections = []
            self._tracks.clear()
            self._external_to_visual.clear()
        return self._status()

    def dispatch(self, action, args):
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self.stop()
        if action == "info":
            return self._status()
        return None

    def _start(self, args):
        topics = list(args.get("input_topics") or [])
        if not topics and args.get("input_topic"):
            topics = [args["input_topic"]]
        image_topic = next((t for t in topics if _topic_kind(t) == "image"), "")
        detection_topic = next((t for t in topics if _topic_kind(t) == "detections"), "")
        if not image_topic and len(topics) >= 1 and _topic_kind(topics[0]) != "detections":
            image_topic = topics[0]
        if not detection_topic and len(topics) >= 2:
            detection_topic = topics[1] if topics[1] != image_topic else topics[0]
        if not image_topic or not detection_topic:
            return {"error": "需要同时连接 camera_rgb 的 image/jpeg 和 VOP 的 data/json 输入"}
        with self.lock:
            if self.closed:
                return {"error": "卡片已关闭"}
            self._destroy_subscriptions()
            self.image_topic, self.detection_topic = image_topic, detection_topic
            self.image_sub = self.node.create_subscription(
                self.image_type, image_topic, self._on_image, self._subscription_qos())
            self.detection_sub = self.node.create_subscription(
                self.json_type, detection_topic, self._on_detections, self._subscription_qos())
            self.running = True
            self.error = None
            self.last_frame_at = 0.0
            self.last_detection_at = 0.0
            self._latest_detections = []
            self._tracks.clear()
            self._external_to_visual.clear()
            self._next_visual_id = 1
        return self._status()

    def _subscription_qos(self):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        return QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                          history=HistoryPolicy.KEEP_LAST)

    def _destroy_subscriptions(self):
        for subscription in (self.image_sub, self.detection_sub):
            if subscription is not None:
                self.node.destroy_subscription(subscription)
        self.image_sub = self.detection_sub = None

    def _on_detections(self, msg):
        try:
            payload = json.loads(str(msg.data))
            raw_objects = payload.get("objects", []) if isinstance(payload, dict) else []
            detections = []
            for raw in raw_objects if isinstance(raw_objects, list) else []:
                if not isinstance(raw, dict):
                    continue
                box = _as_box(raw.get("bbox") or raw.get("box"))
                if box is None:
                    continue
                try:
                    confidence = float(raw.get("confidence", 0.0))
                except (TypeError, ValueError):
                    confidence = 0.0
                detections.append(_Detection(
                    name=str(raw.get("name") or raw.get("class") or "object"),
                    box=box,
                    confidence=confidence,
                    external_id=_external_id(raw),
                ))
            with self.lock:
                self._latest_detections = detections
                self.last_detection_at = time.monotonic()
                self.detection_messages += 1
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            with self.lock:
                self.error = f"VOP JSON 无法解析: {exc}"

    def _on_image(self, msg):
        try:
            import cv2
            import numpy as np

            frame = cv2.imdecode(np.frombuffer(bytes(msg.data), dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError("JPEG 解码失败")
            with self.lock:
                if not self.running:
                    return
                now = time.monotonic()
                detections = (self._latest_detections
                              if self.last_detection_at and now - self.last_detection_at <= self.detection_stale_s
                              else [])
                tracks = self._update_tracks(detections, now, frame.shape[1], frame.shape[0])
            self._draw(cv2, frame, tracks, now)
            ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
            if not ok or len(encoded) > MAX_JPEG_BYTES:
                raise ValueError("标注后的 JPEG 编码失败或过大")
            output = self.image_type()
            output.header = msg.header
            output.format = "jpeg"
            output.data = encoded.tobytes()
            self.publisher.publish(output)
            with self.lock:
                self.frames_published += 1
                self.last_frame_at = time.monotonic()
                self.error = None
        except Exception as exc:
            with self.lock:
                self.error = str(exc)

    def _update_tracks(self, detections, now, width, height):
        active = {track_id: track for track_id, track in self._tracks.items()
                  if now - track.last_seen <= self.max_missing_s}
        unmatched_tracks = set(active)
        unmatched_detections = set(range(len(detections)))
        assignments: dict[int, int] = {}

        # A VOP supplied id is the strongest identity signal.
        for index, detection in enumerate(detections):
            if detection.external_id is None:
                continue
            track_id = self._external_to_visual.get(detection.external_id)
            if track_id in unmatched_tracks:
                assignments[index] = track_id
                unmatched_tracks.remove(track_id)
                unmatched_detections.discard(index)

        # Greedy best-first association for detections without a direct ID.
        candidates = []
        for index in unmatched_detections:
            detection = detections[index]
            for track_id in unmatched_tracks:
                track = active[track_id]
                predicted = track.predicted_box(now)
                iou = _iou(detection.box, predicted)
                distance = _center_distance(detection.box, predicted, width, height)
                if track.name != detection.name or (iou < self.iou_threshold and distance > self.match_distance):
                    continue
                cost = distance + (1.0 - iou) * 0.35
                candidates.append((cost, index, track_id))
        for _, index, track_id in sorted(candidates):
            if index in unmatched_detections and track_id in unmatched_tracks:
                assignments[index] = track_id
                unmatched_detections.remove(index)
                unmatched_tracks.remove(track_id)

        for index, track_id in assignments.items():
            detection = detections[index]
            track = active[track_id]
            old_center = _center(track.box)
            new_center = _center(detection.box)
            dt = max(0.05, now - track.last_update)
            track.vx = (new_center[0] - old_center[0]) / dt
            track.vy = (new_center[1] - old_center[1]) / dt
            track.box = detection.box
            track.name = detection.name
            track.confidence = detection.confidence
            track.last_seen = track.last_update = now
            track.external_key = detection.external_id or track.external_key
            track.missed = False
            if detection.external_id:
                self._external_to_visual[detection.external_id] = track_id

        for index in unmatched_detections:
            detection = detections[index]
            track_id = self._next_visual_id
            self._next_visual_id += 1
            active[track_id] = _Track(track_id, detection.name, detection.box,
                                      detection.confidence, now, now,
                                      external_key=detection.external_id)
            if detection.external_id:
                self._external_to_visual[detection.external_id] = track_id

        for track_id in list(active):
            track = active[track_id]
            if track_id in unmatched_tracks:
                track.missed = True
            if now - track.last_seen > self.max_missing_s:
                del active[track_id]
        self._tracks = active
        return list(active.values())

    @staticmethod
    def _draw(cv2, frame, tracks, now):
        colors = [(40, 220, 80), (40, 180, 255), (220, 100, 40), (220, 60, 220), (80, 210, 220)]
        height, width = frame.shape[:2]
        for track in tracks:
            box = track.predicted_box(now) if track.missed else track.box
            x1, y1, x2, y2 = (int(max(0, min(width - 1, v))) for v in box)
            if x2 <= x1 or y2 <= y1:
                continue
            color = colors[(track.visual_id - 1) % len(colors)]
            thickness = 2 if not track.missed else 1
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, thickness)
            suffix = " (遮挡)" if track.missed else ""
            label = f"#{track.visual_id} {track.name}{suffix}"
            (tw, th), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
            top = max(0, y1 - th - baseline - 5)
            cv2.rectangle(frame, (x1, top), (min(width - 1, x1 + tw + 8), y1), color, -1)
            cv2.putText(frame, label, (x1 + 4, y1 - baseline - 3),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2, cv2.LINE_AA)

    def _status(self):
        with self.lock:
            return {
                "state": "running" if self.running else "idle",
                "topic_in": ([{"topic": self.image_topic, "format": JPEG},
                              {"topic": self.detection_topic, "format": JSON}]
                             if self.image_topic and self.detection_topic else []),
                "topic_out": self.output,
                "frames_published": self.frames_published,
                "detection_messages": self.detection_messages,
                "tracked_objects": len(self._tracks),
                "next_visual_id": self._next_visual_id,
                "max_missing_s": self.max_missing_s,
                "detection_stale_s": self.detection_stale_s,
                "last_frame_age_s": round(time.monotonic() - self.last_frame_at, 2) if self.last_frame_at else None,
                "last_detection_age_s": round(time.monotonic() - self.last_detection_at, 2) if self.last_detection_at else None,
                "error": self.error,
            }

    def __del__(self):
        try:
            if not self.closed:
                self._destroy_subscriptions()
                self.executor.remove_node(self.node)
                self.node.destroy_node()
        except Exception:
            pass

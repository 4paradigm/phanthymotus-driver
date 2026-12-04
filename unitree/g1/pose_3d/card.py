"""MCP and ROS lifecycle for the 3D Pose perception card."""

import json
from pathlib import Path
from threading import Condition, Thread
from time import time
from uuid import uuid4

from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from common.vendor_runtime import action_schema, tool
from rclpy.node import Node

from .perception import PoseDetector
from .contract import OBSERVATION_SCHEMA

QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
SELECTOR_AGE = 0.55


def pose_tool(preview, observation):
    return {
        **tool(
            "pose_3d", "processor", "从 RGB 画面选择一名示教者，提取上半身与手部三维姿态",
            action_schema({
                "start": (["input_topic"], "接入 RGB 画面"),
                "stop": ([], "停止识别"),
                "info": ([], "查看输入状态"),
                "select_person": (["track_id"], "选择画面中的示教者"),
            }, {"input_topic": {"type": "string", "title": "输入话题"},
                "session_id": {"type": "string", "title": "识别会话"},
                "track_id": {"type": "integer", "title": "示教者编号"}}),
            topic_in=[{"topic": "", "format": "image/jpeg"}],
            topic_out=[
                {"topic": preview, "format": "sensor/pose2d"},
                {"topic": observation, "format": "sensor/pose3d"},
            ],
        ),
        "title": "3D Pose",
    }


class PoseCard:
    def __init__(self, assets, namespace, executor):
        self.assets = Path(assets)
        preview = f"/{namespace}/vision2pose/person"
        observation = f"/{namespace}/vision2pose/observation"
        self.definition = pose_tool(preview, observation)
        self.node = Node("motus_pose_3d", context=executor.context)
        executor.add_node(self.node)
        self.frames = Condition()
        self.pending = None
        self.closed = False
        self.camera = None
        self.camera_topic = None
        self.camera_generation = None
        self.last_observation = None
        self.last_preview = None
        self.selection = None
        self.observations = self.node.create_publisher(String, observation, QOS)
        self.preview = self.node.create_publisher(String, preview, QOS)
        self.worker = Thread(target=self._infer, name="pose-3d-inference", daemon=True)

    def start(self):
        self.worker.start()

    def stop(self):
        with self.frames:
            self.closed = True
            self.frames.notify_all()
        self.worker.join()

    def get_tools(self):
        return (self.definition,)

    def _receive_image(self, image, generation):
        stamp = image.header.stamp
        captured = stamp.sec + stamp.nanosec / 1e9 or time()
        with self.frames:
            if generation == self.camera_generation:
                self.pending = bytes(image.data), captured, generation
                self.frames.notify()

    def _infer(self):
        detector = None
        previous_generation = None
        try:
            while True:
                with self.frames:
                    self.frames.wait_for(lambda: self.closed or self.pending is not None)
                    if self.closed:
                        return
                    jpeg, captured, generation = self.pending
                    self.pending = None
                    selection = self.selection
                try:
                    if detector is None:
                        detector = PoseDetector(self.assets)
                    if generation != previous_generation:
                        detector.reset()
                        previous_generation = generation
                    observation, preview = detector.detect(jpeg, captured, selection)
                except (RuntimeError, ValueError, OSError) as exc:
                    observation = {"schema": OBSERVATION_SCHEMA, "capture_time_s": captured,
                                   "valid": False, "reason": str(exc)}
                    preview = None
                with self.frames:
                    if generation != self.camera_generation or self.closed or selection != self.selection:
                        continue
                    observation.setdefault("track_id", (self.last_observation or {}).get("track_id"))
                    observation["session_id"] = generation
                    self.last_observation = observation
                    self.observations.publish(String(data=json.dumps(observation, allow_nan=False)))
                    if preview is not None:
                        preview["session_id"] = generation
                        self.last_preview = preview
                        self.preview.publish(String(data=json.dumps(preview, allow_nan=False)))
        finally:
            if detector is not None:
                detector.close()

    def dispatch(self, action, args):
        with self.frames:
            if action in ("start", "stop"):
                topic = args.get("input_topic") if action == "start" else None
                if action == "start" and not topic:
                    raise ValueError("请连接机载 camera_rgb 的 image/jpeg 输出")
                if topic != self.camera_topic:
                    self.camera_generation = uuid4().hex
                    self.observations.publish(String(data=json.dumps({
                        "schema": OBSERVATION_SCHEMA, "session_id": self.camera_generation,
                        "capture_time_s": time(), "track_id": None, "valid": False,
                        "reason": "camera_changed",
                    })))
                    self.pending = None
                    self.last_observation = None
                    self.last_preview = None
                    self.preview.publish(String(data=json.dumps({
                        "session_id": self.camera_generation, "timestamp": time(),
                        "selectable": True, "selected_track_id": None, "count": 0, "persons": [],
                    })))
                    self.selection = None
                    if self.camera is not None:
                        self.node.destroy_subscription(self.camera)
                        self.camera = None
                    self.camera_topic = topic
                    if topic:
                        generation = self.camera_generation
                        self.camera = self.node.create_subscription(
                            CompressedImage, topic, lambda msg: self._receive_image(msg, generation), QOS,
                        )
            if action == "select_person":
                preview = self.last_preview
                track = args["track_id"]
                now = time()
                if (type(track) is not int or not preview
                        or args.get("session_id", self.camera_generation) != self.camera_generation
                        or not 0 <= now - preview["timestamp"] <= SELECTOR_AGE
                        or not any(person["id"] == track for person in preview["persons"])):
                    raise ValueError("该示教者已离开当前画面，请重新选择。")
                if track != (self.last_observation or {}).get("track_id"):
                    self.selection = track
                    self.last_observation = {
                        "schema": OBSERVATION_SCHEMA, "capture_time_s": now,
                        "session_id": self.camera_generation, "track_id": track, "valid": False, "reason": "target_changed",
                    }
                    self.observations.publish(String(data=json.dumps(self.last_observation)))
            return {"state": "running" if self.camera else "idle",
                    "input_topic": self.camera_topic,
                    "visible_track_ids": [person["id"] for person in (self.last_preview or {}).get("persons", [])],
                    "capture_time_s": (self.last_observation or {}).get("capture_time_s"),
                    "selected_track_id": (self.last_observation or {}).get("track_id"),
                    "last_reason": self.last_observation["reason"] if self.last_observation else None,
                    "valid": bool(self.last_observation and self.last_observation["valid"]),
                    "topic_out": self.definition["topic_out"]}

"""G1 joint-target mapping and preview in the native driver bundle."""

import json
from threading import RLock
from time import time

from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from common.vendor_runtime import action_schema, tool
from rclpy.node import Node

from .control import FollowSession
from .feedback import JointFeedback
from .kinematics import G1Kinematics

QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
STEP = 0.02


def port(topic, fmt):
    return {"topic": topic, "format": fmt}


INPUT_TOPIC = {"input_topic": {"type": "string", "title": "输入话题"}}


def mapping_tool(observation, preview, targets):
    return tool(
        "vision2pose", "processor", "将人体上半身动作映射为 G1 双臂与腰的具名关节目标",
        action_schema({"start": (["input_topic", "input_topics"], "接入三维骨架与 G1 实测反馈"),
                       "calibrate": ([], "采集本轮中立姿态"),
                       "calibrate_wrists": ([], "补标尚未标定的腕轴"),
                       "follow": ([], "启动或续接跟随"),
                       "follow_targets": ([], "使用当前标定持续输出关节目标"),
                       "pause": ([], "暂停跟随"), "stop": ([], "停止跟随与预览"),
                       "info": ([], "查看状态与关节反馈")}, {**INPUT_TOPIC,
                       "input_topics": {"type": "array", "items": {"type": "string"}}}),
        topic_in=[port(observation, "sensor/pose3d"), port("", "sensor/skeleton")],
        topic_out=[port(preview, "sensor/skeleton"), port(targets, "data/json")],
    )


class RetargetingCard:
    def __init__(self, model_path, namespace, executor):
        root = f"/{namespace}/vision2pose"
        self.observation = f"{root}/observation"
        preview, targets = f"{root}/target_preview", f"{root}/joint_targets"
        self.definition = mapping_tool(self.observation, preview, targets)
        self.robot = G1Kinematics(model_path)
        self.session = FollowSession(self.robot)
        self.default_feedback = f"/{namespace}/state/joints"
        self.node = Node("motus_vision2pose", context=executor.context)
        executor.add_node(self.node)
        self.lock = RLock()
        self.closed = False
        self.pose_subscription = None
        self.pose_topic = None
        self.feedback_topic = None
        self.feedback_subscription = None
        self.frame_count = 0
        self.preview = self.node.create_publisher(String, preview, QOS)
        self.targets = self.node.create_publisher(String, targets, QOS)

    def start(self):
        self.node.create_timer(STEP, self._tick)

    def stop(self):
        with self.lock:
            self.session.bind(False)
            self.closed = True

    def get_tools(self):
        return (self.definition,)

    def _publish(self, publisher, value):
        publisher.publish(String(data=json.dumps(value, allow_nan=False, ensure_ascii=False)))

    def _observe(self, message, subscription_topic):
        with self.lock:
            if self.pose_topic != subscription_topic or self.closed:
                return
            try:
                self.session.observe(json.loads(message.data), time())
            except (TypeError, ValueError, KeyError):
                self.session.pause("invalid_pose_message")

    def _tick(self):
        with self.lock:
            if self.closed:
                return
            now = time()
            self.session.tick(now, STEP)
            command = self.session.command(now)
            if command is not None:
                self._publish(self.targets, command)
            self.frame_count += 1
            if self.frame_count % 5 == 0:
                status = self.session.status(now)
                if status["calibrated"] and status["feedback_fresh"]:
                    self._publish(self.preview, {"joints": [
                        {"name": joint["name"], "q": joint["target_q"]} for joint in status["joints"]
                    ]})
                else:
                    self._publish(self.preview, {"joints": []})

    def _receive_feedback(self, msg, topic):
        with self.lock:
            if topic != self.feedback_topic or self.closed:
                return
            try:
                self.session.feedback.observe(json.loads(msg.data), time())
            except (ValueError, TypeError, KeyError, IndexError):
                self.session.feedback.received = None
                self.session.pause("invalid_joint_feedback")

    def dispatch(self, action, args):
        with self.lock:
            if action in ("start", "stop"):
                topics = (args.get("input_topics") or [args.get("input_topic") or self.observation]
                          if action == "start" else [])
                feedback = next((t for t in topics if t.endswith("/state/joints")), None)
                poses = [t for t in topics if t != feedback]
                if action == "start" and (len(poses) != 1 or len(topics) != len(set(topics))):
                    raise ValueError("请连接一路 3D Pose，可选接入 G1 joints 的 /state/joints。")
                if action == "start" and not feedback:
                    feedback = self.default_feedback
                topic = poses[0] if poses else None
                if (topic, feedback) != (self.pose_topic, self.feedback_topic):
                    if self.pose_subscription is not None:
                        self.node.destroy_subscription(self.pose_subscription)
                        self.pose_subscription = None
                    self.pose_topic = topic
                    if self.feedback_subscription is not None:
                        self.node.destroy_subscription(self.feedback_subscription)
                        self.feedback_subscription = None
                    self.feedback_topic = feedback
                    self.session.feedback = JointFeedback() if feedback else None
                    self.session.bind(bool(topic))
                    if feedback:
                        self.feedback_subscription = self.node.create_subscription(
                            String, feedback, lambda msg: self._receive_feedback(msg, feedback), QOS)
                    if topic:
                        self.pose_subscription = self.node.create_subscription(
                            String, topic, lambda msg: self._observe(msg, topic), QOS,
                        )
            now = time()
            if action == "calibrate":
                self.session.calibrate(now)
            elif action == "calibrate_wrists":
                self.session.calibrate_wrists(now)
            elif action in ("follow", "follow_targets"):
                self.session.follow(now, publish_targets=action == "follow_targets")
            elif action == "pause":
                self.session.pause("operator_pause")
            return {**self.session.status(now), "input_topic": self.pose_topic,
                    "topic_in": [port(topic, fmt) for topic, fmt in (
                        (self.pose_topic, "sensor/pose3d"), (self.feedback_topic, "sensor/skeleton")
                    ) if topic] if self.feedback_topic else [],
                    "topic_out": self.definition["topic_out"]}

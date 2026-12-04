"""Motus actuator with a selectable ROS joint-target input."""

import json
from threading import RLock
from time import time

from common.vendor_runtime import action_schema, tool
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .execution import JointExecution

STEP = 0.02
QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class PoseControlCard:
    def __init__(self, robot, executor, namespace):
        state_topic = f"/{namespace}/pose2control/state/joints"
        self.target_topic = f"/{namespace}/vision2pose/joint_targets"
        self.session = JointExecution(robot)
        self.input = None
        self.sub = None
        self.lock = RLock()
        self.node = Node("g1_pose2control", context=executor.context)
        executor.add_node(self.node)
        self.pub = self.node.create_publisher(String, state_topic, QOS)
        self.output = [{"topic": state_topic, "format": "sensor/skeleton"}]
        self.count = 0
        self.timer = None

    def get_tool(self):
        return tool("pose2control", "actuator", "执行宇树 G1 上半身具名关节目标",
                    action_schema({"start": (["input_topic"], "订阅关节目标"),
                                   "engage": ([], "接通或续接执行"),
                                   "pause": ([], "暂停执行并保持"),
                                   "stop": ([], "结束执行并交还控制"),
                                   "info": ([], "查看目标与实际关节角")},
                                  {"input_topic": {"type": "string", "title": "关节目标话题"}}),
                    topic_in=[{"topic": self.target_topic, "format": "data/json"}], topic_out=self.output)

    def start(self):
        self.timer = self.node.create_timer(STEP, self.tick)

    def stop(self):
        with self.lock:
            self.bind(None)
            if self.timer:
                self.timer.cancel()

    def bind(self, topic):
        if topic == self.input:
            return
        self.session.bind(bool(topic))
        if self.sub:
            self.node.destroy_subscription(self.sub)
            self.sub = None
        self.input = topic
        if topic:
            self.sub = self.node.create_subscription(
                String, topic, lambda msg: self.receive(msg, topic), QOS)

    def receive(self, msg, topic):
        with self.lock:
            if topic != self.input:
                return
            try:
                self.session.receive(json.loads(msg.data), time())
            except (KeyError, ValueError, TypeError) as exc:
                self.session.invalidate(str(exc))

    def tick(self):
        with self.lock:
            now = time()
            self.session.tick(now, STEP)
            self.count += 1
            if self.count % 5 == 0:
                self.pub.publish(String(data=json.dumps(self.session.status(now), allow_nan=False)))

    def dispatch(self, action, args):
        with self.lock:
            if action == "start":
                self.bind(args.get("input_topic") or self.target_topic)
            elif action == "engage":
                self.session.engage(time())
            elif action == "pause":
                self.session.pause("operator_pause")
            elif action == "stop":
                self.bind(None)
            elif action != "info":
                return None
            return {**self.session.status(time()), "input_topic": self.input,
                    "topic_out": self.output}

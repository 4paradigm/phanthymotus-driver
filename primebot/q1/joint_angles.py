"""Read-only Q1 joint angles: a simplified joints.py with position only.

Reuses joints.py's ROS 2 reader process (joints_reader.read_ros2) and its
decode/freshness rules; this card only projects name + q (rad) per joint,
with no velocity/effort/temperature, IMU attitude, or model resource.
"""
import json
import multiprocessing
import time
from threading import Lock

from joints import INTERVAL, JOINT_TOPIC, STALE_AFTER, model_joint_names, read_joints, stamp_problem


class JointAnglesCard:
    PREFIX = "joint_angles"

    def __init__(self, namespace, ros, robot_domain):
        from rclpy.node import Node
        from std_msgs.msg import String

        self.message_type = String
        self.expected = model_joint_names()
        self.topic = f"/{namespace}/state/joint_angles"
        self.output = [{"topic": self.topic, "format": "data/json"}]
        self.node = Node("primebot_q1_joint_angles", context=ros.ctx_core)
        self.publisher = self.node.create_publisher(String, self.topic, 5)
        ros.executor_core.add_node(self.node)
        ctx = multiprocessing.get_context("spawn")
        self.receiver, self.sender = ctx.Pipe(duplex=False)
        self.stopping = ctx.Event()
        self.reader = ctx.Process(target=read_joints,
                                  args=(robot_domain, self.sender, self.stopping, self.expected))
        self.lock = Lock()
        self.sample = None
        self.error = None
        self.enabled = True
        self.timer = None

    def get_tool(self):
        from common.vendor_runtime import action_schema, tool

        return tool(self.PREFIX, "sensor",
                    "启元 Q1 实时关节角度，只读，仅 name + q（rad），是 joints 卡片的精简版。",
                    action_schema({"info": ([], "关节角度与数据话题")}, {}),
                    topic_out=self.output)

    def start(self):
        self.reader.start()
        self.sender.close()
        self.timer = self.node.create_timer(INTERVAL, self._tick)

    def stop(self):
        if self.stopping.is_set():
            return
        self.stopping.set()
        if self.timer:
            self.timer.cancel()
        if self.reader.pid:
            self.reader.join(timeout=3)
            if self.reader.is_alive():
                self.reader.terminate()
                self.reader.join(timeout=1)
        self.sender.close()
        with self.lock:
            self.receiver.close()
            self.node.destroy_node()

    def _payload(self):
        now = time.monotonic()
        age = max(0, now - self.sample[0]) if self.sample else None
        state = "waiting" if self.sample is None else "live" if age <= STALE_AFTER else "stale"
        if self.error:
            state = "error"
        if self.reader.pid and not self.reader.is_alive() and not self.stopping.is_set():
            state = "error"
        source_age = None
        source_error = None
        if self.sample and state == "live":
            source_age, source_error = stamp_problem(self.sample[1], time.time())
            if source_error:
                state = "stale"
        joints = [{"name": j["name"], "q": j["q"]} for j in self.sample[1]["joints"]] \
            if self.sample and state == "live" else []
        error = self.error or source_error
        return {"joints": joints, "state": state, "stale": state != "live",
                "age_s": round(age, 3) if age is not None else None,
                "source_age_s": round(max(0, source_age), 3) if source_age is not None else None,
                "timestamp_ms": time.time_ns() // 1_000_000,
                "source": JOINT_TOPIC, "position_unit": "rad",
                "expected_count": len(self.expected), "error": error}

    def _tick(self):
        with self.lock:
            if self.stopping.is_set():
                return
            while not self.receiver.closed and self.receiver.poll():
                try:
                    received, data, error = self.receiver.recv()
                except EOFError:
                    self.receiver.close()
                    self.error = "Joint reader exited"
                    break
                self.error = error
                if data is not None:
                    self.sample = (received, data)
            if self.enabled:
                self.publisher.publish(self.message_type(data=json.dumps(self._payload(), allow_nan=False)))

    def dispatch(self, action, args):
        if action not in ("start", "stop", "info", "status", self.PREFIX):
            return None
        with self.lock:
            if action in ("start", "stop"):
                self.enabled = action == "start"
            return {"state": "running" if self.enabled else "idle", "topic_out": self.output,
                    "data": self._payload()}

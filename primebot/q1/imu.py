"""Read-only PrimeBot Q1 IMU sensor for the Motus Core domain."""

import json
import multiprocessing
import time
from queue import Empty
from threading import Lock

from common.vendor_runtime import action_schema, tool
from imu_source import FRESH_SECONDS, PUBLISH_PERIOD_S

READING_FIELDS = ("quaternion", "gyroscope", "accelerometer", "rpy",
                  "source_topic", "frame_id", "source_stamp_ns")


class ImuCard:
    PREFIX = "imu"

    def __init__(self, namespace, ros):
        from rclpy.node import Node
        from std_msgs.msg import String

        topic = f"/{namespace}/state/imu"
        self.output = [{"topic": topic, "format": "data/json"}]
        self.message_type = String
        self.node = Node("primebot_q1_imu", context=ros.ctx_core)
        self.publisher = self.node.create_publisher(String, topic, 1)
        ros.executor_core.add_node(self.node)
        self.samples = multiprocessing.get_context("spawn").Queue(maxsize=1)
        self.lock = Lock()
        self.latest = None
        self.active = True
        self.closed = False

    def get_tool(self):
        return tool(
            self.PREFIX, "sensor",
            "Live Q1 body IMU: quaternion [w,x,y,z], gyroscope (rad/s), accelerometer "
            "(m/s²), and roll, pitch, yaw (rad). Torso orientation supplies attitude when "
            "the full IMU stream is unavailable.",
            action_schema({"info": ([], "Get the latest IMU reading and output topic"),
                           "start": ([], "Resume publishing IMU readings"),
                           "stop": ([], "Pause publishing IMU readings")}, {}),
            topic_out=self.output,
        )

    def start(self):
        self.node.create_timer(PUBLISH_PERIOD_S, self.tick)

    def stop(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.samples.close()
            self.node.destroy_node()

    def snapshot(self):
        age = None if self.latest is None else max(0, time.monotonic() - self.latest[0])
        if age is not None and age <= FRESH_SECONDS:
            return {"state": "live", "age_s": round(age, 3), **self.latest[1]}
        return {
            "state": "waiting" if age is None else "stale",
            "age_s": None if age is None else round(age, 3),
            **dict.fromkeys(READING_FIELDS),
        }

    def tick(self):
        with self.lock:
            if self.closed:
                return
            try:
                while True:
                    self.latest = self.samples.get_nowait()
            except Empty:
                pass
            if self.active:
                data = json.dumps(self.snapshot(), allow_nan=False)
                self.publisher.publish(self.message_type(data=data))

    def dispatch(self, action, args):
        if action not in ("start", "stop", "info", self.PREFIX):
            return None
        with self.lock:
            if action in ("start", "stop"):
                self.active = action == "start" and not self.closed
            return {"state": "running" if self.active and not self.closed else "idle",
                    "topic_out": self.output, "data": self.snapshot()}

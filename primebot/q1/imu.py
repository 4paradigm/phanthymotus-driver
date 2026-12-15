"""Read-only PrimeBot Q1 IMU sensor for the Motus Core domain."""

import json
import math
import multiprocessing
import time
from queue import Empty, Full
from threading import Lock

from common.control.rotation import roll_pitch_yaw
from common.vendor_runtime import action_schema, tool
from preset_robot import FRESH_SECONDS, FULL_IMU, fresh_imu_samples, imu_quaternion

PUBLISH_PERIOD_S = 0.1
READING_FIELDS = ("quaternion", "gyroscope", "accelerometer", "rpy",
                  "source_topic", "frame_id", "source_stamp_ns")


def vector(value, covariance):
    components = [value.x, value.y, value.z]
    if covariance[0] != -1 and all(math.isfinite(component) for component in components):
        return components
    return None


def imu_reading(topic, msg):
    quaternion = imu_quaternion(topic, msg)
    gyro = accel = None
    if topic == FULL_IMU:
        gyro = vector(msg.angular_velocity, msg.angular_velocity_covariance)
        accel = vector(msg.linear_acceleration, msg.linear_acceleration_covariance)
    if quaternion is None and gyro is None and accel is None:
        return None
    stamp = msg.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    return {
        "quaternion": [quaternion[3], *quaternion[:3]] if quaternion else None,
        "gyroscope": gyro,
        "accelerometer": accel,
        "rpy": list(roll_pitch_yaw(quaternion)) if quaternion else None,
        "source_topic": topic,
        "frame_id": msg.header.frame_id or None,
        "source_stamp_ns": str(stamp_ns) if stamp_ns else None,
    }


def forward_imu(samples, output):
    """Send the best fresh sample without blocking the vendor executor."""
    for topic, received, msg in fresh_imu_samples(samples, time.monotonic()):
        reading = imu_reading(topic, msg)
        if reading is not None:
            try:
                output.put_nowait((received, reading))
            except Full:
                pass
            return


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

"""Read-only Q1 joint telemetry and model for Motus's skeleton renderer."""

import json
import math
import multiprocessing
import os
import time
from threading import Lock

INTERVAL = 0.05
STALE_AFTER = 1.0
STAMP_STALE_AFTER = 1.5
STAMP_MAX_FUTURE = 5.0
IMU_STALE_AFTER = 0.5
JOINT_TOPIC = os.environ.get("Q1_JOINT_TOPIC", "/aima/hal/joint/state")
IMU_TOPIC = os.environ.get("Q1_IMU_TOPIC", "/aima/hal/imu/state")


def stamp_problem(data, now_wall):
    if not isinstance(data, dict) or not data.get("stamp_valid", False):
        return None, "invalid source stamp"
    stamp = data.get("stamp") or {}
    age = now_wall - (stamp.get("sec", 0) + stamp.get("nanosec", 0) / 1e9)
    if age < -STAMP_MAX_FUTURE:
        return age, "source stamp is in the future"
    if age > STAMP_STALE_AFTER:
        return age, "stale source stamp"
    return age, None

def decode_orientation(msg):
    """Return a normalized body-to-reference quaternion, in renderer wxyz order."""
    if len(msg.orientation_covariance) and msg.orientation_covariance[0] == -1:
        return None
    q = [getattr(msg.orientation, name) for name in ("w", "x", "y", "z")]
    if not all(math.isfinite(v) for v in q):
        return None
    norm = math.hypot(*q)
    if norm < 1e-8:
        return None
    return [v / norm for v in q]

def attach_orientation(data, now):
    """Keep attitude freshness independent from the joint stream."""
    result = dict(data)
    sample = result.pop("_attitude", None)
    age = max(0, now - sample["received"]) if sample else None
    valid = bool(sample and sample["quat"] is not None and age <= IMU_STALE_AFTER)
    result["imu_quat"] = sample["quat"] if valid else None
    result["imu_source"] = IMU_TOPIC
    result["imu_age_s"] = round(age, 3) if age is not None else None
    result["imu_state"] = "live" if valid else "stale" if sample else "waiting"
    return result

# Joint names come from the vendor SDK interface. No URDF is redistributed.
JOINT_NAMES = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_roll_joint", "waist_yaw_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint",
]

# Full kinematic index; fixed left_wrist_yaw_joint sits at 18, so arms shift by one.
JOINT_INDEX = {name: i if i < 18 else i + 1 for i, name in enumerate(JOINT_NAMES)}

def model_joint_names():
    return list(JOINT_NAMES)

def joint_index_map():
    """Full kinematic index, including the fixed wrist joint."""
    return dict(JOINT_INDEX)

def decode_joints(msg, expected):
    """Match by name, never by the vendor array's changing order."""
    by_name = {}
    for joint in msg.joints:
        if joint.name in by_name:
            raise ValueError("Duplicate joint: " + joint.name)
        values = (joint.position, joint.velocity, joint.effort,
                  joint.coil_temp, joint.motor_temp)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Non-finite joint sample: " + joint.name)
        by_name[joint.name] = joint
    missing = [name for name in expected if name not in by_name]
    unknown = sorted(set(by_name) - set(expected))
    if missing or unknown:
        raise ValueError(f"Joint/model mismatch: missing={missing}, unknown={unknown}")
    index_map = joint_index_map()
    joints = []
    for ordinal, name in enumerate(expected):
        j = by_name[name]
        joints.append({"idx": index_map.get(name, ordinal), "name": name, "q": j.position,
                       "dq": j.velocity, "tau": j.effort,
                       "coil_temperature_c": j.coil_temp,
                       "motor_temperature_c": j.motor_temp})
    sec, nanosec = msg.header.stamp.sec, msg.header.stamp.nanosec
    return {"joints": joints,
            "stamp": {"sec": sec, "nanosec": nanosec},
            "stamp_valid": sec > 0 and 0 <= nanosec < 1_000_000_000,
            "frame_id": msg.header.frame_id}


def read_joints(domain, output, stopping, expected):
    from joints_reader import read_ros2
    return read_ros2(domain, output, stopping, expected)


class JointsCard:
    PREFIX = "joints"

    def __init__(self, namespace, ros, robot_domain, *, publish_angles=False):
        from rclpy.node import Node
        from std_msgs.msg import String
        from joint_angles import JointAnglesCard

        self.message_type = String
        self.expected = model_joint_names()
        self.model_path = os.environ.get("Q1_MODEL_PATH", "/opt/phanthy-motus/models/q1/q1_v3.urdf")
        self.topic = f"/{namespace}/state/joints"
        self.output = [{"topic": self.topic, "format": "sensor/skeleton"}]
        self.node = Node("primebot_q1_joints", context=ros.ctx_core)
        self.publisher = self.node.create_publisher(String, self.topic, 5)
        self.angles = JointAnglesCard(namespace, self.node, String) if publish_angles else None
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

    def get_tools(self):
        from common.vendor_runtime import action_schema, tool

        definitions = [tool("joints", "sensor", "启元 Q1 实时关节骨架，只读，角度单位 rad。",
                     action_schema({"info": ([], "关节状态与数据话题")}, {}),
                     topic_out=self.output),
                tool("model", "resource", "本地 Q1 运动学骨架，不含实体外形",
                     {"type": "object", "properties": {"topic": {"type": "string"}}})]
        if self.angles is not None:
            definitions.append(self.angles.get_tool())
        return definitions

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
        data = attach_orientation(self.sample[1], now) if self.sample and state == "live" else {
            "joints": [], "imu_quat": None, "imu_state": "waiting"}
        error = self.error or source_error
        stamp = data.get("stamp")
        return {**data, "state": state, "stale": state != "live",
                "age_s": round(age, 3) if age is not None else None,
                "source_age_s": round(max(0, source_age), 3) if source_age is not None else None,
                "timestamp_ms": time.time_ns() // 1_000_000,
                "stamp_ms": stamp["sec"] * 1000 + stamp["nanosec"] // 1_000_000 if stamp else None,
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
            publish_angles = self.angles is not None and self.angles.enabled
            if self.enabled or publish_angles:
                payload = self._payload()
                if self.enabled:
                    self.publisher.publish(self.message_type(data=json.dumps(payload, allow_nan=False)))
                if publish_angles:
                    self.angles.publish(payload)

    def dispatch(self, action, args):
        if self.angles is not None and args.get("_tool_name") == self.angles.PREFIX:
            with self.lock:
                return self.angles.dispatch(action, self._payload)
        if action == "model":
            from skeleton_model import skeleton_model
            return skeleton_model(self.model_path, self.expected)
        if action not in ("start", "stop", "info", "status", "joints"):
            return None
        with self.lock:
            if action in ("start", "stop"):
                self.enabled = action == "start"
            return {"state": "running" if self.enabled else "idle", "topic_out": self.output,
                    "data": self._payload()}

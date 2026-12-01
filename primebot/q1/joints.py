"""Read-only Q1 joint telemetry and model for Motus's skeleton renderer."""

import json
import math
import multiprocessing
import time
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path
from threading import Lock

INTERVAL = 0.05
STALE_AFTER = 1.0
SOURCE = "/aima/hal/joint/state"
MODEL = Path(__file__).with_name("q1_v3.urdf")
IMU_SOURCE = "/aima/hal/imu/state"
IMU_STALE_AFTER = 0.5
STAMP_STALE_AFTER = 1.5
STAMP_MAX_FUTURE = 5.0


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
    result["imu_source"] = IMU_SOURCE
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

# Positions in the full kinematic joint list, fixed joints included. Q1 has a
# fixed left_wrist_yaw_joint between the arms (index 18), hence the gap.
JOINT_INDEX = {
    "left_hip_pitch_joint": 0, "left_hip_roll_joint": 1, "left_hip_yaw_joint": 2,
    "left_knee_joint": 3, "left_ankle_pitch_joint": 4, "left_ankle_roll_joint": 5,
    "right_hip_pitch_joint": 6, "right_hip_roll_joint": 7, "right_hip_yaw_joint": 8,
    "right_knee_joint": 9, "right_ankle_pitch_joint": 10, "right_ankle_roll_joint": 11,
    "waist_roll_joint": 12, "waist_yaw_joint": 13,
    "left_shoulder_pitch_joint": 14, "left_shoulder_roll_joint": 15,
    "left_shoulder_yaw_joint": 16, "left_elbow_joint": 17,
    "right_shoulder_pitch_joint": 19, "right_shoulder_roll_joint": 20,
    "right_shoulder_yaw_joint": 21, "right_elbow_joint": 22,
}


def model_joint_names(path=MODEL):
    if Path(path).is_file():
        root = ET.parse(path).getroot()
        return [j.attrib["name"] for j in root.findall("joint")
                if j.attrib.get("type") in ("revolute", "continuous", "prismatic")]
    return list(JOINT_NAMES)


@lru_cache(maxsize=4)
def joint_index_map(path=MODEL):
    """Full `<joint>` index for every URDF joint, fixed joints included.

    Telemetry only carries movable joints, but a renderer that indexes the URDF
    joint list needs positions in that full list: Q1 has a fixed
    left_wrist_yaw_joint between the arms, so movable ordinals would shift the
    whole right arm by one.
    """
    if not Path(path).is_file():
        return dict(JOINT_INDEX)
    root = ET.parse(path).getroot()
    return {joint.attrib["name"]: index
            for index, joint in enumerate(root.findall("joint"))}


def decode_joints(msg, expected, model_path=MODEL):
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
    index_map = joint_index_map(model_path)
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


def read_joints(domain, output, stopping, expected, model_path=MODEL):
    """Forward joint/IMU samples from whichever vendor transport is live."""
    from joints_dual import read_dual
    return read_dual(domain, output, stopping, expected, str(model_path))

class JointsCard:
    PREFIX = "joints"

    def __init__(self, namespace, ros, robot_domain, model_path=None):
        from rclpy.node import Node
        from std_msgs.msg import String

        self.message_type = String
        self.model_path = Path(model_path) if model_path else MODEL
        self.expected = model_joint_names(self.model_path)
        self.topic = f"/{namespace}/state/joints"
        self.output = [{"topic": self.topic, "format": "sensor/skeleton"}]
        self.node = Node("primebot_q1_joints", context=ros.ctx_core)
        self.publisher = self.node.create_publisher(String, self.topic, 5)
        ros.executor_core.add_node(self.node)
        ctx = multiprocessing.get_context("spawn")
        self.receiver, self.sender = ctx.Pipe(duplex=False)
        self.stopping = ctx.Event()
        self.reader = ctx.Process(target=read_joints,
                                  args=(robot_domain, self.sender, self.stopping,
                                        self.expected, str(self.model_path)))
        self.lock = Lock()
        self.sample = None
        self.error = None
        self.enabled = True
        self.timer = None

    def get_tools(self):
        from common.vendor_runtime import action_schema, tool

        return [tool("joints", "sensor", "启元 Q1 实时关节与 3D 骨架，只读，角度单位 rad。",
                     action_schema({"info": ([], "关节状态与数据话题")}, {}),
                     topic_out=self.output),
                tool("model", "resource", "启元 Q1 v3 骨架 URDF 模型。",
                     {"type": "object", "properties": {"topic": {"type": "string"}}})]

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
        # A republished/buffered vendor message refreshes receive time but not its
        # header stamp, so freshness is decided from the source clock too.
        source_age = None
        source_error = None
        if self.sample and state == "live":
            sample = self.sample[1]
            if not sample.get("stamp_valid", False):
                state = "stale"
                source_error = "invalid source stamp"
            else:
                stamp = sample["stamp"]
                source_age = time.time() - (stamp["sec"] + stamp["nanosec"] / 1e9)
                if source_age < -STAMP_MAX_FUTURE:
                    state = "stale"
                    source_error = "source stamp is in the future"
                elif source_age > STAMP_STALE_AFTER:
                    state = "stale"
                    source_error = "stale source stamp"
        data = attach_orientation(self.sample[1], now) if self.sample and state == "live" else {
            "joints": [], "imu_quat": None, "imu_state": "waiting"}
        error = self.error or source_error
        return {**data, "state": state, "stale": state != "live",
                "age_s": round(age, 3) if age is not None else None,
                "source_age_s": round(max(0, source_age), 3) if source_age is not None else None,
                "timestamp_ms": time.time_ns() // 1_000_000,
                "source": SOURCE, "position_unit": "rad",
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
        if action == "model":
            if not self.model_path.is_file():
                # The vendor URDF is not redistributed with this driver.
                return {"error": "Q1 URDF is not bundled; install the official q1_v3 model locally",
                        "name": "q1_v3", "position_unit": "rad"}
            return {"urdf": self.model_path.read_text(), "name": "q1_v3", "position_unit": "rad"}
        if action not in ("start", "stop", "info", "status", "joints"):
            return None
        with self.lock:
            if action in ("start", "stop"):
                self.enabled = action == "start"
            return {"state": "running" if self.enabled else "idle", "topic_out": self.output,
                    "data": self._payload()}

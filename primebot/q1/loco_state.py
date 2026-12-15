"""PrimeBot Q1 walking state and base odometry on the Motus DDS domain."""
import json
import math
import multiprocessing
import time
from queue import Empty, Full
from threading import Lock

from common.odom import AXES, build_interface, build_sample, is_fresh, mean_twist
from common.vendor_runtime import action_schema, tool

SOURCE_TOPIC = "/odom"
RATE_HZ = 10
MAX_AGE_MS = 500


def wall_time_ms():
    return time.time_ns() // 1_000_000


def rpy_degrees(quaternion):
    norm = math.hypot(*quaternion)
    x, y, z, w = (value / norm for value in quaternion)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return {"roll": math.degrees(roll), "pitch": math.degrees(pitch), "yaw": math.degrees(yaw)}


def source_state(sample, now_ms):
    if sample is None:
        return "waiting"
    return "live" if is_fresh(sample, now_ms, MAX_AGE_MS) else "stale"


class LocoStateReader:
    def __init__(self, node, output, observe_pose=None):
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

        self.observe_pose = observe_pose
        self.output = output
        self.readings = []
        self.motion = None
        odom_qos = (QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                    if observe_pose is not None else qos_profile_sensor_data)
        node.create_subscription(Odometry, SOURCE_TOPIC, self.observe, odom_qos)
        node.create_timer(1 / RATE_HZ, self.flush)

    def observe(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) != ("odom", "base_link"):
            return

        linear, angular = msg.twist.twist.linear, msg.twist.twist.angular
        twist = [value if math.isfinite(value) else None for value in
                 (linear.x, linear.y, linear.z, angular.x, angular.y, angular.z)]
        position, orientation = msg.pose.pose.position, msg.pose.pose.orientation
        xyz = [position.x, position.y, position.z]
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        pose = None
        if all(math.isfinite(value) for value in xyz + quaternion) and any(quaternion):
            pose = {"frame_id": msg.header.frame_id, "child_frame_id": msg.child_frame_id,
                    "position": xyz, "quaternion": quaternion}

        stamp = msg.header.stamp
        source_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.observe_pose is not None:
            self.observe_pose(source_stamp_ns, pose)
        self.readings.append((wall_time_ms(), source_stamp_ns, pose, twist))

    def observe_motion(self, msg):
        status = msg.motion_status
        self.motion = {
            "stamp_ms": wall_time_ms(),
            "mode": msg.action_info.action_desc or None,
            "switch_ready": msg.action_info.switch_ready,
            "is_moving": msg.is_moving,
            "is_fallen": msg.is_fallen,
            "is_lifted": msg.lift_state.is_lifted,
            "action": {
                "value": msg.action_info.current_action.value,
                "status": msg.action_info.status.value,
                "source": msg.action_info.source,
            },
            "motion": {
                "name": status.motion or None,
                "type": status.type.value,
                "player_state": status.player_state.value,
                "current_steps": status.current_steps,
            },
            "fsm_state": msg.fsm_state.current_state,
            "form": msg.form_state.current_form,
            "posture": {
                "roll": msg.posture.roll,
                "pitch": msg.posture.pitch,
                "yaw": msg.posture.yaw,
            },
            "task_id": msg.task_info.task_id,
        }

    def odom_sample(self):
        if not self.readings:
            return None
        stamp_ms, source_stamp_ns, pose, _ = self.readings[-1]
        readings, self.readings = self.readings, []
        return build_sample(
            stamp_ms=stamp_ms, pose=pose,
            twist=mean_twist(reading[3] for reading in readings),
            vendor={"source": SOURCE_TOPIC, "stamp_source": "received",
                    "source_stamp_ns": str(source_stamp_ns) if source_stamp_ns else None},
        )

    def flush(self):
        odom, motion = self.odom_sample(), self.motion
        self.motion = None
        if odom is None and motion is None:
            return
        try:
            self.output.put_nowait((odom, motion))
        except Full:
            # Keep the shared vendor executor available to service locomotion.
            pass


class LocoStateCard:
    PREFIX = "loco_state"

    def __init__(self, namespace, ros):
        from rclpy.node import Node
        from std_msgs.msg import String

        self.message_type = String
        self.interface = build_interface(provides=AXES, rate_hz=RATE_HZ, pose_drift="unbounded",
                                         timing={"stamp_source": "received"})
        self.output = [
            {"topic": f"/{namespace}/loco/state", "format": "data/json"},
            {"topic": f"/{namespace}/state/odom", "format": "state/odom"},
        ]
        self.motion_output = [{"topic": f"/{namespace}/loco/motion_state", "format": "data/json"}]
        self.node = Node("primebot_q1_loco_state", context=ros.ctx_core)
        self.display_publisher = self.node.create_publisher(String, self.output[0]["topic"], 1)
        self.odom_publisher = self.node.create_publisher(String, self.output[1]["topic"], 1)
        self.motion_publisher = self.node.create_publisher(String, self.motion_output[0]["topic"], 1)
        ros.executor_core.add_node(self.node)
        self.samples = multiprocessing.get_context("spawn").Queue(maxsize=4)
        self.lock = Lock()
        self.latest_odom = None
        self.latest_motion = None
        self.display_states = ("waiting", "waiting")
        self.active = True
        self.timer = None
        self.closed = False

    def get_tools(self):
        actions = {"info": ([], "Get card status and the latest state"),
                   "start": ([], "Resume publishing"),
                   "stop": ([], "Pause publishing")}
        schema = action_schema(actions, {})
        return [
            tool(self.PREFIX, "sensor", "Live Q1 walking state, base pose, and body-frame velocity",
                 schema, topic_out=self.output),
            tool("loco_motion_state", "sensor",
                 "Live Q1 motion-controller state — action mode and source, motion/player progress, FSM state, robot form, posture, fall/lift state, and task ID",
                 schema, topic_out=self.motion_output),
        ]

    def start(self):
        self.timer = self.node.create_timer(1 / (2 * RATE_HZ), self.tick)

    def stop(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            if self.timer is not None:
                self.timer.cancel()
            self.samples.close()
            self.node.destroy_node()

    def tick(self):
        with self.lock:
            if self.closed:
                return
            odom_updated = motion_updated = False
            try:
                while True:
                    odom, motion = self.samples.get_nowait()
                    if odom is not None:
                        self.latest_odom = odom
                        odom_updated = True
                    if motion is not None:
                        self.latest_motion = motion
                        motion_updated = True
            except Empty:
                pass
            states = self.source_states()
            previous_states = self.display_states
            display_updated = odom_updated or motion_updated or states != self.display_states
            self.display_states = states
            if not self.active:
                return
            if odom_updated and states[0] == "live":
                data = json.dumps(self.latest_odom, allow_nan=False)
                self.odom_publisher.publish(self.message_type(data=data))
            if display_updated:
                data = json.dumps(self.display_data(states), allow_nan=False)
                self.display_publisher.publish(self.message_type(data=data))
            if motion_updated or states[1] != previous_states[1]:
                data = json.dumps(self.motion_data(states[1]), allow_nan=False)
                self.motion_publisher.publish(self.message_type(data=data))

    def source_states(self):
        now_ms = wall_time_ms()
        return source_state(self.latest_odom, now_ms), source_state(self.latest_motion, now_ms)

    def display_data(self, states):
        odom_state, motion_state = states
        odom = self.latest_odom if odom_state == "live" else {}
        pose = odom.get("pose")
        return {
            **odom,
            "odom_state": odom_state,
            "motion_state": motion_state,
            "rpy_deg": rpy_degrees(pose["quaternion"]) if pose else None,
            "motion": self.latest_motion if motion_state == "live" else None,
        }

    def motion_data(self, state):
        return {"state": state, "data": self.latest_motion if state == "live" else None}

    def dispatch(self, action, args):
        with self.lock:
            if action == "start":
                self.active = True
            elif action == "stop":
                self.active = False
            elif action not in ("info", self.PREFIX, "loco_motion_state"):
                return None
            states = self.source_states()
            if args.get("_tool_name") == "loco_motion_state":
                return {"state": "running" if self.active else "idle", "source_state": states[1],
                        "topic_out": self.motion_output,
                        "data": self.motion_data(states[1]) if states[1] != "waiting" else None}
            return {"state": "running" if self.active else "idle", "source_state": states[0],
                    "motion_source_state": states[1], "topic_out": self.output, "odom_interface": self.interface,
                    "data": self.display_data(states) if states != ("waiting", "waiting") else None}

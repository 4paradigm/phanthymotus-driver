"""PrimeBot Q1 walking state and base odometry on the Motus DDS domain."""
import json
import math
import multiprocessing
import time
from queue import Empty, Full, Queue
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


def motion_events(previous, current):
    """Describe meaningful Q1 motion-state transitions as compact JSON events."""
    if previous is None:
        return []
    transitions = []
    for field, rising, falling in (
        ("is_moving", "motion_start", "motion_stop"),
        ("is_fallen", "fall_detected", "fall_cleared"),
        ("is_lifted", "lift_detected", "lift_cleared"),
    ):
        if previous.get(field) != current.get(field):
            transitions.append(rising if current.get(field) else falling)
    if previous.get("mode") != current.get("mode"):
        transitions.append("mode_change")
    if current.get("task_id") and previous.get("task_id") != current["task_id"]:
        transitions.append("task_start")
    snapshot_fields = ("mode", "is_moving", "is_fallen", "is_lifted", "task_id")
    previous_state = {key: previous.get(key) for key in snapshot_fields}
    current_state = {key: current.get(key) for key in snapshot_fields}
    return [{"type": event_type, "timestamp": current["stamp_ms"] / 1000,
             "source": "/aima/mc/common/state", "previous": previous_state,
             "current": current_state} for event_type in transitions]


class LocoStateReader:
    def __init__(self, node, output, observe_pose=None):
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

        self.observe_pose = observe_pose
        self.output = output
        self.readings = []
        self.motion_readings = Queue()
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
        self.motion_readings.put({
            "stamp_ms": wall_time_ms(),
            "mode": msg.action_info.action_desc or None,
            "switch_ready": msg.action_info.switch_ready,
            "is_moving": msg.is_moving,
            "is_fallen": msg.is_fallen,
            "is_lifted": msg.lift_state.is_lifted,
            "task_id": msg.task_info.task_id,
        })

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
        odom = self.odom_sample()
        motions = []
        while True:
            try:
                motions.append(self.motion_readings.get_nowait())
            except Empty:
                break
        if odom is None and not motions:
            return
        try:
            self.output.put_nowait((odom, motions or None))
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
        self.event_output = [{"topic": f"/{namespace}/safety/motion_events", "format": "data/json"}]
        self.node = Node("primebot_q1_loco_state", context=ros.ctx_core)
        self.display_publisher = self.node.create_publisher(String, self.output[0]["topic"], 1)
        self.odom_publisher = self.node.create_publisher(String, self.output[1]["topic"], 1)
        self.event_publisher = self.node.create_publisher(String, self.event_output[0]["topic"], 10)
        ros.executor_core.add_node(self.node)
        self.samples = multiprocessing.get_context("spawn").Queue(maxsize=4)
        self.lock = Lock()
        self.latest_odom = None
        self.latest_motion = None
        self.previous_event_motion = None
        self.display_states = ("waiting", "waiting")
        self.active = True
        self.events_active = True
        self.timer = None
        self.closed = False

    def get_tools(self):
        actions = {"info": ([], "Get the card state and output topic"),
                   "start": ([], "Resume event publishing"),
                   "stop": ([], "Pause event publishing")}
        event_tool = tool("motion_events", "sensor",
                          "Q1 native motion and safety transitions — movement start/stop, fall/lift changes, mode changes, and task starts",
                          action_schema(actions, {}), topic_out=self.event_output)
        return [self.get_tool(), event_tool]

    def get_tool(self):
        return tool(self.PREFIX, "sensor", "Live Q1 walking state, base pose, and body-frame velocity",
                    action_schema({"info": ([], "Get the card status, output topics, and latest walking state"),
                                   "start": ([], "Resume publishing walking state and odometry"),
                                   "stop": ([], "Pause publishing walking state and odometry")}, {}),
                    topic_out=self.output)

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
            events = []
            try:
                while True:
                    odom, motion = self.samples.get_nowait()
                    if odom is not None:
                        self.latest_odom = odom
                        odom_updated = True
                    if motion is not None:
                        for sample in motion if isinstance(motion, list) else (motion,):
                            events.extend(motion_events(self.previous_event_motion, sample))
                            self.previous_event_motion = sample
                            self.latest_motion = sample
                            motion_updated = True
            except Empty:
                pass
            states = self.source_states()
            display_updated = odom_updated or motion_updated or states != self.display_states
            self.display_states = states
            if self.active:
                if odom_updated and states[0] == "live":
                    data = json.dumps(self.latest_odom, allow_nan=False)
                    self.odom_publisher.publish(self.message_type(data=data))
                if display_updated:
                    data = json.dumps(self.display_data(states), allow_nan=False)
                    self.display_publisher.publish(self.message_type(data=data))
            if self.events_active:
                for event in events:
                    self.event_publisher.publish(
                        self.message_type(data=json.dumps(event, allow_nan=False)))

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

    def dispatch(self, action, args):
        with self.lock:
            if args.get("_tool_name") == "motion_events":
                if action == "start":
                    self.events_active = True
                elif action == "stop":
                    self.events_active = False
                elif action != "info":
                    return None
                state = self.source_states()[1]
                return {"state": "running" if self.events_active else "idle",
                        "source_state": state, "topic_out": self.event_output}
            if action == "start":
                self.active = True
            elif action == "stop":
                self.active = False
            elif action not in ("info", self.PREFIX):
                return None
            states = self.source_states()
            return {"state": "running" if self.active else "idle", "source_state": states[0],
                    "motion_source_state": states[1], "topic_out": self.output, "odom_interface": self.interface,
                    "data": self.display_data(states) if states != ("waiting", "waiting") else None}

"""Shared, single-publisher command path for Q5 direct body cards."""

from __future__ import annotations

import threading

try:
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from xbot_common_interfaces.msg import HybridJointCommand

    _HAS_ROS2 = True
    _QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST, depth=1,
                      durability=DurabilityPolicy.VOLATILE)
except Exception:
    _HAS_ROS2 = False

TOPIC = "/wr1_controller/commands"
NODE = "q5_body_command"
BODY_VELOCITY_RADPS = 0.0
BODY_FEEDFORWARD_NM = 0.0
BODY_KP = 85.0
BODY_KD = 20.0
HEAD_CARDS = frozenset(("head_servo", "head_control", "head_gesture"))
NECK_JOINTS = frozenset(("neck_pitch_joint", "neck_yaw_joint"))


class BodyCommandRouter:
    """One publisher with separate leases for the neck and the remaining body."""

    def __init__(self, executor):
        self._node = None
        self._pub = None
        self._lock = threading.Lock()
        self._owner = None
        self._head_owner = None
        self._head_handover = None
        self._head_release = None
        if _HAS_ROS2 and executor is not None:
            try:
                self._node = Node(NODE)
                self._pub = self._node.create_publisher(HybridJointCommand, TOPIC, _QOS)
                executor.add_node(self._node)
            except Exception as e:
                print(f"[body_command] ROS2 publisher unavailable: {e}", flush=True)
                self._node = None
                self._pub = None

    def status(self):
        competitors = []
        same_name_count = 0
        endpoint_query_available = self._node is not None
        if self._node is not None:
            try:
                endpoints = self._node.get_publishers_info_by_topic(TOPIC)
                same_name_count = sum(1 for endpoint in endpoints if endpoint.node_name == NODE)
                competitors = [{"node_name": endpoint.node_name,
                                "node_namespace": endpoint.node_namespace}
                               for endpoint in endpoints if endpoint.node_name != NODE]
            except Exception:
                endpoint_query_available = False
        with self._lock:
            owner = self._owner
            head_owner = self._head_owner
        return {"ros_publisher_available": self._pub is not None,
                "endpoint_query_available": endpoint_query_available,
                "other_publishers": competitors, "active_owner": owner,
                "head_owner": head_owner,
                "same_name_publisher_count": same_name_count,
                "topic": TOPIC, "publisher_node": NODE}

    def register_head_handover(self, callback) -> None:
        """Register the head-stream handover invoked before explicit neck moves."""
        with self._lock:
            self._head_handover = callback

    def register_head_release(self, callback) -> None:
        """Register a callback invoked when an explicit neck card releases ownership."""
        with self._lock:
            self._head_release = callback

    def acquire_head(self, owner: str) -> bool:
        """Acquire the neck lease, pausing a registered head stream first if active."""
        with self._lock:
            handover = self._head_handover
        if callable(handover):
            return bool(handover(owner))
        return self.acquire(owner)

    def acquire(self, owner: str) -> bool:
        with self._lock:
            if owner in HEAD_CARDS:
                if self._head_owner is not None:
                    return False
                self._head_owner = owner
                return True
            if self._owner not in (None, owner):
                return False
            self._owner = owner
            return True

    def release(self, owner: str):
        released_head = False
        release_cb = None
        with self._lock:
            if self._head_owner == owner:
                self._head_owner = None
                if owner != "head_servo":
                    released_head = True
                    release_cb = self._head_release
            if self._owner == owner:
                self._owner = None
        if released_head and callable(release_cb):
            release_cb(owner)

    def publish(self, positions: dict, *, head_owner=None) -> bool:
        # Serialize the lease check and send. Never cache another card's targets
        # or replay them after a hold, fault or release.
        with self._lock:
            if head_owner is not None:
                if head_owner != self._head_owner:
                    return False
                if not NECK_JOINTS.issuperset(positions):
                    return False
            elif not NECK_JOINTS.isdisjoint(positions):
                return False
            return self._publish(positions)

    def _publish(self, positions: dict) -> bool:
        if self._node is None or self._pub is None or not positions:
            return False
        msg = HybridJointCommand()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.joint_name = list(positions)
        msg.position = [float(positions[name]) for name in msg.joint_name]
        count = len(msg.joint_name)
        # The Q5 SDK example fills every HybridJointCommand vector. Leaving
        # these fields empty can make the vendor controller ignore a command.
        msg.velocity = [BODY_VELOCITY_RADPS] * count
        msg.feedforward = [BODY_FEEDFORWARD_NM] * count
        msg.kp = [BODY_KP] * count
        msg.kd = [BODY_KD] * count
        self._pub.publish(msg)
        return True


def get_router(client, executor) -> BodyCommandRouter:
    router = getattr(client, "_q5_body_command_router", None)
    if router is None:
        router = BodyCommandRouter(executor)
        setattr(client, "_q5_body_command_router", router)
    return router

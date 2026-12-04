"""Read Q1 telemetry on the vendor Fast DDS network."""
import os
import time
from pathlib import Path


def battery_state(msg):
    return {
        "percentage": msg.remaining_capacity_percentage,
        "voltage_v": msg.voltage / 1000,
        "current_a": msg.current / 1000,
        "power_w": msg.power / 1000,
        "temperature_c": round(msg.temperature, 2),
        "remaining_capacity_mah": msg.remaining_capacity,
        "cycle_count": msg.cycle_count,
        "cycle_total_capacity_mah": msg.cycle_total_capacity,
        "status_bits": msg.status,
    }


class ContactCycle:
    """Recognize low -> high -> low from one continuous contact-level source."""

    def __init__(self):
        self.armed = False
        self.pressed_at = None

    def observe(self, contact, received_at):
        if contact:
            if self.armed:
                self.pressed_at = received_at
                self.armed = False
            return None

        self.armed = True
        pressed_at = self.pressed_at
        self.pressed_at = None
        if pressed_at is not None:
            return pressed_at, {"contact": contact}
        return None


def subscribe_touch(node, send, topic):
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool

    writer = None
    cycle = ContactCycle()

    def on_touch(msg):
        nonlocal writer, cycle
        # Humble does not expose a per-sample writer GID. Require a dedicated,
        # single-writer topic and discard partial cycles when its graph identity changes.
        try:
            publishers = node.get_publishers_info_by_topic(topic)
        except RuntimeError:
            publishers = []
        current = None
        if len(publishers) == 1 and publishers[0].topic_type == "std_msgs/msg/Bool":
            gid = bytes(publishers[0].endpoint_gid)
            if any(gid):
                current = gid
        if current != writer:
            writer = current
            cycle = ContactCycle()
        if current is None:
            return
        event = cycle.observe(msg.data, time.monotonic())
        if event is not None:
            pressed_at, values = event
            send(("cycle", pressed_at, values))

    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(Bool, topic, on_touch, qos)


def subscribe_raw_touch(node, send):
    from aimdk_msgs.msg import TouchState

    def on_touch(msg):
        if msg.sensor_id != 1 or msg.event_type != 1:
            return
        header = msg.header
        values = {"location": "head", "gesture": "single_click", "sensor_id": msg.sensor_id,
                  "event_type": msg.event_type, "sequence": header.sequence,
                  "stamp_sec": header.stamp.sec, "stamp_nanosec": header.stamp.nanosec}
        send(("raw", time.monotonic(), values))

    # The Q1 HAL offers reliable, volatile delivery. Match it for discrete clicks.
    node.create_subscription(TouchState, "/aima/hal/touch/state", on_touch, 10)


def read_robot(domain, output, stopping, enable_touch=False, head_contact_topic=None):
    from common import logsafe
    logsafe.install(check_fd=False)

    from ament_index_python.packages import get_package_share_directory
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from aimdk_msgs.msg import Bms

    profile = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
    for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        os.environ[key] = os.environ.get("Q1_FASTDDS_PROFILE", str(profile))
    rclpy.init(domain_id=domain)
    node = rclpy.create_node("primebot_q1_battery_reader", start_parameter_services=False)
    node.create_subscription(
        Bms, "/aima/hal/bms/state",
        lambda msg: output.send((time.monotonic(), battery_state(msg))),
        qos_profile_sensor_data,
    )
    if enable_touch:
        output.send(("ready", None, None))
        try:
            subscribe_raw_touch(node, output.send)
        except Exception as exc:
            output.send(("raw", None, str(exc)))
        if head_contact_topic:
            try:
                subscribe_touch(node, output.send, head_contact_topic)
            except Exception as exc:
                output.send(("cycle", None, str(exc)))
    try:
        while not stopping.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        output.close()
        node.destroy_node()
        rclpy.try_shutdown()

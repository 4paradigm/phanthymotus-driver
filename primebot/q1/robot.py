"""Read Q1 telemetry on the vendor Fast DDS network."""
import time

from sdk_network import vendor_node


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


def read_robot(domain, output, stopping):
    from common import logsafe
    logsafe.install(check_fd=False)

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from aimdk_msgs.msg import Bms

    with output, vendor_node("primebot_q1_battery_reader", domain) as node:
        node.create_subscription(
            Bms, "/aima/hal/bms/state",
            lambda msg: output.send((time.monotonic(), battery_state(msg))),
            qos_profile_sensor_data,
        )
        while not stopping.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)

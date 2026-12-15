"""Read Q1 joint and IMU samples from the wired ROS 2 bridge."""
import time

from joints import decode_joints, decode_orientation

# A decode failure is a property of the stream, not of one frame: a vendor
# publishing a joint outside the expected set fails every frame at the vendor's
# rate. Report the first one at once, then coalesce repeats of the same text.
ERROR_INTERVAL = 0.5
RECONNECT_WAIT = 5


def error_reporter(output, interval=ERROR_INTERVAL):
    """Forward the first failure at once, then coalesce repeats of the same text."""
    reported = {"text": None, "at": 0.}

    def report(now, text):
        if text == reported["text"] and now - reported["at"] < interval:
            return
        reported.update(text=text, at=now)
        output.send((now, None, text))

    return report


def read_ros2(domain, output, stopping, expected):
    from common import logsafe
    logsafe.install(check_fd=False)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from aimdk_msgs.msg import JointStateArray
    from sensor_msgs.msg import Imu
    from sdk_network import vendor_node
    import joints

    attitude = {"sample": None}
    report = error_reporter(output)

    def on_imu(msg):
        attitude["sample"] = (time.monotonic(), decode_orientation(msg))

    def on_joints(msg):
        now = time.monotonic()
        try:
            data = decode_joints(msg, expected)
        except ValueError as exc:
            report(now, str(exc))
            return
        sample = attitude["sample"]
        data["_attitude"] = ({"received": sample[0], "quat": sample[1]} if sample else None)
        data["transport"] = "ros2"
        output.send((now, data, None))

    try:
        while not stopping.is_set():
            try:
                with vendor_node("primebot_q1_joints_reader", domain) as node:
                    node.create_subscription(JointStateArray, joints.JOINT_TOPIC, on_joints,
                                             qos_profile_sensor_data)
                    node.create_subscription(Imu, joints.IMU_TOPIC, on_imu,
                                             qos_profile_sensor_data)
                    while not stopping.is_set() and rclpy.ok():
                        rclpy.spin_once(node, timeout_sec=0.05)
                return
            except Exception as exc:
                report(time.monotonic(), str(exc))
                stopping.wait(RECONNECT_WAIT)
    finally:
        output.close()

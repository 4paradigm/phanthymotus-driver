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


def read_robot(domain, output, stopping, loco_state_output=None, commands=None, motion_stopped=None):
    from common import logsafe
    logsafe.install(check_fd=False)

    from ament_index_python.packages import get_package_share_directory
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from aimdk_msgs.msg import Bms, McCommonState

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
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    motion = None
    if commands is not None:
        from motion import MotionController
        motion = MotionController()
    loco_state = None
    if loco_state_output is not None:
        from loco_state import LocoStateReader
        loco_state = LocoStateReader(node, loco_state_output, motion.feedback.observe if motion else None)
    if motion is not None:
        from nav_msgs.msg import Odometry
        node.create_subscription(Odometry, "/torso_imu_orientation", motion.feedback.observe_imu, qos_profile_sensor_data)
    if motion is not None or loco_state is not None:
        def observe_motion(msg):
            if motion is not None:
                motion.observe(msg)
            if loco_state is not None:
                loco_state.observe_motion(msg)

        node.create_subscription(McCommonState, "/aima/mc/common/state", observe_motion, qos_profile_sensor_data)
    try:
        while not stopping.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.02 if motion else 0.2)
            if motion and commands.poll():
                try:
                    request_id, expiry, action, args = commands.recv()
                except EOFError:
                    break
                completion = args.pop("_completion", None)
                if time.monotonic() > expiry:
                    reply = {"error": "移动卡请求已超时"}
                else:
                    reply = motion.handle(action, args, completion)
                if completion is not None and not reply.get("accepted"):
                    completion.close()
                commands.send((request_id, reply))
    finally:
        if motion:
            motion.close()
            if motion_stopped is not None:
                motion_stopped.set()
            commands.close()
        executor.shutdown()
        output.close()
        node.destroy_node()
        rclpy.try_shutdown()

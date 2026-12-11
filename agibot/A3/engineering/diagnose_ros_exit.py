"""Read-only isolated ROS exit probes; never creates a publisher or calls RPC."""
import argparse
from collections import Counter
import faulthandler
import json
import os
from pathlib import Path
import subprocess
import sys
import time


def emit(stage, **fields):
    print(json.dumps({"stage": stage, **fields}), flush=True)


def worker(case, profile):
    faulthandler.enable(all_threads=True)
    if case == "combined_numerics":
        import agibot.A3.teleop_behavior  # Reproduce existing numerical imports.
    os.environ.update(ROS_DOMAIN_ID="232", RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
        ROS_SUPER_CLIENT="TRUE", ROS_DISCOVERY_SERVER="10.42.10.10:11811;10.42.10.12:11811",
        ROS_LOCALHOST_ONLY="0", FASTRTPS_DEFAULT_PROFILES_FILE=profile,
        RCUTILS_LOGGING_USE_STDOUT="0")
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from ros2_plugin_proto.msg import RosMsgWrapper
    from rosidl_runtime_py.utilities import get_message
    counts = Counter()
    def callback(topic, raw):
        counts[topic] += 1
    rclpy.init()
    node = Node("a3_readonly_exit_probe_" + case)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    subscriptions = []
    topics = []
    if case != "pnc":
        topics.extend((JointState, "/motion/control/" + group + "_joint_state")
                      for group in ("arm", "waist", "hand"))
        topics.extend([
            (RosMsgWrapper, "/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel"),
            (JointState, "/motion/control/arm_joint_command"),
        ])
    if case != "feedback":
        topics.append((get_message("joint_msgs/msg/JointCommand"),
                       "/motion/control/pnc/arm_joint_command"))
    for kind, topic in topics:
        emit("subscribe", topic=topic)
        subscriptions.append(node.create_subscription(kind, topic,
            lambda raw, topic=topic: callback(topic, raw), qos, raw=True))
    emit("spin_begin")
    until = time.monotonic() + 3
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.02)
    emit("spin_done", counts=dict(counts))
    node.destroy_node()
    emit("destroy_node_done")
    rclpy.shutdown()
    emit("shutdown_done")
    # Keep the same local references through return as the existing recorder.
    emit("return")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output")
    parser.add_argument("--profile", default="/work/agibot/A3/dds-profile.xml")
    parser.add_argument("--case", choices=("feedback", "pnc", "combined", "combined_numerics"))
    args = parser.parse_args()
    if not Path(args.profile).is_file():
        parser.error("existing DDS profile required")
    if args.case:
        worker(args.case, args.profile)
        return
    if not args.output:
        parser.error("--output required")
    directory = Path(args.output)
    directory.mkdir(parents=True, exist_ok=False)
    results = []
    for case in ("feedback", "pnc", "combined", "combined_numerics"):
        log = directory / (case + ".log")
        with log.open("w") as stream:
            try:
                result = subprocess.run([sys.executable, str(Path(__file__).resolve()),
                    "--profile", args.profile, "--case", case],
                    stdout=stream, stderr=subprocess.STDOUT, timeout=15)
                code = result.returncode
            except subprocess.TimeoutExpired:
                code = "timeout"
        text = log.read_text(errors="replace")
        row = {"case": case, "exitcode": code,
               "sequence_errors": text.count("sequence size exceeds remaining buffer")}
        results.append(row)
        print("===== " + case + " =====", flush=True)
        print(text, flush=True)
        emit("case_result", **row)
    (directory / "summary.json").write_text(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()

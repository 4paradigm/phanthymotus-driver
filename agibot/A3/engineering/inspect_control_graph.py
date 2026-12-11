"""Read-only DDS endpoint inventory; creates no publisher and calls no RPC."""
import argparse
from collections import Counter
import json
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--observe", action="store_true", help="Count raw command samples for six seconds")
    args = parser.parse_args()
    import rclpy
    from rclpy.node import Node
    rclpy.init()
    node = Node("a3_control_graph_readonly")
    try:
        counts = Counter()
        subscriptions = []
        if args.observe:
            from rosidl_runtime_py.utilities import get_message
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            for topic, name in (
                ("/motion/control/arm_joint_command", "sensor_msgs/msg/JointState"),
                ("/motion/control/pnc/arm_joint_command", "joint_msgs/msg/JointCommand"),
            ):
                counts[topic] = 0
                def receive(raw, topic=topic):
                    counts[topic] += 1
                subscriptions.append(node.create_subscription(get_message(name), topic, receive, qos, raw=True))
        until = time.monotonic() + 6
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        rows = []
        topics = dict(node.get_topic_names_and_types())
        requested = {"/motion/control/arm_joint_command",
                     "/motion/control/pnc/arm_joint_command"}
        requested.update(name for name in topics if "arm" in name and "command" in name)
        for topic in sorted(requested):
            endpoints = []
            for endpoint in node.get_publishers_info_by_topic(topic):
                qos = endpoint.qos_profile
                endpoints.append({
                    "node_name": endpoint.node_name,
                    "node_namespace": endpoint.node_namespace,
                    "type": endpoint.topic_type,
                    "gid": list(endpoint.endpoint_gid),
                    "reliability": str(qos.reliability),
                    "durability": str(qos.durability),
                })
            rows.append({"topic": topic, "types": topics.get(topic, []),
                         "publishers": endpoints})
        print(json.dumps({"topics": rows, "raw_sample_counts": dict(counts), "output_started": False,
                          "absence_proves_exclusive_control": False}, indent=2), flush=True)
        if args.observe:
            endpoints = [endpoint for row in rows for endpoint in row["publishers"]]
            print("\nREVIEW: graph lists known endpoints only; zero samples or endpoints do not prove exclusive control.", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

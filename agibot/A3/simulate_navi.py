"""Publish a small, repeatable A3 test using Navi's normal ROS 2 wire format."""

import argparse
import json
import sys
import time
from pathlib import Path

TOPIC = "/actucore/navi/cmd"
RATE_HZ = 10
AXES = ["vx", "vy", "vz", "wx", "wy", "wz"]
SCHEMA = "motus.control/1"
FORWARD = (0.1, 0, 0, 0, 0, 0)
TURN = (0, 0, 0, 0, 0, 0.2)
STOP = (0, 0, 0, 0, 0, 0)


def command_message(seq, values, stamp_ms, obs_stamp_ms, descriptor=None):
    """Match NaviPlugin._command_message at the test rate of 10 Hz."""
    watchdog = (descriptor or {}).get("rate", {}).get("watchdog_ms", 0)
    ttl_ms = min(200, watchdog) if watchdog > 0 else 200
    command = {
        "schema": SCHEMA,
        "seq": int(seq),
        "stamp_ms": int(stamp_ms),
        "obs_stamp_ms": int(obs_stamp_ms),
        "ttl_ms": int(ttl_ms),
        "source": "mcp__actucore__navi",
        "priority": 50,
        "mode": "twist",
        "dof": 6,
        "values": [float(value) for value in values],
    }
    if seq % 50 == 1:
        command["control_interface"] = descriptor or {
            "control_interface": SCHEMA, "mode": "twist", "dof": 6,
            "joint_names": list(AXES),
        }
    return command


def _make_sample(seq, values, descriptor):
    stamp = time.time_ns() // 1_000_000
    return json.dumps(command_message(seq, values, stamp, stamp - 40, descriptor),
                      ensure_ascii=False)


def _publish(topic, descriptor, silence):
    try:
        import rclpy
        from std_msgs.msg import String
    except ImportError as exc:
        raise RuntimeError("ROS 2 and std_msgs are required for --publish; use a sourced ROS 2 shell.") from exc

    rclpy.init(args=[])
    node = rclpy.create_node("a3_navi_simulator")
    try:
        publisher = node.create_publisher(String, topic, 10)
        deadline = time.monotonic() + 5
        while publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise RuntimeError(f"No subscriber matched {topic}. Start loco_servo on this topic first.")
            rclpy.spin_once(node, timeout_sec=0.1)

        stages = [(FORWARD, 20)] if silence else [(FORWARD, 20), (TURN, 20), (STOP, 15)]
        sequence = 0
        for values, frames in stages:
            for _ in range(frames):
                sequence += 1
                publisher.publish(String(data=_make_sample(sequence, values, descriptor)))
                time.sleep(1 / RATE_HZ)
        print(f"Published {sequence} Navi-format messages to {topic}", file=sys.stderr)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--publish", action="store_true", help="Publish to ROS 2. The default prints one frame.")
    parser.add_argument("--topic", default=TOPIC, help="ROS 2 topic shared with loco_servo.")
    parser.add_argument("--descriptor", type=Path, help="JSON file containing the downstream control interface.")
    parser.add_argument("--silence", action="store_true", help="Send forward commands and end without a zero frame.")
    args = parser.parse_args()
    try:
        descriptor = json.loads(args.descriptor.read_text(encoding="utf-8")) if args.descriptor else None
        if args.publish:
            _publish(args.topic, descriptor, args.silence)
        else:
            print(_make_sample(1, FORWARD, descriptor))
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()

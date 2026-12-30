"""Read-only ROS-to-MCP observation bridge. Run one process per ROS domain."""
import argparse
import json
import threading
import time
from urllib.request import Request, urlopen

from .ros_inputs import detection_packet, frame_packet, joint_packet
from .streaming import RGB, DEPTH
from .joint_history import GROUPS


class LatestWork:
    def __init__(self):
        self.pending = {}
        self.condition = threading.Condition()
        self.closed = False
        self.replaced = 0

    def put(self, key, action, args):
        with self.condition:
            if self.closed:
                return
            self.replaced += int(key in self.pending)
            self.pending[key] = (action, args)
            self.condition.notify()

    def take(self):
        with self.condition:
            self.condition.wait_for(lambda: self.pending or self.closed)
            if self.closed:
                return None
            key = next(iter(self.pending))
            return self.pending.pop(key)

    def close(self):
        with self.condition:
            self.closed = True
            self.pending.clear()
            self.condition.notify_all()


def call(url, action, arguments):
    payload = {"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {
        "name": "vision_pick_and_drop", "arguments": {"action": action, **arguments}}}
    request = Request(url, data=json.dumps(payload).encode(), headers={"Content-Type": "application/json"})
    with urlopen(request, timeout=2) as response:
        result = json.load(response)
    if "error" in result:
        raise ValueError(str(result["error"]))
    return json.loads(result["result"]["content"][0]["text"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["vision", "joints"])
    parser.add_argument("--config", required=True, help="JSON with explicit site profile/provenance or joint mapping")
    parser.add_argument("--url", default="http://127.0.0.1:15719/mcp")
    parser.add_argument("--seconds", type=float, default=30.)
    args = parser.parse_args()
    if not 0 < args.seconds <= 300:
        parser.error("seconds must be in (0,300]")
    with open(args.config, encoding="utf-8") as source:
        config = json.load(source)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, JointState
    from std_msgs.msg import String
    work = LatestWork()
    counts = {"ok": 0, "rejected": 0, "errors": 0}
    def send():
        while True:
            item = work.take()
            if item is None:
                return
            try:
                action, payload = item
                result = call(args.url, action, payload)
                counts["ok" if result.get("ok") else "rejected"] += 1
                if action == "stream_observe":
                    print(json.dumps({k: result.get(k) for k in ("ok", "code", "image_stamp", "observation_age_ms")}), flush=True)
            except Exception as error:
                counts["errors"] += 1
                print(str(error), flush=True)
    def enqueue(key, action, convert):
        def receive(message):
            try:
                work.put(key, action, convert(message))
            except (ValueError, TypeError, KeyError) as error:
                print(str(error), flush=True)
        return receive
    rclpy.init()
    node = rclpy.create_node("a3_pick_observation_" + args.mode)
    subscriptions = []
    worker = threading.Thread(target=send, daemon=True)
    try:
        if args.mode == "vision":
            topics = config["topics"]
            for stream in (RGB, DEPTH):
                subscriptions.append(node.create_subscription(CompressedImage, topics[stream],
                    enqueue(stream, "stream_frame", lambda msg, key=stream: {"frame": frame_packet(key, msg)}), qos_profile_sensor_data))
            context = {key: config[key] for key in ("profile", "provenance", "target_label", "place_id")}
            subscriptions.append(node.create_subscription(String, topics["vop"],
                enqueue("vop", "stream_observe", lambda msg: {**context, "vop": detection_packet(msg)}), qos_profile_sensor_data))
        else:
            for name in GROUPS:
                mapping = config["groups"][name]
                subscriptions.append(node.create_subscription(JointState, mapping["topic"],
                    enqueue(name, "stream_joint", lambda msg, key=name, rules=mapping: {"joint_group": joint_packet(key, msg, rules)}), qos_profile_sensor_data))
        worker.start()
        deadline = time.monotonic() + args.seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        work.close()
        if worker.is_alive():
            worker.join(3)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print(json.dumps({**counts, "replaced": work.replaced, "hardware_commands_sent": 0}), flush=True)


if __name__ == "__main__":
    main()

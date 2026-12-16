"""Single-batch integration probe: no command publisher, one read-only RPC."""
import io
import array
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.engineering.teleop_probe import capture, wrapper_bytes


class ProbeTests(unittest.TestCase):
    def test_ros_byte_representations_preserve_identical_protobuf_payload(self):
        expected = b"\x0a\x00\xff"
        for value in (expected, bytearray(expected), array.array("B", expected),
                      [10, 0, 255], [b"\x0a", b"\x00", b"\xff"],
                      (b"\x0a\x00", b"\xff")):
            self.assertEqual(wrapper_bytes(value), expected)

    def test_invalid_octet_is_not_silently_converted_to_safe_state(self):
        with self.assertRaises(ValueError):
            wrapper_bytes([256])

    def test_probe_collects_groups_and_graph_without_writes(self):
        subscriptions, topics = [], []
        class Node:
            def __init__(self, name):
                pass
            def create_subscription(self, kind, topic, callback, qos):
                subscriptions.append((topic, callback))
                return object()
            def get_publishers_info_by_topic(self, topic):
                topics.append(topic)
                return [types.SimpleNamespace(node_name="vendor", node_namespace="/", topic_type="JointState",
                                              qos_profile=types.SimpleNamespace(reliability="BEST_EFFORT"))]
            def get_subscriptions_info_by_topic(self, topic):
                return []
            def destroy_node(self):
                pass
        def spin(node, timeout_sec):
            for topic, callback in subscriptions:
                if not topic.endswith("joint_state"):
                    continue
                callback(types.SimpleNamespace(header=types.SimpleNamespace(
                    stamp=types.SimpleNamespace(sec=1, nanosec=1), frame_id="O10Hand"),
                    name=["joint"], position=[.1], velocity=[0.], effort=[0.]))
        modules = {}
        for name, fields in {
            "rclpy": {"init": lambda: None, "shutdown": lambda: None, "spin_once": spin},
            "rclpy.node": {"Node": Node}, "rclpy.qos": {"QoSProfile": lambda **kw: kw,
                "ReliabilityPolicy": types.SimpleNamespace(BEST_EFFORT=1)},
            "sensor_msgs.msg": {"JointState": object}}.items():
            module = types.ModuleType(name)
            module.__dict__.update(fields)
            modules[name] = module
        with tempfile.TemporaryDirectory() as directory:
            profile = Path(directory)/"dds.xml"
            profile.write_text("<dds/>")
            with patch.dict(sys.modules, modules), patch("common.logsafe.install"), \
                 patch("urllib.request.urlopen", return_value=io.BytesIO(b'{"info":{"current_action":"MOTION"}}')) as rpc, \
                 patch.dict("os.environ", {}, clear=False):
                path = capture(.002, profile_path=str(profile), output_dir=directory)
            result = json.loads(path.read_text())
        self.assertTrue(result["read_only"])
        self.assertEqual(set(result["samples"]), {"arm", "waist", "hand"})
        self.assertIn("/motion/control/arm_joint_command", topics)
        self.assertEqual(rpc.call_count, 1)
        self.assertEqual(rpc.call_args[0][0].data, b"{}")
        self.assertIsNone(result["unverified"]["stop_strategy"])


if __name__ == "__main__":
    unittest.main()

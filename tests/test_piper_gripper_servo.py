"""Exercise the production card with recorded CAN calls and a fake DDS node."""

import json
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from agilex.piper.device import build_plugins
from common.vendor_runtime import DriverBundle
from test_piper_intent import IntentDriver


class GripperServoTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        config = {"data_dir": temp.name, "async_actions": False,
                  "gripper_limits_mm": [5, 40]}
        plugins = build_plugins(config, "test", None)
        self.runtime = plugins[0]
        self.runtime.factory = IntentDriver
        self.runtime.motion_enabled = True
        self.bundle = DriverBundle(plugins)
        self.addCleanup(self.bundle.stop_all)
        self.sdk = self.runtime.connected().arm
        self.sdk.gripper_enabled = True
        self.node = Mock()
        self.executor = Mock()
        self.runtime.ros2 = SimpleNamespace(ctx_core=object(), executor_core=self.executor)
        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock(return_value=self.node)),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "std_msgs.msg": SimpleNamespace(String=SimpleNamespace),
        }
        with patch.dict("sys.modules", modules):
            status = self.call("start", input_topic="/policy/gripper")
        self.assertEqual(status["control_interface"]["limits"]["upper"], [.04])
        self.assertEqual(self.sdk.calls, [])
        self.command = self.node.create_subscription.call_args.args[2]
        self.tick = self.node.create_timer.call_args.args[1]

    def call(self, action, **args):
        return self.bundle.dispatch("gripper_servo", {"action": action, **args})

    def send(self, width, seq=1, age_ms=0):
        stamp = int(time.time() * 1000) - age_ms
        self.command(SimpleNamespace(data=json.dumps({
            "schema": "motus.control/1", "mode": "joint_position", "dof": 1,
            "values": [width], "source": "policy", "seq": seq,
            "stamp_ms": stamp, "obs_stamp_ms": stamp, "ttl_ms": 200,
        })))

    def test_concurrent_joint_operation_and_lease_expiry_hold(self):
        with self.runtime.operation("arm_control", "set_joints"):
            self.send(.025)
            self.assertEqual(self.sdk.calls, [("gripper", 25000, 500, 1, 0)])
            self.sdk.width = 22  # Readback can differ from the target.
            self.tick()
            result = json.loads(self.node.create_publisher.return_value.publish.call_args.args[0].data)
            self.assertEqual(result["feedback"]["width_mm"], 22)
            self.assertEqual(result["feedback"]["effort_nm"], .5)
            with patch("agilex.piper.gripper_servo.time.monotonic",
                       return_value=time.monotonic() + 1):
                self.tick()
            self.assertEqual(self.sdk.calls[-1], ("gripper", 22000, 500, 1, 0))
            self.assertEqual(self.call("info")["state"], "holding")
            self.tick()
            self.assertEqual(len(self.sdk.calls), 2)

    def test_limits_and_stale_packets_never_reach_can(self):
        self.send(.025, age_ms=1000)
        self.send(.05, seq=2)
        self.assertEqual(self.sdk.calls, [])

    def test_lost_gripper_enable_latches_without_enabling_the_motor(self):
        self.sdk.gripper_enabled = False
        self.send(.025)
        self.assertEqual(self.call("info")["state"], "fault")
        self.sdk.gripper_enabled = True
        self.send(.025, seq=2)
        self.assertEqual(self.sdk.calls, [])

    def test_manual_conflict_and_stop_reject_late_callbacks(self):
        self.send(.025)
        with self.assertRaisesRegex(RuntimeError, "Stop gripper_servo"):
            self.bundle.dispatch("arm_control", {"action": "set_gripper_opening", "width_mm": 30})
        self.assertEqual(self.call("stop")["state"], "idle")
        self.send(.03, seq=2)
        self.tick()
        self.assertEqual(self.sdk.calls, [("gripper", 25000, 500, 1, 0)] * 2)
        self.executor.remove_node.assert_called_once_with(self.node)
        self.node.destroy_node.assert_called_once()


if __name__ == "__main__":
    unittest.main()

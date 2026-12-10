"""用 PICO 的实际消息格式验证入站校验和遥操会话释放。"""

import json
import sys
import unittest
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock


DRIVER_DIR = Path(__file__).resolve().parents[1]
for path in (DRIVER_DIR.parents[1], DRIVER_DIR):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from common.teleop_contract import COMMAND_FORMAT, COMMAND_SCHEMA, COMMAND_TOPIC, TRACKING_FRAME
from common.vendor_runtime import DriverBundle
from teleop_control import TeleopControlPlugin
from teleop_motion import INPUT_AGE_NS


class TeleopControlTest(unittest.TestCase):
    def setUp(self):
        self.now = 200_000_000
        self.sequence = 0
        self.core = Mock()
        self.motion = Mock()
        self.motion.status.return_value = {"active": False, "reason": "waiting_baseline_confirmation"}
        self.factory = Mock(return_value=self.motion)
        self.plugin = TeleopControlPlugin(
            self.core, SimpleNamespace, "a3_test", motion_factory=self.factory,
            clock_ns=lambda: self.now, clock_id="local-boot",
        )
        self.addCleanup(self.plugin.stop)
        self.bundle = DriverBundle({"teleop_control": self.plugin})

    def dispatch(self, action, **kwargs):
        return self.bundle.dispatch("teleop_control", {"action": action, **kwargs})

    def connect(self):
        return self.dispatch("start", input_topic=COMMAND_TOPIC)

    def send(self, *, callback=None, **changes):
        self.sequence += 1
        self.now += 1
        pose = {"tracked": True, "position": [0.0] * 3, "orientation_xyzw": [0., 0., 0., 1.]}
        frame = {
            "schema": COMMAND_SCHEMA, "kind": "input", "instance_id": "pico",
            "device_id": "测试头显", "connection_epoch": 1, "space_epoch": 1,
            "sequence": self.sequence, "received_monotonic_ns": self.now,
            "source_monotonic_ns": self.sequence, "clock_id": "local-boot",
            "tracking_frame": TRACKING_FRAME, "head_reference": pose,
            "left": {**pose, "grip": 0.0, "trigger": 0.0},
            "right": {**pose, "grip": 0.0, "trigger": 0.0},
        }
        frame.update(changes)
        if callback is None:
            callback = self.core.create_subscription.call_args.args[2]
        callback(SimpleNamespace(data=json.dumps(frame)))
        return self.dispatch("info")

    def test_canvas_start_requires_connection_and_creates_motion(self):
        self.bundle.start_all()
        self.factory.assert_not_called()
        card, = self.bundle.get_all_tools()
        self.assertEqual(card["type"], "actuator")
        self.assertEqual(card["topic_in"][0]["format"], COMMAND_FORMAT)
        self.assertEqual(card["topic_out"][0]["topic"], "/a3_test/teleop_control/state")
        self.assertIsNone(self.dispatch("unknown_action"))
        self.assertEqual(self.dispatch("start")["state"], "error")
        started = self.connect()
        self.assertEqual(started["state"], "ready")
        self.assertEqual(started["reason"], "waiting_input")
        self.assertFalse(started["motion"]["active"])
        self.assertEqual(started["topic_out"], card["topic_out"])
        self.assertEqual(self.dispatch("info")["state"], "running")
        self.motion.start.assert_called_once()
        self.send()
        self.motion.observe.assert_called_once()
        self.assertEqual(self.dispatch("stop")["state"], "idle")
        self.motion.stop.assert_called_once()
        self.core.destroy_subscription.assert_called_once()

    def test_invalid_clock_source_or_sequence_stops_motion_admission(self):
        self.connect()
        self.assertEqual(self.send()["reason"], "waiting_baseline_confirmation")
        for changes, reason in (
            ({"clock_id": "other-host"}, "input_clock_mismatch"),
            ({"device_id": "其他头显"}, "input_source_changed"),
            ({"sequence": 1}, "input_out_of_order"),
        ):
            with self.subTest(reason=reason):
                self.assertEqual(self.send(**changes)["reason"], reason)
        self.motion.observe.assert_called_once()
        self.assertEqual(self.motion.invalidate_input.call_count, 3)

    def test_expired_input_and_previous_session_callback_are_discarded(self):
        self.connect()
        old_callback = self.core.create_subscription.call_args.args[2]
        self.send()
        self.now += INPUT_AGE_NS + 2
        self.assertEqual(self.dispatch("info")["reason"], "input_timeout")
        self.assertEqual(self.send(received_monotonic_ns=1)["reason"], "input_stale")
        self.dispatch("stop")
        self.connect()
        self.assertEqual(self.send(callback=old_callback)["reason"], "waiting_input")
        self.motion.observe.assert_called_once()

    def test_losing_status_publisher_stops_motion(self):
        stopped = Event()
        self.motion.stop.side_effect = stopped.set
        self.core.create_publisher.return_value.publish.side_effect = RuntimeError("DDS 写入失败")
        self.connect()
        self.assertTrue(stopped.wait(1))
        self.assertEqual(self.dispatch("info")["reason"], "status_publish_failed")


if __name__ == "__main__":
    unittest.main()

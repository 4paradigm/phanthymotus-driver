"""Offline loco/feedback contracts; all robot transports are fake."""
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path[:0] = [str(ROOT), str(DRIVER)]
from device import M20MotionPlugin, M20MotionEventsPlugin, M20DevicePlugin, M20Nodes, M20ProNavigationPlugin
from loco import native_reply_state
from common.vendor_runtime import marked_strings


class Nodes:
    def __init__(self):
        self.native = Mock()
        self.native.request.side_effect = lambda t, c, items: {
            "PatrolDevice": {"Type": t, "Command": c, "Items": {"ErrorCode": 0}}}
        self.native.enabled = True
        self.chassis_lock = threading.RLock()
        self.motion_event_topic = "/robot/lynx_m20/motion_events"
        self.publish_motion_event = Mock()
        self.stop_velocity = Mock()
        self.set_native_velocity = Mock(return_value={"state": "streaming"})
        self.set_ros_velocity = Mock(return_value={"state": "streaming"})
        self.publish_motion_state = Mock(return_value={"state": "published"})
        self.publish_gait = Mock(return_value={"state": "published"})
        self._motion_command = None
        self.loco_servo = Mock()
        self.navigation_active = Mock(return_value=False)
        self.motion_feedback = Mock(return_value={"sequence": 1, "fresh": True,
                                                  "state": 1, "gait": 0x1001})
        self.pending_motion_transition = False

    def events(self):
        return [call.args[0] for call in self.publish_motion_event.call_args_list]


class LocoTests(unittest.TestCase):
    def setUp(self):
        self.nodes = Nodes()
        self.plugin = M20MotionPlugin(self.nodes)
        self.addCleanup(self.plugin.cancel_transition, "test_end")

    def test_loco_is_only_mode_owner(self):
        tool = self.plugin.get_tool()
        self.assertEqual("loco", tool["name"])
        self.assertIn("mode", tool["inputSchema"]["x-action-params"])
        self.assertNotIn("mode", M20DevicePlugin(self.nodes).get_tool()["inputSchema"]["x-action-params"])
        self.assertIsNone(M20DevicePlugin(self.nodes).dispatch("mode", {"mode": "assist"}))
        with self.assertRaises(ValueError):
            self.plugin.dispatch("mode", {"mode": "assist"})
        self.nodes.native.request.assert_not_called()
        result = self.plugin.dispatch("mode", {"mode": "assist", "confirm": True})
        self.nodes.native.request.assert_called_once_with(1101, 5, {"Mode": 2})
        self.assertFalse(result["physical_confirmed"])
        self.assertNotIn("action_id", result)

    def test_invalid_motion_does_not_pause_or_send(self):
        for v in (float("nan"), float("inf"), 2, True):
            with self.assertRaises(ValueError):
                self.plugin.dispatch("velocity", {"x": v})
        self.nodes.native.request.assert_not_called()
        self.nodes.set_native_velocity.assert_not_called()
        self.nodes.loco_servo.pause_for_explicit_command.assert_not_called()

    def test_navigation_busy_rejects_mode(self):
        self.nodes.navigation_active.return_value = True
        r = self.plugin.dispatch("mode", {"mode": "normal", "confirm": True})
        self.assertEqual("error", r["state"])
        self.nodes.native.request.assert_not_called()

    def test_explicit_error_is_not_acceptance(self):
        self.nodes.native.request.side_effect = None
        self.nodes.native.request.return_value = {"PatrolDevice": {"Type": 2, "Command": 22,
                                            "Items": {"ErrorCode": 57347}}}
        r = self.plugin.dispatch("stand", {})
        self.assertEqual("error", r["state"])
        self.assertNotIn("action_id", r)
        self.assertNotIn("motion_request_accepted", self.nodes.events())

    def test_new_feedback_and_response_gate(self):
        with patch("loco.acp_notify") as notify:
            r = self.plugin.dispatch("stand", {})
            action_id = r["action_id"]
            self.assertEqual([action_id], marked_strings(r))
            self.assertFalse(r["physical_confirmed"])
            self.nodes.motion_feedback.return_value = {"sequence": 1, "fresh": True, "state": 17}
            time.sleep(0.12)
            notify.assert_not_called()
            self.nodes.motion_feedback.return_value = {"sequence": 2, "fresh": True, "state": 17}
            time.sleep(0.12)
            notify.assert_not_called()
            self.plugin.response_sent(action_id)
            deadline = time.monotonic() + 1
            while not notify.called and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual((action_id, "completed"), notify.call_args.args[:2])
            self.assertTrue(notify.call_args.args[2]["feedback_confirmed"])
            self.assertFalse(notify.call_args.args[2]["physical_confirmed"])
            self.assertIn("motion_action_completed", self.nodes.events())

    def test_cancelled_ros_stand_cannot_publish_late_rl(self):
        with patch("loco.acp_notify") as notify:
            r = self.plugin.dispatch("stand", {"transport": "ros2"})
            self.plugin.response_sent(r["action_id"])
            self.plugin.dispatch("stopmotion", {})
            self.nodes.motion_feedback.return_value = {"sequence": 2, "fresh": True, "state": 1}
            time.sleep(0.2)
            self.assertEqual([1], [c.args[0] for c in self.nodes.publish_motion_state.call_args_list])
            self.assertTrue(any(c.args[1] == "cancelled" for c in notify.call_args_list))

    def test_event_card_lifecycle_is_read_only(self):
        plugin = M20MotionEventsPlugin(self.nodes)
        info = plugin.dispatch("info", {})
        self.assertEqual(plugin.get_tool()["topic_out"], info["topic_out"])
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
        self.assertEqual("idle", plugin.dispatch("info", {})["state"])
        self.assertEqual("ready", plugin.dispatch("start", {})["state"])
        self.assertEqual("running", plugin.dispatch("info", {})["state"])
        self.nodes.stop_velocity.assert_not_called()

    def test_reply_unknown_is_not_protocol_acceptance(self):
        def reply(items):
            return {"PatrolDevice": {"Type": 1101, "Command": 5, "Items": items}}
        self.assertEqual("reply_received", native_reply_state(reply({}), 1101, 5))
        self.assertEqual("accepted", native_reply_state(reply({"ErrorCode": 0}), 1101, 5))
        for items in ({"ErrorCode": 57347}, {"ErrorCode": 0, "Ret": 3}, {"Error": "unsupported"}):
            self.assertEqual("error", native_reply_state(reply(items), 1101, 5))
        self.assertEqual("error", native_reply_state({"state": "disabled"}, 1101, 5))

    def test_stale_feedback_cannot_complete_transition(self):
        with patch("loco.acp_notify") as notify, patch("loco.FEEDBACK_TIMEOUT", 0.15):
            r = self.plugin.dispatch("gait", {"gait": "basic"})
            self.plugin.response_sent(r["action_id"])
            self.nodes.motion_feedback.return_value = {"sequence": 9, "fresh": False, "gait": 0x1001}
            deadline = time.monotonic() + 1
            while not notify.called and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual("error", notify.call_args.args[1])
            self.assertEqual("feedback_timeout", notify.call_args.args[2]["reason"])

    def test_feedback_age_and_sequence_use_shared_cache(self):
        nodes = object.__new__(M20Nodes)
        nodes.lock = threading.Lock()
        nodes.values = {"motion_info": {"data": {"motion_state": {"state": 17},
                                                 "gait_state": {"gait": 0x1001}}}}
        nodes._motion_sample_seq = 6
        nodes._motion_received_at = time.monotonic() - 2
        self.assertEqual(6, nodes.motion_feedback()["sequence"])
        self.assertIsNone(nodes.motion_summary()["state"])
        nodes._motion_received_at = time.monotonic()
        self.assertEqual(17, nodes.motion_summary()["state"])

    def test_stop_failure_never_leaves_active_stream(self):
        nodes = object.__new__(M20Nodes)
        nodes._motion_condition = threading.Condition()
        nodes._motion_command = {"motion": {"request_id": "fixture"}, "command": 21, "transport": "native"}
        nodes._active_motion = nodes._motion_command["motion"]
        nodes._stop_stream_locked = Mock(side_effect=OSError("fixture"))
        nodes.publish_motion_event = Mock()
        with self.assertRaises(OSError):
            nodes.stop_velocity()
        self.assertIsNone(nodes._motion_command)
        self.assertIsNone(nodes._active_motion)
        self.assertEqual("motion_command_failed", nodes.publish_motion_event.call_args.args[0])

    def test_navigation_reservation_releases_only_after_explicit_ack(self):
        nodes = self.nodes
        nodes._navigation_at = None
        nodes.mark_navigation = lambda active=True: M20Nodes.mark_navigation(nodes, active)
        nodes.navigation_active = lambda: M20Nodes.navigation_active(nodes)
        nodes.loco_plugin = self.plugin
        nav = M20ProNavigationPlugin(nodes)
        nav.dispatch("goal", {"x": 1, "y": 2, "yaw": 0})
        self.assertTrue(nodes.navigation_active())
        nodes._navigation_at -= 100000
        self.assertTrue(nodes.navigation_active())
        nodes.native.request.side_effect = lambda t, c: {"PatrolDevice": {"Type": t, "Command": c, "Items": {}}}
        nav.dispatch("cancel", {})
        self.assertTrue(nodes.navigation_active())
        nodes.native.request.side_effect = lambda t, c: {"PatrolDevice": {"Type": t, "Command": c, "Items": {"ErrorCode": 0}}}
        nav.dispatch("cancel", {})
        self.assertFalse(nodes.navigation_active())


if __name__ == "__main__":
    unittest.main()

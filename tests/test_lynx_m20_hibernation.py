"""Offline unit tests for the Lynx M20 `hibernation` actuator card."""

from __future__ import annotations

import importlib.util
import sys
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import Mock, call, patch

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
for entry in (str(ROOT), str(DRIVER)):
    if entry not in sys.path:
        sys.path.insert(0, entry)

from common.vendor_runtime import DriverBundle


def _load_device():
    existing = sys.modules.get("lynx_m20_contract")
    if existing is not None:
        return existing
    spec = importlib.util.spec_from_file_location("lynx_m20_contract", DRIVER / "device.py")
    module = importlib.util.module_from_spec(spec)
    assert spec and spec.loader
    sys.modules["lynx_m20_contract"] = module
    spec.loader.exec_module(module)
    return module


device = _load_device()


def reply(items):
    return {"PatrolDevice": {"Items": items}}


class HibernateCardTests(unittest.TestCase):
    def setUp(self):
        self.native = Mock(enabled=True)
        self.native.read_report.return_value = reply({"ControlUsageMode": 0})
        self.motion = {"state": 4, "age_s": 0.1, "vel_x": 0.0, "vel_y": 0.0, "vel_yaw": 0.0}
        self.nodes = Mock(native=self.native, is_pro=False,
                          chassis_command_lock=threading.Lock(), sleep_interlock=False)
        self.nodes.run_motion.side_effect = lambda command, *args: device.M20Nodes.run_motion(self.nodes, command, *args)
        self.nodes.motion_active.return_value = False
        self.nodes.motion_summary.side_effect = lambda: self.motion.copy()
        self.plugin = device.M20HibernatePlugin(self.nodes)
        self.bundle = DriverBundle([self.plugin])

    def call(self, action, **args):
        return self.bundle.dispatch("hibernation", {"action": action, **args})

    def test_canvas_contract_and_read_only_actions(self):
        card, = self.bundle.get_all_tools()
        schema = card["inputSchema"]
        self.assertEqual(("hibernation", "actuator"), (card["name"], card["type"]))
        self.assertEqual(["action"], schema["required"])
        self.assertEqual(["check", "hibernate", "wake"], schema["properties"]["action"]["enum"])
        self.assertEqual(["Check sleep readiness", "Enter hibernation", "Wake robot"],
                         [choice["title"] for choice in schema["properties"]["action"]["oneOf"]])
        self.assertEqual("check", schema["properties"]["action"]["default"])
        self.assertEqual({"action", "confirm"}, set(schema["properties"]))
        confirm = schema["properties"]["confirm"]
        self.assertEqual("boolean", confirm["type"])
        self.assertIs(False, confirm["default"])
        self.assertEqual([False, True], confirm["enum"])
        self.assertEqual([False, True], [choice["const"] for choice in confirm["oneOf"]])
        self.assertEqual(["Do not execute (false)", "Confirm (true)"],
                         [choice["title"] for choice in confirm["oneOf"]])
        self.assertEqual([], schema["x-action-params"]["check"]["params"])
        self.assertEqual(["confirm"], schema["x-action-params"]["hibernate"]["params"])
        self.assertEqual(["confirm"], schema["x-action-params"]["wake"]["params"])
        self.assertEqual(["confirm"], schema["x-action-params"]["hibernate"]["required"])
        self.assertEqual(["confirm"], schema["x-action-params"]["wake"]["required"])
        self.assertIs(True, schema["x-is-dangerous"])
        self.assertEqual("base", schema["x-resource"])
        self.assertEqual({"state": "ready"}, self.call("start"))
        self.assertEqual({"state": "idle"}, self.call("stop"))
        self.assertTrue(self.call("check")["sleep_ready"])
        self.assertTrue(self.call("info")["sleep_ready"])
        for action in ("sleep_status", "sleep", "mode", "lights", "auto_sleep"):
            with self.subTest(action=action), self.assertRaises(ValueError):
                self.call(action)
        with self.assertRaises(ValueError):
            self.bundle.dispatch("hibernation", {})
        self.native.request.assert_not_called()

    def test_explicit_confirmation_is_required(self):
        for action in ("hibernate", "wake"):
            for confirm in (None, False, 1, "true"):
                with self.subTest(action=action, confirm=confirm):
                    self.assertEqual("confirmation_required", self.call(action, confirm=confirm)["state"])
        self.native.request.assert_not_called()

    def test_preflight_uses_measured_motion_feedback_and_reported_mode(self):
        for key, value, reason in (
            ("state", 17, "fresh_lying_feedback_required"),
            ("age_s", 4, "fresh_lying_feedback_required"),
            ("vel_x", 0.2, "robot_moving"),
            ("vel_y", float("nan"), "invalid_velocity"),
            ("vel_yaw", 0.06, "robot_moving"),
        ):
            with self.subTest(key=key, value=value), patch.dict(self.motion, {key: value}):
                self.assertIn(reason, self.call("check")["sleep_blockers"])
                self.assertEqual(reason, self.call("hibernate", confirm=True)["reason"])
        self.nodes.motion_active.return_value = True
        self.assertEqual("chassis_motion_active", self.call("hibernate", confirm=True)["reason"])
        self.nodes.motion_active.return_value = False
        self.native.read_report.return_value = reply({"BasicStatus": {"ControlUsageMode": 1}})
        self.assertEqual("navigation_mode_active", self.call("hibernate", confirm=True)["reason"])
        self.native.read_report.return_value = None
        self.assertFalse(self.call("check")["sleep_ready"])
        self.assertEqual("mode_unconfirmed", self.call("hibernate", confirm=True)["reason"])
        self.native.read_report.return_value = reply({"ControlUsageMode": 2})
        self.assertTrue(self.call("check")["sleep_ready"])
        self.motion["age_s"] = 4
        self.assertEqual("fresh_lying_feedback_required", self.call("hibernate", confirm=True)["reason"])
        self.assertGreaterEqual(self.native.request.call_count, 2)

    def test_pro_checks_idle_navigation_and_rechecks_freshness(self):
        self.nodes.is_pro = True
        self.native.request.return_value = reply({"ErrorCode": 0, "Status": 1})
        check = self.call("check")
        self.assertFalse(check["sleep_ready"])
        self.assertEqual(["navigation_not_idle"], check["sleep_blockers"])
        self.native.request.assert_called_once_with(1007, 1, None)
        self.native.request.reset_mock()
        self.assertEqual("navigation_not_idle", self.call("hibernate", confirm=True)["reason"])
        self.native.request.assert_called_once_with(1007, 1, None)
        self.native.request.reset_mock()

        def idle_after_motion_ages(*_):
            self.motion["age_s"] = 4
            return reply({"ErrorCode": "0x2302", "Status": 4})

        self.native.request.side_effect = idle_after_motion_ages
        self.assertEqual("fresh_lying_feedback_required", self.call("hibernate", confirm=True)["reason"])
        self.native.request.assert_called_once_with(1007, 1, None)

    def test_native_payloads_and_internal_readback(self):
        for action, target, observed in (
            ("hibernate", {"Sleep": True}, {"Sleep": 1}),
            ("wake", {"Sleep": False}, {"Sleep": 0}),
        ):
            with self.subTest(action=action):
                self.native.request.reset_mock()
                self.native.request.side_effect = [
                    reply({"ErrorCode": 0}), reply({"Code": "0x0000", **observed}),
                ]
                result = self.call(action, confirm=True)
                self.assertEqual(("confirmed", "acknowledged", True),
                                 (result["state"], result["write_state"], result["physical_state_confirmed"]))
                self.assertEqual([call(1101, 6, target), call(1101, 7, None)], self.native.request.call_args_list)

    def test_unconfirmed_hibernation_requires_verified_wake(self):
        # A single read is enough to exercise the non-matching reply branches.
        self.plugin.CONFIRM_WAIT_S = 0
        motion = device.M20MotionPlugin(self.nodes)
        nav = device.M20ProNavigationPlugin(self.nodes)
        goal = {"x": 1, "y": 2, "yaw": 0}
        self.native.request.side_effect = [TimeoutError(), reply({"Sleep": False})]
        result = self.call("hibernate", confirm=True)
        self.assertEqual(("unconfirmed", False), (result["state"], result["physical_state_confirmed"]))

        for bad_status in (
            reply({"Sleep": True}),
            reply({"Sleep": False, "Code": 1}),
            reply({"Sleep": False, "ErrorCode": 7}),
            reply({"Sleep": "false"}),
            {"PatrolDevice": "invalid", "reason": "missing_result"},
            TimeoutError(),
        ):
            with self.subTest(status=bad_status):
                self.native.request.side_effect = [reply({"ErrorCode": 0}), bad_status]
                self.assertFalse(self.call("wake", confirm=True)["physical_state_confirmed"])
                self.assertEqual("sleep_not_cleared", motion.dispatch("axis", {})["reason"])
                self.assertEqual("sleep_not_cleared", nav.dispatch("goal", goal)["reason"])

        self.native.request.side_effect = None
        self.native.request.return_value = reply({"ErrorCode": 0})
        motion.dispatch("stopmotion", {})
        self.nodes.stop_velocity.assert_called_once_with(reason="command")
        motion.dispatch("soft_estop", {})
        self.native.request.assert_called_with(2, 22, {"MotionParam": 2})
        nav.dispatch("cancel", {})
        self.native.request.assert_called_with(1004, 1)

        self.native.request.side_effect = [reply({"ErrorCode": 0}), reply({"Sleep": False}), {}]
        self.assertEqual("confirmed", self.call("wake", confirm=True)["state"])
        nav.dispatch("goal", goal)
        self.assertEqual((1003, 1), self.native.request.call_args.args[:2])

    def test_wake_refreshes_mode_feedback_before_hibernating(self):
        native = device.BasicServerClient({})
        native._remember({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"ControlUsageMode": 1}}})
        native.request = Mock(side_effect=[reply({"ErrorCode": 0}), reply({"Sleep": False}), None])
        self.nodes.native = native
        self.assertEqual("navigation", self.call("check")["actual_mode"])
        self.assertEqual("confirmed", self.call("wake", confirm=True)["state"])
        self.assertEqual("mode_unconfirmed", self.call("hibernate", confirm=True)["reason"])
        native._remember({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"ControlUsageMode": 0}}})
        self.assertTrue(self.call("check")["sleep_ready"])

    def test_rejected_commands_do_not_start_readback_or_latch_motion(self):
        self.native.request.return_value = reply({"ErrorCode": 9})
        self.assertEqual("rejected", self.call("hibernate", confirm=True)["state"])
        self.native.request.assert_called_once_with(1101, 6, {"Sleep": True})
        self.assertEqual("moved", self.nodes.run_motion(lambda: "moved"))

    def test_motion_and_sleep_writes_do_not_queue_during_a_write(self):
        entered, release = threading.Event(), threading.Event()

        def request(_, command, items=None):
            if command == 6:
                entered.set()
                self.assertTrue(release.wait(2))
                return reply({"ErrorCode": 0})
            return reply({"Sleep": True})

        self.native.request.side_effect = request
        with ThreadPoolExecutor(max_workers=1) as pool:
            task = pool.submit(self.call, "hibernate", confirm=True)
            try:
                self.assertTrue(entered.wait(2))
                self.assertEqual("chassis_busy", self.call("wake", confirm=True)["reason"])
                self.assertEqual("chassis_busy", self.nodes.run_motion(Mock())["reason"])
                self.assertFalse(self.call("check")["sleep_ready"])
                self.assertEqual("idle", self.call("stop")["state"])
            finally:
                release.set()
            self.assertEqual("confirmed", task.result()["state"])

    def test_readback_retries_without_resending_write(self):
        self.native.request.side_effect = [
            reply({"ErrorCode": 0}), reply({"Sleep": True}), reply({"Sleep": False}),
        ]
        clock = [0.0]

        def advance(seconds):
            clock[0] += seconds

        with (patch.object(time, "monotonic", side_effect=lambda: clock[0]),
              patch.object(time, "sleep", side_effect=advance)):
            self.assertEqual("confirmed", self.call("wake", confirm=True)["state"])
        self.assertEqual([call(1101, 6, {"Sleep": False}), call(1101, 7, None), call(1101, 7, None)],
                         self.native.request.call_args_list)

        self.native.request.side_effect = lambda _, cmd, items: reply(
            {"ErrorCode": 0} if cmd == 6 else {"Sleep": True}
        )
        with (patch.object(time, "monotonic", side_effect=lambda: clock[0]),
              patch.object(time, "sleep", side_effect=advance)):
            started = clock[0]
            result = self.call("wake", confirm=True)
        self.assertEqual(5.0, clock[0] - started)
        self.assertTrue(result["confirmation_timed_out"])
        self.assertFalse(result["physical_state_confirmed"])
        self.assertEqual("moved", self.nodes.run_motion(lambda: "moved"))

    def test_wake_on_awake_robot_does_not_latch_interlock(self):
        self.plugin.CONFIRM_WAIT_S = 0
        self.native.request.side_effect = [reply({"ErrorCode": 0}), TimeoutError()]
        result = self.call("wake", confirm=True)
        self.assertFalse(result["physical_state_confirmed"])
        self.assertFalse(self.nodes.sleep_interlock)
        self.assertEqual("moved", self.nodes.run_motion(lambda: "moved"))

    def test_ros_stand_transition_starts_after_releasing_the_interlock(self):
        self.nodes.motion_summary.return_value = {"state": 1}
        self.nodes.motion_summary.side_effect = None
        self.nodes.publish_motion_state.side_effect = lambda state: {"motion_state": state}
        motion = device.M20MotionPlugin(self.nodes)
        with patch.object(device.threading, "Thread", side_effect=lambda target, daemon: Mock(start=target)):
            motion.dispatch("stand", {"transport": "ros2"})
        self.assertEqual([call(1), call(17)], self.nodes.publish_motion_state.call_args_list)

    def test_read_only_pro_check_does_not_hold_the_motion_lock(self):
        self.nodes.is_pro = True
        entered, release = threading.Event(), threading.Event()

        def request(*_):
            entered.set()
            self.assertTrue(release.wait(2))
            return reply({"ErrorCode": 0, "Status": 0})

        self.native.request.side_effect = request
        with ThreadPoolExecutor(max_workers=1) as pool:
            task = pool.submit(self.call, "check")
            try:
                self.assertTrue(entered.wait(2))
                self.assertEqual("moved", self.nodes.run_motion(lambda: "moved"))
            finally:
                release.set()
            self.assertTrue(task.result()["sleep_ready"])


if __name__ == "__main__":
    unittest.main()

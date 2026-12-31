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
                          chassis_command_lock=threading.Lock(), sleep_interlock=False,
                          sleep_state_known=True)
        self.nodes.run_motion.side_effect = lambda *args, **kwargs: device.M20Nodes.run_motion(
            self.nodes, *args, **kwargs,
        )
        self.nodes.refresh_sleep_interlock.side_effect = lambda: device.M20Nodes.refresh_sleep_interlock(
            self.nodes,
        )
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
        self.assertEqual(["hibernate", "wake"], schema["properties"]["action"]["enum"])
        self.assertEqual(["Enter hibernation", "Wake robot"],
                         [choice["title"] for choice in schema["properties"]["action"]["oneOf"]])
        self.assertEqual("hibernate", schema["properties"]["action"]["default"])
        self.assertEqual({"action"}, set(schema["properties"]))
        self.assertEqual([], schema["x-action-params"]["hibernate"]["params"])
        self.assertEqual([], schema["x-action-params"]["wake"]["params"])
        self.assertIs(True, schema["x-is-dangerous"])
        self.assertEqual("base", schema["x-resource"])
        self.assertEqual({"state": "ready"}, self.call("start"))
        self.assertEqual({"state": "idle"}, self.call("stop"))
        self.native.read_report.return_value = None
        self.assertEqual({"state": "ready"}, self.call("info"))
        for action in ("check", "sleep_status", "sleep", "mode", "lights", "auto_sleep"):
            with self.subTest(action=action), self.assertRaises(ValueError):
                self.call(action)
        with self.assertRaises(ValueError):
            self.bundle.dispatch("hibernation", {})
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
                result = self.call("hibernate")
                self.assertEqual("precondition_failed", result["state"])
                self.assertEqual(reason, result["reason"])
                self.assertIn(reason, result["sleep_blockers"])
                self.assertTrue(result["message"])
        self.nodes.motion_active.return_value = True
        self.assertEqual("chassis_motion_active", self.call("hibernate")["reason"])
        self.nodes.motion_active.return_value = False
        self.native.read_report.return_value = reply({"BasicStatus": {"ControlUsageMode": 1}})
        self.assertEqual("navigation_mode_active", self.call("hibernate")["reason"])
        self.native.read_report.return_value = None
        self.assertFalse(self.plugin._check()["sleep_ready"])
        self.assertEqual("mode_unconfirmed", self.call("hibernate")["reason"])
        self.native.read_report.return_value = reply({"ControlUsageMode": 2})
        self.assertTrue(self.plugin._check()["sleep_ready"])
        self.motion["age_s"] = 4
        self.assertEqual("fresh_lying_feedback_required", self.call("hibernate")["reason"])
        self.assertEqual([call(1002, 6, None), call(1002, 6, None)], self.native.request.call_args_list)

    def test_pro_checks_idle_navigation_and_rechecks_freshness(self):
        self.nodes.is_pro = True
        self.native.request.return_value = reply({"ErrorCode": 0, "Status": 1})
        check = self.plugin._preflight()
        self.assertFalse(check["sleep_ready"])
        self.assertEqual(["navigation_not_idle"], check["sleep_blockers"])
        self.native.request.assert_called_once_with(1007, 1, None)
        self.native.request.reset_mock()
        self.assertEqual("navigation_not_idle", self.call("hibernate")["reason"])
        self.native.request.assert_called_once_with(1007, 1, None)
        self.native.request.reset_mock()

        def idle_after_motion_ages(*_):
            self.motion["age_s"] = 4
            return reply({"ErrorCode": "0x2302", "Status": 4})

        self.native.request.side_effect = idle_after_motion_ages
        self.assertEqual("fresh_lying_feedback_required", self.call("hibernate")["reason"])
        self.native.request.assert_called_once_with(1007, 1, None)

    def test_mode_fallback_cannot_authorize_sleep_with_expired_motion(self):
        self.nodes.is_pro = True
        self.native.read_report.return_value = None

        def request(_, command, items=None):
            if command == 1:
                return reply({"ErrorCode": 0, "Status": 0})
            if self.native.request.call_count == 3:
                self.motion["age_s"] = 4
            return reply({"ControlUsageMode": 0})

        self.native.request.side_effect = request
        result = self.call("hibernate")
        self.assertEqual("fresh_lying_feedback_required", result["reason"])
        self.assertEqual([call(1002, 6, None), call(1007, 1, None), call(1002, 6, None)],
                         self.native.request.call_args_list)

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
                result = self.call(action)
                self.assertEqual({"state": "success", "action": action, "sleep": target["Sleep"],
                                  "physical_state_confirmed": True}, result)
                self.assertEqual([call(1101, 6, target), call(1101, 7, None)], self.native.request.call_args_list)

    def test_unconfirmed_hibernation_requires_verified_wake(self):
        # A single read is enough to exercise the non-matching reply branches.
        self.plugin.CONFIRM_WAIT_S = 0
        motion = device.M20MotionPlugin(self.nodes)
        nav = device.M20ProNavigationPlugin(self.nodes)
        goal = {"x": 1, "y": 2, "yaw": 0}
        self.native.request.side_effect = [TimeoutError(), reply({"Sleep": False})]
        result = self.call("hibernate")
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
                self.native.request.side_effect = [
                    reply({"ErrorCode": 0}), bad_status,
                    reply({"Code": "0x0000", "Sleep": True}),
                    reply({"Code": "0x0000", "Sleep": True}),
                ]
                self.assertFalse(self.call("wake")["physical_state_confirmed"])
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
        self.assertEqual("success", self.call("wake")["state"])
        nav.dispatch("goal", goal)
        self.assertEqual((1003, 1), self.native.request.call_args.args[:2])

    def test_wake_refreshes_mode_feedback_before_hibernating(self):
        native = device.BasicServerClient({})
        native._remember({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"ControlUsageMode": 1}}})
        native.request = Mock(side_effect=[reply({"ErrorCode": 0}), reply({"Sleep": False}), None])
        self.nodes.native = native
        self.assertEqual("navigation", self.plugin._check()["actual_mode"])
        self.assertEqual("success", self.call("wake")["state"])
        self.assertEqual("mode_unconfirmed", self.call("hibernate")["reason"])
        native._remember({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"ControlUsageMode": 0}}})
        self.assertTrue(self.plugin._check()["sleep_ready"])

    def test_rejected_commands_do_not_start_readback_or_latch_motion(self):
        self.native.request.return_value = reply({"ErrorCode": 9})
        self.assertEqual("rejected", self.call("hibernate")["state"])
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
            task = pool.submit(self.call, "hibernate")
            try:
                self.assertTrue(entered.wait(2))
                self.assertEqual("chassis_busy", self.call("wake")["reason"])
                self.assertEqual("chassis_busy", self.nodes.run_motion(Mock())["reason"])
                self.assertFalse(self.plugin._check()["sleep_ready"])
                self.assertEqual("idle", self.call("stop")["state"])
            finally:
                release.set()
            self.assertEqual("success", task.result()["state"])

    def test_readback_retries_without_resending_write(self):
        self.native.request.side_effect = [
            reply({"ErrorCode": 0}), reply({"Sleep": True}), reply({"Sleep": False}),
        ]
        clock = [0.0]

        def advance(seconds):
            clock[0] += seconds

        with (patch.object(time, "monotonic", side_effect=lambda: clock[0]),
              patch.object(time, "sleep", side_effect=advance)):
            self.assertEqual("success", self.call("wake")["state"])
        self.assertEqual([call(1101, 6, {"Sleep": False}), call(1101, 7, None), call(1101, 7, None)],
                         self.native.request.call_args_list)

        self.native.request.side_effect = lambda _, cmd, items: reply(
            {"ErrorCode": 0} if cmd == 6 else {"Sleep": True}
        )
        with (patch.object(time, "monotonic", side_effect=lambda: clock[0]),
              patch.object(time, "sleep", side_effect=advance)):
            started = clock[0]
            result = self.call("wake")
        self.assertEqual(2.0, clock[0] - started)
        self.assertTrue(result["confirmation_timed_out"])
        self.assertEqual(("unconfirmed", "sleep_state_mismatch"), (result["state"], result["reason"]))
        self.assertFalse(result["physical_state_confirmed"])
        self.assertEqual("moved", self.nodes.run_motion(lambda: "moved"))

    def test_wake_on_awake_robot_does_not_latch_interlock(self):
        self.plugin.CONFIRM_WAIT_S = 0
        self.native.request.side_effect = [reply({"ErrorCode": 0}), TimeoutError()]
        result = self.call("wake")
        self.assertEqual(("unconfirmed", "reply_timeout"), (result["state"], result["reason"]))
        self.assertFalse(result["physical_state_confirmed"])
        self.assertFalse(self.nodes.sleep_interlock)
        self.assertEqual("moved", self.nodes.run_motion(lambda: "moved"))

    def test_first_base_command_rederives_sleep_state_after_restart(self):
        self.nodes.sleep_state_known = False
        self.native.request.return_value = reply({"Code": "0x0000", "Sleep": False})
        self.assertEqual("moved", self.nodes.run_motion(lambda: "moved"))
        self.native.request.assert_called_once_with(1101, 7, None)

        self.native.request.reset_mock()
        self.nodes.sleep_state_known = False
        self.native.request.return_value = reply({"Code": "0x0000", "Sleep": True})
        blocked = self.nodes.run_motion(lambda: "moved")
        self.assertEqual("sleep_not_cleared", blocked["reason"])
        self.assertTrue(self.nodes.sleep_interlock)
        self.native.request.assert_called_once_with(1101, 7, None)

    def test_ros_stand_transition_starts_after_releasing_the_interlock(self):
        self.nodes.motion_summary.return_value = {"state": 1}
        self.nodes.motion_summary.side_effect = None
        self.nodes.publish_motion_state.side_effect = lambda state: {"motion_state": state}
        motion = device.M20MotionPlugin(self.nodes)
        with patch.object(device.threading, "Thread", side_effect=lambda target, daemon: Mock(start=target)):
            motion.dispatch("stand", {"transport": "ros2"})
        self.assertEqual([call(1), call(17)], self.nodes.publish_motion_state.call_args_list)

    def test_blocked_ros_stand_transition_reports_failure(self):
        self.motion["state"] = 1
        with self.nodes.chassis_command_lock:
            device.M20MotionPlugin(self.nodes)._enter_rl()
        self.nodes.publish_motion_state.assert_not_called()
        self.nodes.publish_motion_event.assert_called_once_with(
            "motion_command_failed", action="stand", transport="ros2", error="chassis_busy",
        )

    def test_paused_patrol_does_not_capture_independent_navigation_cancel(self):
        patrol = self.nodes.patrol = Mock(cancel_navigation=Mock(side_effect=lambda cancel_native: cancel_native()))
        nav = device.M20ProNavigationPlugin(self.nodes)
        self.assertEqual("cancel", nav.get_tool()["inputSchema"]["x-hooks"]["on_interrupt_m20_navigation"]["action"])
        motion = device.M20MotionPlugin(self.nodes)
        self.assertEqual("soft_estop", motion.get_tool()["inputSchema"]["x-hooks"]["on_interrupt_m20_estop"]["action"])
        nav.dispatch("cancel", {})
        self.native.request.assert_called_once_with(1004, 1)
        patrol.dispatch.assert_not_called()

    def test_navigation_cancel_delegates_to_active_patrol(self):
        patrol = self.nodes.patrol = Mock(active=Mock(return_value=True), lock=threading.RLock())
        result = device.M20ProNavigationPlugin(self.nodes).dispatch("cancel", {})
        patrol.cancel_navigation.assert_called_once()
        self.assertIs(result, patrol.cancel_navigation.return_value)
        self.native.request.assert_not_called()

    def test_motion_estop_signals_patrol_before_native_request(self):
        stopped = threading.Event()
        self.nodes.patrol = device.PatrolControl(threading.RLock(), lambda: True, stopped.set, Mock())
        self.native.request.side_effect = lambda *args: self.assertTrue(stopped.is_set())
        device.M20MotionPlugin(self.nodes).dispatch("soft_estop", {})
        self.native.request.assert_called_once_with(2, 22, {"MotionParam": 2})
        self.assertTrue(stopped.is_set())

    def test_active_patrol_blocks_hibernate_and_delayed_chassis_motion(self):
        self.nodes.patrol = Mock(active=Mock(return_value=True), lock=threading.RLock())
        result = self.call("hibernate")
        self.assertEqual("patrol_active", result["reason"])
        self.assertFalse(result["sleep_ready"])
        self.assertFalse(result["physical_state_confirmed"])
        command = Mock()
        self.assertEqual("patrol_active", self.nodes.run_motion(command)["reason"])
        self.native.request.assert_not_called()
        command.assert_not_called()

    def test_sleep_interlock_blocks_docking_but_allows_reset_and_lights(self):
        self.nodes.sleep_interlock = True
        self.native.request.return_value = reply({"ErrorCode": 0})
        charging = device.M20ChargePlugin(self.nodes)
        for action in ("start_charging", "stop_charging"):
            self.assertEqual("sleep_not_cleared", charging.dispatch(action, {})["reason"])
        self.assertEqual([
            call(1101, 7, None),
            call(1101, 7, None),
        ], self.native.request.call_args_list)
        self.native.request.reset_mock()
        charging.dispatch("reset", {})
        self.native.request.assert_called_once_with(2, 24, {"Charge": 2})
        self.assertTrue(self.nodes.sleep_interlock)
        with self.nodes.chassis_command_lock:
            self.assertEqual("chassis_busy", charging.dispatch("reset", {})["reason"])
        self.native.request.reset_mock()
        lights = device.M20LightsPlugin(self.nodes)
        result = lights.dispatch("lights", {"front": "off", "rear": "off"})
        self.assertEqual("acknowledged", result["state"])
        self.native.request.assert_called_once_with(1101, 2, {"Front": 0, "Back": 0})


if __name__ == "__main__":
    unittest.main()

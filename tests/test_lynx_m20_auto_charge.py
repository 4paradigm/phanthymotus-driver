import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from deep_robotics.lynx_m20.auto_charge import AutoCharge


class TestDirectDock(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.report_time = self.now
        self.basic = dict(Version="PRO", MotionState=17, HES=0, Sleep=0,
                          ControlUsageMode=0, Charge=0)
        self.nav = 0
        self.nodes = SimpleNamespace(native=Mock(), _motion_command=None, _active_motion=None)
        self.nodes.native.report.side_effect = self.report
        self.nodes.native.request.side_effect = lambda typ, cmd, items: {
            "PatrolDevice": {"Type": typ, "Command": cmd, "Items": {"ErrorCode": 0}}}
        self.card = AutoCharge(self.nodes, {"enabled": True, "current_sign": 1},
                               "test", clock=lambda: self.now)
        self.card.ready = True

    def report(self, typ, cmd):
        items = ({"BasicStatus": dict(self.basic)} if cmd == 6 else
                 {"NavStatus": {"Status": self.nav},
                  "LocationStatus": {"Location": 1, "Confidence": 0}})
        return self.report_time, {"PatrolDevice": {"Type": typ, "Command": cmd, "Items": items}}

    def dock(self, **kwargs):
        return self.card.dispatch("dock", {"confirm_at_dock": True, **kwargs})

    def update(self, charge):
        self.now += 1
        self.report_time = self.now
        self.basic["Charge"] = charge
        self.card.tick()

    def test_direct_does_not_need_map_pose(self):
        result = self.dock()
        self.assertEqual((result["mode"], result["phase"]), ("direct", "docking"))
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 1})
        self.update(1)
        self.update(2)
        self.assertEqual(self.card.phase, "verifying")
        self.card.sample = self.now, [2.0, -0.3]
        self.card.tick()
        self.assertEqual(self.card.phase, "charging")
        self.nodes.native.request.assert_called_once()

    def test_canvas_only_offers_dock_and_cancel_without_parameters(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(list(schema["properties"]), ["action"])
        self.assertEqual(schema["properties"]["action"]["enum"], ["dock", "cancel"])
        self.assertEqual({k: v["params"] for k, v in schema["x-action-params"].items()},
                         {"dock": [], "cancel": []})
        self.assertEqual(self.card.dispatch("status", {})["phase"], "idle")
        self.nodes.native.request.assert_not_called()

    def test_dock_without_form_flags(self):
        self.card.dispatch("dock", {})
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 1})

    def test_reset_without_form_flags(self):
        with self.assertRaises(ValueError):
            self.card.dispatch("reset", {"confirm": False})
        self.nodes.native.request.assert_not_called()
        self.card.dispatch("reset", {})
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 2})

    def test_rejects_explicit_veto_invalid_flags_and_coordinates(self):
        for args in ({"confirm_at_dock": False}, {"confirm_at_dock": 1}, {"x": 0}, {"retries": 1}, {"timeout": 180}):
            with self.assertRaises(ValueError):
                self.dock(**args)
        self.nodes.native.request.assert_not_called()

    def test_unsafe_native_state_fails_closed(self):
        for k, v in (("Version", "STD"), ("MotionState", 4), ("HES", 1),
                     ("HES", False), ("Sleep", 1), ("ControlUsageMode", 2), ("Charge", 2)):
            good = self.basic[k]
            self.basic[k] = v
            with self.assertRaisesRegex(RuntimeError, "direct docking requires"):
                self.dock()
            self.assertEqual(self.card.phase, "failed")
            self.basic[k] = good
        self.nav = 3
        with self.assertRaisesRegex(RuntimeError, "navigation"):
            self.dock()
        self.nodes.native.request.assert_not_called()

    def test_stale_report_blocks(self):
        self.report_time = self.now - 4
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.dock()
        self.nodes.native.request.assert_not_called()

    def test_cancel_only_charge_and_wait_for_new_idle(self):
        self.dock()
        self.update(1)
        self.card.dispatch("cancel", {})
        self.assertEqual(self.nodes.native.request.call_args_list[-1].args, (2, 24, {"Charge": 0}))
        self.assertEqual(self.nodes.native.request.call_count, 2)
        self.basic["Charge"] = 0
        self.card.tick()
        self.assertTrue(self.card.busy)
        self.update(0)
        self.assertFalse(self.card.busy)
        self.assertEqual(self.card.phase, "idle")

    def test_cancel_remote_dock_or_charge_waits_for_fresh_idle(self):
        from common.vendor_runtime import DriverBundle
        bundle = DriverBundle([self.card])
        for charge in (1, 2):
            with self.subTest(charge=charge):
                self.nodes.native.request.reset_mock()
                self.basic["Charge"] = charge
                result = bundle.dispatch("auto_charge", {"action": "cancel"})
                self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 0})
                self.assertEqual(result["phase"], "cancelled_request")
                self.assertTrue(result["busy"])
                self.assertIn("退桩", result["message"])
                self.basic["Charge"] = 0
                self.card.tick()
                self.assertTrue(self.card.busy)
                self.update(3)
                self.assertTrue(self.card.busy)
                self.update(0)
                self.assertFalse(self.card.busy)
                self.assertEqual(self.card.phase, "idle")
                self.nodes.native.request.assert_called_once()

    def test_cancel_already_exiting_tracks_without_duplicate_command(self):
        self.basic["Charge"] = 3
        result = self.card.dispatch("cancel", {})
        self.assertIn("正在退桩", result["message"])
        self.assertTrue(result["busy"])
        self.update(0)
        self.assertFalse(self.card.busy)
        self.nodes.native.request.assert_not_called()

    def test_handheld_exit_after_card_dock_releases_only_after_fresh_idle(self):
        for charge in (1, 2):
            with self.subTest(charge=charge):
                self.nodes.native.request.reset_mock()
                self.dock()
                self.update(charge)
                self.update(3)
                self.assertTrue(self.card.busy)
                self.assertIn("正在退桩", self.card.status()["message"])
                with self.assertRaisesRegex(RuntimeError, "未重复"):
                    self.card.dispatch("cancel", {})
                self.update(0)
                self.assertFalse(self.card.busy)
                self.assertEqual(self.card.phase, "idle")
                self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 1})

    def test_idle_before_first_activity_differs_from_interrupted_dock(self):
        for charge in (1, 2):
            with self.subTest(charge=charge):
                self.dock()
                self.update(0)
                self.assertTrue(self.card.busy)
                self.assertIn("尚未确认进桩", self.card.status()["message"])
                self.update(charge)
                self.update(0)
                self.assertFalse(self.card.busy)
                self.assertEqual(self.card.phase, "ended")
                self.assertIn("充电未确认", self.card.error)

    def test_estop_during_exit_does_not_confirm_idle(self):
        self.basic["Charge"] = 2
        self.card.dispatch("cancel", {})
        self.basic["HES"] = 1
        self.update(0)
        self.assertTrue(self.card.busy)
        self.assertEqual(self.card.phase, "unknown")
        self.assertIn("E-stop", self.card.error)

    def test_interrupted_exit_reports_failure_and_allows_explicit_cancel(self):
        self.basic["Charge"] = 3
        self.card.dispatch("cancel", {})
        self.update(2)
        self.assertTrue(self.card.busy)
        self.assertIn("Charge=2", self.card.error)
        self.nodes.native.request.assert_not_called()
        self.card.dispatch("cancel", {})
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 0})
        self.update(0)
        self.assertFalse(self.card.busy)

    def test_charging_fault_is_not_normal_completion(self):
        self.dock()
        self.card.sample = self.now, [1.5]
        self.update(2)
        self.assertEqual(self.card.phase, "charging")
        self.update(5)
        self.assertTrue(self.card.busy)
        self.assertEqual(self.card.phase, "unknown")
        self.assertIn("Charge=5", self.card.error)

    def test_cancel_ack_is_not_completion_and_duplicate_cannot_break_monitoring(self):
        self.basic["Charge"] = 2
        self.assertIn("已受理", self.card.dispatch("cancel", {})["message"])
        self.update(2)
        self.assertIn("Charge=2", self.card.dispatch("status", {})["message"])
        with self.assertRaisesRegex(RuntimeError, "未重复"):
            self.card.dispatch("cancel", {})
        self.assertTrue(self.card.busy)
        self.update(3)
        self.assertIn("正在退桩", self.card.status()["message"])
        self.update(0)
        self.assertFalse(self.card.busy)
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 0})

    def test_remote_cancel_rejection_is_visible_without_retry(self):
        self.basic["Charge"] = 2
        self.nodes.native.request.side_effect = lambda t, c, i: {
            "PatrolDevice": {"Type": t, "Command": c, "Items": {"ErrorCode": 8}}}
        with self.assertRaisesRegex(RuntimeError, "2/24.*8"):
            self.card.dispatch("cancel", {})
        self.update(2)
        self.assertEqual(self.card.phase, "unknown")
        self.assertTrue(self.card.busy)
        self.nodes.native.request.assert_called_once()

    def test_abnormal_charge_during_exit_keeps_guard_and_reports_failure(self):
        self.basic["Charge"] = 2
        self.card.dispatch("cancel", {})
        self.update(4)
        self.assertIn("Charge=4", self.card.status()["error"])
        self.assertEqual(self.card.phase, "unknown")
        self.assertTrue(self.card.busy)
        self.nodes.native.request.assert_called_once()

    def test_remote_cancel_refuses_idle_or_invalid_feedback_without_claiming_chassis(self):
        for charge in (0, 4, 5, True, None, 6):
            with self.subTest(charge=charge):
                self.basic["Charge"] = charge
                with self.assertRaisesRegex(RuntimeError, "Charge"):
                    self.card.dispatch("cancel", {})
                self.assertFalse(self.card.busy)
                self.assertTrue(self.card.status()["error"])
        self.nodes.native.request.assert_not_called()

    def test_remote_cancel_requires_fresh_reports_and_safe_chassis(self):
        self.basic["Charge"] = 2
        for obj, attr, value in ((self, "report_time", self.now - 4), (self, "nav", 1),
                                 (self.nodes, "_motion_command", "axis"),
                                 (self.nodes, "_active_motion", True),
                                 (self.nodes, "navigation_charge", SimpleNamespace(busy=True))):
            with self.subTest(attr=attr):
                with patch.object(obj, attr, value, create=True), self.assertRaises(RuntimeError):
                    self.card.dispatch("cancel", {})
                self.assertFalse(self.card.busy)
        self.basic["HES"] = 1
        with self.assertRaisesRegex(RuntimeError, "E-stop"):
            self.card.dispatch("cancel", {})
        self.basic["HES"] = 0
        self.card.estop.set()
        with self.assertRaisesRegex(RuntimeError, "E-stop"):
            self.card.dispatch("cancel", {})
        self.nodes.native.request.assert_not_called()

    def test_remote_cancel_missing_ack_is_visible_and_keeps_guard(self):
        self.basic["Charge"] = 2
        self.nodes.native.request.side_effect = TimeoutError("no ack")
        with self.assertRaisesRegex(RuntimeError, "no ack"):
            self.card.dispatch("cancel", {})
        self.update(0)
        self.assertTrue(self.card.busy)
        self.assertEqual(self.card.phase, "unknown")
        self.assertIn("no ack", self.card.status()["error"])
        self.assertIn("可能已开始移动", self.card.status()["error"])
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 0})

    def test_ambiguous_start_keeps_guard_without_retry(self):
        self.nodes.native.request.side_effect = TimeoutError("no ack")
        with self.assertRaisesRegex(RuntimeError, "no ack"):
            self.dock()
        self.assertEqual(self.card.phase, "unknown")
        self.assertTrue(self.card.busy)
        self.card.tick()
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 1})

    def test_explicit_rejection_no_retry(self):
        self.nodes.native.request.side_effect = lambda t, c, i: {
            "PatrolDevice": {"Type": t, "Command": c, "Items": {"ErrorCode": 8}}}
        with self.assertRaisesRegex(RuntimeError, "2/24.*8"):
            self.dock()
        self.assertEqual(self.card.phase, "failed")
        self.assertFalse(self.card.busy)
        self.card.tick()
        self.nodes.native.request.assert_called_once()

    def test_estop_no_exit(self):
        self.dock()
        self.update(1)
        self.card.estop.set()
        with self.assertRaisesRegex(RuntimeError, "E-stop"):
            self.card.dispatch("cancel", {})
        self.assertTrue(self.card.busy)
        self.assertEqual(self.card.phase, "unknown")
        self.nodes.native.request.assert_called_once()

    def test_cancel_before_new_dock_report_does_not_blindly_exit(self):
        self.dock()
        with self.assertRaisesRegex(RuntimeError, "新状态"):
            self.card.dispatch("cancel", {})
        self.assertTrue(self.card.busy)
        self.update(1)
        self.assertEqual(self.card.phase, "docking")
        self.nodes.native.request.assert_called_once()

    def test_disconnect_stale_during_docking_keeps_guard(self):
        self.dock()
        self.update(1)
        self.now += 4
        self.card.tick()
        self.assertEqual(self.card.phase, "unknown")
        self.assertTrue(self.card.busy)
        self.nodes.native.request.assert_called_once()

    def test_shutdown_no_uncommanded_exit(self):
        self.dock()
        self.update(1)
        self.card.stop()
        self.assertEqual(self.card.phase, "unknown")
        self.nodes.native.request.assert_called_once()

    def test_real_bundle_dispatch_and_disabled_default(self):
        from common.vendor_runtime import DriverBundle
        bundle = DriverBundle([self.card])
        actions = bundle.get_all_tools()[0]["inputSchema"]["properties"]["action"]["enum"]
        self.assertNotIn("start", actions)
        self.assertIn("dock", actions)
        self.card.enabled = False
        with self.assertRaises(RuntimeError):
            bundle.dispatch("auto_charge", {"action": "dock", "confirm_at_dock": True})
        self.nodes.native.request.assert_not_called()
        self.card.enabled = True
        result = bundle.dispatch("auto_charge", {"action": "dock", "confirm_at_dock": True})
        self.assertEqual(result["phase"], "docking")
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 1})

    def test_cache_preserves_real_receive_time_and_invalidates_disconnect(self):
        from deep_robotics.lynx_m20.basic_server import BasicServerClient
        native = BasicServerClient({})
        push = {"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"BasicStatus": {}}}}
        self.assertEqual(native.report(1002, 6), (None, None))
        with patch("deep_robotics.lynx_m20.basic_server.time.monotonic", return_value=10.0):
            native._remember(push)
        with patch("deep_robotics.lynx_m20.basic_server.time.monotonic", return_value=100.0):
            self.assertEqual(native.report(1002, 6), (10.0, push))
        native._close_tcp()
        self.assertEqual(native.report(1002, 6), (None, push))

    def test_no_automatic_exit_after_long_dock(self):
        self.dock()
        self.now += 3600
        self.update(1)
        self.assertEqual(self.card.phase, "docking")
        self.update(2)
        self.assertEqual(self.card.phase, "verifying")
        self.assertTrue(self.card.busy)
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 1})

    def test_map_parameters_are_not_exposed(self):
        actions = self.card.get_tool()["inputSchema"]["properties"]["action"]["enum"]
        self.assertNotIn("start", actions)
        with self.assertRaises(ValueError):
            self.card.dispatch("dock", {"confirm_at_dock": True, "x": 1, "y": 2, "yaw": 0})
        self.nodes.native.request.assert_not_called()

    def test_canvas_lifecycle_start_ignores_saved_action_params(self):
        from common.vendor_runtime import DriverBundle
        bundle = DriverBundle([self.card])
        for params in ({}, {"confirm_at_dock": True, "timeout": 180},
                       {"confirm": True}, {"x": 1, "y": 2, "yaw": 0}):
            with self.subTest(params=params):
                result = bundle.dispatch("auto_charge", {"action": "start", **params})
                self.assertEqual(result["state"], "ready")
                self.assertEqual(result["phase"], "idle")
                self.assertFalse(result["busy"])
                self.assertEqual(result["attempt"], 0)
        self.nodes.native.request.assert_not_called()
        self.nodes.native.report.assert_not_called()

    def test_navigation_charge_peer_blocks(self):
        self.nodes.navigation_charge = SimpleNamespace(busy=True)
        with self.assertRaises(RuntimeError):
            self.dock()
        self.nodes.native.request.assert_not_called()

import unittest
from types import SimpleNamespace
from unittest.mock import Mock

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

    def test_canvas_defaults_to_status_and_hides_confirmations(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(schema["properties"]["action"]["enum"][0], "status")
        for key in ("confirm", "confirm_at_dock"):
            self.assertNotIn(key, schema["properties"])
        self.assertEqual(schema["x-action-params"]["dock"]["params"], ["timeout"])
        self.assertEqual(schema["x-action-params"]["reset"]["params"], [])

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
        for args in ({"confirm_at_dock": False}, {"confirm_at_dock": 1}, {"x": 0}, {"retries": 1}, {"timeout": True}):
            with self.assertRaises(ValueError):
                self.dock(**args)
        self.nodes.native.request.assert_not_called()

    def test_unsafe_native_state_fails_closed(self):
        for k, v in (("Version", "STD"), ("MotionState", 4), ("HES", 1),
                     ("HES", False), ("Sleep", 1), ("ControlUsageMode", 2), ("Charge", 2)):
            good = self.basic[k]
            self.basic[k] = v
            self.assertEqual(self.dock()["phase"], "failed")
            self.basic[k] = good
        self.nav = 3
        self.assertEqual(self.dock()["phase"], "failed")
        self.nodes.native.request.assert_not_called()

    def test_stale_report_blocks(self):
        self.report_time = self.now - 4
        self.assertEqual(self.dock()["phase"], "failed")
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

    def test_ambiguous_start_keeps_guard_without_retry(self):
        self.nodes.native.request.side_effect = TimeoutError("no ack")
        self.assertEqual(self.dock()["phase"], "unknown")
        self.assertTrue(self.card.busy)
        self.card.tick()
        self.nodes.native.request.assert_called_once_with(2, 24, {"Charge": 1})

    def test_explicit_rejection_no_retry(self):
        self.nodes.native.request.side_effect = lambda t, c, i: {
            "PatrolDevice": {"Type": t, "Command": c, "Items": {"ErrorCode": 8}}}
        self.assertEqual(self.dock()["phase"], "failed")
        self.assertFalse(self.card.busy)
        self.card.tick()
        self.nodes.native.request.assert_called_once()

    def test_estop_no_exit(self):
        self.dock()
        self.update(1)
        self.card.estop.set()
        self.card.dispatch("cancel", {})
        self.assertTrue(self.card.busy)
        self.assertEqual(self.card.phase, "unknown")
        self.nodes.native.request.assert_called_once()

    def test_timeout_does_not_blindly_exit_idle(self):
        self.dock(timeout=5)
        self.now += 6
        self.report_time = self.now
        self.card.tick()
        self.assertTrue(self.card.busy)
        self.assertEqual(self.card.phase, "unknown")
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
        from unittest.mock import patch
        native = BasicServerClient({})
        push = {"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"BasicStatus": {}}}}
        self.assertEqual(native.report(1002, 6), (None, None))
        with patch("deep_robotics.lynx_m20.basic_server.time.monotonic", return_value=10.0):
            native._remember(push)
        with patch("deep_robotics.lynx_m20.basic_server.time.monotonic", return_value=100.0):
            self.assertEqual(native.report(1002, 6), (10.0, push))
        native._close_tcp()
        self.assertEqual(native.report(1002, 6), (None, push))

    def test_timeout_with_active_dock_sends_only_charge_exit(self):
        self.dock(timeout=5)
        self.update(1)
        self.now += 5
        self.report_time = self.now
        self.card.tick()
        self.assertEqual(self.card.phase, "timeout")
        self.assertTrue(self.card.busy)
        self.assertEqual([c.args for c in self.nodes.native.request.call_args_list],
                         [(2, 24, {"Charge": 1}), (2, 24, {"Charge": 0})])
        self.update(0)
        self.assertFalse(self.card.busy)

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

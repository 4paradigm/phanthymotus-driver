import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from deep_robotics.lynx_m20.navigation_charge import NavigationCharge


class TestNavigationCharge(unittest.TestCase):
    def setUp(self):
        self.now = 10
        self.charge = self.nav = 0
        self.errors = {}
        self.calls = []
        self.nodes = SimpleNamespace(native=Mock(), _motion_command=None, _active_motion=None)
        self.nodes.native.request.side_effect = self.request
        self.nodes.native.report.side_effect = self.report
        self.loc = 0
        self.card = NavigationCharge(self.nodes, {"enabled": True, "current_sign": 1},
                               "test", clock=lambda: self.now)
        self.card.ready = True
        self.goal = dict(x=1, y=2, yaw=0, map_id=3, timeout=20, confirm_navigation=True)

    def report(self, typ, cmd):
        if cmd == 6:
            items = {"BasicStatus": dict(Charge=self.charge, Version="PRO",
                MotionState=17, Sleep=0, HES=0, ControlUsageMode=1)}
        else:
            items = {"NavStatus": {"Status": self.nav}, "LocationStatus": {
                "Location": self.loc, "PosX": 0., "PosY": 0., "Yaw": 0.}}
        return self.now, {"PatrolDevice": {"Type": typ, "Command": cmd, "Items": items}}

    def request(self, typ, cmd, items=None):
        self.calls.append((typ, cmd, items))
        data = {"ErrorCode": self.errors.get(typ, 0)}
        if typ == 1007:
            data["Status"] = self.nav
        if typ == 1002:
            data["BasicStatus"] = {"Charge": self.charge}
        return {"PatrolDevice": {"Type": typ, "Command": cmd, "Items": data}}

    def sample(self, current):
        slot = SimpleNamespace(current=current, voltage=4800, battery_level=50,
                               nominal_capacity=1000, remaining_capacity=500, cycles=1)
        self.card.observe(SimpleNamespace(data=[slot]))

    def start(self, **kw):
        return self.card.dispatch("navigate_to_dock", {**self.goal, **kw})

    def test_canvas_lifecycle_ignores_confirmed_persisted_goal(self):
        from common.vendor_runtime import DriverBundle
        bundle = DriverBundle([self.card])
        actions = bundle.get_all_tools()[0]["inputSchema"]["properties"]["action"]["enum"]
        self.assertNotIn("start", actions)
        self.assertIn("navigate_to_dock", actions)
        self.assertEqual(actions[0], "status")
        for args in ({}, self.goal, {**self.goal, "confirm_navigation": False}):
            result = bundle.dispatch("navigation_charge", {"action": "start", **args})
            self.assertEqual(result["state"], "ready")
            self.assertEqual(result["phase"], "idle")
            self.assertFalse(result["busy"])
            self.assertEqual(result["attempt"], 0)
        self.assertFalse(self.calls)
        self.nodes.native.report.assert_not_called()
        result = bundle.dispatch("navigation_charge", {"action": "navigate_to_dock", **self.goal})
        self.assertEqual(result["phase"], "navigating")
        self.assertEqual(self.calls[-1][2]["PointInfo"], 3)

    def test_evidence(self):
        self.sample(100)
        self.assertEqual(self.start()["phase"], "navigating")
        self.assertEqual(self.calls[-1][2]["PointInfo"], 3)
        self.assertEqual(self.calls[-1][2]["MapID"], 3)
        self.charge = 2
        for current in (None, -100, 0, 100):
            if current is not None:
                self.sample(current)
            self.now += 4
            self.card.tick()
            self.assertNotEqual(self.card.phase, "charging")
        self.sample(100)
        self.card.tick()
        self.assertEqual(self.card.phase, "charging")

    def test_cancel_order(self):
        self.start()
        self.charge = 1
        self.card.dispatch("cancel", {})
        self.assertEqual([r[0] for r in self.calls[-2:]], [1004, 2])
        self.assertEqual(self.calls[-1], (2, 24, {"Charge": 0}))

    def test_reset(self):
        with self.assertRaises(ValueError):
            self.card.dispatch("reset", {"confirm": 1})
        self.assertFalse(self.calls)
        self.card.dispatch("reset", {"confirm": True})
        self.assertEqual(self.calls[-1], (2, 24, {"Charge": 2}))

    def test_timeout(self):
        self.start()
        self.now += 21
        self.card.tick()
        self.assertIn(1004, [r[0] for r in self.calls])
        self.assertEqual(self.card.phase, "timeout")

    def test_invalid(self):
        for bad in (dict(speed=True), dict(x=float("nan")), dict(retries=-1)):
            with self.assertRaises(ValueError):
                self.start(**bad)
        self.assertFalse(self.calls)

    def test_busy(self):
        self.start()
        with self.assertRaises(RuntimeError):
            self.start()

    def test_retry_limit(self):
        self.errors[1003] = 8
        self.start(retries=1)
        self.card.tick()
        self.card.tick()
        self.assertEqual(sum(t == 1003 for t, _, _ in self.calls), 2)
        self.assertEqual(self.card.phase, "failed")

    def test_stale_after_success(self):
        self.start()
        self.charge = 2
        self.now += 1
        self.sample(100)
        self.card.tick()
        self.now += 4
        self.card.tick()
        self.assertEqual(self.card.phase, "evidence_lost")

    def test_unconfirmed_cancel_keeps_lock(self):
        self.start()
        self.errors[1004] = 3
        self.card.dispatch("cancel", {})
        self.assertEqual(self.card.phase, "unknown")
        self.assertTrue(self.card.busy)
        self.assertEqual(self.calls[-1][0], 1004)

    def test_no_retry_after_estop(self):
        self.errors[1003] = 3
        self.start(retries=2)
        self.card.estop.set()
        self.card.tick()
        self.assertEqual(sum(t == 1003 for t, _, _ in self.calls), 1)

    def test_direction_required(self):
        self.card.sign = 0
        with self.assertRaises(ValueError):
            self.start()
        self.assertFalse(self.calls)

    def test_busy_native(self):
        self.nav = 1
        self.assertEqual(self.start()["phase"], "failed")
        self.assertEqual(len(self.calls), 0)

    def test_status_rechecks_evidence_without_poll(self):
        self.start()
        self.charge = 2
        self.now += 1
        self.sample(100)
        self.card.tick()
        self.sample(-50)
        self.assertEqual(self.card.dispatch("status", {})["phase"], "evidence_lost")

    def test_no_retry_on_ambiguous_transport(self):
        def request(typ, cmd, items):
            if typ == 1003:
                self.calls.append((typ, cmd, items))
                raise TimeoutError("no reply")
            return self.request(typ, cmd, items)
        self.nodes.native.request.side_effect = request
        self.start(retries=3)
        self.card.tick()
        self.assertEqual([r[0] for r in self.calls].count(1003), 1)
        self.assertEqual(self.card.phase, "unknown")
        self.assertTrue(self.card.busy)

    def test_invalid_map_localization_does_not_write(self):
        self.loc = 1
        self.assertEqual(self.start()["phase"], "failed")
        self.assertFalse(self.calls)

    def test_direct_charge_peer_blocks(self):
        self.nodes.auto_charge = SimpleNamespace(busy=True)
        with self.assertRaises(RuntimeError):
            self.start()
        self.assertFalse(self.calls)

    def test_map_confirmation_required(self):
        with self.assertRaises(ValueError):
            self.start(confirm_navigation=False)
        self.assertFalse(self.calls)

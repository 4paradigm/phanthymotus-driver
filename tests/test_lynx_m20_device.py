"""Offline unit tests for the hardened, light-free Lynx M20 device actuator card."""

from __future__ import annotations

import importlib.util
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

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


def _ack(command: int, code: int | str = 0) -> dict:
    return {"PatrolDevice": {"Type": 1101, "Command": command, "Items": {"ErrorCode": code}}}


def _sleep_reply(sleep=0, auto=0, minutes=5, error_code=None) -> dict:
    items = {"Sleep": sleep, "Auto": auto, "Time": minutes}
    if error_code is not None:
        items["ErrorCode"] = error_code
    return {"PatrolDevice": {"Type": 1101, "Command": 7, "Items": items}}


class DeviceCardTests(unittest.TestCase):
    def setUp(self):
        self.native = Mock()
        self.motion = {"state": 4, "fresh": True, "age_s": 0.1}
        self.nodes = SimpleNamespace(
            native=self.native,
            _active_motion=None,
            motion_summary=lambda: dict(self.motion),
        )
        self.plugin = device.M20DevicePlugin(self.nodes)
        self.bundle = DriverBundle([self.plugin])

    def call(self, **arguments):
        return self.bundle.dispatch("device", arguments)

    def test_schema_excludes_lights_and_lifecycle_never_writes(self):
        tool_def, = self.bundle.get_all_tools()
        self.assertEqual(("device", "actuator"), (tool_def["name"], tool_def["type"]))
        schema = tool_def["inputSchema"]
        actions = list(schema["x-action-params"])
        self.assertEqual(["mode", "sleep", "wake", "auto_sleep", "sleep_status"], actions)
        for forbidden in ("lights", "lights_status", "front", "rear"):
            self.assertNotIn(forbidden, actions)
            self.assertNotIn(forbidden, schema["properties"])

        self.assertEqual({"state": "ready"}, self.call(action="start"))
        self.assertEqual({"state": "ready"}, self.call(action="info"))
        self.assertEqual({"state": "idle"}, self.call(action="stop"))

        for bad_action in ("lights", "lights_status", "unknown"):
            with self.subTest(bad_action=bad_action):
                with self.assertRaises(ValueError):
                    self.call(action=bad_action, front=True, rear=False)
        self.native.request.assert_not_called()

    def test_mode_validation_and_five_reply_classifications(self):
        for bad_mode in (None, "", "sport", 0, True):
            with self.subTest(bad_mode=bad_mode):
                with self.assertRaises(ValueError):
                    self.call(action="mode", mode=bad_mode)
        self.native.request.assert_not_called()

        # Five documented terminal reply states + non-dict / bool ErrorCode / exceptions.
        cases = (
            (_ack(5, 0), "acknowledged"),
            (_ack(5, "0"), "acknowledged"),
            (_ack(5, 7), "rejected"),
            (_ack(5, "9"), "rejected"),
            ({"PatrolDevice": {"Type": 1101, "Command": 5, "Items": {}}}, "unconfirmed"),
            ({"PatrolDevice": {"Type": 1101, "Command": 5, "Items": {"ErrorCode": False}}}, "invalid_reply"),
            ({}, "invalid_reply"),
            ({"PatrolDevice": "bad"}, "invalid_reply"),
            ({"state": "disabled"}, "disabled"),
            (None, "invalid_reply"),
            ("bad", "invalid_reply"),
        )
        for raw, expected in cases:
            with self.subTest(raw=raw):
                self.native.request.return_value = raw
                res = self.call(action="mode", mode="assist")
                self.assertEqual((expected, "assist", False), (res["state"], res["requested_mode"], res["physical_state_confirmed"]))
                self.native.request.assert_called_with(1101, 5, {"Mode": 2})

        for exc, expected_state, expected_reason in (
            (TimeoutError("t"), "unconfirmed", "reply_timeout"),
            (OSError("net"), "unconfirmed", "transport_error"),
            (ValueError("bad"), "invalid_reply", None),
        ):
            with self.subTest(exc=type(exc).__name__):
                self.native.request.side_effect = exc
                res = self.call(action="mode", mode="normal")
                self.assertEqual(expected_state, res["state"])
                self.assertEqual(expected_reason, res.get("reason"))
                self.assertFalse(res["physical_state_confirmed"])

    def test_sleep_preconditions_and_confirmation_gate(self):
        # Missing or non-True confirm blocks writes.
        for bad_confirm in (None, False, "true", 1):
            with self.subTest(confirm=bad_confirm):
                res = self.call(action="sleep", confirm=bad_confirm)
                self.assertEqual(("confirmation_required", False), (res["state"], res["physical_state_confirmed"]))
        self.native.request.assert_not_called()

        # Active chassis motion blocks sleep.
        self.nodes._active_motion = {"action": "velocity"}
        res = self.call(action="sleep", confirm=True)
        self.assertEqual(("precondition_failed", "chassis_motion_active"), (res["state"], res["reason"]))
        self.nodes._active_motion = None

        # Non-lying or stale posture blocks sleep.
        for motion in (
            {"state": 1, "fresh": True, "age_s": 0.1},
            {"state": 4, "fresh": False, "age_s": 5.0},
            {"state": None, "fresh": False, "age_s": None},
        ):
            with self.subTest(motion=motion):
                self.motion = motion
                res = self.call(action="sleep", confirm=True)
                self.assertEqual(("precondition_failed", "fresh_lying_feedback_required"), (res["state"], res["reason"]))
        self.native.request.assert_not_called()

        # Tracked navigation mode blocks sleep until switched back to normal/assist.
        self.motion = {"state": 4, "fresh": True, "age_s": 0.1}
        self.native.request.return_value = _ack(5, 0)
        self.assertEqual("acknowledged", self.call(action="mode", mode="navigation")["state"])
        nav_blocked = self.call(action="sleep", confirm=True)
        self.assertEqual(("precondition_failed", "navigation_mode_active"), (nav_blocked["state"], nav_blocked["reason"]))

        self.assertEqual("acknowledged", self.call(action="mode", mode="normal")["state"])
        self.native.request.return_value = _ack(6, 0)
        acked = self.call(action="sleep", confirm=True)
        self.assertEqual(("acknowledged", "sleep", False), (acked["state"], acked["pending_action"], acked["physical_state_confirmed"]))
        self.native.request.assert_called_with(1101, 6, {"Sleep": True})

        # Unresolved pending action blocks duplicate sleep/wake writes until sleep_status confirms.
        self.assertEqual("command_unresolved", self.call(action="wake", confirm=True)["state"])

        # Mismatched status keeps pending_feedback; matching status confirms and clears lock.
        self.native.request.return_value = _sleep_reply(sleep=0, auto=0, minutes=5)
        pending = self.call(action="sleep_status")
        self.assertEqual(("pending_feedback", False, "sleep"), (pending["state"], pending["physical_state_confirmed"], pending["pending_action"]))

        self.native.request.return_value = _sleep_reply(sleep=1, auto=0, minutes=5)
        confirmed = self.call(action="sleep_status")
        self.assertEqual(("confirmed", True, True, None), (confirmed["state"], confirmed["sleep"], confirmed["physical_state_confirmed"], confirmed["pending_action"]))

    def test_wake_auto_sleep_validation_and_status_errors(self):
        self.assertEqual("confirmation_required", self.call(action="wake")["state"])
        self.assertEqual("confirmation_required", self.call(action="auto_sleep", enabled=True)["state"])

        for bad_args in (
            {"enabled": "false", "confirm": True},
            {"enabled": 1, "confirm": True},
            {"enabled": True, "minutes": 4, "confirm": True},
            {"enabled": True, "minutes": 31, "confirm": True},
            {"enabled": True, "minutes": True, "confirm": True},
        ):
            with self.subTest(bad_args=bad_args):
                with self.assertRaises(ValueError):
                    self.call(action="auto_sleep", **bad_args)
        self.native.request.assert_not_called()

        # Rejected or disabled writes do not latch pending_action.
        self.native.request.return_value = {"state": "disabled"}
        dis = self.call(action="auto_sleep", enabled=False, confirm=True)
        self.assertEqual(("disabled", None), (dis["state"], dis["pending_action"]))
        self.native.request.assert_called_with(1101, 6, {"Auto": False})

        self.native.request.return_value = _ack(6, 12)
        rej = self.call(action="wake", confirm=True)
        self.assertEqual(("rejected", 12, None), (rej["state"], rej["vendor_error_code"], rej["pending_action"]))

        # Timeout write latches pending_action so operator must verify via sleep_status before retry.
        self.native.request.side_effect = TimeoutError("offline")
        unconf = self.call(action="auto_sleep", enabled=True, minutes=15, confirm=True)
        self.assertEqual(("unconfirmed", "reply_timeout", "auto_sleep"), (unconf["state"], unconf["reason"], unconf["pending_action"]))
        self.assertEqual("command_unresolved", self.call(action="auto_sleep", enabled=False, confirm=True)["state"])

        # Failed sleep_status never clears pending_action.
        self.native.request.side_effect = None
        for bad_status in (
            _sleep_reply(sleep=0, auto=1, minutes=15, error_code=7),
            _sleep_reply(sleep=0, auto=1, minutes=15, error_code=False),
            {"PatrolDevice": "bad"},
            {},
            None,
        ):
            with self.subTest(bad_status=bad_status):
                self.native.request.return_value = bad_status
                st = self.call(action="sleep_status")
                self.assertEqual(("status_unavailable", False, "auto_sleep"), (st["state"], st["physical_state_confirmed"], st["pending_action"]))

        for exc, expected_reason in (
            (TimeoutError("t"), "reply_timeout"),
            (OSError("net"), "transport_error"),
            (ValueError("bad"), "invalid_reply"),
        ):
            with self.subTest(status_exc=type(exc).__name__):
                self.native.request.side_effect = exc
                st = self.call(action="sleep_status")
                self.assertEqual(("status_unavailable", expected_reason, False, "auto_sleep"),
                                 (st["state"], st.get("reason"), st["physical_state_confirmed"], st["pending_action"]))
        self.native.request.side_effect = None

        self.native.request.return_value = {"state": "disabled"}
        self.assertEqual(("disabled", "auto_sleep"), (self.call(action="sleep_status")["state"], self.call(action="sleep_status")["pending_action"]))

        # Matching status clears pending_action cleanly.
        self.native.request.return_value = _sleep_reply(sleep=0, auto=1, minutes=15)
        ok = self.call(action="sleep_status")
        self.assertEqual(("confirmed", False, True, 15, True, None),
                         (ok["state"], ok["sleep"], ok["auto_sleep"], ok["auto_sleep_minutes"], ok["physical_state_confirmed"], ok["pending_action"]))

    def test_motion_summary_reports_freshness_from_received_at(self):
        nodes = object.__new__(device.M20Nodes)
        nodes.lock = threading.Lock()
        nodes.values = {"motion_info": {"data": {"motion_state": {"state": 4}, "gait_state": {"gait": 1}}}}
        nodes._received_at = {"motion_info": time.monotonic()}
        fresh = nodes.motion_summary()
        self.assertEqual((4, True), (fresh["state"], fresh["fresh"]))

        nodes._received_at["motion_info"] = time.monotonic() - 5.0
        stale = nodes.motion_summary()
        self.assertEqual((4, False), (stale["state"], stale["fresh"]))


if __name__ == "__main__":
    unittest.main()

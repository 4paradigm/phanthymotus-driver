"""Offline unit tests for the Lynx M20 `loco` actuator card."""

from __future__ import annotations

import importlib.util
import sys
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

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


def _mode_report(mode):
    return {"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"ControlUsageMode": mode}}}


def _sleep_reply(sleep=0, auto=0, minutes=5, error_code=None) -> dict:
    items = {"Sleep": sleep, "Auto": auto, "Time": minutes}
    if error_code is not None:
        items["ErrorCode"] = error_code
    return {"PatrolDevice": {"Type": 1101, "Command": 7, "Items": items}}


class LocoCardTests(unittest.TestCase):
    def setUp(self):
        self.native = Mock()
        self.native.read_report.return_value = None
        self.motion = {"state": 4, "fresh": True, "age_s": 0.1, "vel_x": 0., "vel_y": 0., "vel_yaw": 0.}
        self.nodes = SimpleNamespace(
            native=self.native,
            motion_active=Mock(return_value=False), is_pro=False,
            motion_summary=lambda: dict(self.motion),
        )
        self.plugin = device.M20LocoPlugin(self.nodes)
        self.bundle = DriverBundle([self.plugin])

    def call(self, **arguments):
        return self.bundle.dispatch("loco", arguments)

    def test_schema_excludes_lights_and_lifecycle_never_writes(self):
        tool_def, = self.bundle.get_all_tools()
        self.assertEqual(("loco", "actuator"), (tool_def["name"], tool_def["type"]))
        self.assertIsNone(self.bundle.dispatch("device", {"action": "check"}))
        schema = tool_def["inputSchema"]
        self.assertIs(True, schema["x-is-dangerous"])
        self.assertEqual("base", schema["x-resource"])
        actions = list(schema["x-action-params"])
        self.assertEqual(
            ["check", "mode", "sleep_status", "sleep", "wake", "auto_sleep"], actions
        )
        self.assertEqual(
            ["confirm", "wait_confirm_s"],
            schema["x-action-params"]["sleep"]["params"],
        )
        self.assertEqual(
            ["confirm", "wait_confirm_s"],
            schema["x-action-params"]["wake"]["params"],
        )
        self.assertEqual(
            ["enabled", "minutes", "confirm", "wait_confirm_s"],
            schema["x-action-params"]["auto_sleep"]["params"],
        )
        self.assertEqual(
            ["clear_pending"], schema["x-action-params"]["sleep_status"]["params"]
        )
        self.assertEqual(["mode", "confirm"], schema["x-action-params"]["mode"]["params"])
        self.assertEqual("normal", schema["properties"]["mode"]["default"])
        self.assertIs(True, schema["properties"]["enabled"]["default"])
        self.assertEqual(5, schema["properties"]["minutes"]["default"])
        self.assertIs(False, schema["properties"]["confirm"]["default"])
        self.assertEqual(0, schema["properties"]["wait_confirm_s"]["default"])
        self.assertIs(False, schema["properties"]["clear_pending"]["default"])
        for forbidden in ("lights", "lights_status", "front", "rear"):
            self.assertNotIn(forbidden, actions)
            self.assertNotIn(forbidden, schema["properties"])

        self.assertEqual({"state": "ready"}, self.call(action="start"))
        info = self.call(action="info")
        self.assertEqual(
            ("ready", True, [], "lie", True, None, None),
            (
                info["state"],
                info["sleep_ready"],
                info["sleep_blockers"],
                info["motion_state_name"],
                info["motion_fresh"],
                info["last_mode"],
                info["pending_action"],
            ),
        )
        self.assertEqual({"state": "idle"}, self.call(action="stop"))

        for bad_action in ("lights", "lights_status", "unknown"):
            with self.subTest(bad_action=bad_action), self.assertRaises(ValueError):
                self.call(action=bad_action, front=True, rear=False)
        self.native.request.assert_not_called()

    def test_canvas_defaults_and_typed_choices(self):
        schema = self.plugin.get_tool()["inputSchema"]
        props = schema["properties"]
        defaults = {}
        for key in ("action", "mode", "confirm", "enabled", "clear_pending"):
            field = props[key]
            choices = field["oneOf"]
            self.assertEqual(field["enum"], [choice["const"] for choice in choices])
            self.assertEqual(field["default"], choices[0]["const"])
            self.assertTrue(all(choice["title"] for choice in choices))
            defaults[key] = field["default"]
        self.assertEqual("check", defaults["action"])
        self.assertEqual([], schema["x-action-params"]["check"]["params"])
        self.assertEqual(
            ["常规模式", "导航模式", "辅助模式"],
            [entry["title"] for entry in props["mode"]["oneOf"]],
        )
        for key in ("confirm", "enabled", "clear_pending"):
            self.assertTrue(all(type(option) is bool for option in props[key]["enum"]))
        # Canvas sends values for hidden fields as well.
        self.assertTrue(self.call(**defaults)["sleep_ready"])
        for action in ("mode", "sleep", "wake", "auto_sleep"):
            response = self.call(**{**defaults, "action": action})
            self.assertEqual("confirmation_required", response["state"])
            self.assertIn("确认执行所选操作", response["message"])
        self.native.request.assert_not_called()

    def test_check_reports_all_blockers_and_never_sends_a_command(self):
        self.motion.update(fresh=False, age_s=9)
        self.nodes.motion_active.return_value = True
        self.native.enabled = False
        info = self.call(action="check", confirm=True, clear_pending=True)
        self.assertEqual(self.call(action="info"), info)
        self.assertFalse(info["sleep_ready"])
        self.assertEqual(
            ["disabled", "chassis_motion_active", "fresh_lying_feedback_required"],
            info["sleep_blockers"],
        )
        for hint in ("basic_server", "停止运动", "MOTION_INFO"):
            self.assertIn(hint, info["message"])
        blocked = self.call(action="sleep", confirm=True)
        self.assertEqual(info["message"], blocked["message"])
        self.native.request.assert_not_called()

    def test_mode_timeout_does_not_report_requested_mode_as_acknowledged(self):
        self.native.request.return_value = _ack(5)
        self.call(action="mode", confirm=True, mode="navigation")
        self.native.request.side_effect = TimeoutError()
        result = self.call(action="mode", confirm=True, mode="normal")
        self.assertIn("常规模式", result["message"])
        self.assertIn("超时", result["message"])
        info = self.call(action="check")
        self.assertEqual("navigation", info["last_mode"])
        self.assertTrue(info["mode_uncertain"])
        self.assertEqual(
            "mode_unconfirmed", self.call(action="sleep", confirm=True)["reason"]
        )
        self.native.request.side_effect = None
        self.native.request.return_value = _ack(5, 7)
        self.assertEqual("rejected", self.call(action="mode", confirm=True, mode="normal")["state"])
        self.assertFalse(self.call(action="check")["sleep_ready"])
        self.native.request.return_value = _ack(5)
        result = self.call(action="mode", confirm=True, mode="assist")
        self.assertEqual(["state", "message"], list(result)[:2])
        self.assertFalse(result["physical_state_confirmed"])
        self.assertFalse(self.call(action="check")["sleep_ready"])
        self.native.read_report.return_value = _mode_report(2)
        self.assertTrue(self.call(action="check")["sleep_ready"])

    def test_mode_requires_matching_fresh_feedback_and_accepts_late_report(self):
        self.native.request.return_value = _ack(5)
        for value in (None, True, 9, 1.0, "1", 0):
            with self.subTest(value=value):
                self.native.read_report.return_value = _mode_report(value)
                result = self.call(action="mode", mode="navigation", confirm=True)
                self.assertEqual("acknowledged", result["state"])
                self.assertFalse(result["physical_state_confirmed"])
                self.assertEqual("normal" if value == 0 else None, result["actual_mode"])
                self.assertTrue(self.call(action="check")["mode_uncertain"])
        self.native.read_report.return_value = _mode_report(1)
        info = self.call(action="check")
        self.assertEqual("navigation", info["actual_mode"])
        self.assertFalse(info["mode_uncertain"])
        self.assertIn("navigation_mode_active", info["sleep_blockers"])
        self.assertEqual(6, self.native.request.call_count)
        rejected = _mode_report(1)
        rejected["PatrolDevice"]["Items"]["ErrorCode"] = 7
        self.native.read_report.return_value = rejected
        self.assertIsNone(self.call(action="check")["actual_mode"])

    def test_mode_rejects_conflicting_or_mistyped_duplicate_fields(self):
        self.native.request.return_value = _ack(5)
        for outer, confirmed in ((True, False), (1.0, False), (0, False), (1, True)):
            with self.subTest(outer=outer):
                report = _mode_report(outer)
                report["PatrolDevice"]["Items"]["BasicStatus"] = {"ControlUsageMode": 1}
                self.native.read_report.return_value = report
                result = self.call(action="mode", mode="navigation", confirm=True)
                self.assertIs(confirmed, result["physical_state_confirmed"])

    def test_partial_status_cannot_clear_pending_and_shows_target(self):
        self.native.request.return_value = _ack(6)
        self.call(action="sleep", confirm=True)
        self.native.request.return_value = _sleep_reply(sleep=None, auto=0)
        result = self.call(action="sleep_status", clear_pending=True)
        self.assertEqual("pending_feedback", result["state"])
        self.assertEqual("sleep", result["pending_action"])
        self.assertIn("反馈不完整", result["message"])
        self.native.request.return_value = _sleep_reply(sleep=1)
        self.assertEqual("confirmed", self.call(action="sleep_status")["state"])

        self.native.request.return_value = _ack(6)
        result = self.call(action="auto_sleep", enabled=True, minutes=15, confirm=True)
        self.assertIn("15 分钟", result["message"])
        self.assertIn("查询休眠状态", result["message"])
        for minutes in (None, True, 4, 31):
            with self.subTest(minutes=minutes):
                self.native.request.return_value = _sleep_reply(auto=1, minutes=minutes)
                result = self.call(action="sleep_status", clear_pending=True)
                self.assertEqual("auto_sleep", result["pending_action"])
        self.native.request.return_value = _sleep_reply(auto=1, minutes=10)
        result = self.call(action="sleep_status")
        self.assertIn("10 分钟", result["message"])
        self.assertIn("15 分钟", result["message"])
        self.assertFalse(result["physical_state_confirmed"])
        self.native.request.return_value = _sleep_reply(auto=1, minutes=15)
        self.assertEqual("confirmed", self.call(action="sleep_status")["state"])

    def test_no_state_is_not_a_successful_query(self):
        self.native.request.return_value = _sleep_reply(sleep=None, auto=None)
        result = self.call(action="sleep_status")
        self.assertEqual("status_unavailable", result["state"])
        self.assertEqual("missing_status", result["reason"])
        self.assertFalse(result["physical_state_confirmed"])

    def test_mode_validation_and_five_reply_classifications(self):
        for bad_mode in (None, "", "sport", 0, True):
            with self.subTest(bad_mode=bad_mode), self.assertRaises(ValueError):
                self.call(action="mode", confirm=True, mode=bad_mode)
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
                res = self.call(action="mode", confirm=True, mode="assist")
                self.assertEqual((expected, "assist", False), (res["state"], res["requested_mode"], res["physical_state_confirmed"]))
                self.native.request.assert_called_with(1101, 5, {"Mode": 2})

        for exc, expected_state, expected_reason in (
            (TimeoutError("t"), "unconfirmed", "reply_timeout"),
            (OSError("net"), "unconfirmed", "transport_error"),
            (ValueError("bad"), "invalid_reply", None),
        ):
            with self.subTest(exc=type(exc).__name__):
                self.native.request.side_effect = exc
                res = self.call(action="mode", confirm=True, mode="normal")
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
        self.nodes.motion_active.return_value = True
        res = self.call(action="sleep", confirm=True)
        self.assertEqual(("precondition_failed", "chassis_motion_active"), (res["state"], res["reason"]))
        self.nodes.motion_active.return_value = False

        # Non-lying or stale posture blocks sleep with named state and actionable guidance.
        for motion, expected_name in (
            ({"state": 1, "fresh": True, "age_s": 0.1}, "stand"),
            ({"state": 4, "fresh": False, "age_s": 5.0}, "lie"),
            ({"state": None, "fresh": False, "age_s": None}, "unknown"),
        ):
            with self.subTest(motion=motion):
                self.motion.update(motion)
                res = self.call(action="sleep", confirm=True)
                self.assertEqual(("precondition_failed", "fresh_lying_feedback_required", expected_name),
                                 (res["state"], res["reason"], res["motion_state_name"]))
                self.assertTrue(res["message"])
                info = self.call(action="info")
                self.assertFalse(info["sleep_ready"])
                self.assertIn("fresh_lying_feedback_required", info["sleep_blockers"])
        self.native.request.assert_not_called()

        # Tracked navigation mode blocks sleep until switched back to normal/assist.
        self.motion = {"state": 4, "fresh": True, "age_s": 0.1, "vel_x": 0., "vel_y": 0., "vel_yaw": 0.}
        self.native.request.return_value = _ack(5, 0)
        self.native.read_report.return_value = _mode_report(1)
        self.assertEqual("confirmed", self.call(action="mode", confirm=True, mode="navigation")["state"])
        nav_blocked = self.call(action="sleep", confirm=True)
        self.assertEqual(("precondition_failed", "navigation_mode_active"), (nav_blocked["state"], nav_blocked["reason"]))

        self.native.read_report.return_value = _mode_report(0)
        self.assertEqual("confirmed", self.call(action="mode", confirm=True, mode="normal")["state"])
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
            {"enabled": True, "minutes": "10", "confirm": True},
        ):
            with self.subTest(bad_args=bad_args), self.assertRaises(ValueError):
                self.call(action="auto_sleep", **bad_args)
        with self.assertRaises(ValueError):
            self.call(action="sleep_status", clear_pending="true")
        self.native.request.assert_not_called()

        # Blank minutes from Canvas defaults to 5 when enabled=True.
        self.native.request.return_value = {"state": "disabled"}
        for blank in (None, ""):
            with self.subTest(blank_minutes=blank):
                res = self.call(action="auto_sleep", enabled=True, minutes=blank, confirm=True)
                self.assertEqual(("disabled", None), (res["state"], res["pending_action"]))
                self.native.request.assert_called_with(1101, 6, {"Auto": True, "Sleep": False, "Time": 5})

        # Rejected or disabled writes do not latch pending_action.
        self.native.request.return_value = {"state": "disabled"}
        dis = self.call(action="auto_sleep", enabled=False, minutes="", confirm=True)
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
            {"PatrolDevice": {"Items": {"Sleep": 0, "Auto": 1, "Time": 15, "Code": "0x0001"}}},
            {"PatrolDevice": "bad", "reason": "missing_result"},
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
        self.assertTrue(ok["message"])

        # Clear-pending recovery: a timed-out write that never took effect can be released
        # ONLY after a valid parsed 1101/7 reply with explicit clear_pending=True.
        self.native.request.side_effect = TimeoutError("dropped")
        self.assertEqual("unconfirmed", self.call(action="sleep", confirm=True)["state"])
        self.assertEqual("command_unresolved", self.call(action="sleep", confirm=True)["state"])

        # Failed status or empty Items never clears pending_action even with clear_pending=True.
        self.assertEqual(("status_unavailable", "sleep"),
                         (self.call(action="sleep_status", clear_pending=True)["state"],
                          self.call(action="sleep_status", clear_pending=True)["pending_action"]))
        self.native.request.side_effect = None
        self.native.request.return_value = {"PatrolDevice": {"Type": 1101, "Command": 7, "Items": {}}}
        empty_st = self.call(action="sleep_status", clear_pending=True)
        self.assertEqual(("pending_feedback", "sleep", False),
                         (empty_st["state"], empty_st["pending_action"], empty_st["physical_state_confirmed"]))

        # Valid parsed mismatch + clear_pending=True releases the stuck lock cleanly.
        self.native.request.return_value = _sleep_reply(auto=0, minutes=0)
        cleared = self.call(action="sleep_status", clear_pending=True)
        self.assertEqual(0, cleared["auto_sleep_minutes"])
        self.assertEqual(("pending_cleared", "sleep", None, False, False),
                         (cleared["state"], cleared["cleared_pending_action"], cleared["pending_action"],
                          cleared["sleep"], cleared["physical_state_confirmed"]))
        self.assertTrue(cleared["message"])

        # Subsequent write is now unblocked.
        self.native.request.return_value = _ack(6, 0)
        retried = self.call(action="sleep", confirm=True)
        self.assertEqual(("acknowledged", "sleep"), (retried["state"], retried["pending_action"]))

    def test_s10_aligned_motion_guards_and_age_validation(self):
        # Active motion stream blocks mode switch without sending any native request.
        self.nodes.motion_active.return_value = True
        blocked_mode = self.call(action="mode", confirm=True, mode="navigation")
        self.assertEqual(("precondition_failed", "chassis_motion_active", False),
                         (blocked_mode["state"], blocked_mode["reason"], blocked_mode["physical_state_confirmed"]))
        self.assertFalse(self.call(action="check")["mode_switch_ready"])
        self.nodes.motion_active.return_value = False

        # Fresh non-zero /MOTION_INFO velocity blocks both mode and sleep (even when _active_motion is None).
        self.motion = {"state": 4, "fresh": True, "age_s": 0.1, "vel_x": 0.2, "vel_y": 0.0, "vel_yaw": 0.0}
        moving_mode = self.call(action="mode", confirm=True, mode="assist")
        self.assertEqual(("precondition_failed", "robot_moving"), (moving_mode["state"], moving_mode["reason"]))
        moving_sleep = self.call(action="sleep", confirm=True)
        self.assertEqual(("precondition_failed", "robot_moving"), (moving_sleep["state"], moving_sleep["reason"]))
        info = self.call(action="check")
        self.assertEqual((False, True, False), (info["mode_switch_ready"], info["measured_moving"], info["sleep_ready"]))
        self.native.request.assert_not_called()

        for bad_age in (-0.1, float("nan"), 3.5):
            with self.subTest(bad_age=bad_age):
                self.motion = {"state": 4, "fresh": True, "age_s": bad_age, "vel_x": 0.5}
                chk = self.call(action="check")
                self.assertEqual((False, False, False), (chk["motion_fresh"], chk["measured_moving"], chk["sleep_ready"]))
                self.assertIn("fresh_lying_feedback_required", chk["sleep_blockers"])

        # Pending sleep action also blocks mode switches until verified.
        self.motion = {"state": 4, "fresh": True, "age_s": 0.1, "vel_x": 0.0, "vel_y": 0.0, "vel_yaw": 0.0}
        self.native.request.return_value = _ack(6, 0)
        self.call(action="sleep", confirm=True)
        self.assertEqual("command_unresolved", self.call(action="mode", confirm=True, mode="assist")["state"])
        self.assertFalse(self.call(action="check")["mode_switch_ready"])

    def test_invalid_velocity_or_age_blocks_mode_and_sleep(self):
        for key, value in (("vel_x", None), ("vel_y", float("nan")), ("vel_yaw", True),
                           ("age_s", None), ("age_s", 3.1)):
            with self.subTest(key=key), patch.dict(self.motion, {key: value}):
                check = self.call(action="check")
                self.assertFalse(check["sleep_ready"] or check["mode_switch_ready"])
                for action in ("mode", "sleep"):
                    result = self.call(action=action, mode="assist", confirm=True)
                    self.assertEqual("precondition_failed", result["state"])
        for value in (None, False, "true", 1):
            result = self.call(action="mode", mode="normal", confirm=value)
            self.assertEqual("confirmation_required", result["state"])
        self.native.request.assert_not_called()

    def test_waiter_does_not_consume_another_commands_reply(self):
        self.native.request.side_effect = [
            _ack(6), _sleep_reply(0), _sleep_reply(1), _ack(6), _sleep_reply(0)
        ]

        def interleave(_):
            self.assertEqual("confirmed", self.call(action="sleep_status")["state"])
            self.call(action="wake", confirm=True)

        with patch.object(device.time, "sleep", interleave):
            result = self.call(action="sleep", confirm=True, wait_confirm_s=2)
        self.assertEqual(("confirmed", True), (result["state"], result["sleep"]))
        self.assertEqual("wake", self.call(action="check")["pending_action"])
        self.assertEqual("confirmed", self.call(action="sleep_status")["state"])

    def test_pro_requires_idle_navigation_and_fresh_feedback_at_write(self):
        self.nodes.is_pro = True
        for reply in (TimeoutError(), {}, {"ErrorCode": 0, "Status": 3},
                      {"ErrorCode": 0, "Status": 255}, {"ErrorCode": 1, "Status": 0}):
            with self.subTest(reply=reply):
                self.native.request.side_effect = [
                    reply if isinstance(reply, Exception) else {"PatrolDevice": {"Items": reply}}
                ]
                self.assertEqual("precondition_failed", self.call(action="sleep", confirm=True)["state"])
                self.native.request.assert_called_with(1007, 1, None)
        idle = {"PatrolDevice": {"Items": {"ErrorCode": 0, "Status": 0}}}

        def stale(*_):
            self.motion["age_s"] = 4
            return idle

        self.native.request.side_effect = stale
        result = self.call(action="mode", mode="normal", confirm=True)
        self.assertEqual("precondition_failed", result["state"])
        self.motion["age_s"] = 0
        for code in (0x2300, "0x2302"):
            terminal = {"PatrolDevice": {"Items": {"Status": 4, "ErrorCode": code}}}
            self.native.request.side_effect = [terminal, _ack(5)]
            self.native.read_report.return_value = _mode_report(0)
            self.assertEqual("confirmed", self.call(action="mode", mode="normal", confirm=True)["state"])
        self.native.request.side_effect = [idle, _ack(6)]
        self.assertEqual("acknowledged", self.call(action="sleep", confirm=True)["state"])

    def test_pending_and_confirmed_sleep_guard_motion_but_not_stop_or_cancel(self):
        self.nodes.is_pro = True
        self.nodes.publish_motion_event = Mock()
        self.nodes.stop_velocity = Mock()
        self.nodes.set_native_velocity = Mock(return_value={"state": "streaming"})
        motion = device.M20MotionPlugin(self.nodes, self.plugin)
        nav = device.M20ProNavigationPlugin(self.nodes, self.plugin)
        goal = {"x": 1, "y": 2, "yaw": 0}
        idle = {"PatrolDevice": {"Items": {"ErrorCode": 0, "Status": 0}}}
        self.native.request.side_effect = [idle, _ack(6)]
        self.assertEqual("acknowledged", self.call(action="sleep", confirm=True)["state"])
        self.native.request.side_effect = None
        for phase in ("pending", "asleep"):
            with self.subTest(phase=phase):
                self.native.request.reset_mock()
                self.assertEqual("sleep_not_cleared", nav.dispatch("goal", goal)["reason"])
                self.assertEqual("sleep_not_cleared", motion.dispatch("axis", {})["reason"])
                self.native.request.assert_not_called()
                self.nodes.set_native_velocity.assert_not_called()
                motion.dispatch("stopmotion", {})
                self.nodes.stop_velocity.assert_called_with(reason="command")
                motion.dispatch("soft_estop", {})
                self.native.request.assert_called_with(2, 22, {"MotionParam": 2})
                nav.dispatch("cancel", {})
                self.native.request.assert_called_with(1004, 1)
                self.native.request.return_value = _sleep_reply(1)
                self.call(action="sleep_status")
        self.native.request.side_effect = [_ack(6), _sleep_reply(0), _ack(1)]
        self.call(action="wake", confirm=True, wait_confirm_s=1)
        nav.dispatch("goal", goal)
        self.assertEqual(1003, self.native.request.call_args.args[0])

    def test_motion_is_not_queued_behind_sleep_write(self):
        motion = device.M20MotionPlugin(self.nodes, self.plugin)
        entered, release = threading.Event(), threading.Event()

        def write(*_):
            entered.set()
            self.assertTrue(release.wait(3))
            return _ack(6)

        self.native.request.side_effect = write
        with ThreadPoolExecutor(1) as pool:
            sleep = pool.submit(self.call, action="sleep", confirm=True)
            try:
                self.assertTrue(entered.wait(2))
                self.assertEqual("chassis_busy", motion.dispatch("axis", {})["reason"])
            finally:
                release.set()
            self.assertEqual("acknowledged", sleep.result()["state"])

    def test_wait_confirm_s_polls_until_confirmed_or_times_out(self):
        self.plugin.CONFIRM_POLL_INTERVAL_S = 0.001

        for bad_wait in (-1, 16, True, "3", float("nan"), float("inf")):
            with self.subTest(bad_wait=bad_wait), self.assertRaises(ValueError):
                self.call(action="wake", confirm=True, wait_confirm_s=bad_wait)
        self.native.request.assert_not_called()

        # Blank wait_confirm_s behaves identically to 0 (single 1101/6 write, no polling).
        self.native.request.return_value = _ack(6, 12)
        rej = self.call(action="wake", confirm=True, wait_confirm_s="")
        self.assertEqual("rejected", rej["state"])
        self.assertEqual(1, self.native.request.call_count)

        # Positive wait_confirm_s polls 1101/7 until observed state matches, then returns confirmed.
        self.native.request.reset_mock()
        self.native.request.side_effect = [
            _ack(6, 0),
            _sleep_reply(sleep=0, auto=0, minutes=5),
            _sleep_reply(sleep=1, auto=0, minutes=5),
        ]
        confirmed = self.call(action="sleep", confirm=True, wait_confirm_s=1.0)
        self.assertEqual(("confirmed", "sleep", "acknowledged", True, True, None),
                         (confirmed["state"], confirmed["action"], confirmed["write_state"],
                          confirmed["sleep"], confirmed["physical_state_confirmed"], confirmed["pending_action"]))
        self.assertEqual(3, self.native.request.call_count)

        # Timed-out wait_confirm_s keeps pending_action latched and returns last_status + hint.
        self.native.request.side_effect = lambda t, c, items=None: _ack(6) if c == 6 else _sleep_reply(1)
        timed_out = self.call(action="wake", confirm=True, wait_confirm_s=0.01)
        self.assertEqual(("acknowledged", "wake", True, False),
                         (timed_out["state"], timed_out["pending_action"],
                          timed_out["confirmation_timed_out"], timed_out["physical_state_confirmed"]))
        self.assertEqual("pending_feedback", timed_out["last_status"]["state"])
        self.assertIn("尚未核实完成", timed_out["message"])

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

"""Offline tests for Panther's OmniPicker eef_grasp card (armnavi/ik contract)."""

from __future__ import annotations

import math
import sys
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1])]

from eef_grasp import (
    DEFAULT_SQUEEZE_MM,
    EEF_PROFILE_SCHEMA,
    GRASP_PLAN_SCHEMA,
    GRASP_SCHEMA,
    PantherEefGraspPlugin,
    build_eef_profile,
    describe_parallel_options,
    evaluate_grasp_feedback,
    plan_parallel_grasp,
)
from gripper_model import WidthCurve

RIGHT_CAL = {
    "offset_mm": 44.5,
    "amplitude_mm": 53.8,
    "phase_rad": 0.22,
    "rate_rad": 2.51,
    "closed_position": 0.927,
}


def eef_config(**overrides):
    cfg = {
        "dry_run": False,
        "approach_mode": "side",
        "standoff_m": 0.12,
        "insert_depth_m": 0.12,
        "retreat_m": 0.14,
        "pocket_depth_m": 0.03,
        "open_margin_mm": 35.0,
        "minimum_clearance_mm": 5.0,
        "settle_timeout_s": 0.3,
        "preshape_timeout_s": 0.3,
        "holding_threshold": 0.012,
        "contact_effort": 0.12,
        "effort_position_limit": 0.90,
        "feedback_max_age_s": 0.5,
        "poll_interval_s": 0.001,
        "open_position": 0.0,
        "force_levels": {k: {"squeeze_mm": v} for k, v in DEFAULT_SQUEEZE_MM.items()},
        "width_calibration": {"right": dict(RIGHT_CAL)},
    }
    cfg.update(overrides)
    return cfg


class FakeBridge:
    def __init__(self):
        self.published = []

    def publish(self, card, payload):
        self.published.append((card, dict(payload)))


class FakeGripperDevice:
    def __init__(self):
        self._cfg = {"plugins": {}}
        self._bridge = FakeBridge()
        self.responses = {"right": "held", "left": "held"}
        self.positions = {"right": 0.927, "left": 0.927}
        self.efforts = {"right": 0.0, "left": 0.0}
        # A live gripper publishes joint feedback continuously, including
        # before the first command.  Seed a fresh sample so pre-command
        # position can be used as the closure baseline.
        self.received = {"right": time.monotonic(), "left": time.monotonic()}
        self.commands = []
        self._poll_seq = 0

    def eef_grasp_command(self, side, position):
        self.commands.append((side, float(position)))
        response = self.responses.get(side, "held")
        if response == "no_feedback":
            return
        current = self.positions[side]
        target = float(position)
        if target < current - 1e-9:
            # opening / preshape: fingers reach the open width
            self.positions[side] = target
            self.efforts[side] = 0.0
        elif response == "held":
            self.positions[side] = max(0.0, target - 0.05)
            self.efforts[side] = 0.05
        elif response == "held_effort":
            self.positions[side] = target
            self.efforts[side] = 0.2
        elif response == "empty":
            self.positions[side] = target
            self.efforts[side] = 0.0
        self.received[side] = time.monotonic()

    def gripper_sample(self, side, *, max_age_s=0.5):
        rec = self.received.get(side)
        self._poll_seq += 1
        now = time.monotonic()
        fresh = rec is not None and (now - rec) <= max_age_s
        return {
            "available": rec is not None,
            "fresh": fresh,
            "received_mono": None if rec is None else rec + self._poll_seq * 1e-7,
            "position": self.positions.get(side),
            "effort": self.efforts.get(side),
        }


def handoff(**overrides):
    base = {
        "target": "bottle",
        "frame": "base_link",
        "target_position_base": [0.4, 0.0, 0.8],
        "target_extent_m": [0.06, 0.08],
        "tcp_pose_base": [0.4, 0.0, 0.9, 0.0, 0.0, 0.0, 1.0],
        "standoff_m": 0.12,
        "recommended_insert_m": 0.12,
        "profile": "panther_omnipicker",
        "arm": "arm_r",
    }
    base.update(overrides)
    return base


class ProfileAndPlanTest(unittest.TestCase):
    def test_eef_profile_is_declared_with_measured_geometry(self):
        profile = build_eef_profile()
        self.assertEqual(profile["schema"], EEF_PROFILE_SCHEMA)
        self.assertEqual(profile["name"], "panther_omnipicker")
        self.assertEqual(profile["approach_mode"], "side")
        self.assertEqual(profile["orientation_mode"], "full_6d")
        self.assertAlmostEqual(profile["finger_length_m"], 0.098)
        self.assertEqual(profile["source"], "estimated")
        right = profile["arm_r"]["tcp_offset"] if isinstance(profile.get("arm_r"), dict) else profile["arms"]["arm_r"]["tcp_offset"]
        left = profile["arms"]["arm_l"]["tcp_offset"]
        self.assertEqual(len(right), 7)
        self.assertEqual(len(left), 7)
        # TCP pocket sits 30 mm behind the calibrated fingertip midpoint in link_rf.
        self.assertAlmostEqual(right[0], 0.001203, places=5)
        self.assertAlmostEqual(right[1], -0.007, places=5)
        self.assertAlmostEqual(right[2], -0.127796, places=5)
        self.assertAlmostEqual(left[1], 0.007, places=5)
        q = right[3:]
        self.assertAlmostEqual(math.sqrt(sum(v * v for v in q)), 1.0, places=5)
        self.assertEqual(profile["arms"]["arm_r"]["name"], "panther_omnipicker_right")

    def test_plan_uses_width_and_force_level_not_dexterous_shapes(self):
        curve = WidthCurve(RIGHT_CAL)
        profile = build_eef_profile()
        plan = plan_parallel_grasp(
            "right",
            curve=curve,
            squeeze_by_level=DEFAULT_SQUEEZE_MM,
            profile=profile,
            handoff=handoff(),
            force_level="medium",
        )
        self.assertEqual(plan["grasp_type"], "parallel")
        self.assertEqual(plan["force_level"], "medium")
        self.assertEqual(plan["squeeze_mm"], 5.0)
        self.assertAlmostEqual(plan["object_width_mm"], 60.0)
        self.assertAlmostEqual(plan["preshape_width_mm"], 95.0)  # 60 + 35 margin, clamped by 97.2 max
        self.assertAlmostEqual(plan["grasp_width_mm"], 55.0)
        self.assertGreater(plan["grasp_position"], plan["preshape_position"])
        self.assertEqual(plan["align_and_insert"]["arm"], "arm_r")
        self.assertEqual(plan["align_and_insert"]["insert_depth_m"], 0.12)
        self.assertEqual(plan["align_and_insert"]["offset_tcp"], [0.0, 0.0, 0.0])
        self.assertEqual(plan["warnings"], [])

        gentle = plan_parallel_grasp(
            "right", curve=curve, squeeze_by_level=DEFAULT_SQUEEZE_MM, profile=profile,
            handoff=handoff(), force_level="gentle",
        )
        firm = plan_parallel_grasp(
            "right", curve=curve, squeeze_by_level=DEFAULT_SQUEEZE_MM, profile=profile,
            handoff=handoff(), force_level="firm",
        )
        self.assertGreater(gentle["grasp_width_mm"], plan["grasp_width_mm"])
        self.assertGreater(plan["grasp_width_mm"], firm["grasp_width_mm"])
        self.assertEqual(gentle["grasp_width_mm"], 57.0)
        self.assertEqual(firm["grasp_width_mm"], 52.0)

    def test_plan_rejects_too_wide_or_unclearable_objects(self):
        curve = WidthCurve(RIGHT_CAL)
        profile = build_eef_profile()
        with self.assertRaisesRegex(ValueError, "exceeds"):
            plan_parallel_grasp(
                "right", curve=curve, squeeze_by_level=DEFAULT_SQUEEZE_MM, profile=profile,
                object_width_m=0.11, force_level="medium",
            )
        with self.assertRaisesRegex(ValueError, "clearance"):
            plan_parallel_grasp(
                "right", curve=curve, squeeze_by_level=DEFAULT_SQUEEZE_MM, profile=profile,
                object_width_m=0.095, force_level="medium",
            )
        with self.assertRaisesRegex(ValueError, "force_level"):
            plan_parallel_grasp(
                "right", curve=curve, squeeze_by_level=DEFAULT_SQUEEZE_MM, profile=profile,
                object_width_m=0.06, force_level="ultra",
            )

    def test_describe_options_lists_three_force_levels_and_auto_medium(self):
        curve = WidthCurve(RIGHT_CAL)
        result = describe_parallel_options(
            "right", curve=curve, squeeze_by_level=DEFAULT_SQUEEZE_MM,
            profile=build_eef_profile(), handoff=handoff(),
        )
        self.assertEqual(result["schema"], GRASP_PLAN_SCHEMA)
        self.assertEqual(result["grasp_type"], "parallel")
        self.assertEqual([o["force_level"] for o in result["options"]], ["gentle", "medium", "firm"])
        self.assertEqual(result["auto_selected"], "medium")
        self.assertEqual(sum(1 for o in result["options"] if o["auto_selected"]), 1)
        self.assertFalse(result["hardware_command_sent"])

    def test_feedback_evaluation_position_and_effort_not_used_for_hold(self):
        curve = WidthCurve(RIGHT_CAL)
        commanded = 0.33
        held = evaluate_grasp_feedback(commanded, commanded - 0.05, 0.05, curve=curve, steady=True)
        self.assertTrue(held["held"])
        self.assertEqual(held["status"], "held")
        self.assertEqual(held["method"], "finger_stop_position")
        # PR #715 measured the same fixed effort limit when holding and when
        # closed empty.  Effort alone must therefore never confirm a grasp.
        effort_only = evaluate_grasp_feedback(commanded, commanded, 0.2, curve=curve, steady=True)
        self.assertFalse(effort_only["held"])
        self.assertEqual(effort_only["status"], "closed_empty")
        self.assertFalse(effort_only["effort_used_for_judgement"])
        empty = evaluate_grasp_feedback(commanded, commanded, 0.0, curve=curve, steady=True)
        self.assertFalse(empty["held"])
        self.assertEqual(empty["status"], "closed_empty")
        unknown = evaluate_grasp_feedback(commanded, commanded - 0.05, 0.0, curve=curve, steady=False)
        self.assertIsNone(unknown["held"])
        self.assertEqual(unknown["status"], "uncertain")
        no_fb = evaluate_grasp_feedback(commanded, None, None, curve=curve, steady=False)
        self.assertIsNone(no_fb["held"])
        self.assertEqual(no_fb["status"], "no_feedback")


class PluginWorkflowTest(unittest.TestCase):
    def setUp(self):
        self.device = FakeGripperDevice()
        self.plugin = PantherEefGraspPlugin(self.device, eef_config(), "unixai_panther")

    def test_tool_declares_eef_profile_topics_and_resources(self):
        tool = self.plugin.get_tool()
        self.assertEqual(tool["name"], "eef_grasp")
        self.assertEqual(tool["topic_out"][0]["format"], "state/grasp")
        self.assertEqual(tool["topic_out"][0]["topic"], "/unixai_panther/panther/eef_grasp/state")
        self.assertEqual(tool["topic_in"][0]["format"], "control/grasp")
        self.assertEqual(tool["inputSchema"]["x-resource"], ["hand_l", "hand_r"])
        self.assertTrue(tool["inputSchema"]["x-is-dangerous"])
        actions = set(tool["inputSchema"]["properties"]["action"]["enum"])
        self.assertTrue({"plan_grasp", "prepare_grasp", "grasp", "check_grasp", "release", "hold"} <= actions)
        self.assertTrue(tool["inputSchema"]["x-action-params"]["plan_grasp"]["readOnly"])
        self.assertTrue(tool["inputSchema"]["x-action-params"]["check_grasp"]["readOnly"])
        info = self.plugin.dispatch("info")
        self.assertEqual(info["eef_profile"]["schema"], EEF_PROFILE_SCHEMA)
        self.assertEqual(info["force_levels"], DEFAULT_SQUEEZE_MM)

    def test_plan_grasp_is_read_only_and_uses_handoff_width(self):
        res = self.plugin.dispatch("plan_grasp", {"side": "auto", "handoff": handoff()})
        self.assertEqual(res["state"], "ok")
        self.assertEqual(res["side"], "right")
        self.assertEqual(res["arm"], "arm_r")
        self.assertAlmostEqual(res["object_width_mm"], 60.0)
        self.assertFalse(res["hardware_command_sent"])
        self.assertEqual(self.device.commands, [])
        self.assertEqual(len(res["options"]), 3)
        self.assertEqual(res["selected_option"]["force_level"], "medium") if "selected_option" in res else None
        selected = self.plugin.dispatch("plan_grasp", {"handoff": handoff(), "force_level": "firm"})
        self.assertEqual(selected["selected_option"]["force_level"], "firm")
        self.assertEqual(selected["selected_option"]["squeeze_mm"], 8.0)

    def test_left_gripper_without_calibration_is_refused(self):
        res = self.plugin.dispatch("plan_grasp", {"side": "left", "object_width_m": 0.06})
        self.assertEqual(res["state"], "error")
        self.assertIn("width_calibration", res["error"])
        res = self.plugin.dispatch("prepare_grasp", {"side": "left", "object_width_m": 0.06})
        self.assertEqual(res["state"], "error")

    def test_prepare_commits_plan_and_preopens_widely(self):
        res = self.plugin.dispatch("prepare_grasp", {
            "side": "auto", "handoff": handoff(), "force_level": "gentle", "rationale": "thin cup",
        })
        self.assertEqual(res["mode"], "prepare_grasp")
        self.assertTrue(res["prepared"])
        self.assertTrue(res["plan_id"].startswith("plan_"))
        self.assertEqual(res["force_level"], "gentle")
        self.assertEqual(res["preshape_width_mm"], 95.0)
        self.assertEqual(len(self.device.commands), 1)
        side, position = self.device.commands[0]
        self.assertEqual(side, "right")
        self.assertAlmostEqual(position, res["preshape_position"], places=6)
        self.assertEqual(self.plugin.committed_grasps()["right"]["force_level"], "gentle")
        self.assertEqual(self.plugin.committed_grasps()["right"]["rationale"], "thin cup")
        self.assertFalse(self.plugin.is_holding("right"))

    def test_grasp_held_confirms_and_sets_latch_and_blocks_prepare(self):
        prepared = self.plugin.dispatch("prepare_grasp", {"handoff": handoff(), "force_level": "medium"})
        self.assertEqual(prepared["mode"], "prepare_grasp")
        res = self.plugin.dispatch("grasp", {"handoff": handoff(), "force_level": "medium", "wait_s": 0.2})
        self.assertTrue(res["held"])
        self.assertTrue(res["confirmed_held"])
        self.assertEqual(res["outcome"], "held")
        self.assertEqual(res["grasp_status"], "held")
        self.assertEqual(res["plan_id"], prepared["plan_id"])
        self.assertEqual(res["feedback"]["method"], "finger_stop_position")
        self.assertTrue(self.plugin.is_holding("right"))
        self.assertTrue(res["hand_locked"])
        self.assertEqual(res["align_and_insert"], prepared["align_and_insert"])
        # hold alias also works and keeps holding latch
        hold = self.plugin.dispatch("hold", {"handoff": handoff(), "wait_s": 0.2})
        self.assertTrue(hold["confirmed_held"])
        # prepare while holding would open the fingers -> refused
        blocked = self.plugin.dispatch("prepare_grasp", {"handoff": handoff(), "force_level": "gentle"})
        self.assertEqual(blocked["state"], "error")
        self.assertEqual(blocked["code"], "grasp_holding")
        self.assertEqual(len(self.device.commands), 3)  # prepare + two grasp/hold closures only

    def test_grasp_empty_clears_latch_and_reports_empty(self):
        self.device.responses["right"] = "empty"
        self.plugin.dispatch("prepare_grasp", {"handoff": handoff()})
        res = self.plugin.dispatch("grasp", {"handoff": handoff(), "wait_s": 0.2})
        self.assertFalse(res["held"])
        self.assertFalse(res["confirmed_held"])
        self.assertEqual(res["outcome"], "empty")
        self.assertFalse(self.plugin.is_holding("right"))
        self.assertFalse(res["hand_locked"])

    def test_grasp_effort_alone_does_not_confirm_without_position_resistance(self):
        self.device.responses["right"] = "held_effort"
        self.plugin.dispatch("prepare_grasp", {"handoff": handoff()})
        res = self.plugin.dispatch("grasp", {"handoff": handoff(), "wait_s": 0.2})
        self.assertFalse(res["confirmed_held"])
        self.assertEqual(res["outcome"], "empty")
        self.assertFalse(res["feedback"]["effort_used_for_judgement"])

    def test_missing_feedback_is_uncertain_and_keeps_protection_latch(self):
        self.plugin.dispatch("prepare_grasp", {"handoff": handoff()})
        self.device.responses["right"] = "no_feedback"
        self.plugin._feedback_max_age_s = 0.01
        time.sleep(0.02)
        res = self.plugin.dispatch("grasp", {"handoff": handoff(), "wait_s": 0.05})
        self.assertIsNone(res["held"])
        self.assertFalse(res["confirmed_held"])
        self.assertEqual(res["outcome"], "no_feedback")
        self.assertTrue(res["hand_locked"])
        self.assertTrue(self.plugin.is_holding("right"))
        check = self.plugin.dispatch("check_grasp", {"handoff": handoff()})
        self.assertEqual(check["outcome"], "no_feedback")
        self.assertIsNone(check["held"])

    def test_check_grasp_detects_slip_without_new_command(self):
        self.plugin.dispatch("prepare_grasp", {"handoff": handoff()})
        self.plugin.dispatch("grasp", {"handoff": handoff(), "wait_s": 0.2})
        self.assertTrue(self.plugin.is_holding("right"))
        commands = len(self.device.commands)
        # Object slipped out: fingers continue closing to the commanded position.
        commanded = self.device.commands[-1][1]
        self.device.positions["right"] = commanded
        self.device.efforts["right"] = 0.0
        check = self.plugin.dispatch("check_grasp", {"handoff": handoff()})
        self.assertEqual(check["state"], "ok")
        self.assertFalse(check["held"])
        self.assertFalse(check["confirmed_held"])
        self.assertEqual(check["outcome"], "empty")
        self.assertFalse(self.plugin.is_holding("right"))
        self.assertEqual(len(self.device.commands), commands)

    def test_prepare_refuses_when_gripper_never_reaches_preshape(self):
        def stuck(side, position):
            self.device.commands.append((side, float(position)))
            self.device.received[side] = time.monotonic()

        self.device.eef_grasp_command = stuck
        res = self.plugin.dispatch("prepare_grasp", {"handoff": handoff()})
        self.assertEqual(res["state"], "error")
        self.assertEqual(res["code"], "preshape_not_settled")
        self.assertEqual(self.plugin.committed_grasps(), {})
        self.assertAlmostEqual(self.device.positions["right"], 0.927)

    def test_grasp_does_not_confirm_stationary_old_position(self):
        prepared = self.plugin.dispatch("prepare_grasp", {"handoff": handoff()})
        self.assertTrue(prepared["prepared"])

        def stuck_at_preshape(side, position):
            # Command accepted, but the actuator has not moved from the
            # pre-command pose yet.  A settled old pose must not be reported
            # as a confirmed grasp.
            self.device.commands.append((side, float(position)))
            self.device.received[side] = time.monotonic()

        self.device.eef_grasp_command = stuck_at_preshape
        res = self.plugin.dispatch("grasp", {"handoff": handoff(), "wait_s": 0.05})
        self.assertFalse(res["confirmed_held"])
        self.assertIsNone(res["held"])
        self.assertEqual(res["outcome"], "uncertain")
        self.assertEqual(res["grasp_status"], "uncertain")
        self.assertTrue(self.plugin.is_holding("right"))

    def test_check_grasp_does_not_confirm_without_closure_evidence(self):
        prepared = self.plugin.dispatch("prepare_grasp", {"handoff": handoff()})
        self.plugin.dispatch("grasp", {"handoff": handoff(), "wait_s": 0.2})
        self.assertTrue(self.plugin.is_holding("right"))
        self.plugin._check_settle_s = 0.05
        # Fingers are back at the pre-grasp open pose; being stationary there
        # is not evidence that an object is held.
        self.device.positions["right"] = prepared["preshape_position"]
        self.device.received["right"] = time.monotonic()
        check = self.plugin.dispatch("check_grasp", {"side": "right"})
        self.assertFalse(check["confirmed_held"])
        self.assertIsNone(check["held"])
        self.assertEqual(check["outcome"], "uncertain")
        self.assertTrue(self.plugin.is_holding("right"))

    def test_release_keeps_holding_latch_if_gripper_never_opens(self):
        self.plugin.dispatch("prepare_grasp", {"handoff": handoff()})
        self.plugin.dispatch("grasp", {"handoff": handoff(), "wait_s": 0.2})
        self.assertTrue(self.plugin.is_holding("right"))
        held_position = self.device.positions["right"]

        def stuck_closed(side, position):
            self.device.commands.append((side, float(position)))
            self.device.received[side] = time.monotonic()

        self.device.eef_grasp_command = stuck_closed
        res = self.plugin.dispatch("release", {"side": "right"})
        self.assertEqual(res["state"], "error")
        self.assertEqual(res["code"], "release_not_settled")
        self.assertTrue(self.plugin.is_holding("right"))
        self.assertIn("right", self.plugin.committed_grasps())
        self.assertAlmostEqual(self.device.positions["right"], held_position)

    def test_check_grasp_before_any_grasp_errors(self):
        res = self.plugin.dispatch("check_grasp", {"side": "right"})
        self.assertEqual(res["state"], "error")
        self.assertEqual(res["code"], "no_grasp_plan")

    def test_grasp_committed_plan_mismatch_is_refused_before_moving(self):
        self.plugin.dispatch("prepare_grasp", {"handoff": handoff(), "force_level": "gentle"})
        commands = len(self.device.commands)
        res = self.plugin.dispatch("grasp", {"handoff": handoff(), "force_level": "firm"})
        self.assertEqual(res["state"], "error")
        self.assertEqual(res["code"], "grasp_plan_mismatch")
        self.assertEqual(len(self.device.commands), commands)
        moved = handoff(target_position_base=[0.5, 0.0, 0.8])
        res = self.plugin.dispatch("grasp", {"handoff": moved, "force_level": "gentle"})
        self.assertEqual(res["code"], "grasp_plan_mismatch")
        # Explicit "auto" means "use the committed plan", not the medium default.
        ok = self.plugin.dispatch("grasp", {"handoff": handoff(), "force_level": "auto", "wait_s": 0.2})
        self.assertTrue(ok["confirmed_held"])
        self.assertEqual(ok["force_level"], "gentle")

    def test_direct_grasp_without_prepare_still_uses_width_and_force(self):
        self.device.positions["right"] = 0.0  # already open; direct closure can straddle the object
        res = self.plugin.dispatch("grasp", {"handoff": handoff(), "force_level": "firm", "wait_s": 0.2})
        self.assertTrue(res["confirmed_held"])
        self.assertEqual(res["force_level"], "firm")
        self.assertIsNone(res["plan_id"])
        self.assertFalse(res["prepared"])

    def test_release_opens_and_clears_latch_and_plan(self):
        self.plugin.dispatch("prepare_grasp", {"handoff": handoff()})
        self.plugin.dispatch("grasp", {"handoff": handoff(), "wait_s": 0.2})
        self.assertTrue(self.plugin.is_holding("right"))
        res = self.plugin.dispatch("release", {"side": "auto"})
        self.assertEqual(res["mode"], "release")
        self.assertTrue(res["released"])
        self.assertEqual(self.device.commands[-1], ("right", 0.0))
        self.assertFalse(self.plugin.is_holding("right"))
        self.assertEqual(self.plugin.held_sides(), [])
        self.assertEqual(self.plugin.committed_grasps(), {})
        res = self.plugin.dispatch("check_grasp", {"side": "right"})
        self.assertEqual(res["code"], "no_grasp_plan")

    def test_dry_run_never_commands_hardware_and_does_not_confirm(self):
        device = FakeGripperDevice()
        plugin = PantherEefGraspPlugin(device, eef_config(dry_run=True), "ns")
        prepared = plugin.dispatch("prepare_grasp", {"handoff": handoff(), "force_level": "medium"})
        self.assertEqual(prepared["state"], "dry_run")
        self.assertTrue(prepared["prepared"])
        res = plugin.dispatch("grasp", {"handoff": handoff(), "wait_s": 0.1})
        self.assertEqual(res["state"], "dry_run")
        self.assertIsNone(res["held"])
        self.assertFalse(res["confirmed_held"])
        self.assertEqual(res["outcome"], "dry_run")
        self.assertEqual(device.commands, [])
        self.assertFalse(plugin.is_holding("right"))

    def test_legacy_grasp_type_is_accepted_and_ignored(self):
        res = self.plugin.dispatch("plan_grasp", {"handoff": handoff(), "grasp_type": "power"})
        self.assertEqual(res["state"], "ok")
        self.assertEqual(res["legacy_grasp_type_ignored"], "power")
        self.assertEqual(res["grasp_type"], "parallel")
        bad = self.plugin.dispatch("plan_grasp", {"handoff": handoff(), "grasp_type": "spherical"})
        self.assertEqual(bad["state"], "error")

    def test_bridge_payload_publishes_motus_grasp_ack_and_dedupes_retry(self):
        payload = {
            "schema": GRASP_SCHEMA,
            "req_id": "req-1",
            "op": "prepare_grasp",
            "side": "auto",
            "force_level": "medium",
            "handoff": handoff(),
            "stamp_ms": int(time.time() * 1000),
        }
        ack = self.plugin._handle_bridge_payload(payload)
        self.assertEqual(ack["schema"], GRASP_SCHEMA)
        self.assertEqual(ack["req_id"], "req-1")
        self.assertEqual(ack["op"], "prepare_grasp")
        self.assertEqual(ack["status"], "done")
        self.assertEqual(ack["plan_id"], self.plugin.committed_grasps()["right"]["plan_id"])
        commands = len(self.device.commands)
        acks = len(self.device._bridge.published)
        ack2 = self.plugin._handle_bridge_payload(payload)
        self.assertEqual(ack2, ack)
        self.assertEqual(len(self.device.commands), commands)  # duplicate did not re-run hardware
        self.assertEqual(len(self.device._bridge.published), acks + 1)
        self.assertEqual(self.device._bridge.published[-1][0], "eef_grasp_state")
        self.assertEqual(self.device._bridge.published[-1][1]["req_id"], "req-1")

        stale = dict(payload, req_id="old", stamp_ms=int(time.time() * 1000) - 60_000)
        self.assertIsNone(self.plugin._handle_bridge_payload(stale))

    def test_settle_wait_honors_task_stop_event(self):
        device = FakeGripperDevice()
        plugin = PantherEefGraspPlugin(device, eef_config(poll_interval_s=0.001), "ns")
        tick = {"n": 0}

        def changing_sample(side, *, max_age_s=0.5):
            tick["n"] += 1
            base = device.gripper_sample(side, max_age_s=max_age_s)
            # Never settles, so only the cancellation event can end this wait.
            base["position"] = 0.2 + 0.01 * (tick["n"] % 2)
            return base

        device.gripper_sample = changing_sample
        cancel = threading.Event()
        timer = threading.Timer(0.05, cancel.set)
        timer.start()
        started = time.monotonic()
        _position, steady, _feedback = plugin._wait_settled(
            "right", 0.0, 2.0, cancel_event=cancel
        )
        elapsed = time.monotonic() - started
        timer.cancel()
        self.assertFalse(steady)
        self.assertLess(elapsed, 1.0)

    def test_inflight_gripper_command_is_protected_from_other_owners(self):
        self.plugin._mark_inflight("right")
        self.assertTrue(self.plugin.is_holding("right"))
        self.assertEqual(self.plugin.held_sides(), ["right"])
        self.plugin._clear_inflight("right")
        self.assertFalse(self.plugin.is_holding("right"))

    def test_stop_bridge_signals_cancel_before_waiting_for_io_lock(self):
        worker_stop = threading.Event()
        closing = threading.Event()
        self.plugin._bridge_stop = worker_stop
        self.plugin._bridge_closing = closing
        self.plugin._bridge_worker = None
        self.plugin._bridge_process = None
        self.plugin._bridge_inbox = None
        self.plugin._io_lock.acquire()
        thread = threading.Thread(target=self.plugin._stop_bridge)
        try:
            thread.start()
            self.assertTrue(worker_stop.wait(0.3))
            self.assertTrue(closing.is_set())
        finally:
            self.plugin._io_lock.release()
            thread.join(timeout=2.0)
        self.assertFalse(thread.is_alive())
        self.assertIsNone(self.plugin._bridge_stop)


if __name__ == "__main__":
    unittest.main()

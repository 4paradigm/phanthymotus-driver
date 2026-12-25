"""Schema/adapter contract tests for Adam RL locomotion."""

from __future__ import annotations

import sys
import time
import threading
from unittest.mock import patch
import types
import unittest
from pathlib import Path

sys.modules.setdefault("numpy", types.ModuleType("numpy"))
sys.path.insert(0, str(Path(__file__).parent))

import device
from device import (
    MotionPlugin,
    RlLocoPlugin,
)


class _Grpc:
    def __init__(self):
        self.mode = None
        self.state = {
            "success": True,
            "fsm_state": "STOP",
            "switchable_states": ["STOP", "STAND_WALK", "MULTI_AGENT", "MOTION_TRACK"],
            "available_actions": ["SetMotion", "SetTrackingMotion"],
        }
        self.control_state = {"success": True, "domain_id": 1}

    def set_mode(self, mode):
        self.mode = mode
        self.state["fsm_state"] = mode
        return {"success": True, "current_state": mode}

    def set_control_mode(self, domain_id):
        self.domain_id = domain_id
        return {"success": True, "domain_id": domain_id}

    def set_velocity(self, vx, vy, vyaw):
        self.velocity = (vx, vy, vyaw)
        return {"success": True}

    def set_height(self, height):
        self.height = height
        return {"success": True}

    def get_robot_state(self):
        return dict(self.state)

    def set_tracking_motion(self, motion_file):
        self.tracking_motion = motion_file
        return {"success": True, "current_tracking_motion": motion_file}

    def get_control_state(self):
        return dict(self.control_state)

    def set_motion(self, command, motion_file):
        self.motion = (command, motion_file)
        if command == "STOP":
            self.state["motion_playing"] = False
        return {"success": True, "current_motion": motion_file}

    def shutdown(self, force=False):
        self.shutdown_force = force
        return {"success": True}


class LocoContractTests(unittest.TestCase):
    def test_loco_hides_mode_and_automatically_enters_walking_state(self):
        grpc = _Grpc()
        plugin = RlLocoPlugin({}, "adam", None, grpc)

        schema = plugin.get_tool()["inputSchema"]
        self.assertEqual(["move", "set_height", "stop"], schema["properties"]["action"]["enum"])
        self.assertNotIn("target_state", schema["properties"])
        self.assertNotIn("set_mode", schema["x-action-params"])
        self.assertEqual(0.1, schema["properties"]["duration_s"]["minimum"])
        self.assertEqual(30.0, schema["properties"]["duration_s"]["maximum"])
        self.assertEqual(-1.0, schema["properties"]["vx"]["minimum"])
        self.assertEqual(1.0, schema["properties"]["height"]["maximum"])

        result = plugin.dispatch("move", {
            "vx": 0.2, "vy": 0.0, "vyaw": -0.1, "duration_s": 1.0,
        })
        self.assertEqual(grpc.mode, "STAND_WALK")
        self.assertEqual((0.2, 0.0, -0.1), grpc.velocity)
        self.assertTrue(result["success"])
        self.assertTrue(result["auto_stop"])

    def test_loco_rejects_unbounded_move(self):
        grpc = _Grpc()
        plugin = RlLocoPlugin({}, "adam", None, grpc)
        result = plugin.dispatch("move", {"vx": 0.2, "vy": 0.0, "vyaw": 0.0})
        self.assertEqual("INVALID_ARGUMENT", result["code"])

    def test_loco_height_and_stop_use_direct_motion_requests(self):
        grpc = _Grpc()
        plugin = RlLocoPlugin({}, "adam", None, grpc)

        plugin.dispatch("set_height", {"height": 0.1})
        self.assertEqual(0.1, grpc.height)
        result = plugin.dispatch("stop", {})
        self.assertTrue(result["success"])
        self.assertEqual("idle", result["state"])
        self.assertEqual((0.0, 0.0, 0.0), grpc.velocity)

    def test_focused_execution_cards_are_registered_contracts(self):
        grpc = _Grpc()
        cards = [
            MotionPlugin({}, "adam", None, grpc),
        ]
        self.assertEqual(
            {"motion"},
            {card.get_tool()["name"] for card in cards},
        )
        self.assertIn("上半身", cards[0].get_tool()["description"])

    def test_motion_card_uses_robot_side_files(self):
        grpc = _Grpc()
        motion = MotionPlugin({}, "adam", None, grpc)
        motion.dispatch("play", {"motion_file": "Sources/motion/Wave.txt"})
        self.assertEqual(("PLAY", "Sources/motion/Wave.txt"), grpc.motion)
        motion.dispatch("stop", {})
        self.assertEqual(("STOP", ""), grpc.motion)

    def test_motion_card_answers_the_canvas_lifecycle_verbs(self):
        grpc = _Grpc()
        motion = MotionPlugin({}, "adam", None, grpc)
        self.assertEqual({"state": "ready"}, motion.dispatch("start", {}))
        self.assertIsNotNone(motion.dispatch("info", {}))
        self.assertIsNotNone(motion.dispatch("stop", {}))
        # Only the lifecycle verbs are answered; anything else still declines
        # so the bundle reports it as an unknown action.
        self.assertIsNone(motion.dispatch("teleport", {}))

    def test_timed_move_declares_and_reports_completion(self):
        grpc = _Grpc()
        plugin = RlLocoPlugin({}, "adam", None, grpc)

        completion = plugin.get_tool()["inputSchema"]["x-completion"]
        self.assertEqual(["move"], completion["actions"])
        # Must outlast the 30s maximum duration plus the reporting round trip.
        self.assertGreaterEqual(completion["timeout"], 30)

        reported = []
        original = device._notify_action_completion
        device._notify_action_completion = (
            lambda action_id, status, result, tool:
            reported.append((action_id, status, tool)))
        try:
            result = plugin.dispatch("move", {
                "vx": 0.2, "vy": 0.0, "vyaw": 0.0, "duration_s": 0.1,
            })
            deadline = time.monotonic() + 2.0
            while not reported and time.monotonic() < deadline:
                time.sleep(0.02)
        finally:
            device._notify_action_completion = original

        self.assertTrue(result["action_id"].startswith("adam_loco_move_"))
        self.assertEqual([(result["action_id"], "completed", "loco")], reported)

    def test_superseded_timed_move_is_reported_cancelled(self):
        grpc = _Grpc()
        plugin = RlLocoPlugin({}, "adam", None, grpc)
        reported = []
        original = device._notify_action_completion
        device._notify_action_completion = (
            lambda action_id, status, result, tool:
            reported.append((action_id, status)))
        try:
            first = plugin.dispatch("move", {
                "vx": 0.2, "vy": 0.0, "vyaw": 0.0, "duration_s": 5.0,
            })
            # An explicit stop ends the move long before its timer is due;
            # Agent Core must not keep waiting on the declared timeout.
            plugin.dispatch("stop", {})
        finally:
            device._notify_action_completion = original

        self.assertEqual([(first["action_id"], "cancelled")], reported)
        self.assertEqual((0.0, 0.0, 0.0), grpc.velocity)


    def test_rejected_timed_stop_reports_failure(self):
        grpc = _Grpc()
        move = RlLocoPlugin({}, "sim", None, grpc)
        done = threading.Event()
        with patch.object(device, "_notify_action_completion", side_effect=lambda *a: done.set()) as notify:
            result = move.dispatch("move", {"vx": 0.2, "duration_s": 0.1})
            with patch.object(grpc, "set_velocity", return_value={"success": False, "code": "UNAVAILABLE"}):
                self.assertTrue(done.wait(2))
            self.assertEqual(notify.call_args.args[:2], (result["action_id"], "failed"))
            self.assertEqual(notify.call_args.args[2]["stop_result"]["code"], "UNAVAILABLE")
            move.stop()
            self.assertEqual(grpc.velocity, (0.0, 0.0, 0.0))

    def test_rejected_explicit_stop_keeps_the_original_timer_and_does_not_report_idle(self):
        grpc = _Grpc()
        plugin = RlLocoPlugin({}, "sim", None, grpc)
        # Trigger the actual scheduled callback deterministically after the rejection.
        with patch.object(device.threading, "Timer") as timer, patch.object(device, "_notify_action_completion") as notify:
            accepted = plugin.dispatch("move", {"vx": 0.2, "duration_s": 1})
            with patch.object(grpc, "set_velocity", return_value={"success": False, "code": "UNAVAILABLE"}):
                rejected = plugin.dispatch("stop", {})
            self.assertEqual(rejected, {"success": False, "code": "UNAVAILABLE"})
            self.assertEqual(grpc.velocity, (0.2, 0.0, 0.0))
            notify.assert_not_called()
            callback = timer.call_args.args[1]
            callback(*timer.call_args.kwargs["args"])
            self.assertEqual(grpc.velocity, (0.0, 0.0, 0.0))
            self.assertEqual(notify.call_args.args[:2], (accepted["action_id"], "completed"))

    def test_rejected_replacement_keeps_original_timeout(self):
        grpc = _Grpc()
        move = RlLocoPlugin({}, "sim", None, grpc)
        done = threading.Event()
        with patch.object(device, "_notify_action_completion", side_effect=lambda *a: done.set()) as notify:
            original = move.dispatch("move", {"vx": 0.2, "duration_s": 0.2})
            with patch.object(grpc, "set_velocity", return_value={"success": False}):
                self.assertFalse(move.dispatch("move", {"vx": 0.4, "duration_s": 2})["success"])
            self.assertTrue(done.wait(2))
            self.assertEqual(notify.call_args.args[:2], (original["action_id"], "completed"))
            self.assertEqual(grpc.velocity, (0.0, 0.0, 0.0))

    def test_stop_during_mode_preparation_prevents_late_move(self):
        grpc = _Grpc()
        move = RlLocoPlugin({}, "sim", None, grpc)
        started, proceed = threading.Event(), threading.Event()
        response = {}

        def prepare(client):
            started.set()
            return {"success": proceed.wait(2)}

        with patch.object(device, "_ensure_rl_locomotion", side_effect=prepare):
            worker = threading.Thread(target=lambda: response.update(move.dispatch("move", {"vx": 0.3, "duration_s": 1})))
            worker.start()
            self.assertTrue(started.wait(1))
            move.dispatch("stop", {})
            proceed.set()
            worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(response["code"], "SUPERSEDED")
        self.assertEqual(grpc.velocity, (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()

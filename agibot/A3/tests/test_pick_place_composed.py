"""vision_pick_and_drop composition tests; no ROS, network or robot."""
from copy import deepcopy
from pathlib import Path
import sys
import threading
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from agibot.A3.pick_place.composed import ExistingCardExecutor, LEFT_ARM, RIGHT_ARM


class FakeMode:
    def __init__(self, ready=True):
        self.ready = ready
        self.calls = []

    def dispatch(self, action, args):
        self.calls.append((action, deepcopy(args)))
        return {"current": "MOTION" if self.ready else "PASSIVE",
                "ready_for_motion": self.ready}


class FakeArm:
    def __init__(self, feedback):
        self.feedback = feedback
        self.calls = []

    def dispatch(self, action, args):
        self.calls.append((action, deepcopy(args)))
        if action == "stop":
            return {"state": "idle"}
        self.feedback["position"] = list(args["left"]) + list(args["right"])
        return {"state": "published"}


class FakeHand:
    def __init__(self):
        self.calls = []

    def dispatch(self, action, args):
        self.calls.append((action, deepcopy(args)))
        return {"state": "published"}


def trajectory():
    start = {name: 0.0 for name in RIGHT_ARM}
    close = {name: 0.1 for name in RIGHT_ARM}
    release = {name: 0.2 for name in RIGHT_ARM}
    return {
        "start": start,
        "frames": [
            {"phase": "approach", "q": close, "event": None},
            {"phase": "grasp", "q": close, "event": "close"},
            {"phase": "place", "q": release, "event": "release"},
        ],
    }


class ExistingCardExecutorTests(unittest.TestCase):
    def setUp(self):
        self.feedback = {"name": list(LEFT_ARM + RIGHT_ARM), "position": [0.0] * 14}
        self.arm = FakeArm(self.feedback)
        self.hand = FakeHand()
        self.mode = FakeMode()
        self.config = {
            "hardware_execution_enabled": True,
            "right_hand_open_profile": [0] * 10,
            "right_hand_soft_close_profile": [500] * 10,
            "command_stride_frames": 1,
            "arm_command_burst_ms": 100,
            "hand_duration_ms": 100,
            "hand_dwell_s": 0.1,
            "settle_tolerance_rad": 0.01,
            "settle_timeout_s": 1.0,
            "start_tolerance_rad": 0.01,
        }

    def executor(self, *, mode=None):
        return ExistingCardExecutor(
            self.arm, self.hand, mode or self.mode,
            lambda key: deepcopy(self.feedback), config=self.config,
            wait=lambda cancel, seconds: cancel.is_set())

    def test_sequences_only_existing_cards_with_feedback(self):
        result = self.executor().run(trajectory(), threading.Event())
        self.assertEqual(result["state"], "execution_completed")
        self.assertEqual(result["physical_grasp_confirmed"], False)
        self.assertEqual([call[1]["right"] for call in self.hand.calls],
                         [[0] * 10, [500] * 10, [0] * 10])
        self.assertTrue(self.arm.calls)
        self.assertTrue(all(action == "send" for action, _ in self.arm.calls))
        self.assertEqual(self.mode.calls, [("get_state", {})])

    def test_cancel_before_first_target_sends_nothing(self):
        cancel = threading.Event()
        cancel.set()
        result = self.executor().run(trajectory(), cancel)
        self.assertEqual(result["state"], "execution_cancelled")
        self.assertTrue(all(a == "stop" for a, _ in self.arm.calls))
        self.assertEqual(self.hand.calls, [])
        self.assertFalse(result["physical_stop_confirmed"])

    def test_missing_left_feedback_never_calls_send(self):
        self.feedback = {"name": list(RIGHT_ARM), "position": [0.] * 7}
        with self.assertRaisesRegex(RuntimeError, "both arms"):
            self.executor().run(trajectory(), threading.Event())
        self.assertFalse(self.arm.calls)

    def test_hold_failure_prevents_hand_command(self):
        self.arm.dispatch = lambda action, args: {"state": "idle"} if action == "stop" else {"state": "rejected"}
        result = self.executor().run(trajectory(), threading.Event())
        self.assertEqual(result["state"], "execution_failed")
        self.assertEqual(self.hand.calls, [])
        self.assertTrue(result["software_stop_confirmed"])

    def test_hand_window_waits_before_next_stage(self):
        waits = []
        executor = self.executor()
        executor.wait = lambda cancel, seconds: waits.append(seconds) or cancel.is_set()
        result = executor.run(trajectory(), threading.Event())
        self.assertEqual(result["state"], "execution_completed")
        self.assertGreaterEqual(sum(seconds >= .2 for seconds in waits), 3)
        self.assertTrue(all(len(args["left"]) == len(args["right"]) == 7 for action,args in self.arm.calls if action == "send"))

    def test_hand_rejection_stops_arm_and_blocks_following_stages(self):
        self.hand.dispatch = lambda action, args: {"state": "rejected"}
        result = self.executor().run(trajectory(), threading.Event())
        self.assertEqual(result["state"], "execution_failed")
        self.assertTrue(result["software_stop_confirmed"])
        self.assertEqual([action for action, _ in self.arm.calls], ["send", "stop"])
        self.assertIsNone(result["physical_stop_confirmed"])

    def test_cancel_during_hand_window_stops_arm(self):
        cancel = threading.Event()
        executor = self.executor()
        def wait(event, seconds):
            event.set()
            return True
        executor.wait = wait
        result = executor.run(trajectory(), cancel)
        self.assertEqual(result["state"], "execution_cancelled")
        self.assertTrue(result["software_stop_confirmed"])
        self.assertEqual([action for action, _ in self.arm.calls], ["send", "stop"])
        self.assertEqual(len(self.hand.calls), 1)

    def test_mode_and_measured_hand_profiles_gate_execution(self):
        with self.assertRaisesRegex(RuntimeError, "mc_mode"):
            self.executor(mode=FakeMode(False)).run(trajectory(), threading.Event())
        self.config["right_hand_soft_close_profile"] = None
        with self.assertRaisesRegex(ValueError, "right_hand_soft_close_profile"):
            self.executor().run(trajectory(), threading.Event())


if __name__ == "__main__":
    unittest.main()

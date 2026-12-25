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

    def test_keypoints_adapt_to_size_and_preserve_stage_events(self):
        executor = self.executor()
        def path(distance):
            start = dict.fromkeys(RIGHT_ARM, 0.)
            frames = [{"phase":"approach", "q": {n:distance*i/100 for n in RIGHT_ARM}}
                      for i in range(1,101)]
            frames[-1]["event"] = "close"
            return {"start":start,"frames":frames}
        small=executor._selected(path(.05))
        large=executor._selected(path(.5))
        self.assertEqual(len(small),1)
        self.assertEqual(len(large), 2)
        slow = path(.5)
        slow["speed_rad_s"] = .1
        self.assertEqual(len(executor._selected(slow)), 3)
        self.assertEqual(large[-1][1]["event"],"close")
        self.assertEqual(large[-1][0],99)

    def test_path_bend_and_shortcut_collision_preserve_intermediate_goal(self):
        from types import SimpleNamespace
        start=dict.fromkeys(RIGHT_ARM,0.)
        mid=dict(start); mid[RIGHT_ARM[1]]=.04
        end=dict(start); end[RIGHT_ARM[0]]=.05
        frames=[{"phase":"approach","q":mid},{"phase":"approach","q":end}]
        executor=self.executor()
        self.assertEqual(len(executor._selected({"start":start,"frames":frames})),2)
        mid[RIGHT_ARM[1]]=.005
        executor.checker=SimpleNamespace(path=lambda a,b,**kw: {"clear": not (a==start and b==end)})
        self.assertEqual(len(executor._selected({"start":start,"frames":frames})),2)

    def test_keypoints_preserve_joint_reversal_and_waypoint_boundary(self):
        executor = self.executor()
        start = dict.fromkeys(RIGHT_ARM, 0.)
        frames = []
        for position, waypoint in ((.08, "entry"), (.02, "entry"),
                                   (.09, "entry"), (.10, "exit")):
            q = dict(start)
            q[RIGHT_ARM[0]] = position
            frames.append({"phase": "approach", "waypoint": waypoint, "q": q})
        selected = executor._selected({"start": start, "frames": frames})
        self.assertEqual([index for index, _ in selected], [0, 1, 2, 3])

    def test_motion_windows_scale_with_distance_and_wait_for_feedback(self):
        executor = self.executor()
        start = dict.fromkeys(RIGHT_ARM, 0.)
        frames = []
        for distance in (.025, .20):
            frames.append({"phase": "approach", "q": dict.fromkeys(RIGHT_ARM, distance)})
        plan = {"start": start, "frames": frames, "speed_rad_s": .25}
        # Keep both points mandatory while testing the dispatch contract.
        frames[0]["waypoint"] = "entry"
        frames[1]["waypoint"] = "approach"
        pending = []
        def dispatch(action, args):
            self.arm.calls.append((action, deepcopy(args)))
            if action == "stop":
                return {"state": "idle"}
            pending[:] = args["left"] + args["right"]
            return {"state": "published"}
        def wait(cancel, seconds):
            self.feedback["position"] = list(pending)
            return cancel.is_set()
        self.arm.dispatch = dispatch
        executor.wait = wait
        result = executor.run(plan, threading.Event())
        self.assertEqual(result["state"], "execution_completed")
        self.assertEqual(result["reached_keypoints"], 2)
        durations = [args["duration_ms"] for _, args in self.arm.calls]
        self.assertEqual(durations[:2], [200, 100])
        self.assertTrue(700 <= durations[2] <= 701)

    def test_stalled_intermediate_keypoint_blocks_next_target(self):
        self.config["keypoint_max_delta_rad"] = .2
        executor = self.executor()
        time_s = [0.]
        executor.clock = lambda: time_s[0]
        def wait(cancel, seconds):
            time_s[0] += seconds
            return cancel.is_set()
        executor.wait = wait
        def dispatch(action, args):
            self.arm.calls.append((action, deepcopy(args)))
            return {"state": "idle" if action == "stop" else "published"}
        self.arm.dispatch = dispatch
        plan = trajectory()
        plan["frames"][0]["q"] = dict.fromkeys(RIGHT_ARM, .1)
        plan["frames"][1]["phase"] = "approach"
        plan["frames"][1]["q"] = dict.fromkeys(RIGHT_ARM, .35)
        plan["frames"][1]["event"] = None
        plan["frames"].insert(1, {"phase": "approach", "q": dict.fromkeys(RIGHT_ARM, .2)})
        result = executor.run(plan, threading.Event())
        self.assertEqual(result["state"], "execution_failed")
        self.assertEqual(result["reached_keypoints"], 0)
        self.assertTrue(result["software_stop_confirmed"])
        self.assertTrue(all(args["right"][0] <= .2 for action, args in self.arm.calls if action == "send"))
        self.assertEqual(len(self.hand.calls), 1)

    def test_mode_and_measured_hand_profiles_gate_execution(self):
        with self.assertRaisesRegex(RuntimeError, "mc_mode"):
            self.executor(mode=FakeMode(False)).run(trajectory(), threading.Event())
        self.config["right_hand_soft_close_profile"] = None
        with self.assertRaisesRegex(ValueError, "right_hand_soft_close_profile"):
            self.executor().run(trajectory(), threading.Event())


if __name__ == "__main__":
    unittest.main()

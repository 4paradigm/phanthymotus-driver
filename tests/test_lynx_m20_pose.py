import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"),
                str(Path(__file__).resolve().parents[1])]
from body_pose import BodyPose
from device import M20MotionPlugin


class TestPose(unittest.TestCase):
    def setUp(self):
        self.n = SimpleNamespace(lock=threading.Lock(), values={}, _received_at={},
                                 native=Mock(enabled=True), _motion_command=None,
                                 _motion_shutdown=False, is_pro=True)
        self.pose = BodyPose(self.n, Mock(), True)
        self.n.pose = self.pose
        self.pose.start()
        self.addCleanup(self.pose.stop)
        self.call = self.pose.dispatch
        self.sample(4097)

    def sample(self, gait, velocity=0, age=0):
        with self.n.lock:
            self.n.values["motion_info"] = {"data": {
                "motion_state": {"state": 17}, "gait_state": {"gait": gait},
                "vel_x": velocity, "vel_y": 0, "vel_yaw": 0}}
            self.n._received_at["motion_info"] = time.monotonic() - age

    def enter(self):
        self.call("enter", {})
        self.n.native.request.assert_called_with(2, 23, {"GaitParam": 61441})
        self.sample(61441)
        self.assertEqual(self.call("status", {})["phase"], "ready")

    def test_transition(self):
        self.call("enter", {})
        with self.assertRaises(RuntimeError):
            self.call("adjust", {"z": .1})
        self.n.native.send_velocity.assert_not_called()
        self.sample(61441)
        self.call("adjust", {"pitch": .1, "z": -.1, "duration": .1})
        frame = self.n.native.send_velocity.call_args.args[1]
        self.assertEqual(frame, dict(X=0, Y=0, Z=-.1, Pitch=.1, Roll=0, Yaw=0))
        self.wait_zero()
        self.call("exit", {})
        self.n.native.request.assert_called_with(2, 23, {"GaitParam": 4097})
        self.sample(4097)
        self.assertEqual(self.call("status", {})["phase"], "idle")

    def wait_zero(self):
        end = time.monotonic() + 1
        while time.monotonic() < end:
            if not any(self.n.native.send_velocity.call_args.args[1].values()):
                return
            time.sleep(.01)
        self.fail("no zero frame")

    def test_bad_feedback(self):
        for speed, age in [(1, 0), (None, 0), (0, 1)]:
            self.sample(4097, speed, age)
            with self.assertRaises(RuntimeError):
                self.call("enter", {})
        self.n.native.request.assert_not_called()

    def test_interlock(self):
        self.enter()
        with self.assertRaises(RuntimeError):
            M20MotionPlugin(self.n).dispatch("axis", {"x": .1})
        self.call("adjust", {"roll": .1})
        self.sample(4097)
        self.wait_zero()
        self.assertEqual(self.call("status", {})["phase"], "fault")

    def test_limits(self):
        self.enter()
        for args in [{}, {"x": True}, {"z": float("nan")}, {"yaw": 2},
                     {"x": .1, "duration": 0}, {"xyz": 1}]:
            with self.assertRaises(ValueError):
                self.call("adjust", args)
        self.n.native.send_velocity.assert_not_called()


    def test_zero_failure_latches_fault(self):
        self.enter()
        self.call("adjust", {"x": .1})
        self.n.native.send_velocity.side_effect = OSError()
        with self.assertRaises(OSError):
            self.call("reset", {})
        self.assertEqual(self.call("status", {})["phase"], "fault")

    def test_no_replay_after_stop(self):
        self.enter()
        self.call("adjust", {"y": .1})
        self.call("stop", {})
        count = self.n.native.send_velocity.call_count
        time.sleep(.12)
        self.assertEqual(count, self.n.native.send_velocity.call_count)
        self.assertFalse(self.call("status", {})["active"])

    def test_stale_during_hold(self):
        self.enter()
        self.call("adjust", {"yaw": .1})
        self.sample(61441, age=.6)
        self.wait_zero()
        self.assertEqual(self.call("status", {})["phase"], "fault")

    def test_existing_stream(self):
        self.n._motion_command = {"command": 21}
        with self.assertRaises(RuntimeError):
            self.call("enter", {})
        self.n.native.request.assert_not_called()

    def test_failed_switch(self):
        self.n.native.request.side_effect = TimeoutError()
        with self.assertRaises(TimeoutError):
            self.call("enter", {})
        self.assertEqual(self.call("status", {})["phase"], "fault")
        self.wait_zero()

    def test_stop_during_switch(self):
        self.n.native.request.side_effect = lambda *_: self.call("stop", {})
        self.call("enter", {})
        self.sample(61441)
        with self.assertRaises(RuntimeError):
            self.call("adjust", {"pitch": .1})

    def test_disabled(self):
        self.pose.stop()
        disabled = BodyPose(self.n, Mock(), False)
        disabled.start()
        with self.assertRaises(RuntimeError):
            disabled.dispatch("enter", {})
        self.n.native.request.assert_not_called()

    def test_refresh_and_shutdown(self):
        self.enter()
        repeated = threading.Event()
        frames = []

        def record(cmd, frame):
            frames.append((cmd, frame))
            if len(frames) >= 2 and frame["X"]:
                repeated.set()

        self.n.native.send_velocity.side_effect = record
        self.call("adjust", {"x": .1})
        self.assertTrue(repeated.wait(.25))
        self.pose.stop()
        self.assertEqual([21] * len(frames), [cmd for cmd, _ in frames])
        self.assertTrue(all(not any(f.values()) for _, f in frames[-3:]))

    def test_external_stop(self):
        self.enter()
        self.n.stop_velocity = Mock()
        self.call("adjust", {"x": .1})
        M20MotionPlugin(self.n).dispatch("stop", {})
        self.wait_zero()
        self.assertEqual(self.call("status", {})["phase"], "fault")

    def test_no_motion_before_fresh_ack(self):
        self.n.native.request.side_effect = lambda *_: self.sample(61441)
        self.call("enter", {})
        with self.assertRaises(RuntimeError):
            self.call("adjust", {"x": .1})
        self.n.native.send_velocity.assert_not_called()

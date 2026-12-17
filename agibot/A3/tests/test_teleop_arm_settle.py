"""Deterministic CUT and feedback checks without ROS, devices or real-time waits."""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3 import teleop_bridge as bridge
from agibot.A3.teleop_kinematics import JOINT_NAMES, WAIST_NAMES


def sample(ms, stamp, *, names=JOINT_NAMES, speed=.01, group="arm"):
    header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=stamp))
    msg = SimpleNamespace(header=header, name=names, position=[0.] * len(names),
                          velocity=[0.] * (len(names) - 1) + [speed])
    return group, msg, ms * 1_000_000


class ArmSettleTest(unittest.TestCase):
    def observe(self, *events):
        settle = bridge.ArmSettle(bridge.JointSamples())
        settle.update(*sample(0, 100))
        settle.update(*sample(0, 100, names=WAIST_NAMES, group="waist"))
        writer = Mock()
        pending = iter(events)
        now = 0

        def deliver(timeout):
            nonlocal now
            writer.cut.assert_called_once_with()
            self.assertAlmostEqual(timeout, .4 - now / 1e9)
            event = next(pending, None)
            if event is None:
                now = 400_000_000
                return
            now = event[2]
            settle.update(*event)

        clock = SimpleNamespace(monotonic_ns=lambda: now, monotonic=lambda: now / 1e9)
        with patch.object(bridge, "time", clock), patch.object(settle.changed, "wait", deliver):
            return settle.cut_and_wait(writer, threading.Event())

    def test_pre_cut_duplicate_single_and_early_feedback_cannot_confirm(self):
        for events in ((), (sample(40, 101),), (sample(0, 101), sample(40, 102)),
                       (sample(10, 100), sample(40, 100)),
                       (sample(10, 101), sample(40, 101)), (sample(10, 101), sample(30, 102)),
                       (sample(10, 101), sample(250, 102)), (sample(390, 101), sample(400, 102))):
            with self.subTest(samples=[(ns, msg.header.stamp.nanosec) for _, msg, ns in events]):
                self.assertFalse(self.observe(*events)[0])

    def test_arm_or_waist_timestamp_regression_invalidates_the_cut(self):
        for reset in (sample(25, 99), sample(25, 99, names=WAIST_NAMES, group="waist")):
            self.assertFalse(self.observe(sample(10, 101), reset, sample(40, 102), sample(50, 103))[0])

    def test_moving_or_invalid_feedback_breaks_the_low_speed_sequence(self):
        short = sample(40, 102)
        short[1].velocity.pop()
        for bad in (short, sample(40, 102, speed=-.05), sample(40, 102, speed=float("nan")),
                    sample(40, 102, names=JOINT_NAMES[:-1] + ("other_joint",))):
            self.assertFalse(self.observe(sample(10, 101), bad, sample(50, 103))[0])

    def test_distinct_low_speed_samples_after_cut_confirm_even_at_lower_rates(self):
        self.assertEqual(self.observe(sample(10, 101, speed=.1), sample(20, 102),
                                      sample(40, 103, speed=-.02)), (True, .02))
        self.assertEqual(self.observe(sample(100, 101), sample(200, 102, names=JOINT_NAMES[::-1])),
                         (True, .01))

    def test_peak_velocity_uses_only_valid_samples_in_this_lease(self):
        settle = bridge.ArmSettle(bridge.JointSamples())
        settle.update(*sample(0, 100, speed=9.))
        settle.begin_measurement()
        self.assertIsNone(settle.peak_feedback)
        settle.update(*sample(1, 101, speed=-2.1))
        settle.update(*sample(2, 101, speed=3.))
        settle.update(*sample(3, 102, speed=float("nan")))
        settle.update(*sample(4, 103, speed=.01))
        self.assertEqual(settle.peak_feedback, 2.1)
        self.assertIsNone(settle.velocity)
        settle.begin_measurement()
        self.assertIsNone(settle.peak_feedback)

    def test_failed_cut_never_reaches_feedback_confirmation(self):
        writer = Mock()
        writer.cut.side_effect = RuntimeError("arm_publisher_cut_failed")
        settle = bridge.ArmSettle(bridge.JointSamples())
        with self.assertRaisesRegex(RuntimeError, "arm_publisher_cut_failed"):
            settle.cut_and_wait(writer, threading.Event())


if __name__ == "__main__":
    unittest.main()

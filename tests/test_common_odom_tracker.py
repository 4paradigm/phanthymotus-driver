"""Unit tests for the shared ROS-free common.motion.odom_tracker module."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.motion.odom_tracker import MotionAbort, OdomTracker, quat_to_yaw, rotate_2d


def yaw_to_quat(yaw_rad: float) -> list[float]:
    return [0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)]


class CommonOdomTrackerTest(unittest.TestCase):
    def _snap(self, *, received=10.0, stamp_ns=1_000_000_000, x=0.0, y=0.0, yaw=0.0, segment="seg-1"):
        return {
            "received": received,
            "segment": segment,
            "stamp_ns": stamp_ns,
            "pose": {"position": [x, y, 0.0], "quaternion": yaw_to_quat(yaw)},
            "vx": 0.0,
            "vy": 0.0,
            "wz": 0.0,
        }

    def test_quat_to_yaw_and_rotate_2d(self):
        self.assertAlmostEqual(quat_to_yaw(yaw_to_quat(math.pi / 2.0)), math.pi / 2.0)
        rx, ry = rotate_2d(1.0, 0.0, math.pi / 2.0)
        self.assertAlmostEqual(rx, 0.0, places=6)
        self.assertAlmostEqual(ry, 1.0, places=6)
        with self.assertRaises(ValueError):
            quat_to_yaw([0.0, 0.0, 0.0, 0.0])

    def test_unwraps_yaw_across_pi_boundary(self):
        tracker = OdomTracker(
            max_age_s=0.5,
            max_linear_mps=0.50,
            max_angular_rad_s=math.radians(90.0),
            pos_jump_slack_m=0.05,
            yaw_jump_slack_rad=math.radians(5.0),
            jump_speed_factor=1.5,
        )
        p1 = tracker.read(self._snap(received=10.0, stamp_ns=1_000_000_000, yaw=math.radians(175.0)), 10.0)
        p2 = tracker.read(self._snap(received=10.1, stamp_ns=1_100_000_000, yaw=math.radians(-175.0)), 10.1)
        self.assertAlmostEqual(math.degrees(p2.yaw - p1.yaw), 10.0, places=5)

    def test_rejects_stale_segment_change_regression_and_jump(self):
        tracker = OdomTracker(
            max_age_s=0.5,
            max_linear_mps=0.50,
            max_angular_rad_s=math.radians(45.0),
            pos_jump_slack_m=0.05,
            yaw_jump_slack_rad=math.radians(5.0),
            jump_speed_factor=1.5,
        )
        tracker.read(self._snap(received=10.0, stamp_ns=1_000_000_000), 10.0)

        with self.assertRaises(MotionAbort) as stale:
            tracker.read(self._snap(received=10.0, stamp_ns=1_000_000_000), 10.6)
        self.assertEqual(stale.exception.reason, "odom_stale")

        with self.assertRaises(MotionAbort) as seg:
            tracker.read(self._snap(received=10.1, stamp_ns=1_100_000_000, segment="seg-2"), 10.1)
        self.assertEqual(seg.exception.reason, "odom_segment_changed")

        with self.assertRaises(MotionAbort) as reg:
            tracker.read(self._snap(received=10.1, stamp_ns=900_000_000), 10.1)
        self.assertEqual(reg.exception.reason, "odom_stamp_regressed")

        # 0.25 m in 0.05 s exceeds 1.5 * 0.50 * 0.05 + 0.05 = 0.0875 m.
        with self.assertRaises(MotionAbort) as jump:
            tracker.read(self._snap(received=10.05, stamp_ns=1_050_000_000, x=0.25), 10.05)
        self.assertEqual(jump.exception.reason, "odom_jump")


if __name__ == "__main__":
    unittest.main()

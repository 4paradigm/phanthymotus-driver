"""Software preview only. No controller or ROS modules are required."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

with patch.object(sys, 'path', [str(Path(__file__).resolve().parents[1]), *sys.path]):
    from arm_teach_plan import plan_motion, sample, trim_frames


class TeachPlanTests(unittest.TestCase):
    def test_trim_round_trip_keeps_one_boundary_frame_and_the_interior_pause(self):
        idle = [0.] * 14
        moved = idle[:-1] + [.02]
        frames = [(i, q) for i, q in enumerate(
            [idle, idle, idle, moved, moved, idle, idle], start=10)]
        self.assertEqual(trim_frames(frames), [(0, idle), (1, moved), (2, moved), (3, idle)])
        for bad in [[], frames[:1], [(0, idle), (1, [math.radians(.09)] * 14)],
                    [(1, idle), (1, moved)], [(1, idle), (2, moved[:7])]]:
            with self.assertRaises(ValueError):
                trim_frames(bad)

    def test_recorded_preserves_pauses_but_path_uses_the_fastest_joint(self):
        start = [.09] * 7
        end = [.24] + [.12] * 6
        frames = [(0., start), (2., start), (8., end)]
        approach, recorded = plan_motion([0.] * 7, frames, 'trajectory')
        self.assertAlmostEqual(approach[-1][0], 2.)
        self.assertEqual(sample(approach, 2.), sample(recorded, 0.))
        self.assertEqual(sample(recorded, 1.), start)
        self.assertAlmostEqual(sample(recorded, 5.)[0], .165)
        self.assertEqual(sample(recorded, 9.), end)
        _, path = plan_motion(start, frames, 'trajectory', timing='path', speed_pct=50)
        self.assertAlmostEqual(path[-1][0], 1.)
        self.assertAlmostEqual(sample(path, .5)[1], .105)

    def test_sequence_blend_rounds_corner_without_overshoot_or_overspeed(self):
        start = [0.] * 14
        corner = [.3] + [0.] * 13
        end = [.3, .3] + [0.] * 12
        points = [(0, corner), (0, corner), (0, end)]
        _, exact = plan_motion(start, points, 'sequence', speed_pct=100)
        self.assertEqual(sample(exact, 1.), corner)
        _, smooth = plan_motion(start, points, 'sequence', speed_pct=100, blend_deg=15)
        self.assertLess(sample(smooth, 1.)[0], .3)
        self.assertGreater(sample(smooth, 1.)[1], 0.)
        self.assertEqual(sample(smooth, 2.), end)
        for (ta, a), (tb, b) in zip(smooth, smooth[1:]):
            self.assertGreater(tb, ta)
            for x, y in zip(a, b):
                self.assertTrue(0 <= y <= .3)
                self.assertLessEqual(abs(y - x) / (tb - ta), .3000001)

    def test_point_at_current_pose_and_invalid_inputs(self):
        q = [0.] * 7
        _, point = plan_motion(q, [(0, q)], 'point')
        self.assertEqual(sample(point, 0.), q)
        for args in ({'speed_pct': True}, {'speed_pct': 0}, {'speed_pct': 101},
                     {'blend_deg': -1}, {'blend_deg': math.nan}, {'timing': 'unknown'}):
            with self.assertRaises(ValueError):
                plan_motion(q, [(0, q)], 'point', **args)
        with self.assertRaises(ValueError):
            plan_motion(q, [(0, q), (1, [math.inf] * 7)], 'trajectory')

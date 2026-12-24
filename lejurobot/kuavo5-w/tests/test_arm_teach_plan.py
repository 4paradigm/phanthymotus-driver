"""Arm trajectory calculations. No controller or ROS modules are required."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

with patch.object(sys, 'path', [str(Path(__file__).resolve().parents[1]), *sys.path]):
    from arm_teach_plan import live_rates, next_sample, peak_speed, plan_motion, sample, trim_frames


class TeachPlanTests(unittest.TestCase):
    def test_peak_joint_speed_checks_every_interval_and_filters_live_rates(self):
        q = [0.] * 14
        top = [.01] + q[1:-1] + [-.075]
        trace = [(0., q), (1., top), (1.5, q), (2., q)]
        self.assertEqual(peak_speed(trace), .15)
        rates = {'1x': 1., '2x': 2., 'fast': 2.0001}
        self.assertEqual(live_rates(trace, rates), ['1x', '2x'])
        self.assertEqual(live_rates([(0., q), (.01, top)], rates), [])
        self.assertEqual(live_rates([(0., q), (1., q)], rates), list(rates))

    def test_invalid_recorded_speed_inputs_and_nonfinite_results_fail_closed(self):
        q = [0.] * 7
        for frames in ([], [(0., q)], [(1., q), (2., q)], [(0., q), (0., q)],
                       [(0., q), (math.inf, q)], [(0., q), (1., [math.nan] * 7)],
                       [(0., q), (1., q[:-1])], [(0., q), (1e-320, [1.] * 7)]):
            with self.assertRaises(ValueError):
                peak_speed(frames)
        for rate in (0, -1, math.inf, math.nan, True):
            with self.assertRaises(ValueError):
                live_rates([(0., q), (1., q)], {'bad': rate})

    def test_next_sample_stops_at_each_waypoint_and_holds_terminal_pose(self):
        a, b, c = [[v] * 7 for v in (0., .01, .02)]
        plan = [(0., a), (.02, b), (.04, c)]
        self.assertEqual(next_sample(plan, 0., .01), (.01, [.005] * 7))
        self.assertEqual(next_sample(plan, .01, .04), (.02, b))
        self.assertEqual(next_sample(plan, .02, 1.), (.04, c))
        self.assertEqual(next_sample(plan, .04, .1), (.04, c))
        self.assertEqual(next_sample([(0., a)], 0., .1), (0., a))
        self.assertEqual(next_sample(plan, .02, 0.), (.02, b))
        for bad in (-1, math.inf, math.nan, True):
            with self.assertRaises(ValueError):
                next_sample(plan, bad, 1.)
            with self.assertRaises(ValueError):
                next_sample(plan, .01, bad)

    def test_recorded_next_sample_skips_dense_samples_but_keeps_turning_points(self):
        a, b, c = [[v] * 7 for v in (0., .001, .002)]
        out_and_back = [(0., a), (.01, b), (.02, c), (.03, b), (.04, a)]
        self.assertEqual(next_sample(out_and_back, .005, .05, preserve_nodes=False), (.02, c))
        self.assertEqual(next_sample(out_and_back, .02, .05, preserve_nodes=False), (.04, a))
        plateau = [(0., a), (.01, c), (.02, c), (.03, a)]
        self.assertEqual(next_sample(plateau, 0., .05, preserve_nodes=False), (.02, c))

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

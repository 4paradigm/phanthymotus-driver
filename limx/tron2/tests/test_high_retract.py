"""DACH reset routing and sampled URDF link positions, not a collision model."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from reset import DEFAULT_NATURAL_HOME_Q as HOME, duration_for_change
from vendor import validate_movej
from workbench import (
    WORKBENCH_HIGH_RETRACT_Q as HIGH,
    WORKBENCH_INTERMEDIATE_Q as INTER,
    WORKBENCH_READY_Q as READY,
    arm_ee_positions, needs_high_retract_for_reset, plan_raise_to_workbench, plan_reset_stages,
)

# Representative high reach, not a recording from a robot.
REACH = (-.8, .2, 0., -1.3, 0., 0., 0., -.8, -.2, 0., -1.3, 0., 0., 0.)


def _plan(start, target=HOME, **options):
    return plan_reset_stages({'current_q': start, 'target_q': target, 'duration_seconds': 8.}, **options)


def _sweep(start, end):
    return [arm_ee_positions([a + (b - a) * i / 300 for a, b in zip(start, end)]) for i in range(301)]


class HighRetractTests(unittest.TestCase):
    def test_high_reach_uses_three_validated_segments(self):
        plan = _plan(REACH)
        self.assertTrue(plan['routed_via_intermediate'] and plan['routed_via_high_retract'])
        self.assertEqual(plan['stages_total'], 3)
        self.assertEqual([s['label'] for s in plan['stages']],
                         ['workbench_high_retract', 'workbench_intermediate', 'home'])
        self.assertEqual(plan['stages'][0]['target_pose'], 'workbench_high_retract')
        previous = REACH
        total = 0.
        for stage, target in zip(plan['stages'], (HIGH, INTER, HOME)):
            delta = max(abs(math.degrees(a - b)) for a, b in zip(previous, target))
            self.assertEqual((stage['target_q'], stage['duration']),
                             validate_movej(list(target), duration_for_change(delta)))
            total += stage['duration']
            previous = target
        self.assertEqual(plan['duration_seconds'], total)

    def test_low_reach_lifts_without_dipping_but_initially_extends(self):
        low = (-.2, .2, 0., -1.3, 0., 0., 0., -.2, -.2, 0., -1.3, 0., 0., 0.)
        validate_movej(list(low), 4.)
        plan = _plan(low)
        self.assertTrue(plan['routed_via_high_retract'])
        self.assertEqual(plan['stages_total'], 3)
        self.assertEqual(HIGH, (-.75, .55, .80, -2.10, 0., 0., 0., -.75, -.55, -.80, -2.10, 0., 0., 0.))
        first = plan['stages'][0]['target_q']
        self.assertEqual(first, list(HIGH))
        withdraw = _sweep(low, first)
        for side in ('left', 'right'):
            path = [sample[side]['grasper'] for sample in withdraw]
            self.assertGreaterEqual(min(p[2] for p in path), path[0][2])
            self.assertAlmostEqual(path[0][0], .392333, places=5)
            self.assertAlmostEqual(max(p[0] for p in path), .411526, places=5)

    def test_single_arm_depth_or_height_triggers_retraction(self):
        # Left grasper x=.392, z=-.313 (depth only); right x=.302, z=-.109 (height only).
        left = (-.2, .2, 0., -1.3, 0., 0., 0.) + READY[7:]
        right = READY[:7] + (-.1, -.2, 0., -2.1, 0., 0., 0.)
        for q in (left, right):
            self.assertTrue(needs_high_retract_for_reset(q, HOME))
            self.assertTrue(_plan(q)['routed_via_high_retract'])

    def test_flat_workbench_and_raise_paths(self):
        # READY display tips exceed x=.34, but the grasper origins do not.
        self.assertFalse(needs_high_retract_for_reset(READY, HOME))
        self.assertEqual(_plan(READY)['stages_total'], 2)
        self.assertEqual(_plan(READY, high_retract=True)['stages_total'], 3)
        self.assertEqual([s['target_q'] for s in plan_raise_to_workbench(HOME)['stages']],
                         [list(INTER), list(READY)])

    def test_force_never_duplicates_a_waypoint_or_enables_routing(self):
        near_high = (HIGH[0] + math.radians(1), *HIGH[1:])
        for q in (HIGH, near_high):
            self.assertFalse(needs_high_retract_for_reset(q, HOME))
            self.assertEqual(_plan(q, high_retract=True)['stages_total'], 2)
        for plan in (_plan(REACH, enable_workbench_routing=False, high_retract=True),
                     _plan(REACH, REACH, high_retract=True),
                     _plan(REACH, READY, high_retract=True)):
            self.assertFalse(plan['routed_via_high_retract'])
            self.assertEqual(plan['stages_total'], 1)
            self.assertEqual(plan['duration_seconds'], 8.)
        with self.assertRaises(ValueError):
            _plan(READY, high_retract='false')

    def test_urdf_retract_lifts_before_moving_sideways(self):
        validate_movej(list(REACH), 4.)
        for arm in arm_ee_positions(HIGH).values():
            self.assertAlmostEqual(arm['grasper'][0], .1661, places=4)
            self.assertAlmostEqual(arm['grasper'][2], .1367, places=4)
        withdraw = _sweep(REACH, HIGH)
        sideways = _sweep(HIGH, INTER)
        # The left grasper peak is not the maximum of both arms or of the display tips.
        for side, center_x, tip_x in [('left', .189012, .192757), ('right', .194125, .205260)]:
            for link, peak_x in [('grasper', center_x), ('tip', tip_x)]:
                path = [sample[side][link] for sample in withdraw]
                self.assertTrue(all(b[0] < a[0] and b[2] > a[2] for a, b in zip(path, path[1:])))
                self.assertAlmostEqual(max(s[side][link][0] for s in sideways), peak_x, places=5)

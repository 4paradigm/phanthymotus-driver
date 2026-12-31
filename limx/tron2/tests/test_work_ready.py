"""RUA arm plans and DACH URDF samples, not a scene collision check."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from reset import DEFAULT_NATURAL_HOME_Q as HOME, duration_for_change
from vendor import validate_movej
from workbench import (
    RUA_WORK_READY_Q as RUA, WORK_READY_ARM_DEG,
    WORKBENCH_HIGH_RETRACT_Q as HIGH, WORKBENCH_INTERMEDIATE_Q as INTER,
    WORKBENCH_READY_Q as READY, arm_ee_positions, plan_reset_to_work,
)


class WorkReadyTests(unittest.TestCase):
    def test_work_pose_and_optional_head_target(self):
        expected = (-40, 60, -60, -60, 30, -30, -30, -40, -60, 60, -60, -30, -30, 30)
        self.assertEqual(WORK_READY_ARM_DEG, expected)
        self.assertEqual(RUA, tuple(map(math.radians, expected)))
        plan = plan_reset_to_work(RUA)
        self.assertEqual(plan['action'], 'reset_to_work')
        self.assertEqual(plan['target_pose'], 'rua_work_ready')
        self.assertTrue(plan['reset_head'])
        self.assertEqual(plan['head_target_deg'], [-50., 0.])
        arms_only = plan_reset_to_work(RUA, reset_head=False)
        self.assertFalse(arms_only['reset_head'])
        self.assertNotIn('head_target_deg', arms_only)
        self.assertEqual(plan['stages'], arms_only['stages'])
        for value in (1, 0, None, "false"):
            for option in ('high_retract', 'reset_head'):
                with self.assertRaises(ValueError):
                    plan_reset_to_work(READY, **{option: value})

    def test_routing_and_segment_timing(self):
        # x-only on the left, z-only on the right, each inside the central strip.
        deep = (-.2, .2, 0., -1.3, 0., 0., 0.) + READY[7:]
        high = READY[:7] + (-.1, -.2, 0., -2.1, 0., 0., 0.)
        near_high = (HIGH[0] + math.radians(1), *HIGH[1:])
        near_rua = (RUA[0] - math.radians(1), *RUA[1:])
        cases = [
            (HOME, False, INTER), (HOME[:7] + high[7:], True, INTER),
            (deep[:7] + HOME[7:], False, INTER),
            (deep, False, HIGH), (high, False, HIGH), (READY, True, HIGH),
            (READY, False, None), (INTER, False, None),
            # Neither arm qualifies on its own: do not mix one arm’s x/z with the other’s y.
            (RUA[:7] + READY[7:], False, None), (READY[:7] + RUA[7:], False, None),
            (HIGH, True, None), (near_high, True, None),
            (RUA, False, None), (near_rua, False, None), (RUA, True, HIGH),
        ]
        labels = {INTER: 'workbench_intermediate', HIGH: 'workbench_high_retract', RUA: 'rua_work_ready'}
        for start, force, via in cases:
            with self.subTest(start=start, force=force):
                validate_movej(list(start), 4.)
                plan = plan_reset_to_work(start, high_retract=force)
                self.assertEqual(plan['routed_via_intermediate'], via == INTER)
                self.assertEqual(plan['routed_via_high_retract'], via == HIGH)
                targets = [via, RUA] if via else [RUA]
                self.assertEqual(plan['stages_total'], len(targets))
                self.assertEqual(len(plan['stages']), len(targets))
                total = 0.
                for stage, target in zip(plan['stages'], targets):
                    delta = max(abs(math.degrees(a - b)) for a, b in zip(start, target))
                    self.assertEqual((stage['target_q'], stage['duration']),
                                     validate_movej(list(target), duration_for_change(delta)))
                    self.assertEqual(stage['label'], labels[target])
                    self.assertEqual(stage['target_pose'], labels[target])
                    total += stage['duration']
                    start = target
                self.assertEqual(plan['duration_seconds'], total)

    def test_high_to_work_urdf_sweep(self):
        samples = [arm_ee_positions([a + (b - a) * i / 300 for a, b in zip(HIGH, RUA)])
                   for i in range(301)]
        for side, sign, tip_min in [('left', 1, .353810), ('right', -1, .348253)]:
            x, y, z = samples[-1][side]['grasper']
            self.assertAlmostEqual(x, .376077, places=5)
            self.assertAlmostEqual(sign * y, .453063, places=5)
            self.assertAlmostEqual(z, -.224330, places=5)
            # The .40 m routing threshold is not a minimum lateral path clearance.
            self.assertAlmostEqual(min(sign * s[side]['grasper'][1] for s in samples), .383588, places=5)
            self.assertAlmostEqual(min(sign * s[side]['tip'][1] for s in samples), tip_min, places=5)

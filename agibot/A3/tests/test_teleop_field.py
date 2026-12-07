"""Recorded A3 field regression: do not confuse a bounded rejection with success."""
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
import numpy as np
from agibot.A3.teleop_kinematics import A3Kinematics
from common.control.kinematics import ArmChain
from common.control.rotation import angle_between, slerp_limit


class FieldTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sample = json.loads(Path(__file__).with_name("field_ik_sample.json").read_text())
        cls.kin = A3Kinematics()

    def test_original_algorithm_reproduces_field_failure(self):
        d = self.sample
        q, position, rotation, _ = ArmChain.solve(
            self.kin.chains[0], d["targets"][0], d["seed"][:7], extra=d["waist"])
        self.assertAlmostEqual(position, .013772820597011112, places=7)
        self.assertAlmostEqual(rotation, .03009915624015128, places=7)
        self.assertAlmostEqual(max(abs(a-b) for a, b in zip(q, d["seed"][:7])),
                               .7261675675349825, places=7)

    def test_recorded_fk_matches_actual_measurement(self):
        d = self.sample
        np.testing.assert_allclose(self.kin.forward(d["seed"], waist=d["waist"]),
                                   d["measured_palms"], atol=1e-9)

    def test_zero_delta_at_field_pose_has_zero_joint_change(self):
        d = self.sample
        targets = self.kin.forward(d["seed"], waist=d["waist"])
        result = self.kin.solve(targets, d["seed"], waist=d["waist"])
        self.assertTrue(result.accepted)
        self.assertEqual(result.diagnostics["max_seed_delta_rad"], 0.)

    def test_full_field_request_remains_rejected_without_large_candidate(self):
        d = self.sample
        result = self.kin.solve(d["targets"], d["seed"], waist=d["waist"])
        self.assertFalse(result.accepted)
        self.assertIsNone(result.joints)
        self.assertLessEqual(result.diagnostics["max_seed_delta_rad"], .35+1e-12)
        # Do not replace the requested pose by a nearby pose then report success.
        self.assertGreater(max(result.position_errors_m), .001)

    def test_continuous_half_path_from_field_seed_is_locally_solvable(self):
        d = self.sample
        palms = self.kin.forward(d["seed"], waist=d["waist"])
        previous = d["seed"]
        for fraction in np.linspace(0., .5, 31):
            targets = []
            for start, end in zip(palms, d["targets"]):
                translation = tuple(float(a+fraction*(b-a)) for a, b in zip(start[:3], end[:3]))
                if fraction == 0:
                    orientation = start[3:]
                else:
                    orientation, _ = slerp_limit(start[3:], end[3:],
                        float(fraction)*angle_between(start[3:], end[3:]))
                targets.append(translation+tuple(orientation))
            result = self.kin.solve(targets, previous, waist=d["waist"])
            self.assertTrue(result.accepted, (fraction, result))
            self.assertLess(result.diagnostics["max_seed_delta_rad"], .05)
            previous = list(result.joints)

    def test_field_request_generates_safe_reference_without_claiming_full_goal(self):
        d = self.sample
        result = self.kin.solve_reference(d["targets"], d["seed"], waist=d["waist"])
        self.assertTrue(result.accepted, result)
        self.assertLess(result.diagnostics["max_seed_delta_rad"], .1)
        ref = result.diagnostics["reference"]
        self.assertFalse(ref["requested_goal_reached"])
        self.assertLess(ref["fraction"], 1.)
        self.assertGreater(max(ref["requested_position_errors_m"]), .01)
        self.assertLess(max(result.position_errors_m), .001)
        self.assertLess(max(result.orientation_errors_rad), .001)

    def test_reference_repeated_without_robot_motion_does_not_march_away(self):
        d = self.sample
        a = self.kin.solve_reference(d["targets"], d["seed"], waist=d["waist"])
        for _ in range(5):
            b = self.kin.solve_reference(d["targets"], d["seed"], waist=d["waist"])
            self.assertEqual(a.joints, b.joints)

    def test_grossly_unreachable_goal_is_not_disguised_by_reference_step(self):
        d = self.sample
        targets = [list(p) for p in d["targets"]]
        targets[0][:3] = [10., 10., 10.]
        result = self.kin.solve_reference(targets, d["seed"], waist=d["waist"])
        self.assertFalse(result.accepted)
        self.assertIsNone(result.joints)


if __name__ == "__main__":
    unittest.main()

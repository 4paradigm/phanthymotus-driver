"""Recorded A3 field regression: do not confuse a bounded rejection with success."""
import json
import copy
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
        cls.recorded = copy.deepcopy(cls.sample)
        cls.kin = A3Kinematics()
        from agibot.A3.teleop_kinematics import JOINT_NAMES, MODEL
        cls.legacy = [ArmChain(str(MODEL.with_name("a3_ultra.urdf")),
            tip_link=f"{side}_hand_palm_Link", joint_names=JOINT_NAMES[i*7:(i+1)*7])
            for i, side in enumerate(("left", "right"))]
        # Historical targets used the old palm frame. Convert via wrist pose,
        # never compare the old quaternion directly to a T3D0 palm target.
        import pinocchio as pin
        def pose(value):
            return pin.SE3(pin.Quaternion(value[6], *value[3:6]).matrix(), np.array(value[:3]))
        for i, old_chain in enumerate(cls.legacy):
            # left chain geometry is identical; right elbow differs 0.5mm.
            # The fixed local frame relation is computed at the wrist directly.
            old_joint = pin.SE3(pin.rpy.rpyToMatrix(np.array([3.14 if i==0 else -3.14, 0., -1.57 if i==0 else 1.5708])),
                                np.array([.08, 0., 0.]))
            new_joint = pin.SE3(np.eye(3), np.array([.048, 0., 0.]))
            mapped = pose(cls.recorded["targets"][i])*old_joint.inverse()*new_joint
            quaternion = pin.Quaternion(mapped.rotation)
            cls.sample["targets"][i] = mapped.translation.tolist()+[quaternion.x, quaternion.y, quaternion.z, quaternion.w]

    def test_original_algorithm_reproduces_field_failure(self):
        d = self.recorded
        q, position, rotation, _ = ArmChain.solve(
            self.legacy[0], d["targets"][0], d["seed"][:7], extra=d["waist"])
        self.assertAlmostEqual(position, .013772820597011112, places=7)
        self.assertAlmostEqual(rotation, .03009915624015128, places=7)
        self.assertAlmostEqual(max(abs(a-b) for a, b in zip(q, d["seed"][:7])),
                               .7261675675349825, places=7)

    def test_recorded_fk_matches_actual_measurement(self):
        d = self.recorded
        old_fk = [chain.forward(d["seed"][i*7:(i+1)*7], extra=d["waist"])
                  for i, chain in enumerate(self.legacy)]
        np.testing.assert_allclose(old_fk,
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

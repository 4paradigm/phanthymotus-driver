"""A3 palm geometry and local IK checks. Requires requirements-kinematics.txt."""
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
import numpy as np
from agibot.A3.teleop_kinematics import A3Kinematics, MODEL, JOINT_NAMES, WAIST_NAMES


def xml_fk(q, waist, side):
    """Independent URDF transform product; does not call Pinocchio or ArmChain."""
    root = ET.parse(MODEL).getroot()
    parents = {j.find("child").get("link"): j for j in root.findall("joint")}
    chain, link = [], f"{side}_palm_Link"
    while link != "pelvis_link":
        joint = parents[link]
        chain.append(joint)
        link = joint.find("parent").get("link")
    positions = dict(zip(JOINT_NAMES, q)) | waist

    def rotation(axis, angle):
        axis = np.asarray(axis, dtype=float)
        axis /= np.linalg.norm(axis)
        x, y, z = axis
        skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        return np.eye(3) + math.sin(angle)*skew + (1-math.cos(angle))*(skew @ skew)

    result = np.eye(4)
    for joint in reversed(chain):
        origin = joint.find("origin")
        xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
        roll, pitch, yaw = [float(v) for v in origin.get("rpy", "0 0 0").split()]
        transform = np.eye(4)
        transform[:3, :3] = rotation([0, 0, 1], yaw) @ rotation([0, 1, 0], pitch) @ rotation([1, 0, 0], roll)
        transform[:3, 3] = xyz
        result = result @ transform
        if joint.get("type") != "fixed":
            transform = np.eye(4)
            transform[:3, :3] = rotation([float(v) for v in joint.find("axis").get("xyz").split()],
                                         positions[joint.get("name")])
            result = result @ transform
    return result


class KinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kin = A3Kinematics()

    def setUp(self):
        self.waist = dict(zip(WAIST_NAMES, (.1, .03, -.04)))
        self.seed = [-.25, .3, .15, .5, .1, -.2, .1,
                     -.25, -.3, -.15, .5, -.1, -.2, -.1]

    def test_descriptor_and_joint_order(self):
        descriptor = self.kin.descriptor()
        self.assertEqual(len(descriptor["joint_names"]), 14)
        self.assertEqual(JOINT_NAMES[6], "left_wrist_yaw_joint")
        self.assertEqual(JOINT_NAMES[7], "right_shoulder_pitch_joint")
        self.assertFalse(descriptor["tcp_verified"])
        self.assertFalse(descriptor["collision_checked"])
        self.assertEqual(descriptor["variant"], "A3_ULTRA_T3D0")
        self.assertEqual(descriptor["source_model_sha256"],
            "051ac9ffc2fb6c66197fe0c220e474ec73bb5d889e085eba453965c395b8a99d")

    def test_reduced_model_is_only_pelvis_waist_and_arm_kinematics(self):
        root = ET.parse(MODEL).getroot()
        movable = {j.get("name") for j in root.findall("joint") if j.get("type") != "fixed"}
        self.assertEqual(movable, set(JOINT_NAMES)|set(WAIST_NAMES))
        self.assertEqual(len(root.findall("joint")), 19)
        self.assertEqual(root.findall(".//mesh"), [])
        for side in ("left", "right"):
            joint = root.find(f"joint[@name='{side}_palm_joint']")
            self.assertEqual(joint.find("origin").get("xyz"), "0.048 0 0")
            self.assertEqual(joint.find("origin").get("rpy"), "0 0 0")

    def test_field_seed_fk_matches_full_t3d0_model_golden(self):
        import json
        sample = json.loads(Path(__file__).with_name("field_ik_sample.json").read_text())
        # Golden obtained from the full on-robot URDF, not the reduced model.
        golden = [[0.049162405160362674, 0.26819886916263375, -0.23395955560509907,
                   0.0432435597690652, 0.5426950841400664, 0.02187029838188129, 0.8385306972540678],
                  [0.04949308262005588, -0.2720153175092386, -0.2338314980097514,
                   -0.0478561964379063, 0.54334853735591, -0.021552725425569696, 0.8378649243418773]]
        np.testing.assert_allclose(self.kin.forward(sample["seed"], waist=sample["waist"]), golden, atol=1e-10)

    def test_fk_matches_independent_urdf_product(self):
        from pinocchio import Quaternion
        for pose, side in zip(self.kin.forward(self.seed, waist=self.waist), ("left", "right")):
            expected = xml_fk(self.seed, self.waist, side)
            np.testing.assert_allclose(pose[:3], expected[:3, 3], atol=1e-10)
            actual_rotation = Quaternion(pose[6], *pose[3:6]).matrix()
            np.testing.assert_allclose(actual_rotation, expected[:3, :3], atol=1e-10)

    def test_explicit_waist_affects_pelvis_pose(self):
        zero = dict.fromkeys(WAIST_NAMES, 0.)
        a = self.kin.forward(self.seed, waist=zero)
        b = self.kin.forward(self.seed, waist=self.waist)
        self.assertGreater(np.linalg.norm(np.array(a[0][:3])-b[0][:3]), .001)

    def test_fk_ik_roundtrip_near_seed(self):
        random = np.random.default_rng(7)
        for _ in range(20):
            desired = (np.asarray(self.seed) + random.uniform(-.04, .04, 14)).tolist()
            targets = self.kin.forward(desired, waist=self.waist)
            result = self.kin.solve(targets, self.seed, waist=self.waist)
            self.assertTrue(result.accepted, result)
            self.assertLess(max(result.position_errors_m), .001)
            self.assertLess(max(result.orientation_errors_rad), .001)

    def test_continuous_path_has_no_large_joint_jump(self):
        previous = self.seed
        for t in np.linspace(0., 2*math.pi, 101):
            desired = list(self.seed)
            desired[0] += .08*math.sin(t)
            desired[3] += .06*math.sin(t)
            desired[7] += .08*math.sin(t)
            desired[10] += .06*math.sin(t)
            targets = self.kin.forward(desired, waist=self.waist)
            result = self.kin.solve(targets, previous, waist=self.waist)
            self.assertTrue(result.accepted, result)
            self.assertLess(max(abs(a-b) for a, b in zip(result.joints, previous)), .04)
            previous = list(result.joints)

    def test_quaternion_sign_does_not_change_solution(self):
        targets = self.kin.forward(self.seed, waist=self.waist)
        negated = [tuple(p[:3])+tuple(-v for v in p[3:]) for p in targets]
        result = self.kin.solve(negated, self.seed, waist=self.waist)
        self.assertTrue(result.accepted)
        np.testing.assert_allclose(result.joints, self.seed, atol=1e-10)

    def test_small_translation_and_rotation_on_each_axis(self):
        from pinocchio import Quaternion, exp3
        original = self.kin.forward(self.seed, waist=self.waist)
        for side in range(2):
            for axis in range(3):
                for rotation in (False, True):
                    targets = [list(pose) for pose in original]
                    if rotation:
                        vector = np.zeros(3)
                        vector[axis] = .01
                        pose = original[side]
                        matrix = exp3(vector) @ Quaternion(pose[6], *pose[3:6]).matrix()
                        quaternion = Quaternion(matrix)
                        targets[side][3:] = [quaternion.x, quaternion.y, quaternion.z, quaternion.w]
                    else:
                        targets[side][axis] += .002
                    result = self.kin.solve(targets, self.seed, waist=self.waist)
                    self.assertTrue(result.accepted, (side, axis, rotation, result))

    def test_unreachable_target_has_no_usable_joints(self):
        targets = list(self.kin.forward(self.seed, waist=self.waist))
        targets[0] = (10., 10., 10., *targets[0][3:])
        result = self.kin.solve(targets, self.seed, waist=self.waist)
        self.assertFalse(result.accepted)
        self.assertIsNone(result.joints)
        self.assertGreater(result.position_errors_m[0], 1.)

    def test_straight_arm_pose_is_finite_or_rejected(self):
        zero = [0.] * 14
        targets = list(self.kin.forward(zero, waist=self.waist))
        targets[0] = (targets[0][0]+.002, *targets[0][1:])
        result = self.kin.solve(targets, zero, waist=self.waist)
        self.assertTrue(all(math.isfinite(v) for v in (*result.position_errors_m, *result.orientation_errors_rad)))
        if result.accepted:
            self.assertLess(max(result.position_errors_m), .001)
        else:
            self.assertIsNone(result.joints)

    def test_large_branch_change_rejected(self):
        targets = self.kin.forward(self.seed, waist=self.waist)
        strict = A3Kinematics(max_seed_delta=1e-8)
        different = list(self.seed)
        different[0] += .02
        result = strict.solve(targets, different, waist=self.waist)
        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "target_unreachable_or_not_converged")
        self.assertIsNone(result.joints)
        self.assertLessEqual(result.diagnostics["max_seed_delta_rad"], 1e-8+1e-12)
        self.assertIn(result.diagnostics["max_seed_delta_joint"], JOINT_NAMES)
        self.assertEqual(len(result.diagnostics["candidate_q"]), 14)

    def test_missing_waist_and_bad_values_rejected(self):
        for waist in ({}, {"waist_yaw_joint": 0.}, dict.fromkeys(WAIST_NAMES, float("nan"))):
            with self.assertRaises(ValueError):
                self.kin.forward(self.seed, waist=waist)
        for bad in (self.seed[:10], [float("nan")]*14, [100.]*14, [True]*14):
            with self.assertRaises(ValueError):
                self.kin.forward(bad, waist=self.waist)

    def test_invalid_pose_quaternion_rejected(self):
        good = self.kin.forward(self.seed, waist=self.waist)[1]
        for bad in ((0.,)*7, (0., 0., 0., 0., 0., 0., 2.), (float("inf"), 0., 0., 0., 0., 0., 1.)):
            with self.assertRaises(ValueError):
                self.kin.solve((bad, good), self.seed, waist=self.waist)


if __name__ == "__main__":
    unittest.main()

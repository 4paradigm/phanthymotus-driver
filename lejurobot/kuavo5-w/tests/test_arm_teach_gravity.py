"""Independent static moment checks using synthetic masses, without ROS."""
import hashlib
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
with patch.object(sys, 'path', [str(ROOT), *sys.path]):
    from arm_teach_gravity import holding_torques


class HoldingTorqueTests(unittest.TestCase):
    def setUp(self):
        self.robot = ET.parse(ROOT / 'resource/kuavo5w_model.urdf').getroot()
        self.names = [j.get('name') for j in self.robot.findall("joint[@type='revolute']")]
        self.q = [0.] * 20
        for side, wrist in [('l', '.10 .05 0'), ('r', '-.08 -.03 0')]:
            for i in range(1, 8):
                link = self.robot.find(f"link[@name='zarm_{side}{i}_link']")
                inertia = ET.SubElement(link, 'inertial')
                ET.SubElement(inertia, 'mass', value='1')
                if i == 7:
                    ET.SubElement(inertia, 'origin', xyz=wrist)

    def torques(self):
        urdf = ET.tostring(self.robot, encoding='unicode')
        return holding_torques({'urdf': urdf, 'model_sha256': hashlib.sha256(urdf.encode()).hexdigest(),
                                'joint_names': self.names, 'q': self.q, 'capture_ns': 1, 'captured_at': 1.})

    def test_left_then_right_moments_about_each_axis(self):
        # Holding torque about +Y is -mg*x, about +X is +mg*y. The elbow
        # is 2 cm forward of the shoulder and the last three joint origins.
        moments = [-.12, .05, 0., -.04, 0., .05, -.10,
                    .06, -.03, 0., .14, 0., -.03, .08]
        torques = self.torques()
        self.assertIsInstance(torques, list)
        self.assertEqual(len(torques), 14)
        for actual, moment in zip(torques, moments):
            self.assertAlmostEqual(actual, moment * 9.80665)

    def test_measured_waist_and_wrist_pitch_change_horizontal_lever(self):
        self.q[2], self.q[10] = math.pi / 3, -math.pi / 6
        torques = self.torques()
        self.assertAlmostEqual(torques[6], -.10 * 9.80665 * math.cos(math.pi / 6))
        self.assertAlmostEqual(torques[13], .08 * 9.80665 * math.cos(math.pi / 3))

    def test_rotated_fixed_payload_changes_only_its_ancestor_joints(self):
        before = self.torques()
        tool = 'zarm_l7_end_effector_2'
        origin = self.robot.find(f"joint[@name='{tool}_joint']/origin")
        origin.set('rpy', f'0 0 {math.pi / 2}')
        inertia = ET.SubElement(self.robot.find(f"link[@name='{tool}']"), 'inertial')
        ET.SubElement(inertia, 'mass', value='2')
        ET.SubElement(inertia, 'origin', xyz='.1 0 0')
        # The 2 kg load is at x=.03, y=.10 relative to the wrist.
        moments = [-.06, .20, 0., -.02, 0., .20, -.06] + [0.] * 7
        for old, new, moment in zip(before, self.torques(), moments):
            self.assertAlmostEqual(new - old, moment * 9.80665)

    def test_unmeasured_moving_tool_is_rejected(self):
        joint = self.robot.find("joint[@name='zarm_l7_end_effector_joint']")
        joint.set('type', 'continuous')
        ET.SubElement(joint, 'axis', xyz='0 1 0')
        with self.assertRaises(ValueError):
            self.torques()

    def test_missing_or_invalid_inertia_is_rejected(self):
        link = self.robot.find("link[@name='zarm_r7_link']")
        for tag, key, value in [('mass', 'value', 'nan'), ('mass', 'value', '-1'),
                                ('origin', 'xyz', '0 inf 0')]:
            with self.subTest(value=value):
                field = link.find('inertial/' + tag)
                old = field.get(key)
                field.set(key, value)
                with self.assertRaises(ValueError):
                    self.torques()
                field.set(key, old)
        link.remove(link.find('inertial'))
        with self.assertRaises(ValueError):
            self.torques()

    def test_nonfinite_joint_position_is_rejected(self):
        self.q[5] = math.nan
        with self.assertRaises(ValueError):
            self.torques()

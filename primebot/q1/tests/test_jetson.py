"""Offline Jetson deployment and stock-Core skeleton contracts."""
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1))
from joints import JointsCard, JOINT_NAMES
from skeleton_model import skeleton_model


class JetsonContract(unittest.TestCase):
    def test_operator_model_is_kinematics_only(self):
        root = ET.Element("robot", name="test")
        ET.SubElement(root, "link", name="base")
        for i, name in enumerate(JOINT_NAMES):
            if i == 18:
                fixed = ET.SubElement(root, "joint", name="left_wrist_yaw_joint", type="fixed")
                ET.SubElement(fixed, "parent", link="link17")
                ET.SubElement(fixed, "child", link="link17")
            link = ET.SubElement(root, "link", name=f"link{i}")
            visual = ET.SubElement(link, "visual")
            geometry = ET.SubElement(visual, "geometry")
            ET.SubElement(geometry, "mesh", filename="not-loaded.STL")
            ET.SubElement(link, "inertial")
            joint = ET.SubElement(root, "joint", name=name, type="revolute")
            ET.SubElement(joint, "parent", link="base" if i == 0 else f"link{i-1}")
            ET.SubElement(joint, "child", link=f"link{i}")
            ET.SubElement(joint, "origin", xyz="0 0 0.1", rpy="0 0 0")
            ET.SubElement(joint, "axis", xyz="0 1 0")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "q1.urdf"
            path.write_text(ET.tostring(root, encoding="unicode"))
            result = skeleton_model(path, JOINT_NAMES)
            parsed = ET.fromstring(result["urdf"])
            self.assertEqual(len(parsed.findall("joint")), 23)
            self.assertFalse(parsed.findall(".//visual"))
            self.assertFalse(parsed.findall(".//mesh"))
            self.assertFalse(parsed.findall(".//inertial"))
            self.assertEqual(parsed.find("joint/origin").get("xyz"), "0 0 0.1")
            card = JointsCard.__new__(JointsCard)
            card.angles = None
            card.expected = JOINT_NAMES
            card.model_path = path
            self.assertIn("urdf", card.dispatch("model", {}))

    def test_model_rejects_missing_fixed_slot(self):
        root = ET.Element("robot")
        ET.SubElement(root, "link", name="base")
        for i, name in enumerate(JOINT_NAMES):
            joint = ET.SubElement(root, "joint", name=name, type="revolute")
            ET.SubElement(joint, "parent", link="base")
            ET.SubElement(joint, "child", link=f"link{i}")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "q1.urdf"
            path.write_text(ET.tostring(root, encoding="unicode"))
            with self.assertRaises(ValueError):
                skeleton_model(path, JOINT_NAMES)

    def test_model_rejects_wrong_fixed_joint_name(self):
        root = ET.Element("robot")
        ET.SubElement(root, "link", name="base")
        for i, name in enumerate(JOINT_NAMES):
            if i == 18:
                ET.SubElement(root, "joint", name="other_fixed_joint", type="fixed")
            ET.SubElement(root, "joint", name=name, type="revolute")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "q1.urdf"
            path.write_text(ET.tostring(root, encoding="unicode"))
            with self.assertRaises(ValueError):
                skeleton_model(path, JOINT_NAMES)

    def test_missing_and_wrong_model(self):
        self.assertEqual(skeleton_model("/no-such-q1-model.urdf", JOINT_NAMES)["error"], "missing_skeleton_model")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.urdf"
            path.write_text('<robot name="bad"><link name="base"/></robot>')
            with self.assertRaises(ValueError):
                skeleton_model(path, JOINT_NAMES)

    def test_jetson_is_remote_ros2_not_robot_shared_memory(self):
        text = (Q1 / "deploy/compose.jetson.yaml").read_text()
        entry = (Q1 / "deploy/jetson_main.py").read_text()
        self.assertNotIn("Q1_JOINT_TRANSPORT", text)
        self.assertIn("JointsCard", entry)
        self.assertIn("joints_reader", (Q1 / "joints.py").read_text())
        self.assertNotIn("ipc: host", text)
        self.assertNotIn("pid: host", text)
        self.assertNotIn("/tmp:/tmp", text)
        self.assertIn("Q1_ROBOT_IP", text)
        self.assertNotIn("Q1_FASTDDS_PROFILE", text)
        self.assertNotIn("Q1_ROBOT_DDS", text)
        self.assertIn("/opt/phanthy-motus/dds-local.xml:/opt/phanthy-motus/dds-local.xml:ro", text)
        self.assertIn("/models/q1:ro", text)
        self.assertNotIn("BatteryCard", entry)
        self.assertIn("q1-jetson-joints-expression", entry)
        self.assertIn("ExpressionCard", entry)


if __name__ == "__main__":
    unittest.main()

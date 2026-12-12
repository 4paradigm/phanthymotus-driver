"""Exercise URDF collision loading without on-robot vendor mesh assets."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER))
sys.path.insert(0, str(DRIVER.parent.parent))
from arm_collision import ARM_JOINTS, PantherCollision


class CollisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.urdf = (DRIVER / "resource/panther.urdf").read_text()
        cls.names = ARM_JOINTS["left"] + ARM_JOINTS["right"]
        cls.neutral = dict.fromkeys(cls.names, 0.0)
        model = ET.fromstring(cls.urdf)
        for geometry in model.findall("link/collision/geometry"):
            geometry.clear()
            ET.SubElement(geometry, "box", size="0.02 0.02 0.02")
        cls.fixture = ET.tostring(model, encoding="unicode")
        cls.checker = PantherCollision(cls.fixture)

    def test_collision_origin_affects_floor_check(self):
        model = ET.fromstring(self.fixture)
        collision = model.find("link[@name='link_la0']/collision")
        collision.find("origin").set("xyz", "0 0 -2")
        checker = PantherCollision(ET.tostring(model, encoding="unicode"))
        with self.assertRaisesRegex(ValueError, r"link_la0.* / floor"):
            checker.check_state(self.neutral, .8)

    def test_vendor_mesh_is_required(self):
        with TemporaryDirectory() as directory, patch.dict(
                "os.environ", {"PANTHER_COLLISION_MESH_DIR": directory}):
            with self.assertRaisesRegex(ValueError, "Panther collision mesh missing:"):
                PantherCollision(self.urdf)

    def test_rejects_missing_feedback_and_unsynchronized_motion(self):
        with self.assertRaisesRegex(ValueError, "joint_ra7"):
            self.checker.check_state(dict.fromkeys(self.names[:-1], 0.0), .8)
        goal = dict(self.neutral, joint_la0=.01)
        with patch.object(self.checker, "check_state"):
            with self.assertRaisesRegex(ValueError, "mixes arm and lift motion"):
                self.checker.check_path(self.neutral, .6, [{"joints_rad": goal, "lifting_m": .8}])


if __name__ == "__main__":
    unittest.main()

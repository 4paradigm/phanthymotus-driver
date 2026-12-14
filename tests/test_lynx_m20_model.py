import sys, unittest
from pathlib import Path
from xml.etree import ElementTree as ET
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"
sys.path.insert(0,str(DRIVER))
from model import Model, URDF

class ModelTest(unittest.TestCase):
    def test_resource_contract(self):
        m=Model()
        self.assertEqual("resource",m.get_tool()["type"])
        self.assertEqual("model",m.get_tool()["name"])
        self.assertFalse(m.dispatch("info",{})["live_joint_mapping_verified"])
        self.assertEqual("idle",m.dispatch("stop",{})["state"])
    def test_kinematics(self):
        root=ET.fromstring(Model().dispatch("model",{})["urdf"])
        links={n.get("name") for n in root.findall("link")}
        joints=root.findall("joint")
        names={n.get("name") for n in joints if n.get("type")!="fixed"}
        self.assertEqual({f"{leg}_{joint}_joint" for leg in ("fl","fr","hl","hr") for joint in ("hipx","hipy","knee","wheel")},names)
        self.assertEqual(4,sum(j.get("type")=="continuous" for j in joints))
        self.assertTrue(all(j.find("parent").get("link") in links and j.find("child").get("link") in links for j in joints))
        self.assertFalse(root.findall(".//mesh"))
    def test_license_and_package(self):
        self.assertIn("BSD 3-Clause",(URDF.parent/"M20_LICENSE.txt").read_text())
        self.assertIn("resource/","".join((DRIVER/"Dockerfile").read_text().splitlines()))
        self.assertIn("name: model,",(DRIVER/"driver.yaml").read_text())

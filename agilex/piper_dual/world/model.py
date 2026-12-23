"""One URDF rooted at the common workspace, with distinct left/right joint names."""

from xml.etree import ElementTree as ET

import numpy as np

from agilex.piper_shared.monitor import load_model

from .geometry import ARMS, pose


def model(profile):
    robot = ET.Element("robot", name="piper_pair")
    root = ET.SubElement(robot, "link", name="world")
    for index, axis in enumerate("xyz"):
        visual = ET.SubElement(root, "visual", name=axis)
        v = np.eye(3)[index]
        ET.SubElement(visual, "origin", xyz=" ".join(map(str, 0.06 * v)))
        ET.SubElement(ET.SubElement(visual, "geometry"), "box", size=" ".join(map(str, 0.115 * v + 0.005)))
    template = load_model()
    for side in ARMS:
        # Until measured, space the two independent skeletons for viewing only.
        if profile:
            values = pose(np.array(profile["world_from_base"][side]))
        else:
            values = [-350 if side == "left" else 350, 0, 0, 0, 0, 90]
        base = ET.SubElement(robot, "joint", name=f"{side}_mount", type="fixed")
        ET.SubElement(base, "parent", link="world")
        ET.SubElement(base, "child", link=f"{side}_dummy_link")
        ET.SubElement(
            base,
            "origin",
            xyz=" ".join(map(str, np.array(values[:3]) / 1000)),
            rpy=" ".join(map(str, np.deg2rad(values[3:]))),
        )
        for node in ET.fromstring(template):
            node.set("name", side + "_" + node.get("name"))
            for ref in node.findall("parent") + node.findall("child"):
                ref.set("link", side + "_" + ref.get("link"))
            robot.append(node)
    return {
        "urdf": ET.tostring(robot, encoding="unicode"),
        "skeleton_visual_links": ["world"],
        "calibrated": profile is not None,
    }

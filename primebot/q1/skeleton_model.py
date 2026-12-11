"""Strip a mounted URDF down to kinematics for skeleton rendering."""
import xml.etree.ElementTree as ET
from pathlib import Path

def skeleton_model(path, expected):
    model = Path(path)
    if not model.is_file():
        return {"error": "missing_skeleton_model", "message": "请在 Jetson 本地安装官方骨架 URDF",
                "path": str(model)}
    root = ET.parse(model).getroot()
    if root.tag != "robot":
        raise ValueError("骨架文件必须是 URDF robot")
    joints = root.findall("joint")
    names = [j.get("name") for j in joints]
    movable = [j.get("name") for j in joints
               if j.get("type") in ("revolute", "continuous", "prismatic")]
    if len(names) != len(set(names)) or movable != list(expected):
        raise ValueError("骨架关节顺序与 Q1 SDK 接口不匹配")
    if (len(names) <= 18 or joints[18].get("name") != "left_wrist_yaw_joint"
            or joints[18].get("type") in ("revolute", "continuous", "prismatic")):
        raise ValueError("骨架第 19 个关节必须是固定的 left_wrist_yaw_joint")
    # Return only kinematics. No mesh, material, collision or inertia is served.
    clean = ET.Element("robot", {"name": "q1_kinematic_skeleton"})
    for link in root.findall("link"):
        ET.SubElement(clean, "link", {"name": link.attrib["name"]})
    for joint in joints:
        copy = ET.SubElement(clean, "joint", dict(joint.attrib))
        for tag in ("parent", "child", "origin", "axis", "limit", "mimic"):
            for item in joint.findall(tag):
                copy.append(ET.fromstring(ET.tostring(item)))
    return {"name": "q1_kinematic_skeleton", "urdf": ET.tostring(clean, encoding="unicode"),
            "joint_indices": {name: i for i, name in enumerate(names)}}

"""Pure A3/O10 model data relocated unchanged from device.py for offline reuse."""
import xml.etree.ElementTree as ET

HAND_SKELETON_JOINTS = {
    "left": (
        "L_thumb_roll_joint", "L_thumb_abad_joint", "L_thumb_mcp_joint",
        "L_index_abad_joint", "L_index_pip_joint", "L_middle_pip_joint",
        "L_ring_abad_joint", "L_ring_pip_joint", "L_pinky_abad_joint",
        "L_pinky_pip_joint",
    ),
    "right": (
        "R_thumb_roll_joint", "R_thumb_abad_joint", "R_thumb_mcp_joint",
        "R_index_abad_joint", "R_index_pip_joint", "R_middle_pip_joint",
        "R_ring_abad_joint", "R_ring_pip_joint", "R_pinky_abad_joint",
        "R_pinky_pip_joint",
    ),
}

HAND_STATE_COUNT_MAX = 4096

HAND_JOINT_LIMITS = {
    "L_thumb_roll_joint": (-1.1213740444063567, 0.029670597283903602),
    "L_thumb_abad_joint": (-0.04537856055185257, 1.642354826126664),
    "L_thumb_mcp_joint": (-0.8415977653116657, 0.0),
    "L_index_abad_joint": (0.0, 0.16406094968746698),
    "L_index_pip_joint": (0.0, 1.4835298641951802),
    "L_middle_pip_joint": (0.0, 1.4835298641951802),
    "L_ring_abad_joint": (-0.16929693744344995, 0.0),
    "L_ring_pip_joint": (0.0, 1.4835298641951802),
    "L_pinky_abad_joint": (-0.1850049007113989, 0.0),
    "L_pinky_pip_joint": (0.0, 1.4835298641951802),
    "R_thumb_roll_joint": (-0.029670597283903602, 1.1213740444063567),
    "R_thumb_abad_joint": (-1.642354826126664, 0.04537856055185257),
    "R_thumb_mcp_joint": (0.0, 0.8415977653116657),
    "R_index_abad_joint": (-0.16406094968746698, 0.0),
    "R_index_pip_joint": (0.0, 1.4835298641951802),
    "R_middle_pip_joint": (0.0, 1.4835298641951802),
    "R_ring_abad_joint": (0.0, 0.16929693744344995),
    "R_ring_pip_joint": (0.0, 1.4835298641951802),
    "R_pinky_abad_joint": (0.0, 0.1850049007113989),
    "R_pinky_pip_joint": (0.0, 1.4835298641951802),
}

HAND_INVERTED_COUNT_JOINTS = {
    "L_thumb_abad_joint", "R_thumb_abad_joint",
    "L_index_pip_joint", "L_middle_pip_joint",
    "L_ring_pip_joint", "L_pinky_pip_joint",
    "R_thumb_mcp_joint", "R_index_pip_joint", "R_middle_pip_joint",
    "R_ring_pip_joint", "R_pinky_pip_joint",
}

HAND_MIMIC_JOINTS = {
    "L_thumb_pip_joint": ("L_thumb_mcp_joint", 1.33),
    "L_thumb_dip_joint": ("L_thumb_mcp_joint", 1.3),
    "L_index_dip_joint": ("L_index_pip_joint", 1.097),
    "L_middle_dip_joint": ("L_middle_pip_joint", 1.097),
    "L_ring_dip_joint": ("L_ring_pip_joint", 1.097),
    "L_pinky_dip_joint": ("L_pinky_pip_joint", 1.097),
    "R_thumb_pip_joint": ("R_thumb_mcp_joint", 1.33),
    "R_thumb_dip_joint": ("R_thumb_mcp_joint", 1.3),
    "R_index_dip_joint": ("R_index_pip_joint", 1.097),
    "R_middle_dip_joint": ("R_middle_pip_joint", 1.097),
    "R_ring_dip_joint": ("R_ring_pip_joint", 1.097),
    "R_pinky_dip_joint": ("R_pinky_pip_joint", 1.097),
}

HAND_JOINT_ALIASES = {
    "left_thumb_roration_0": "L_thumb_roll_joint",
    "left_thumb_rotation_0": "L_thumb_roll_joint",
    "left_thumb_wiggles_1": "L_thumb_abad_joint",
    "left_thumb_bent_2": "L_thumb_mcp_joint",
    "left_index_wiggles_0": "L_index_abad_joint",
    "left_index_bent_1": "L_index_pip_joint",
    "left_middle_bent": "L_middle_pip_joint",
    "left_ring_wiggles_0": "L_ring_abad_joint",
    "left_ring_bent_1": "L_ring_pip_joint",
    "left_pinky_wiggles_0": "L_pinky_abad_joint",
    "left_pinky_bent_1": "L_pinky_pip_joint",
    "right_thumb_roration_0": "R_thumb_roll_joint",
    "right_thumb_rotation_0": "R_thumb_roll_joint",
    "right_thumb_wiggles_1": "R_thumb_abad_joint",
    "right_thumb_bent_2": "R_thumb_mcp_joint",
    "right_index_wiggles_0": "R_index_abad_joint",
    "right_index_bent_1": "R_index_pip_joint",
    "right_middle_bent": "R_middle_pip_joint",
    "right_ring_wiggles_0": "R_ring_abad_joint",
    "right_ring_bent_1": "R_ring_pip_joint",
    "right_pinky_wiggles_0": "R_pinky_abad_joint",
    "right_pinky_bent_1": "R_pinky_pip_joint",
}

def build_urdf_root(resource_dir):
    """Load the A3 model with the calibrated O10 hand kinematics attached."""
    root = ET.parse(resource_dir / "a3_ultra.urdf").getroot()
    for element in list(root):
        name = element.get("name", "")
        if element.tag == "link" and (
                "_hand_channel_" in name or name in {
                    "left_thumb_tip", "left_index_tip", "left_middle_tip",
                    "left_ring_tip", "left_pinky_tip", "right_thumb_tip",
                    "right_index_tip", "right_middle_tip", "right_ring_tip",
                    "right_pinky_tip"}):
            root.remove(element)
        elif element.tag == "joint":
            parent = element.find("parent")
            child = element.find("child")
            names = (parent.get("link", "") if parent is not None else "",
                     child.get("link", "") if child is not None else "")
            if (any("_hand_channel_" in link for link in names)
                    or name.endswith("_tip_fixed")):
                root.remove(element)
    hand = ET.parse(resource_dir / "a3_o10_hand.urdf").getroot()
    root.extend(list(hand))
    return root

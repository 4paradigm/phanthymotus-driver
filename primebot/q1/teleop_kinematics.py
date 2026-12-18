"""Pure-NumPy URDF forward/inverse kinematics and relative pose mapping for PrimeBot Q1 teleop.

Zero external numerical dependencies beyond NumPy and Python's standard XML parser:
  * Loads `/opt/phanthy-motus/models/q1/q1_v3.urdf` when available, with built-in
    exact Q1 v3 kinematic constants as fallback for offline testing without vendor files.
  * Solves damped least-squares (CLIK) IK for Q1's 2x4-DOF arms:
      left:  left_shoulder_pitch_joint, left_shoulder_roll_joint,
             left_shoulder_yaw_joint, left_elbow_joint -> left_wrist_yaw_link
      right: right_shoulder_pitch_joint, right_shoulder_roll_joint,
             right_shoulder_yaw_joint, right_elbow_joint -> right_wrist_yaw_link
    holding measured waist (waist_roll_joint, waist_yaw_joint) fixed.
  * Position-priority weighting with gentle null-space orientation guidance fits
    4-DOF arms cleanly (3 DOF for wrist position + 1 redundant swivel DOF).
"""
from __future__ import annotations

from pathlib import Path
from typing import Sequence

import numpy as np

from common.teleop_kinematics import (
    ArmKinematics, IKResult, JointDef, RelativeMapping, axis_angle_rot, rot_to_quat, rpy_to_rot,
)
from joints import JOINT_NAMES

BASE_LINK = "pelvis"
TORSO_LINK = "torso_link"

WAIST_JOINTS = ("waist_roll_joint", "waist_yaw_joint")
LEFT_ARM_JOINTS = (
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
)
RIGHT_ARM_JOINTS = (
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
)
ARM_JOINTS = {
    "left": LEFT_ARM_JOINTS,
    "right": RIGHT_ARM_JOINTS,
}
DUAL_ARM_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
UPPER_BODY_JOINTS = WAIST_JOINTS + DUAL_ARM_JOINTS

JOINT_ORDINAL = {name: i for i, name in enumerate(JOINT_NAMES)}
WAIST_INDICES = tuple(JOINT_ORDINAL[name] for name in WAIST_JOINTS)
ARM_INDICES = {
    "left": tuple(JOINT_ORDINAL[name] for name in LEFT_ARM_JOINTS),
    "right": tuple(JOINT_ORDINAL[name] for name in RIGHT_ARM_JOINTS),
}
DUAL_ARM_INDICES = ARM_INDICES["left"] + ARM_INDICES["right"]

TIP_LINKS = {
    "left": "left_wrist_yaw_link",
    "right": "right_wrist_yaw_link",
}

DEFAULT_URDF_PATH = Path("/opt/phanthy-motus/models/q1/q1_v3.urdf")

# Exact Q1 v3 upper-body joint limits (rad) from q1_v3.urdf.
Q1_JOINT_LIMITS: dict[str, tuple[float, float]] = {
    "waist_roll_joint": (-0.2618, 0.2618),
    "waist_yaw_joint": (-1.5708, 1.5708),
    "left_shoulder_pitch_joint": (-3.1416, 1.5708),
    "left_shoulder_roll_joint": (-0.087266, 2.7925),
    "left_shoulder_yaw_joint": (-1.5708, 1.5708),
    "left_elbow_joint": (-0.87266, 1.6581),
    "right_shoulder_pitch_joint": (-3.1416, 1.5708),
    "right_shoulder_roll_joint": (-2.7925, 0.087266),
    "right_shoulder_yaw_joint": (-1.5708, 1.5708),
    "right_elbow_joint": (-0.87266, 1.6581),
}

# Built-in fallback kinematic tree (pelvis -> torso -> left/right wrist tip)
# matching `/opt/phanthy-motus/models/q1/q1_v3.urdf` for URDF-free unit tests.
_BUILTIN_JOINTS = (
    ("waist_roll_joint", "revolute", "pelvis", "waist_roll_link",
     (0.0015, 0.0, 0.0895), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), -0.2618, 0.2618),
    ("waist_yaw_joint", "revolute", "waist_roll_link", "torso_link",
     (0.0, 0.0, 0.041), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), -1.5708, 1.5708),
    ("left_shoulder_pitch_joint", "revolute", "torso_link", "left_shoulder_pitch_link",
     (-0.01, 0.086836, 0.17439), (0.087266, 0.0, 0.0), (0.0, 1.0, 0.0), -3.1416, 1.5708),
    ("left_shoulder_roll_joint", "revolute", "left_shoulder_pitch_link", "left_shoulder_roll_link",
     (0.0, 0.0358, 0.0), (-0.087266, 0.0, 0.0), (1.0, 0.0, 0.0), -0.087266, 2.7925),
    ("left_shoulder_yaw_joint", "revolute", "left_shoulder_roll_link", "left_shoulder_yaw_link",
     (0.0, 0.0, -0.0736), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), -1.5708, 1.5708),
    ("left_elbow_joint", "revolute", "left_shoulder_yaw_link", "left_elbow_link",
     (0.01, 0.0, -0.0706), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0), -0.87266, 1.6581),
    ("left_wrist_yaw_joint", "fixed", "left_elbow_link", "left_wrist_yaw_link",
     (0.126588, 0.0, -0.01), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), None, None),
    ("right_shoulder_pitch_joint", "revolute", "torso_link", "right_shoulder_pitch_link",
     (-0.01, -0.086836, 0.17439), (-0.087266, 0.0, 0.0), (0.0, 1.0, 0.0), -3.1416, 1.5708),
    ("right_shoulder_roll_joint", "revolute", "right_shoulder_pitch_link", "right_shoulder_roll_link",
     (0.0, -0.0358, 0.0), (0.087266, 0.0, 0.0), (1.0, 0.0, 0.0), -2.7925, 0.087266),
    ("right_shoulder_yaw_joint", "revolute", "right_shoulder_roll_link", "right_shoulder_yaw_link",
     (0.0, 0.0, -0.0736), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), -1.5708, 1.5708),
    ("right_elbow_joint", "revolute", "right_shoulder_yaw_link", "right_elbow_link",
     (0.01, 0.0, -0.0706), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0), -0.87266, 1.6581),
    ("right_wrist_yaw_joint", "fixed", "right_elbow_link", "right_wrist_yaw_link",
     (0.126588, 0.0, -0.01), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), None, None),
)


class Q1ArmKinematics(ArmKinematics):
    """Dual-arm FK/IK for PrimeBot Q1 (2x4-DOF arms + fixed wrist tips)."""

    def __init__(self, urdf_path: str | Path | None = DEFAULT_URDF_PATH):
        path = Path(urdf_path) if urdf_path is not None else None
        if path is not None and path.is_file():
            joints_by_child = self._parse_urdf(path)
            self._source = str(path)
        else:
            joints_by_child = self._builtin_tree()
            self._source = "builtin_q1_v3"
        self._chains: dict[str, list[JointDef]] = {
            side: self._build_chain(joints_by_child, BASE_LINK, tip_link)
            for side, tip_link in TIP_LINKS.items()
        }
        self._limits: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        for side, names in ARM_JOINTS.items():
            lowers, uppers = [], []
            chain_map = {j.name: j for j in self._chains[side]}
            for name in names:
                jdef = chain_map.get(name)
                if jdef is None or jdef.lower is None or jdef.upper is None:
                    low, high = Q1_JOINT_LIMITS[name]
                else:
                    low, high = jdef.lower, jdef.upper
                lowers.append(low)
                uppers.append(high)
            self._limits[side] = (
                np.array(lowers, dtype=np.float64),
                np.array(uppers, dtype=np.float64),
            )
        self.arm_bounds = np.vstack([
            np.column_stack(self._limits["left"]),
            np.column_stack(self._limits["right"]),
        ])

    @staticmethod
    def _builtin_tree() -> dict[str, JointDef]:
        by_child: dict[str, JointDef] = {}
        for name, jtype, parent, child, xyz, rpy, axis, lower, upper in _BUILTIN_JOINTS:
            by_child[child] = JointDef(
                name=name,
                joint_type=jtype,
                parent=parent,
                child=child,
                xyz=np.array(xyz, dtype=np.float64),
                rot=rpy_to_rot(rpy),
                axis=np.array(axis, dtype=np.float64),
                lower=lower,
                upper=upper,
            )
        return by_child

    def limits(self, side: str) -> tuple[np.ndarray, np.ndarray]:
        return self._limits[side]

    def clamp_arm(self, side: str, q_arm: Sequence[float]) -> np.ndarray:
        lower, upper = self._limits[side]
        return np.clip(np.asarray(q_arm, dtype=np.float64), lower, upper)

    def _fk_internal(
        self, side: str, q_arm: np.ndarray, waist: tuple[float, float]
    ) -> tuple[np.ndarray, np.ndarray, list[np.ndarray], list[np.ndarray], list[list[float]]]:
        arm_names = ARM_JOINTS[side]
        angle_map = {
            WAIST_JOINTS[0]: float(waist[0]),
            WAIST_JOINTS[1]: float(waist[1]),
        }
        for name, val in zip(arm_names, q_arm):
            angle_map[name] = float(val)

        pos = np.zeros(3, dtype=np.float64)
        rot = np.eye(3, dtype=np.float64)
        joint_origins: list[np.ndarray] = []
        joint_axes: list[np.ndarray] = []
        chain_points: list[list[float]] = []

        for jdef in self._chains[side]:
            pos = pos + rot @ jdef.xyz
            rot = rot @ jdef.rot
            if jdef.joint_type == "revolute":
                axis_world = rot @ jdef.axis
                if jdef.name in arm_names:
                    joint_origins.append(pos.copy())
                    joint_axes.append(axis_world)
                    chain_points.append([float(pos[0]), float(pos[1]), float(pos[2])])
                angle = angle_map.get(jdef.name, 0.0)
                rot = rot @ axis_angle_rot(jdef.axis, angle)
            elif jdef.child == TIP_LINKS[side]:
                chain_points.append([float(pos[0]), float(pos[1]), float(pos[2])])

        return pos, rot, joint_origins, joint_axes, chain_points

    def fk_arm(
        self, side: str, q_arm: Sequence[float], *, waist: tuple[float, float] = (0.0, 0.0)
    ) -> dict:
        q = np.asarray(q_arm, dtype=np.float64)
        pos, rot, _, _, points = self._fk_internal(side, q, waist)
        return {
            "position": [float(pos[0]), float(pos[1]), float(pos[2])],
            "orientation_xyzw": rot_to_quat(rot),
            "rotation": rot,
            "chain_points": points,
        }

    def fk_dual_arm(self, q_22: Sequence[float]) -> dict:
        if len(q_22) < len(JOINT_NAMES):
            raise ValueError(f"expected at least {len(JOINT_NAMES)} joint positions, got {len(q_22)}")
        waist = (float(q_22[WAIST_INDICES[0]]), float(q_22[WAIST_INDICES[1]]))
        left = self.fk_arm("left", [q_22[i] for i in ARM_INDICES["left"]], waist=waist)
        right = self.fk_arm("right", [q_22[i] for i in ARM_INDICES["right"]], waist=waist)
        shoulder_l = left["chain_points"][0]
        shoulder_r = right["chain_points"][0]
        shoulder_mid = [0.5 * (shoulder_l[k] + shoulder_r[k]) for k in range(3)]
        torso_lines = [
            [[0.0, 0.0, 0.0], [0.0015, 0.0, 0.1305], shoulder_mid],
            [shoulder_l, shoulder_mid, shoulder_r],
        ]
        return {
            "left": left,
            "right": right,
            "poses": [
                left["position"] + left["orientation_xyzw"],
                right["position"] + right["orientation_xyzw"],
            ],
            "torso": torso_lines,
            "shoulder_height": float(shoulder_mid[2]),
        }

    def solve_arm_ik(self, side, target_position, target_orientation_xyzw, q_seed,
                     *, waist=(0.0, 0.0), **options) -> IKResult:
        return self._solve_arm_ik(
            side, target_position, target_orientation_xyzw, q_seed,
            base_pose=waist, rotation_tolerance_rad=0.08, **options,
        )

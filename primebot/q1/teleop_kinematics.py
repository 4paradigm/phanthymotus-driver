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

import copy
import math
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np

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


# ── Quaternion & SO(3) helpers (xyzw convention) ──────────────────────────────

def quat_mul(a: Sequence[float], b: Sequence[float]) -> list[float]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def quat_inv(q: Sequence[float]) -> list[float]:
    return [-float(q[0]), -float(q[1]), -float(q[2]), float(q[3])]


def quat_normalize(q: Sequence[float]) -> list[float]:
    norm = math.sqrt(sum(float(v) * float(v) for v in q))
    if not math.isfinite(norm) or norm < 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [float(v) / norm for v in q]


def quat_rotate(q: Sequence[float], v: Sequence[float]) -> list[float]:
    return quat_mul(quat_mul(q, [float(v[0]), float(v[1]), float(v[2]), 0.0]), quat_inv(q))[:3]


def quat_to_rot(q: Sequence[float]) -> np.ndarray:
    x, y, z, w = quat_normalize(q)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rot_to_quat(rot: np.ndarray) -> list[float]:
    m = rot
    trace = float(m[0, 0] + m[1, 1] + m[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + m[0, 0] - m[1, 1] - m[2, 2])) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + m[1, 1] - m[0, 0] - m[2, 2])) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(max(1e-12, 1.0 + m[2, 2] - m[0, 0] - m[1, 1])) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return quat_normalize([x, y, z, w])


def rpy_to_rot(rpy: Sequence[float]) -> np.ndarray:
    r, p, y = (float(v) for v in rpy)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def axis_angle_rot(axis: np.ndarray, angle: float) -> np.ndarray:
    if abs(angle) < 1e-12:
        return np.eye(3, dtype=np.float64)
    ax = axis / max(float(np.linalg.norm(axis)), 1e-12)
    x, y, z = float(ax[0]), float(ax[1]), float(ax[2])
    c = math.cos(angle)
    s = math.sin(angle)
    omc = 1.0 - c
    return np.array(
        [
            [c + x * x * omc, x * y * omc - z * s, x * z * omc + y * s],
            [y * x * omc + z * s, c + y * y * omc, y * z * omc - x * s],
            [z * x * omc - y * s, z * y * omc + x * s, c + z * z * omc],
        ],
        dtype=np.float64,
    )


def rot_log(rot_err: np.ndarray) -> np.ndarray:
    """SO(3) logarithm: rotation vector w such that exp([w]_x) = rot_err."""
    trace = float(np.trace(rot_err))
    cos_theta = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    theta = math.acos(cos_theta)
    if theta < 1e-7:
        return 0.5 * np.array(
            [
                rot_err[2, 1] - rot_err[1, 2],
                rot_err[0, 2] - rot_err[2, 0],
                rot_err[1, 0] - rot_err[0, 1],
            ],
            dtype=np.float64,
        )
    if math.pi - theta < 1e-5:
        diag = np.maximum(0.0, 0.5 * (np.diag(rot_err) + 1.0))
        axis = np.sqrt(diag)
        if rot_err[2, 1] - rot_err[1, 2] < 0.0:
            axis[0] = -axis[0]
        if rot_err[0, 2] - rot_err[2, 0] < 0.0:
            axis[1] = -axis[1]
        if rot_err[1, 0] - rot_err[0, 1] < 0.0:
            axis[2] = -axis[2]
        norm = float(np.linalg.norm(axis))
        if norm > 1e-9:
            return (theta / norm) * axis
    scale = theta / (2.0 * math.sin(theta))
    return scale * np.array(
        [
            rot_err[2, 1] - rot_err[1, 2],
            rot_err[0, 2] - rot_err[2, 0],
            rot_err[1, 0] - rot_err[0, 1],
        ],
        dtype=np.float64,
    )


# ── URDF Kinematic Chain ──────────────────────────────────────────────────────

@dataclass(frozen=True)
class _JointDef:
    name: str
    joint_type: str
    parent: str
    child: str
    xyz: np.ndarray
    rot: np.ndarray
    axis: np.ndarray
    lower: float | None
    upper: float | None


@dataclass(frozen=True)
class IKResult:
    q_arm: list[float]
    position_error_m: float
    orientation_error_rad: float
    converged: bool
    reachable: bool
    tip_position: list[float]
    tip_orientation_xyzw: list[float]
    chain_points: list[list[float]]


class Q1ArmKinematics:
    """Dual-arm FK/IK for PrimeBot Q1 (2x4-DOF arms + fixed wrist tips)."""

    def __init__(self, urdf_path: str | Path | None = DEFAULT_URDF_PATH):
        path = Path(urdf_path) if urdf_path is not None else None
        if path is not None and path.is_file():
            joints_by_child = self._parse_urdf(path)
            self._source = str(path)
        else:
            joints_by_child = self._builtin_tree()
            self._source = "builtin_q1_v3"
        self._chains: dict[str, list[_JointDef]] = {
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
    def _builtin_tree() -> dict[str, _JointDef]:
        by_child: dict[str, _JointDef] = {}
        for name, jtype, parent, child, xyz, rpy, axis, lower, upper in _BUILTIN_JOINTS:
            by_child[child] = _JointDef(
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

    @staticmethod
    def _parse_urdf(path: Path) -> dict[str, _JointDef]:
        root = ET.parse(str(path)).getroot()
        by_child: dict[str, _JointDef] = {}
        for elem in root.findall("joint"):
            name = elem.attrib["name"]
            jtype = elem.attrib.get("type", "fixed")
            parent = elem.find("parent").attrib["link"]
            child = elem.find("child").attrib["link"]
            origin = elem.find("origin")
            xyz = np.zeros(3, dtype=np.float64)
            rpy = [0.0, 0.0, 0.0]
            if origin is not None:
                if "xyz" in origin.attrib:
                    xyz = np.array([float(v) for v in origin.attrib["xyz"].split()], dtype=np.float64)
                if "rpy" in origin.attrib:
                    rpy = [float(v) for v in origin.attrib["rpy"].split()]
            axis_elem = elem.find("axis")
            axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
            if axis_elem is not None and "xyz" in axis_elem.attrib:
                raw = np.array([float(v) for v in axis_elem.attrib["xyz"].split()], dtype=np.float64)
                norm = float(np.linalg.norm(raw))
                if norm > 1e-12:
                    axis = raw / norm
            limit_elem = elem.find("limit")
            lower = upper = None
            if limit_elem is not None and "lower" in limit_elem.attrib and "upper" in limit_elem.attrib:
                lower = float(limit_elem.attrib["lower"])
                upper = float(limit_elem.attrib["upper"])
            by_child[child] = _JointDef(
                name=name,
                joint_type=jtype,
                parent=parent,
                child=child,
                xyz=xyz,
                rot=rpy_to_rot(rpy),
                axis=axis,
                lower=lower,
                upper=upper,
            )
        return by_child

    @staticmethod
    def _build_chain(by_child: dict[str, _JointDef], base_link: str, tip_link: str) -> list[_JointDef]:
        chain: list[_JointDef] = []
        cursor = tip_link
        visited = set()
        while cursor != base_link:
            if cursor in visited or cursor not in by_child:
                raise ValueError(f"URDF chain broken between {base_link!r} and {tip_link!r} at {cursor!r}")
            visited.add(cursor)
            jdef = by_child[cursor]
            chain.append(jdef)
            cursor = jdef.parent
        chain.reverse()
        return chain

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

    def solve_arm_ik(
        self,
        side: str,
        target_position: Sequence[float],
        target_orientation_xyzw: Sequence[float],
        q_seed: Sequence[float],
        *,
        waist: tuple[float, float] = (0.0, 0.0),
        orientation_weight: float = 0.08,
        damping: float = 0.05,
        max_iterations: int = 40,
        position_tolerance_m: float = 0.005,
        reachable_tolerance_m: float = 0.08,
        max_iter_step_rad: float = 0.25,
        deadline_ns: int | None = None,
    ) -> IKResult:
        """Solve 4-DOF damped least-squares IK for one Q1 arm."""
        target_p = np.asarray(target_position, dtype=np.float64)
        target_r = quat_to_rot(target_orientation_xyzw)
        lower, upper = self._limits[side]
        q = np.clip(np.asarray(q_seed, dtype=np.float64).copy(), lower, upper)
        w_rot = max(0.0, float(orientation_weight))
        lam2 = float(damping) ** 2

        pos = np.zeros(3, dtype=np.float64)
        rot = np.eye(3, dtype=np.float64)
        points: list[list[float]] = []
        pos_err_norm = float("inf")
        rot_err_norm = float("inf")

        I3 = np.eye(3, dtype=np.float64)
        for _ in range(max(1, int(max_iterations))):
            if deadline_ns is not None and time.monotonic_ns() >= deadline_ns:
                raise TimeoutError("ik_timeout")
            pos, rot, origins, axes, points = self._fk_internal(side, q, waist)
            dp = target_p - pos
            dr = rot_log(target_r @ rot.T)
            pos_err_norm = float(np.linalg.norm(dp))
            rot_err_norm = float(np.linalg.norm(dr))
            if pos_err_norm <= position_tolerance_m and (w_rot == 0.0 or rot_err_norm <= 0.08):
                break

            n = len(origins)
            jac_r = np.asarray(axes).T
            jac_p = np.cross(jac_r.T, pos - np.asarray(origins)).T

            # Null-space priority CLIK: 3-DOF wrist position has full priority;
            # the 1 redundant swivel DOF softly aligns forearm orientation.
            j_p_pinv = jac_p.T @ np.linalg.solve(jac_p @ jac_p.T + lam2 * I3, I3)
            dq_pos = j_p_pinv @ dp
            if w_rot > 0.0:
                null_proj = np.eye(n, dtype=np.float64) - j_p_pinv @ jac_p
                dq_rot = w_rot * (null_proj @ (jac_r.T @ dr))
                dq = dq_pos + dq_rot
            else:
                dq = dq_pos
            dq = np.clip(dq, -max_iter_step_rad, max_iter_step_rad)
            q_next = np.clip(q + dq, lower, upper)
            if float(np.max(np.abs(q_next - q))) < 1e-6:
                q = q_next
                break
            q = q_next

        pos, rot, _, _, points = self._fk_internal(side, q, waist)
        pos_err_norm = float(np.linalg.norm(target_p - pos))
        rot_err_norm = float(np.linalg.norm(rot_log(target_r @ rot.T)))
        return IKResult(
            q_arm=[float(v) for v in q],
            position_error_m=pos_err_norm,
            orientation_error_rad=rot_err_norm,
            converged=pos_err_norm <= position_tolerance_m,
            reachable=pos_err_norm <= reachable_tolerance_m,
            tip_position=[float(pos[0]), float(pos[1]), float(pos[2])],
            tip_orientation_xyzw=rot_to_quat(rot),
            chain_points=points,
        )


# ── Relative Human-to-Robot Pose Mapping (same convention as G1/T800 teleop) ──

class RelativeMapping:
    """Maps operator hand pose deltas relative to the X+A baseline anchor."""

    def __init__(self, scale: float = 0.5):
        self.set_scale(scale)
        self.anchor = None
        self.epoch = 0

    def set_scale(self, scale: float) -> None:
        if isinstance(scale, bool) or not isinstance(scale, (int, float)):
            raise ValueError("invalid_position_scale")
        val = float(scale)
        if not math.isfinite(val) or not 0.0 < val <= 1.0:
            raise ValueError("invalid_position_scale")
        self.scale = val

    def clear(self) -> None:
        self.anchor = None

    def calibrate(self, frame: dict, robot_poses: Sequence[Sequence[float]]) -> int:
        """Record operator & robot wrist anchor and align horizontal head yaw."""
        forward = quat_rotate(frame["head_reference"]["orientation_xyzw"], [1.0, 0.0, 0.0])
        yaw = math.atan2(forward[1], forward[0])
        alignment = [0.0, 0.0, math.sin(-yaw / 2.0), math.cos(-yaw / 2.0)]
        self.anchor = (copy.deepcopy(frame), copy.deepcopy(robot_poses), alignment)
        self.epoch += 1
        return self.epoch

    def targets(self, frame: dict) -> dict[str, tuple[list[float], list[float]]]:
        if self.anchor is None:
            raise ValueError("needs_calibration")
        origin, robot_poses, alignment = self.anchor
        out: dict[str, tuple[list[float], list[float]]] = {}
        for side, robot in zip(("left", "right"), robot_poses):
            cur = frame[side]
            start = origin[side]
            delta = quat_rotate(
                alignment,
                [float(cur["position"][k]) - float(start["position"][k]) for k in range(3)],
            )
            rot_delta = quat_mul(cur["orientation_xyzw"], quat_inv(start["orientation_xyzw"]))
            aligned_rot = quat_mul(quat_mul(alignment, rot_delta), quat_inv(alignment))
            target_pos = [float(robot[k]) + self.scale * delta[k] for k in range(3)]
            target_quat = quat_normalize(quat_mul(aligned_rot, robot[3:7]))
            out[side] = (target_pos, target_quat)
        return out

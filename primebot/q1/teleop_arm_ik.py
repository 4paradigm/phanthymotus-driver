"""NumPy arm IK, URDF chain traversal and relative PICO pose mapping."""
from __future__ import annotations

import math
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np

from common.control.rotation import quat_xyzw_to_rot, rot_to_quat_xyzw
from teleop_geometry import axis_angle_rot, rot_log, rpy_to_rot


# ── URDF Kinematic Chain ──────────────────────────────────────────────────────

@dataclass(frozen=True)
class JointDef:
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


class ArmKinematics:
    """Drivers supply joint limits and forward kinematics in their base frame."""

    @staticmethod
    def _parse_urdf(path: Path) -> dict[str, JointDef]:
        root = ET.parse(str(path)).getroot()
        by_child: dict[str, JointDef] = {}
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
            by_child[child] = JointDef(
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
    def _build_chain(by_child: dict[str, JointDef], base_link: str, tip_link: str) -> list[JointDef]:
        chain: list[JointDef] = []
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

    def _solve_arm_ik(
        self,
        side: str,
        target_position: Sequence[float],
        target_orientation_xyzw: Sequence[float],
        q_seed: Sequence[float],
        *,
        base_pose,
        rotation_tolerance_rad: float,
        orientation_weight: float = 0.08,
        damping: float = 0.05,
        adaptive_damping: bool = False,
        max_iterations: int = 40,
        position_tolerance_m: float = 0.005,
        reachable_tolerance_m: float = 0.08,
        max_iter_step_rad: float = 0.25,
        deadline_ns: int | None = None,
        clock_ns=time.monotonic_ns,
    ) -> IKResult:
        """Solve damped least-squares IK for one Q1 arm."""
        target_p = np.asarray(target_position, dtype=np.float64)
        target_r = np.asarray(quat_xyzw_to_rot(target_orientation_xyzw), dtype=np.float64)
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
            if deadline_ns is not None and clock_ns() >= deadline_ns:
                raise TimeoutError("ik_timeout")
            pos, rot, origins, axes, points = self._fk_internal(side, q, base_pose)
            dp = target_p - pos
            dr = rot_log(target_r @ rot.T)
            pos_err_norm = float(np.linalg.norm(dp))
            rot_err_norm = float(np.linalg.norm(dr))
            if pos_err_norm <= position_tolerance_m and (w_rot == 0.0 or rot_err_norm <= rotation_tolerance_rad):
                break

            n = len(origins)
            jac_r = np.asarray(axes).T
            jac_p = np.cross(jac_r.T, pos - np.asarray(origins)).T
            if adaptive_damping:
                # PR #558 motion_core/qp_solver: increase regularization near a singularity.
                sigma = np.linalg.svd(jac_p, compute_uv=False)[-1]
                lam2 = (damping + 0.015 * math.exp(-((sigma / 0.025) ** 2))) ** 2

            # Null-space priority CLIK: 3-DOF wrist position has full priority;
            # redundant motion softly aligns forearm orientation.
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

        pos, rot, _, _, points = self._fk_internal(side, q, base_pose)
        pos_err_norm = float(np.linalg.norm(target_p - pos))
        rot_err_norm = float(np.linalg.norm(rot_log(target_r @ rot.T)))
        return IKResult(
            q_arm=[float(v) for v in q],
            position_error_m=pos_err_norm,
            orientation_error_rad=rot_err_norm,
            converged=pos_err_norm <= position_tolerance_m,
            reachable=pos_err_norm <= reachable_tolerance_m,
            tip_position=[float(pos[0]), float(pos[1]), float(pos[2])],
            tip_orientation_xyzw=rot_to_quat_xyzw(rot),
            chain_points=points,
        )


# ── Relative Human-to-Robot Pose Mapping (same convention as G1/T800 teleop) ──

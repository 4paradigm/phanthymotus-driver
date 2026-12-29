"""URDF-based right-arm FK/IK with the real Panther base-frame and TCP geometry.

``teleop_kinematics.PantherArmKinematics`` computes the arm in ``body_link``
space and stops at ``link_rf``.  The grasp task needs two additional pieces:

* the fixed/prismatic ``base_link -> body_link`` lift transform, so operator
  targets and status poses are expressed in the accepted ``base_link`` frame;
* the fixed ``link_rf -> OmniPicker TCP`` pocket transform used by
  ``eef_grasp`` (the pocket centre is an estimate; see the eef profile).

The module is ROS-free and safe to import in offline tests.  It does not move
anything; all hardware access stays in the executor and servo layers.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from common.control.rotation import rot_to_quat_xyzw
from eef_grasp import tcp_offset as omnipicker_tcp_offset
from teleop_kinematics import (
    DEFAULT_URDF_PATH,
    PantherArmKinematics,
    _rot_error_vec,
    _rot_rpy,
    quat_xyzw_to_rot,
    urdf_root,
)

RIGHT = "right"
RIGHT_JOINTS = tuple(f"joint_ra{i}" for i in range(8))
BASE_LINK = "base_link"
BODY_LINK = "body_link"


def _origin_matrix(element: ET.Element | None) -> np.ndarray:
    matrix = np.eye(4, dtype=np.float64)
    if element is None:
        return matrix
    xyz = tuple(float(v) for v in element.attrib.get("xyz", "0 0 0").split())
    rpy = tuple(float(v) for v in element.attrib.get("rpy", "0 0 0").split())
    if len(xyz) != 3 or len(rpy) != 3:
        raise ValueError("URDF origin must contain three xyz and three rpy values")
    matrix[:3, :3] = _rot_rpy(*rpy)
    matrix[:3, 3] = xyz
    return matrix


def _joint_axis(element: ET.Element) -> np.ndarray:
    axis_el = element.find("axis")
    values = tuple(float(v) for v in (axis_el.attrib.get("xyz", "0 0 1") if axis_el is not None else "0 0 1").split())
    if len(values) != 3:
        raise ValueError("URDF joint axis must contain three values")
    vector = np.asarray(values, dtype=np.float64)
    norm = float(np.linalg.norm(vector))
    if norm < 1e-9:
        raise ValueError("URDF joint axis must be non-zero")
    return vector / norm


def _base_to_body_matrix(
    root: ET.Element,
    *,
    base_link: str,
    body_link: str,
    body_joint_name: str,
    body_lift_m: float | None,
) -> tuple[np.ndarray, dict]:
    """Compose the URDF chain from base_link to body_link.

    The bundled model has a prismatic ``body_joint``.  Some live control URDFs
    freeze that joint at a fixed height, which is also supported.  A revolute
    joint on this path would require an angle this model does not receive, so
    it is rejected rather than silently ignored.
    """
    joints = [joint for joint in root.findall("joint") if joint.attrib.get("name")]
    children: dict[str, list[ET.Element]] = {}
    for joint in joints:
        parent = joint.find("parent")
        if parent is not None and parent.attrib.get("link"):
            children.setdefault(parent.attrib["link"], []).append(joint)

    queue: list[tuple[str, list[ET.Element]]] = [(base_link, [])]
    seen = {base_link}
    path: list[ET.Element] | None = None
    while queue:
        link, trail = queue.pop(0)
        if link == body_link:
            path = trail
            break
        for joint in children.get(link, []):
            child = joint.find("child")
            child_link = child.attrib.get("link") if child is not None else None
            if not child_link or child_link in seen:
                continue
            seen.add(child_link)
            queue.append((child_link, [*trail, joint]))
    if path is None:
        raise ValueError(f"URDF has no kinematic path {base_link} -> {body_link}")

    matrix = np.eye(4, dtype=np.float64)
    used_joints: list[dict] = []
    prismatic = [joint for joint in path if joint.attrib.get("type") == "prismatic"]
    if len(prismatic) > 1:
        raise ValueError("multiple prismatic joints on base->body path are unsupported")
    if prismatic and body_lift_m is None:
        names = ", ".join(str(j.attrib.get("name")) for j in prismatic)
        raise ValueError(
            f"body lift is required to express {body_link} in {base_link}: "
            f"prismatic joint(s) {names} need body_lift_m"
        )
    for joint in path:
        name = str(joint.attrib.get("name"))
        kind = str(joint.attrib.get("type", "fixed"))
        transform = _origin_matrix(joint.find("origin"))
        if kind == "fixed":
            used_joints.append({"name": name, "type": kind})
        elif kind == "prismatic":
            shift = _joint_axis(joint) * float(body_lift_m)
            translation = np.eye(4, dtype=np.float64)
            translation[:3, 3] = shift
            transform = transform @ translation
            used_joints.append({"name": name, "type": kind, "position_m": float(body_lift_m)})
        else:
            raise ValueError(
                f"unsupported {kind} joint {name} on the {base_link}->{body_link} path"
            )
        matrix = matrix @ transform
    return matrix, {"joints": used_joints, "body_lift_m": body_lift_m}


class RightArmModel:
    """Right-arm FK/DLS-IK in ``base_link`` with OmniPicker TCP support."""

    def __init__(
        self,
        urdf_source: Path | str = DEFAULT_URDF_PATH,
        *,
        live_limits: dict[str, tuple[float, float]] | None = None,
        require_live_limits: bool = False,
        body_lift_m: float | None = None,
        body_joint_name: str = "body_joint",
        pocket_depth_m: float = 0.03,
    ):
        self.urdf_source = urdf_source
        self.kinematics = PantherArmKinematics(
            urdf_source,
            live_limits=live_limits,
            require_live_limits=require_live_limits,
        )
        root = urdf_root(urdf_source)
        self.base_from_body, self.body_mount = _base_to_body_matrix(
            root,
            base_link=BASE_LINK,
            body_link=BODY_LINK,
            body_joint_name=body_joint_name,
            body_lift_m=body_lift_m,
        )
        self.body_from_base = np.linalg.inv(self.base_from_body)
        offset = omnipicker_tcp_offset(RIGHT, float(pocket_depth_m))
        self.tcp_offset_in_tip = np.asarray(offset[:3], dtype=np.float64)
        self.tcp_rotation_in_tip = quat_xyzw_to_rot(offset[3:7])
        self.tcp_quaternion_xyzw = rot_to_quat_xyzw(self.tcp_rotation_in_tip)
        self.lower = np.array([joint.lower for joint in self.kinematics.chains[RIGHT]], dtype=np.float64)
        self.upper = np.array([joint.upper for joint in self.kinematics.chains[RIGHT]], dtype=np.float64)

    @property
    def body_lift_m(self) -> float | None:
        return self.body_mount.get("body_lift_m")

    def clamp(self, q: np.ndarray | list[float]) -> np.ndarray:
        return self.kinematics.clamp(RIGHT, np.asarray(q, dtype=np.float64))

    def fk_tip_body(self, q: np.ndarray | list[float]) -> tuple[np.ndarray, np.ndarray]:
        values = np.asarray(q, dtype=np.float64)
        if values.shape != (8,):
            raise ValueError("right arm requires 8 joint values")
        pos, rot, _ = self.kinematics.fk_and_jacobian(RIGHT, values)
        return pos, rot

    def fk_tcp(self, q: np.ndarray | list[float]) -> tuple[np.ndarray, np.ndarray]:
        """Return (position[3], rotation[3,3]) of the OmniPicker TCP in base_link."""
        tip_pos, tip_rot = self.fk_tip_body(q)
        body_pos = self.base_from_body[:3, :3] @ tip_pos + self.base_from_body[:3, 3]
        body_rot = self.base_from_body[:3, :3] @ tip_rot
        tcp_pos = body_pos + body_rot @ self.tcp_offset_in_tip
        tcp_rot = body_rot @ self.tcp_rotation_in_tip
        return tcp_pos, tcp_rot

    def pose7(self, q: np.ndarray | list[float]) -> list[float]:
        position, rotation = self.fk_tcp(q)
        return [float(position[0]), float(position[1]), float(position[2]), *rot_to_quat_xyzw(rotation)]

    def joint_origins_base(self, q: np.ndarray | list[float]) -> np.ndarray:
        """Eight joint origins transformed from body_link into base_link."""
        origins = self.kinematics.joint_origins(RIGHT, q)
        return origins @ self.base_from_body[:3, :3].T + self.base_from_body[:3, 3]

    def tip_pose7(self, q: np.ndarray | list[float]) -> list[float]:
        position, rotation = self.fk_tip_body(q)
        return [float(position[0]), float(position[1]), float(position[2]), *rot_to_quat_xyzw(rotation)]

    def pose_error(
        self,
        target_pose7: list[float] | np.ndarray,
        q: np.ndarray | list[float],
    ) -> tuple[float, float, list[float]]:
        target = np.asarray(target_pose7, dtype=np.float64)
        if target.shape != (7,):
            raise ValueError("target pose must contain x, y, z, qx, qy, qz, qw")
        target_pos = target[:3]
        target_rot = quat_xyzw_to_rot(target[3:7])
        actual_pos, actual_rot = self.fk_tcp(q)
        pos_error = float(np.linalg.norm(target_pos - actual_pos))
        rot_error = float(np.linalg.norm(_rot_error_vec(target_rot, actual_rot)))
        return pos_error, rot_error, self.pose7(q)

    def solve_ik_tcp(
        self,
        target_pose7: list[float] | np.ndarray,
        q_init: np.ndarray | list[float],
        *,
        q_nominal: np.ndarray | list[float] | None = None,
        max_iters: int = 200,
        damping: float = 0.03,
        rot_weight: float = 1.0,
        nullspace_gain: float = 0.0,
        pos_tol_m: float = 0.001,
        rot_tol_rad: float = 0.01,
    ) -> tuple[np.ndarray, float, float, dict]:
        """Solve a base_link TCP pose using the body-link arm chain.

        Returns ``(q, pos_error_m, rot_error_rad, diagnostics)``.  The
        diagnostics include the solver's own tip-link residuals; callers decide
        whether a failed solve is an unreachable target or insufficient time.
        """
        target = np.asarray(target_pose7, dtype=np.float64)
        if target.shape != (7,):
            raise ValueError("target pose must contain x, y, z, qx, qy, qz, qw")
        if not np.all(np.isfinite(target)):
            raise ValueError("target pose must be finite")
        quat_norm = float(np.linalg.norm(target[3:7]))
        if abs(quat_norm - 1.0) > 1e-3:
            raise ValueError(f"target quaternion must be unit length (norm={quat_norm:.5f})")

        target_pos = target[:3]
        target_rot = quat_xyzw_to_rot(target[3:7])
        target_tip_rot_base = target_rot @ self.tcp_rotation_in_tip.T
        target_tip_pos_base = target_pos - target_tip_rot_base @ self.tcp_offset_in_tip
        target_tip_pos_body = (
            self.body_from_base[:3, :3] @ target_tip_pos_base
            + self.body_from_base[:3, 3]
        )
        target_tip_rot_body = self.body_from_base[:3, :3] @ target_tip_rot_base
        tip_pose_body = [
            *target_tip_pos_body,
            *rot_to_quat_xyzw(target_tip_rot_body),
        ]
        nominal = None if q_nominal is None else self.clamp(q_nominal)
        q, tip_pos_error, tip_rot_error = self.kinematics.solve_ik(
            RIGHT,
            self.clamp(q_init),
            tip_pose_body,
            q_nominal=nominal,
            max_iters=max_iters,
            damping=damping,
            rot_weight=rot_weight,
            nullspace_gain=nullspace_gain,
            pos_tol_m=pos_tol_m,
            rot_tol_rad=rot_tol_rad,
        )
        pos_error, rot_error, actual_pose = self.pose_error(target, q)
        diagnostics = {
            "tip_pos_error_m": float(tip_pos_error),
            "tip_rot_error_rad": float(tip_rot_error),
            "actual_pose": actual_pose,
            "iterations_limit": int(max_iters),
        }
        return q, pos_error, rot_error, diagnostics

    @staticmethod
    def rotation_error_between(q_a: np.ndarray, q_b: np.ndarray) -> float:
        return float(np.max(np.abs(np.asarray(q_a) - np.asarray(q_b)))) if len(q_a) else 0.0


def quaternion_angle_rad(q_a: list[float] | np.ndarray, q_b: list[float] | np.ndarray) -> float:
    """Smallest rotation angle between two xyzw quaternions (sign-insensitive)."""
    a = np.asarray(q_a, dtype=np.float64)
    b = np.asarray(q_b, dtype=np.float64)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    dot = abs(float(np.dot(a, b)))
    return float(2.0 * math.acos(min(1.0, max(-1.0, dot))))

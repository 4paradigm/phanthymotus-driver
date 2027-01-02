"""Pure-NumPy URDF kinematics and Cartesian straight-line DLS IK for RobotEra Q5.

Parses the bundled ``resource/q5_model.urdf`` directly (no ROS or C++ solver
dependencies beyond ``numpy``) and provides:
  - Exact forward kinematics (FK) and analytical 6x7 geometric Jacobians for
    both 7-DOF arms (``waist_yaw_link`` -> ``*_hand_palm_link``).
  - Live frame transforms across ``base_link`` (leg + waist chain),
    ``waist_yaw_link`` (torso), and ``head_rs_link`` (head D455 camera).
  - Upright horizontal ``side_grasp`` target orientation aligned with floor
    vertical (``base_link`` +Z) so standing bottles stay upright even when Q5
    crouches its legs or rotates its waist.
  - Damped-least-squares (CLIK) inverse kinematics with joint-limit projection,
    nullspace posture bias, strict residual validation, and multi-waypoint
    Cartesian straight-line path planning.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


URDF_PATH = Path(__file__).resolve().parent / "resource" / "q5_model.urdf"

BASE_LINK = "base_link"
TORSO_LINK = "waist_yaw_link"
CAMERA_LINK = "head_rs_link"

PALM_LINKS = {
    "left": "left_hand_palm_link",
    "right": "right_hand_palm_link",
}

LEFT_ARM_JOINTS = (
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_arm_yaw_joint",
    "left_elbow_pitch_joint",
    "left_elbow_yaw_joint",
    "left_wrist_pitch_joint",
    "left_wrist_roll_joint",
)
RIGHT_ARM_JOINTS = (
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_arm_yaw_joint",
    "right_elbow_pitch_joint",
    "right_elbow_yaw_joint",
    "right_wrist_pitch_joint",
    "right_wrist_roll_joint",
)
ARM_JOINTS_BY_SIDE = {
    "left": LEFT_ARM_JOINTS,
    "right": RIGHT_ARM_JOINTS,
}

LEG_WAIST_JOINTS = (
    "ankle_joint",
    "knee_joint",
    "hip_joint",
    "waist_yaw_joint",
)
NECK_JOINTS = (
    "neck_yaw_joint",
    "neck_pitch_joint",
)

# Natural human elbow-down, slightly-outward tabletop posture seeds (radians).
NOMINAL_ARM_Q = {
    "left": np.array([-0.45, 0.22, 0.0, -1.15, 0.0, 0.0, 0.0], dtype=np.float64),
    "right": np.array([-0.45, -0.22, 0.0, -1.15, 0.0, 0.0, 0.0], dtype=np.float64),
}
ALT_SEEDS = {
    "left": (
        np.array([-0.75, 0.35, 0.15, -1.45, 0.0, 0.25, 0.0], dtype=np.float64),
        np.array([-0.20, 0.15, -0.15, -0.85, 0.0, -0.15, 0.0], dtype=np.float64),
    ),
    "right": (
        np.array([-0.75, -0.35, -0.15, -1.45, 0.0, 0.25, 0.0], dtype=np.float64),
        np.array([-0.20, -0.15, 0.15, -0.85, 0.0, -0.15, 0.0], dtype=np.float64),
    ),
}


class KinematicsError(RuntimeError):
    """Raised when URDF parsing fails or an IK target/path is unreachable."""

    def __init__(self, code: str, message: str, **details):
        super().__init__(message)
        self.code = code
        self.details = details


@dataclass(frozen=True)
class ChainStep:
    name: str
    joint_type: str
    origin_T: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float


def _parse_vec3(raw: str | None, default: tuple[float, float, float]) -> tuple[float, float, float]:
    if not raw:
        return default
    parts = [float(x) for x in raw.strip().split()]
    if len(parts) != 3:
        raise ValueError(f"Expected 3 floats, got {raw!r}")
    return (parts[0], parts[1], parts[2])


def rot_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def rot_to_rpy_deg(R: np.ndarray) -> dict[str, float]:
    sy = -float(R[2, 0])
    sy_clamped = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy_clamped)
    if abs(sy_clamped) < 0.999999:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        roll = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        yaw = 0.0
    return {
        "roll_deg": round(math.degrees(roll), 2),
        "pitch_deg": round(math.degrees(pitch), 2),
        "yaw_deg": round(math.degrees(yaw), 2),
    }


def rot_axis(axis: np.ndarray, angle: float) -> np.ndarray:
    c = math.cos(angle)
    s = math.sin(angle)
    v = 1.0 - c
    x, y, z = float(axis[0]), float(axis[1]), float(axis[2])
    return np.array(
        [
            [x * x * v + c, x * y * v - z * s, x * z * v + y * s],
            [y * x * v + z * s, y * y * v + c, y * z * v - x * s],
            [z * x * v - y * s, z * y * v + x * s, z * z * v + c],
        ],
        dtype=np.float64,
    )


def make_transform(R: np.ndarray, xyz: tuple[float, float, float] | np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[0, 3], T[1, 3], T[2, 3] = float(xyz[0]), float(xyz[1]), float(xyz[2])
    return T


def invert_transform(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    t = T[:3, 3]
    inv = np.eye(4, dtype=np.float64)
    inv[:3, :3] = R.T
    inv[:3, 3] = -(R.T @ t)
    return inv


def so3_log(R: np.ndarray) -> np.ndarray:
    """Map SO(3) rotation matrix to its 3D axis-angle vector in R^3."""
    trace = float(R[0, 0] + R[1, 1] + R[2, 2])
    cos_theta = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    theta = math.acos(cos_theta)
    if theta < 1e-7:
        return 0.5 * np.array(
            [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]],
            dtype=np.float64,
        )
    if math.pi - theta < 1e-5:
        # Near-pi rotation: extract axis from symmetric part (R + I) / 2.
        diag = np.maximum(0.0, 0.5 * (np.diag(R) + 1.0))
        axis = np.sqrt(diag)
        if axis[0] >= axis[1] and axis[0] >= axis[2]:
            if R[1, 0] + R[0, 1] < 0:
                axis[1] = -axis[1]
            if R[2, 0] + R[0, 2] < 0:
                axis[2] = -axis[2]
        elif axis[1] >= axis[2]:
            if R[1, 0] + R[0, 1] < 0:
                axis[0] = -axis[0]
            if R[2, 1] + R[1, 2] < 0:
                axis[2] = -axis[2]
        else:
            if R[2, 0] + R[0, 2] < 0:
                axis[0] = -axis[0]
            if R[2, 1] + R[1, 2] < 0:
                axis[1] = -axis[1]
        norm = float(np.linalg.norm(axis))
        return (axis / norm) * theta if norm > 1e-9 else np.array([theta, 0.0, 0.0], dtype=np.float64)
    factor = theta / (2.0 * math.sin(theta))
    return factor * np.array(
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]],
        dtype=np.float64,
    )


def so3_exp(omega: np.ndarray) -> np.ndarray:
    theta = float(np.linalg.norm(omega))
    if theta < 1e-9:
        return np.eye(3, dtype=np.float64)
    return rot_axis(omega / theta, theta)


def so3_slerp(R0: np.ndarray, R1: np.ndarray, alpha: float) -> np.ndarray:
    u = max(0.0, min(1.0, float(alpha)))
    omega = so3_log(R0.T @ R1)
    return R0 @ so3_exp(u * omega)


class Q5Kinematics:
    """Thread-safe, immutable kinematic chains parsed from ``q5_model.urdf``."""

    def __init__(self, urdf_path: Path = URDF_PATH):
        try:
            root = ET.parse(urdf_path).getroot()
        except (OSError, ET.ParseError) as exc:
            raise KinematicsError("URDF_LOAD_FAILED", f"Failed to load Q5 URDF ({urdf_path}): {exc}") from exc

        by_child: dict[str, ChainStep] = {}
        parent_of: dict[str, str] = {}
        for j in root.findall("joint"):
            name = j.get("name") or ""
            jtype = j.get("type") or "fixed"
            parent_el = j.find("parent")
            child_el = j.find("child")
            if not name or parent_el is None or child_el is None:
                continue
            parent_link = parent_el.get("link") or ""
            child_link = child_el.get("link") or ""
            origin_el = j.find("origin")
            xyz = _parse_vec3(origin_el.get("xyz") if origin_el is not None else None, (0.0, 0.0, 0.0))
            rpy = _parse_vec3(origin_el.get("rpy") if origin_el is not None else None, (0.0, 0.0, 0.0))
            axis_el = j.find("axis")
            raw_axis = _parse_vec3(axis_el.get("xyz") if axis_el is not None else None, (1.0, 0.0, 0.0))
            axis_arr = np.array(raw_axis, dtype=np.float64)
            norm = float(np.linalg.norm(axis_arr))
            if norm > 1e-9:
                axis_arr /= norm
            limit_el = j.find("limit")
            lower, upper = -math.pi, math.pi
            if limit_el is not None and "lower" in limit_el.attrib and "upper" in limit_el.attrib:
                lower = float(limit_el.attrib["lower"])
                upper = float(limit_el.attrib["upper"])
            by_child[child_link] = ChainStep(
                name=name,
                joint_type=jtype,
                origin_T=make_transform(rot_rpy(*rpy), xyz),
                axis=axis_arr,
                lower=lower,
                upper=upper,
            )
            parent_of[child_link] = parent_link

        def _extract_chain(base: str, tip: str) -> tuple[ChainStep, ...]:
            steps: list[ChainStep] = []
            cur = tip
            visited: set[str] = set()
            while cur != base:
                if cur in visited or cur not in by_child:
                    raise KinematicsError("URDF_CHAIN_MISSING", f"No URDF chain from {base!r} to {tip!r}")
                visited.add(cur)
                steps.append(by_child[cur])
                cur = parent_of[cur]
            steps.reverse()
            return tuple(steps)

        self._torso_chain = _extract_chain(BASE_LINK, TORSO_LINK)
        self._camera_chain = _extract_chain(TORSO_LINK, CAMERA_LINK)
        self._arm_chains = {
            side: _extract_chain(TORSO_LINK, PALM_LINKS[side])
            for side in ("left", "right")
        }
        self._arm_limits: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        for side, expected_names in ARM_JOINTS_BY_SIDE.items():
            active = [s for s in self._arm_chains[side] if s.joint_type != "fixed"]
            actual_names = tuple(s.name for s in active)
            if actual_names != expected_names:
                raise KinematicsError(
                    "URDF_ARM_MISMATCH",
                    f"{side} arm joints {actual_names} do not match expected {expected_names}",
                )
            lowers = np.array([s.lower for s in active], dtype=np.float64)
            uppers = np.array([s.upper for s in active], dtype=np.float64)
            self._arm_limits[side] = (lowers, uppers)

    def arm_limits(self, side: str, margin_rad: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        low, high = self._arm_limits[side]
        return low + margin_rad, high - margin_rad

    @staticmethod
    def _eval_chain(chain: tuple[ChainStep, ...], joint_angles: dict[str, float]) -> np.ndarray:
        missing = [s.name for s in chain if s.joint_type != "fixed" and s.name not in joint_angles]
        if missing:
            raise KinematicsError(
                "JOINT_UNAVAILABLE",
                f"Missing required kinematic chain joints in /joint_states: {missing}",
                missing_joints=missing,
            )
        invalid = [
            s.name
            for s in chain
            if s.joint_type != "fixed"
            and (
                isinstance(joint_angles[s.name], bool)
                or not isinstance(joint_angles[s.name], (int, float))
                or not math.isfinite(float(joint_angles[s.name]))
            )
        ]
        if invalid:
            raise KinematicsError(
                "JOINT_STATE_INVALID",
                f"Non-finite kinematic chain joints in /joint_states: {invalid}",
                invalid_joints=invalid,
            )
        T = np.eye(4, dtype=np.float64)
        for step in chain:
            T = T @ step.origin_T
            if step.joint_type != "fixed":
                angle = float(joint_angles[step.name])
                if abs(angle) > 1e-12:
                    R_j = rot_axis(step.axis, angle)
                    T_rot = np.eye(4, dtype=np.float64)
                    T_rot[:3, :3] = R_j
                    T = T @ T_rot
        return T

    def base_to_torso(self, joint_angles: dict[str, float]) -> np.ndarray:
        """Transform T_base_torso mapping torso (waist_yaw_link) vectors into base_link."""
        return self._eval_chain(self._torso_chain, joint_angles)

    def torso_to_camera(self, joint_angles: dict[str, float]) -> np.ndarray:
        """Transform T_torso_camera mapping camera (head_rs_link) vectors into waist_yaw_link."""
        return self._eval_chain(self._camera_chain, joint_angles)

    def arm_fk_jacobian(self, side: str, q: np.ndarray | list[float] | tuple[float, ...]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (pos_torso, rot_torso, J_6x7) for ``*_hand_palm_link`` in ``waist_yaw_link``."""
        q_arr = np.asarray(q, dtype=np.float64)
        if q_arr.shape != (7,):
            raise ValueError(f"Expected 7 joint angles for {side} arm, got shape {q_arr.shape}")

        T = np.eye(4, dtype=np.float64)
        origins = np.zeros((7, 3), dtype=np.float64)
        axes = np.zeros((7, 3), dtype=np.float64)
        idx = 0
        for step in self._arm_chains[side]:
            T = T @ step.origin_T
            if step.joint_type != "fixed":
                origins[idx] = T[:3, 3]
                axes[idx] = T[:3, :3] @ step.axis
                angle = float(q_arr[idx])
                if abs(angle) > 1e-12:
                    T_rot = np.eye(4, dtype=np.float64)
                    T_rot[:3, :3] = rot_axis(step.axis, angle)
                    T = T @ T_rot
                idx += 1

        p_tip = T[:3, 3].copy()
        R_tip = T[:3, :3].copy()
        J = np.zeros((6, 7), dtype=np.float64)
        for k in range(7):
            J[:3, k] = np.cross(axes[k], p_tip - origins[k])
            J[3:, k] = axes[k]
        return p_tip, R_tip, J

    def arm_fk(self, side: str, q: np.ndarray | list[float] | tuple[float, ...]) -> np.ndarray:
        p, R, _ = self.arm_fk_jacobian(side, q)
        return make_transform(R, p)

    def side_grasp_rotation_in_torso(
        self,
        side: str,
        joint_angles: dict[str, float],
        approach_yaw_deg: float = 0.0,
    ) -> np.ndarray:
        """Build an upright horizontal side-grasp palm orientation in ``waist_yaw_link``.

        Aligns the thumb/radial edge of the palm with true floor vertical
        (``base_link`` +Z) so a standing bottle remains vertical even when Q5's
        legs crouch to a non-zero net pitch, while pointing the fingers along
        the torso's horizontal forward direction rotated by ``approach_yaw_deg``.
        """
        T_base_torso = self.base_to_torso(joint_angles)
        R_torso_base = T_base_torso[:3, :3].T
        up_torso = R_torso_base @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
        up_norm = float(np.linalg.norm(up_torso))
        up_torso = up_torso / up_norm if up_norm > 1e-9 else np.array([0.0, 0.0, 1.0], dtype=np.float64)

        yaw_rad = math.radians(float(approach_yaw_deg))
        raw_fwd = np.array([math.cos(yaw_rad), math.sin(yaw_rad), 0.0], dtype=np.float64)
        # Project torso horizontal approach vector orthogonal to floor vertical.
        fwd = raw_fwd - float(np.dot(raw_fwd, up_torso)) * up_torso
        fwd_norm = float(np.linalg.norm(fwd))
        if fwd_norm < 1e-6:
            fwd = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        else:
            fwd /= fwd_norm

        left_vec = np.cross(up_torso, fwd)
        left_vec /= float(np.linalg.norm(left_vec))

        # URDF palm frame convention verified on Q5:
        # +Z_palm = wrist -> fingertips (fwd)
        # Right hand: +X_palm (palm face) = +left_vec (inward), +Y_palm (thumb side) = +up_torso
        # Left hand:  +X_palm (palm face) = -left_vec (inward), +Y_palm (pinky side) = -up_torso (thumb -Y_palm = +up)
        if side == "right":
            return np.column_stack((left_vec, up_torso, fwd))
        return np.column_stack((-left_vec, -up_torso, fwd))

    def target_to_torso(
        self,
        *,
        frame: str,
        pos_xyz: tuple[float, float, float],
        joint_angles: dict[str, float],
    ) -> np.ndarray:
        p = np.array([float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2])], dtype=np.float64)
        if frame == "torso":
            return p
        if frame == "base":
            T_torso_base = invert_transform(self.base_to_torso(joint_angles))
            return T_torso_base[:3, :3] @ p + T_torso_base[:3, 3]
        if frame == "camera":
            T_torso_cam = self.torso_to_camera(joint_angles)
            return T_torso_cam[:3, :3] @ p + T_torso_cam[:3, 3]
        raise ValueError(f"Unsupported coordinate frame: {frame!r}")

    def solve_ik(
        self,
        side: str,
        target_pos_torso: np.ndarray,
        target_rot_torso: np.ndarray,
        *,
        seed_q: np.ndarray | list[float] | tuple[float, ...] | None = None,
        margin_rad: float = 0.015,
        pos_tol_m: float = 0.004,
        rot_tol_rad: float = 0.035,
        max_iterations: int = 80,
        allow_fallback_seeds: bool = True,
    ) -> np.ndarray:
        """Solve 7-DOF arm IK in ``waist_yaw_link`` with joint-limit clamping and nullspace bias."""
        lower, upper = self.arm_limits(side, margin_rad=margin_rad)
        if np.any(lower >= upper):
            raise KinematicsError("INVALID_LIMIT_MARGIN", f"limit_margin_rad={margin_rad} collapses {side} limits")

        q_nom = np.clip(NOMINAL_ARM_Q[side], lower, upper)
        seeds: list[np.ndarray] = []
        if seed_q is not None:
            seeds.append(np.clip(np.asarray(seed_q, dtype=np.float64), lower, upper))
        if allow_fallback_seeds or not seeds:
            seeds.append(q_nom)
            for alt in ALT_SEEDS[side]:
                seeds.append(np.clip(alt, lower, upper))

        rot_weight = 0.35
        weights = np.array([1.0, 1.0, 1.0, rot_weight, rot_weight, rot_weight], dtype=np.float64)
        best_err = (math.inf, math.inf)

        for q0 in seeds:
            q = q0.copy()
            for _ in range(max_iterations):
                p_cur, R_cur, J = self.arm_fk_jacobian(side, q)
                e_pos = target_pos_torso - p_cur
                e_rot = so3_log(target_rot_torso @ R_cur.T)
                pos_err = float(np.linalg.norm(e_pos))
                rot_err = float(np.linalg.norm(e_rot))
                if pos_err < best_err[0]:
                    best_err = (pos_err, rot_err)
                if pos_err <= pos_tol_m and rot_err <= rot_tol_rad:
                    return q

                err_w = np.concatenate((e_pos, e_rot)) * weights
                J_w = J * weights[:, None]
                damping = 0.04 if pos_err > 0.08 else 0.015
                jjt = J_w @ J_w.T + (damping * damping) * np.eye(6, dtype=np.float64)
                J_pinv = J_w.T @ np.linalg.solve(jjt, np.eye(6, dtype=np.float64))
                dq = J_pinv @ err_w

                # Fade nullspace posture bias near convergence so it never fights exact pose tolerances.
                if pos_err > pos_tol_m * 2.0:
                    null_proj = np.eye(7, dtype=np.float64) - J_pinv @ J_w
                    dq = dq + null_proj @ (0.06 * (q_nom - q))

                max_abs = float(np.max(np.abs(dq)))
                if max_abs > 0.18:
                    dq *= 0.18 / max_abs
                q = np.clip(q + dq, lower, upper)

            # Final residual check after max_iterations.
            p_cur, R_cur, _ = self.arm_fk_jacobian(side, q)
            pos_err = float(np.linalg.norm(target_pos_torso - p_cur))
            rot_err = float(np.linalg.norm(so3_log(target_rot_torso @ R_cur.T)))
            if pos_err <= pos_tol_m and rot_err <= rot_tol_rad:
                return q
            if pos_err < best_err[0]:
                best_err = (pos_err, rot_err)

        raise KinematicsError(
            "IK_UNREACHABLE",
            f"Target palm pose is outside {side} arm reachable workspace or joint limits",
            side=side,
            target_torso_m=[round(float(v), 4) for v in target_pos_torso],
            best_pos_error_m=round(best_err[0], 4),
            best_rot_error_rad=round(best_err[1], 4),
        )

    def plan_cartesian_path(
        self,
        side: str,
        q_start: np.ndarray | list[float] | tuple[float, ...],
        target_pos_torso: np.ndarray,
        target_rot_torso: np.ndarray,
        *,
        margin_rad: float = 0.015,
        waypoint_step_m: float = 0.025,
        waypoint_rot_rad: float = 0.20,
        max_branch_jump_rad: float = 0.50,
    ) -> list[np.ndarray]:
        """Plan a straight-line 3D Cartesian path as dense, pre-validated IK waypoints."""
        q0 = np.asarray(q_start, dtype=np.float64)
        p0, R0, _ = self.arm_fk_jacobian(side, q0)
        dist = float(np.linalg.norm(target_pos_torso - p0))
        ang = float(np.linalg.norm(so3_log(target_rot_torso @ R0.T)))
        segments = max(1, int(math.ceil(max(dist / waypoint_step_m, ang / waypoint_rot_rad))))

        waypoints: list[np.ndarray] = [q0.copy()]
        prev_q = q0.copy()
        for k in range(1, segments + 1):
            alpha = k / segments
            p_k = (1.0 - alpha) * p0 + alpha * target_pos_torso
            R_k = so3_slerp(R0, target_rot_torso, alpha)
            # Only allow fallback seeds on the first step (e.g., escaping a straight-arm boot singularity);
            # subsequent waypoints must track continuously from prev_q without flipping elbow branches.
            q_k = self.solve_ik(
                side,
                p_k,
                R_k,
                seed_q=prev_q,
                margin_rad=margin_rad,
                allow_fallback_seeds=(k == 1),
            )
            if k > 1 and float(np.max(np.abs(q_k - prev_q))) > max_branch_jump_rad:
                raise KinematicsError(
                    "IK_BRANCH_JUMP",
                    f"Cartesian straight-line path encountered an unsafe IK discontinuity at step {k}/{segments}",
                    side=side,
                    step=k,
                    segments=segments,
                    max_jump_rad=round(float(np.max(np.abs(q_k - prev_q))), 4),
                )
            waypoints.append(q_k)
            prev_q = q_k
        return waypoints

    def describe_live_frames(self, joint_angles: dict[str, float]) -> dict:
        """Compute live 3D palm poses (torso & base frames) and camera pose from a joint snapshot.

        Never substitutes 0.0 for missing neck/leg/waist joints: a transform whose
        kinematic chain is incomplete in ``joint_angles`` is reported as ``None``.
        """
        def _chain_ready(names: tuple[str, ...]) -> bool:
            return all(
                n in joint_angles
                and not isinstance(joint_angles[n], bool)
                and isinstance(joint_angles[n], (int, float))
                and math.isfinite(float(joint_angles[n]))
                for n in names
            )

        T_base_torso = self.base_to_torso(joint_angles) if _chain_ready(LEG_WAIST_JOINTS) else None
        T_torso_cam = self.torso_to_camera(joint_angles) if _chain_ready(NECK_JOINTS) else None
        T_base_cam = (T_base_torso @ T_torso_cam) if (T_base_torso is not None and T_torso_cam is not None) else None

        def _fmt_pose(T: np.ndarray | None, link: str | None = None) -> dict | None:
            if T is None:
                return None
            d: dict = {
                "position_m": {axis: round(float(T[i, 3]), 4) for i, axis in enumerate(("x", "y", "z"))},
                "orientation_deg": rot_to_rpy_deg(T[:3, :3]),
            }
            if link is not None:
                d["link"] = link
            return d

        out: dict = {
            "camera_in_torso": _fmt_pose(T_torso_cam, CAMERA_LINK),
            "camera_in_base": _fmt_pose(T_base_cam, CAMERA_LINK),
            "palms": {},
        }
        for side, names in ARM_JOINTS_BY_SIDE.items():
            if _chain_ready(names):
                q = [float(joint_angles[n]) for n in names]
                T_torso_palm = self.arm_fk(side, q)
                T_base_palm = (T_base_torso @ T_torso_palm) if T_base_torso is not None else None
                out["palms"][side] = {
                    "link": PALM_LINKS[side],
                    "torso": _fmt_pose(T_torso_palm),
                    "base": _fmt_pose(T_base_palm),
                }
        return out


_DEFAULT_KINEMATICS: Q5Kinematics | None = None


def get_kinematics() -> Q5Kinematics:
    global _DEFAULT_KINEMATICS
    if _DEFAULT_KINEMATICS is None:
        _DEFAULT_KINEMATICS = Q5Kinematics()
    return _DEFAULT_KINEMATICS

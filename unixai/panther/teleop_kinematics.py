"""Pure-NumPy 8-DOF dual-arm URDF kinematics, DLS IK, and PICO relative mapping for Panther."""

from __future__ import annotations

import copy
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from contracts import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS


DEFAULT_URDF_PATH = Path(__file__).resolve().parent / "resource" / "panther.urdf"
TOOL_LINK_TARGETS: dict[str, tuple[str, str]] = {
    "left": ("link_la7", "link_lf"),
    "right": ("link_ra7", "link_rf"),
}


@dataclass(frozen=True)
class FixedTransform:
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]


@dataclass(frozen=True)
class JointSpec:
    name: str
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]
    axis: tuple[float, float, float]
    lower: float
    upper: float


def _rot_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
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


def _rot_axis(axis: tuple[float, float, float], angle: float) -> np.ndarray:
    ax, ay, az = axis
    c = math.cos(angle)
    s = math.sin(angle)
    t = 1.0 - c
    return np.array(
        [
            [t * ax * ax + c, t * ax * ay - s * az, t * ax * az + s * ay],
            [t * ax * ay + s * az, t * ay * ay + c, t * ay * az - s * ax],
            [t * ax * az - s * ay, t * ay * az + s * ax, t * az * az + c],
        ],
        dtype=np.float64,
    )


def rot_to_quat_xyzw(rot: np.ndarray) -> list[float]:
    """Convert 3x3 rotation matrix to unit quaternion [x, y, z, w]."""
    tr = float(rot[0, 0] + rot[1, 1] + rot[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (rot[2, 1] - rot[1, 2]) / s
        y = (rot[0, 2] - rot[2, 0]) / s
        z = (rot[1, 0] - rot[0, 1]) / s
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2]) * 2.0
        w = (rot[2, 1] - rot[1, 2]) / s
        x = 0.25 * s
        y = (rot[0, 1] + rot[1, 0]) / s
        z = (rot[0, 2] + rot[2, 0]) / s
    elif rot[1, 1] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2]) * 2.0
        w = (rot[0, 2] - rot[2, 0]) / s
        x = (rot[0, 1] + rot[1, 0]) / s
        y = 0.25 * s
        z = (rot[1, 2] + rot[2, 1]) / s
    else:
        s = math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1]) * 2.0
        w = (rot[1, 0] - rot[0, 1]) / s
        x = (rot[0, 2] + rot[2, 0]) / s
        y = (rot[1, 2] + rot[2, 1]) / s
        z = 0.25 * s
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [float(x / norm), float(y / norm), float(z / norm), float(w / norm)]


def quat_xyzw_to_rot(q: list[float] | tuple[float, ...]) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def quat_mul(a: list[float], b: list[float]) -> list[float]:
    x, y, z, w = a
    X, Y, Z, W = b
    return [
        w * X + x * W + y * Z - z * Y,
        w * Y - x * Z + y * W + z * X,
        w * Z + x * Y - y * X + z * W,
        w * W - x * X - y * Y - z * Z,
    ]


def quat_inverse(q: list[float]) -> list[float]:
    return [-q[0], -q[1], -q[2], q[3]]


def quat_rotate(q: list[float], p: list[float]) -> list[float]:
    return quat_mul(quat_mul(q, [p[0], p[1], p[2], 0.0]), quat_inverse(q))[:3]


def _rot_error_vec(rot_target: np.ndarray, rot_current: np.ndarray) -> np.ndarray:
    """Axis-angle rotation error vector in body_link frame bringing rot_current -> rot_target."""
    r_err = rot_target @ rot_current.T
    trace = float(np.clip((np.trace(r_err) - 1.0) * 0.5, -1.0, 1.0))
    angle = math.acos(trace)
    skew = np.array(
        [
            r_err[2, 1] - r_err[1, 2],
            r_err[0, 2] - r_err[2, 0],
            r_err[1, 0] - r_err[0, 1],
        ],
        dtype=np.float64,
    )
    if angle < 1e-6:
        return 0.5 * skew
    sin_a = math.sin(angle)
    if abs(sin_a) < 1e-6:
        return 0.5 * skew
    return (angle / (2.0 * sin_a)) * skew


def load_arm_chains(
    urdf_path: Path | str = DEFAULT_URDF_PATH,
    live_limits: dict[str, tuple[float, float]] | None = None,
    require_live_limits: bool = False,
) -> dict[str, tuple[JointSpec, ...]]:
    """Parse Panther left/right 8-DOF arm chains from URDF."""
    root = ET.parse(str(urdf_path)).getroot()
    by_name = {joint.attrib["name"]: joint for joint in root.findall("joint") if "name" in joint.attrib}

    def _parse_side(names: tuple[str, ...]) -> tuple[JointSpec, ...]:
        specs: list[JointSpec] = []
        for name in names:
            elem = by_name.get(name)
            if elem is None:
                raise ValueError(f"missing arm joint in URDF: {name}")
            origin = elem.find("origin")
            xyz = tuple(float(v) for v in (origin.attrib.get("xyz", "0 0 0") if origin is not None else "0 0 0").split())
            rpy = tuple(float(v) for v in (origin.attrib.get("rpy", "0 0 0") if origin is not None else "0 0 0").split())
            axis_el = elem.find("axis")
            axis = tuple(float(v) for v in (axis_el.attrib.get("xyz", "0 0 1") if axis_el is not None else "0 0 1").split())
            lim = elem.find("limit")
            lower = float(lim.attrib["lower"]) if lim is not None and "lower" in lim.attrib else -math.pi
            upper = float(lim.attrib["upper"]) if lim is not None and "upper" in lim.attrib else math.pi
            if require_live_limits:
                if not live_limits or name not in live_limits:
                    raise RuntimeError(
                        f"live /robot_description limits are required for arm joint: {name}"
                    )
            if live_limits and name in live_limits:
                lo_live, hi_live = live_limits[name]
                lower = max(lower, float(lo_live))
                upper = min(upper, float(hi_live))
            if lower > upper:
                raise ValueError(
                    f"empty joint limit intersection for {name}: [{lower}, {upper}]"
                )
            specs.append(JointSpec(name=name, xyz=xyz, rpy=rpy, axis=axis, lower=lower, upper=upper))
        return tuple(specs)

    return {"left": _parse_side(LEFT_ARM_JOINTS), "right": _parse_side(RIGHT_ARM_JOINTS)}


def load_tool_transforms(
    urdf_path: Path | str = DEFAULT_URDF_PATH,
) -> dict[str, tuple[FixedTransform, ...]]:
    """Parse fixed post-wrist tool transforms (link_la7->link_lf, link_ra7->link_rf) from URDF."""
    root = ET.parse(str(urdf_path)).getroot()
    by_parent: dict[str, list[ET.Element]] = {}
    for joint in root.findall("joint"):
        parent_el = joint.find("parent")
        if parent_el is not None and "link" in parent_el.attrib:
            by_parent.setdefault(parent_el.attrib["link"], []).append(joint)

    def _find_fixed_path(start_link: str, target_link: str) -> tuple[FixedTransform, ...]:
        if start_link == target_link:
            return ()
        for joint in by_parent.get(start_link, []):
            if joint.attrib.get("type") != "fixed":
                continue
            child_el = joint.find("child")
            if child_el is None or "link" not in child_el.attrib:
                continue
            child_link = child_el.attrib["link"]
            origin = joint.find("origin")
            xyz = tuple(
                float(v)
                for v in (origin.attrib.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()
            )
            rpy = tuple(
                float(v)
                for v in (origin.attrib.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()
            )
            step = FixedTransform(xyz=xyz, rpy=rpy)
            if child_link == target_link:
                return (step,)
            tail = _find_fixed_path(child_link, target_link)
            if tail:
                return (step, *tail)
        return ()

    transforms: dict[str, tuple[FixedTransform, ...]] = {}
    for side, (wrist_link, tool_link) in TOOL_LINK_TARGETS.items():
        path = _find_fixed_path(wrist_link, tool_link)
        if not path:
            raise ValueError(f"missing fixed tool transform path in URDF: {wrist_link} -> {tool_link}")
        transforms[side] = path
    return transforms


class PantherArmKinematics:
    """8-DOF FK + Damped Least Squares IK for Panther left/right arms in body_link frame."""

    def __init__(
        self,
        urdf_path: Path | str = DEFAULT_URDF_PATH,
        live_limits: dict[str, tuple[float, float]] | None = None,
        require_live_limits: bool = False,
    ):
        self.chains = load_arm_chains(
            urdf_path,
            live_limits=live_limits,
            require_live_limits=require_live_limits,
        )
        self.tool_transforms = load_tool_transforms(urdf_path)
        self._lower = {
            side: np.array([j.lower for j in chain], dtype=np.float64)
            for side, chain in self.chains.items()
        }
        self._upper = {
            side: np.array([j.upper for j in chain], dtype=np.float64)
            for side, chain in self.chains.items()
        }

        # Cache constant local transforms; never share mutable solver buffers.
        self._joint_frames = {}
        self._tools = {}
        for side, chain in self.chains.items():
            self._joint_frames[side] = tuple(
                (np.asarray(j.xyz), _rot_rpy(*j.rpy) if any(j.rpy) else None,
                 np.asarray(j.axis), j.axis) for j in chain
            )
            tip, orientation = np.zeros(3), np.eye(3)
            for tf in self.tool_transforms[side]:
                tip += orientation @ tf.xyz
                orientation = orientation @ _rot_rpy(*tf.rpy)
            self._tools[side] = tip, orientation

    def clamp(self, side: str, q: np.ndarray | list[float]) -> np.ndarray:
        return np.clip(np.asarray(q, dtype=np.float64), self._lower[side], self._upper[side])

    def fk_and_jacobian(self, side: str, q: np.ndarray | list[float]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (ee_pos[3], ee_rot[3,3], jacobian[6,8]) in body_link frame."""
        frames = self._joint_frames[side]
        rot, pos = np.eye(3), np.zeros(3)
        origins = np.empty((len(frames), 3))
        axes = np.empty_like(origins)
        for idx, (xyz, fixed, axis, local_axis) in enumerate(frames):
            pos += rot @ xyz
            if fixed is not None:
                rot = rot @ fixed
            origins[idx] = pos
            axes[idx] = rot @ axis
            rot = rot @ _rot_axis(local_axis, float(q[idx]))

        tip, orientation = self._tools[side]
        pos += rot @ tip
        rot = rot @ orientation
        jac = np.empty((6, len(frames)))
        jac[:3] = np.cross(axes, pos - origins).T
        jac[3:] = axes.T
        return pos, rot, jac

    def ee_pose_7(self, side: str, q: np.ndarray | list[float]) -> list[float]:
        """Return [x, y, z, qx, qy, qz, qw] in body_link frame."""
        pos, rot, _ = self.fk_and_jacobian(side, q)
        return [float(pos[0]), float(pos[1]), float(pos[2]), *rot_to_quat_xyzw(rot)]

    def solve_ik(
        self,
        side: str,
        q_init: np.ndarray | list[float],
        target_pose_7: list[float],
        *,
        q_nominal: np.ndarray | list[float] | None = None,
        max_iters: int = 12,
        damping: float = 0.06,
        rot_weight: float = 0.35,
        nullspace_gain: float = 0.05,
        pos_tol_m: float = 1e-3,
        rot_tol_rad: float = 1e-2,
    ) -> tuple[np.ndarray, float, float]:
        """Iterative DLS IK with null-space posture regularization and strict joint limits.

        Returns (q_solution[8], pos_error_m, rot_error_rad).
        """
        q = self.clamp(side, q_init)
        q_ref = self.clamp(side, q_nominal if q_nominal is not None else q)
        target_pos = np.asarray(target_pose_7[:3], dtype=np.float64)
        target_rot = quat_xyzw_to_rot(target_pose_7[3:7])

        weights = np.array([1.0, 1.0, 1.0, rot_weight, rot_weight, rot_weight], dtype=np.float64)
        lam2 = damping * damping
        regularizer = lam2 * np.eye(6)

        pos_err_norm = 0.0
        rot_err_norm = 0.0
        for _ in range(max_iters):
            pos, rot, jac = self.fk_and_jacobian(side, q)
            pos_err = target_pos - pos
            rot_err = _rot_error_vec(target_rot, rot)
            pos_err_norm = float(np.linalg.norm(pos_err))
            rot_err_norm = float(np.linalg.norm(rot_err))
            if pos_err_norm <= pos_tol_m and rot_err_norm <= rot_tol_rad:
                return q, pos_err_norm, rot_err_norm

            err6 = np.concatenate([pos_err, rot_err]) * weights
            jw = jac * weights[:, None]
            # J+ e + (I - J+ J) b = b + J+ (e - J b). Solve one RHS, not six.
            bias = nullspace_gain * (q_ref - q)
            correction = np.linalg.solve(jw @ jw.T + regularizer, err6 - jw @ bias)
            dq = np.clip(bias + jw.T @ correction, -0.25, 0.25)
            q = self.clamp(side, q + dq)

        pos, rot, _ = self.fk_and_jacobian(side, q)
        pos_err_norm = float(np.linalg.norm(target_pos - pos))
        rot_err_norm = float(np.linalg.norm(_rot_error_vec(target_rot, rot)))
        return q, pos_err_norm, rot_err_norm


class RelativeMapping:
    """Head-yaw-aligned relative controller-to-end-effector mapping (matches G1)."""

    def __init__(self, scale: float = 0.7):
        self.scale = float(scale)
        self.anchor = None
        self.epoch = 0

    def calibrate(self, frame: dict, robot_poses: tuple[list[float], list[float]]) -> None:
        forward = quat_rotate(frame["head_reference"]["orientation_xyzw"], [1.0, 0.0, 0.0])
        yaw = math.atan2(forward[1], forward[0])
        alignment = [0.0, 0.0, math.sin(-yaw / 2.0), math.cos(-yaw / 2.0)]
        self.anchor = (copy.deepcopy(frame), copy.deepcopy(robot_poses), alignment)
        self.epoch += 1

    def targets(self, frame: dict) -> tuple[list[float], list[float]]:
        if self.anchor is None:
            raise ValueError("needs_calibration")
        origin, poses, alignment = self.anchor
        result: list[list[float]] = []
        for side, robot in zip(("left", "right"), poses):
            cur = frame[side]
            start = origin[side]
            delta = quat_rotate(
                alignment,
                [cur["position"][i] - start["position"][i] for i in range(3)],
            )
            rotation = quat_mul(cur["orientation_xyzw"], quat_inverse(start["orientation_xyzw"]))
            aligned_rot = quat_mul(quat_mul(alignment, rotation), quat_inverse(alignment))
            pos = [robot[i] + self.scale * delta[i] for i in range(3)]
            quat = quat_mul(aligned_rot, robot[3:7])
            norm = math.sqrt(sum(v * v for v in quat))
            quat = [v / norm for v in quat] if norm > 1e-12 else [0.0, 0.0, 0.0, 1.0]
            result.append([*pos, *quat])
        return result[0], result[1]

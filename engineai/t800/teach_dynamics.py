"""Pure-NumPy URDF arm gravity compensation and teach dynamics helpers for EngineAI T800."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np

if __package__:
    from .control import (
        T800_JOINT_INDEX,
        T800_JOINT_NAMES,
        T800_JOINT_POSITION_LIMITS,
    )
else:
    from control import (
        T800_JOINT_INDEX,
        T800_JOINT_NAMES,
        T800_JOINT_POSITION_LIMITS,
    )


ARM_SIDES = ("left", "right")
ARM_DOF = 5
ARM_INDICES = {
    "left": (13, 14, 15, 16, 17),
    "right": (18, 19, 20, 21, 22),
}
ARM_JOINT_NAMES = {
    side: tuple(T800_JOINT_NAMES[index] for index in indices)
    for side, indices in ARM_INDICES.items()
}
ARM_TIP_LINKS = {
    "left": "LINK_WRIST_END_L",
    "right": "LINK_WRIST_END_R",
}
TORSO_JOINT_NAME = "J12_TORSO_YAW"
TORSO_JOINT_INDEX = T800_JOINT_INDEX[TORSO_JOINT_NAME]
BASE_LINK = "LINK_BASE"

# Calibrated on Shanghai 008 T800 in lower_body_balance (0.0 deg hover drift over 8 s).
DEFAULT_GRAVITY_SCALE = 0.90
# Firmware holds velocity damping kd=3.0 on arms in lower_body_balance.
DEFAULT_DRAG_DAMPING = (3.0, 3.0, 3.0, 3.0, 3.0)
DEFAULT_MAX_GRAVITY_TORQUE_NM = (18.0, 18.0, 8.0, 8.0, 4.0)
# Official upper-body arm gains aligned with config.yaml motion_recorder.
DEFAULT_PLAYBACK_STIFFNESS = {
    "left": (30.0, 30.0, 15.0, 30.0, 15.0),
    "right": (40.0, 40.0, 20.0, 40.0, 20.0),
}
DEFAULT_PLAYBACK_DAMPING = (1.0, 1.0, 1.0, 1.0, 1.0)
DEFAULT_SOFT_LIMIT_MARGIN_RAD = 0.10
DEFAULT_LIMIT_MARGIN_RAD = 0.03
# Conservative human-safe teaching playback limits in deg/s (never raw motor maximums).
DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S = (90.0, 90.0, 120.0, 90.0, 120.0)
DEFAULT_MAX_DRAG_SPEED_RAD_S = 3.0
DEFAULT_MAX_TILT_RAD = 0.25

DEFAULT_URDF_PATH = Path(__file__).resolve().parent / "resource" / "serial_t800.urdf"
_WORLD_GRAVITY = np.array([0.0, 0.0, -9.81], dtype=np.float64)


def validate_side(side: object) -> str:
    if side not in ARM_SIDES:
        raise ValueError("请选择 left 或 right")
    return str(side)


def _rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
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


def _axis_angle_rot(axis: np.ndarray, theta: float) -> np.ndarray:
    if abs(theta) < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z = float(axis[0]), float(axis[1]), float(axis[2])
    c, s = math.cos(theta), math.sin(theta)
    omc = 1.0 - c
    return np.array(
        [
            [c + x * x * omc, x * y * omc - z * s, x * z * omc + y * s],
            [y * x * omc + z * s, c + y * y * omc, y * z * omc - x * s],
            [z * x * omc - y * s, z * y * omc + x * s, c + z * z * omc],
        ],
        dtype=np.float64,
    )


@dataclass(frozen=True)
class _ChainStep:
    joint_name: str
    joint_type: str
    parent: str
    xyz: np.ndarray
    rot_offset: np.ndarray
    axis: np.ndarray
    mass: float
    com_local: np.ndarray
    lower: float | None
    upper: float | None


class T800ArmGravityModel:
    """Analytic 5-DOF arm gravity compensation and URDF soft-limit model."""

    def __init__(self, urdf_path: str | Path = DEFAULT_URDF_PATH):
        path = Path(urdf_path)
        if not path.is_file():
            raise FileNotFoundError(f"T800 URDF not found: {path}")
        self._urdf_path = path
        self._chains, self._limits_rad = self._parse_urdf(path)

    @staticmethod
    def _parse_urdf(
        path: Path,
    ) -> tuple[dict[str, tuple[_ChainStep, ...]], dict[str, tuple[tuple[float, float], ...]]]:
        root = ET.parse(str(path)).getroot()
        links: dict[str, tuple[float, np.ndarray]] = {}
        for link in root.findall("link"):
            inertial = link.find("inertial")
            if inertial is None:
                links[link.attrib["name"]] = (0.0, np.zeros(3, dtype=np.float64))
                continue
            mass_elem = inertial.find("mass")
            mass = float(mass_elem.attrib["value"]) if mass_elem is not None else 0.0
            origin = inertial.find("origin")
            xyz = (
                np.array([float(v) for v in origin.attrib.get("xyz", "0 0 0").split()], dtype=np.float64)
                if origin is not None
                else np.zeros(3, dtype=np.float64)
            )
            links[link.attrib["name"]] = (mass, xyz)

        by_child: dict[str, _ChainStep] = {}
        for joint in root.findall("joint"):
            name = joint.attrib["name"]
            jtype = joint.attrib.get("type", "fixed")
            parent = joint.find("parent").attrib["link"]
            child = joint.find("child").attrib["link"]
            origin = joint.find("origin")
            xyz = (
                np.array([float(v) for v in origin.attrib.get("xyz", "0 0 0").split()], dtype=np.float64)
                if origin is not None and "xyz" in origin.attrib
                else np.zeros(3, dtype=np.float64)
            )
            rpy = (
                [float(v) for v in origin.attrib["rpy"].split()]
                if origin is not None and "rpy" in origin.attrib
                else [0.0, 0.0, 0.0]
            )
            axis_elem = joint.find("axis")
            axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
            if axis_elem is not None and "xyz" in axis_elem.attrib:
                raw_axis = np.array([float(v) for v in axis_elem.attrib["xyz"].split()], dtype=np.float64)
                norm = float(np.linalg.norm(raw_axis))
                if norm > 1e-12:
                    axis = raw_axis / norm
            limit = joint.find("limit")
            lower = float(limit.attrib["lower"]) if limit is not None and "lower" in limit.attrib else None
            upper = float(limit.attrib["upper"]) if limit is not None and "upper" in limit.attrib else None
            mass, com_local = links.get(child, (0.0, np.zeros(3, dtype=np.float64)))
            by_child[child] = _ChainStep(
                joint_name=name,
                joint_type=jtype,
                parent=parent,
                xyz=xyz,
                rot_offset=_rpy_to_rot(rpy[0], rpy[1], rpy[2]),
                axis=axis,
                mass=mass,
                com_local=com_local,
                lower=lower,
                upper=upper,
            )

        chains: dict[str, tuple[_ChainStep, ...]] = {}
        limits: dict[str, tuple[tuple[float, float], ...]] = {}
        for side, tip in ARM_TIP_LINKS.items():
            chain: list[_ChainStep] = []
            cursor = tip
            while cursor in by_child and cursor != BASE_LINK:
                step = by_child[cursor]
                chain.append(step)
                cursor = step.parent
            if cursor != BASE_LINK:
                raise ValueError(f"URDF arm chain for {side} does not reach {BASE_LINK}")
            chain.reverse()
            revolute = [step for step in chain if step.joint_type == "revolute"]
            expected = (TORSO_JOINT_NAME, *ARM_JOINT_NAMES[side])
            if tuple(step.joint_name for step in revolute) != expected:
                raise ValueError(f"unexpected {side} arm URDF chain: {[s.joint_name for s in revolute]}")
            side_limits = []
            for step, index in zip(revolute[1:], ARM_INDICES[side]):
                if step.lower is None or step.upper is None:
                    side_limits.append(T800_JOINT_POSITION_LIMITS[index])
                else:
                    side_limits.append((step.lower, step.upper))
            chains[side] = tuple(chain)
            limits[side] = tuple(side_limits)
        return chains, limits

    def limits_rad(
        self, side: str, *, margin_rad: float = 0.0
    ) -> tuple[list[float], list[float]]:
        side = validate_side(side)
        if not math.isfinite(margin_rad) or margin_rad < 0.0:
            raise ValueError("margin_rad must be non-negative and finite")
        lows = [lo + margin_rad for lo, _hi in self._limits_rad[side]]
        highs = [hi - margin_rad for _lo, hi in self._limits_rad[side]]
        for lo, hi in zip(lows, highs):
            if lo >= hi:
                raise ValueError("margin_rad exceeds joint limit span")
        return lows, highs

    def limits_deg(
        self, side: str, *, margin_rad: float = DEFAULT_LIMIT_MARGIN_RAD
    ) -> tuple[list[float], list[float]]:
        lows, highs = self.limits_rad(side, margin_rad=margin_rad)
        return [math.degrees(v) for v in lows], [math.degrees(v) for v in highs]

    def gravity_torques(
        self,
        side: str,
        q_arm_rad: Sequence[float],
        torso_yaw_rad: float = 0.0,
        imu_roll_rad: float = 0.0,
        imu_pitch_rad: float = 0.0,
    ) -> list[float]:
        """Compute static joint holding torques (N·m) that balance arm gravity."""
        side = validate_side(side)
        if len(q_arm_rad) != ARM_DOF:
            raise ValueError(f"expected {ARM_DOF} arm joint angles")
        q_vals = [float(v) for v in q_arm_rad]
        scalars = [float(torso_yaw_rad), float(imu_roll_rad), float(imu_pitch_rad)]
        if not all(math.isfinite(v) for v in (*q_vals, *scalars)):
            raise ValueError("joint and IMU inputs must be finite")

        q_map = {TORSO_JOINT_NAME: scalars[0]}
        for name, value in zip(ARM_JOINT_NAMES[side], q_vals):
            q_map[name] = value

        g_base = _rpy_to_rot(scalars[1], scalars[2], 0.0).T @ _WORLD_GRAVITY
        pos = np.zeros(3, dtype=np.float64)
        rot = np.eye(3, dtype=np.float64)
        frames: list[tuple[str, str, np.ndarray, np.ndarray | None, float, np.ndarray]] = []
        for step in self._chains[side]:
            pos = pos + rot @ step.xyz
            rot = rot @ step.rot_offset
            if step.joint_type == "revolute":
                rot = rot @ _axis_angle_rot(step.axis, q_map[step.joint_name])
                z_world: np.ndarray | None = rot @ step.axis
            else:
                z_world = None
            frames.append((
                step.joint_name,
                step.joint_type,
                pos.copy(),
                z_world,
                step.mass,
                pos + rot @ step.com_local,
            ))

        torques: list[float] = []
        for idx, (joint_name, joint_type, origin_p, z_axis, _mass, _com) in enumerate(frames):
            if joint_type != "revolute" or joint_name == TORSO_JOINT_NAME:
                continue
            tau_grav = 0.0
            for _name, _jtype, _p, _z, link_mass, com_world in frames[idx:]:
                tau_grav += float(np.dot(z_axis, np.cross(com_world - origin_p, link_mass * g_base)))
            torques.append(-tau_grav)
        return torques

    def drag_feedforward(
        self,
        side: str,
        q_arm_rad: Sequence[float],
        torso_yaw_rad: float = 0.0,
        imu_roll_rad: float = 0.0,
        imu_pitch_rad: float = 0.0,
        *,
        scale: float = DEFAULT_GRAVITY_SCALE,
        max_torque_nm: Sequence[float] = DEFAULT_MAX_GRAVITY_TORQUE_NM,
        soft_limit_margin_rad: float = DEFAULT_SOFT_LIMIT_MARGIN_RAD,
    ) -> tuple[list[float], list[bool], list[bool]]:
        """Compute bounded gravity-compensation feed-forward torques for hand drag."""
        if not math.isfinite(scale) or scale < 0.0:
            raise ValueError("scale must be finite and non-negative")
        if len(max_torque_nm) != ARM_DOF or any(not math.isfinite(float(v)) or float(v) <= 0.0 for v in max_torque_nm):
            raise ValueError(f"max_torque_nm must contain {ARM_DOF} positive finite values")
        tau_g = self.gravity_torques(side, q_arm_rad, torso_yaw_rad, imu_roll_rad, imu_pitch_rad)
        limits = self._limits_rad[side]
        q_vals = [float(v) for v in q_arm_rad]
        ff: list[float] = []
        soft_clipped = [False] * ARM_DOF
        torque_clamped = [False] * ARM_DOF
        for i in range(ARM_DOF):
            val = float(scale) * tau_g[i]
            lo, hi = limits[i]
            if (q_vals[i] < lo + soft_limit_margin_rad and val < 0.0) or (
                q_vals[i] > hi - soft_limit_margin_rad and val > 0.0
            ):
                val = 0.0
                soft_clipped[i] = True
            cap = float(max_torque_nm[i])
            if abs(val) > cap:
                val = math.copysign(cap, val)
                torque_clamped[i] = True
            ff.append(val)
        return ff, soft_clipped, torque_clamped

    def playback_feedforward(
        self,
        side: str,
        q_arm_rad: Sequence[float],
        torso_yaw_rad: float = 0.0,
        imu_roll_rad: float = 0.0,
        imu_pitch_rad: float = 0.0,
        *,
        scale: float = 1.0,
        max_torque_nm: Sequence[float] = DEFAULT_MAX_GRAVITY_TORQUE_NM,
    ) -> list[float]:
        """Compute bounded gravity feed-forward torques for trajectory playback/hold."""
        if not math.isfinite(scale) or scale < 0.0:
            raise ValueError("scale must be finite and non-negative")
        if len(max_torque_nm) != ARM_DOF or any(not math.isfinite(float(v)) or float(v) <= 0.0 for v in max_torque_nm):
            raise ValueError(f"max_torque_nm must contain {ARM_DOF} positive finite values")
        tau_g = self.gravity_torques(side, q_arm_rad, torso_yaw_rad, imu_roll_rad, imu_pitch_rad)
        out: list[float] = []
        for i in range(ARM_DOF):
            val = float(scale) * tau_g[i]
            cap = float(max_torque_nm[i])
            if abs(val) > cap:
                val = math.copysign(cap, val)
            out.append(val)
        return out

"""Pure-NumPy URDF upper-body gravity compensation and teach dynamics helpers for EngineAI T800."""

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
TEACH_GROUPS = ("left", "right", "arms", "upper_body")
ARM_DOF = 5
ARM_INDICES = {
    "left": (13, 14, 15, 16, 17),
    "right": (18, 19, 20, 21, 22),
}
HEAD_INDICES = (23, 24)
TORSO_JOINT_NAME = "J12_TORSO_YAW"
TORSO_JOINT_INDEX = T800_JOINT_INDEX[TORSO_JOINT_NAME]
TEACH_INDICES = {
    "left": ARM_INDICES["left"],
    "right": ARM_INDICES["right"],
    "arms": ARM_INDICES["left"] + ARM_INDICES["right"],
    "upper_body": (TORSO_JOINT_INDEX, *ARM_INDICES["left"], *ARM_INDICES["right"], *HEAD_INDICES),
}
ARM_JOINT_NAMES = {
    side: tuple(T800_JOINT_NAMES[index] for index in indices)
    for side, indices in ARM_INDICES.items()
}
HEAD_JOINT_NAMES = tuple(T800_JOINT_NAMES[index] for index in HEAD_INDICES)
TEACH_JOINT_NAMES = {
    group: tuple(T800_JOINT_NAMES[index] for index in indices)
    for group, indices in TEACH_INDICES.items()
}
ARM_TIP_LINKS = {
    "left": "LINK_WRIST_END_L",
    "right": "LINK_WRIST_END_R",
}
HEAD_TIP_LINK = "LINK_HEAD_YAW"
BASE_LINK = "LINK_BASE"

# Calibrated on Shanghai 008 T800 in lower_body_balance (0.0 deg hover drift over 8 s).
DEFAULT_GRAVITY_SCALE = 0.90
# Firmware holds velocity damping kd=3.0 on arms in lower_body_balance; waist uses higher
# viscous damping so hand-turning the 19 kg torso stays controlled without swinging.
DEFAULT_DRAG_DAMPING = (3.0, 3.0, 3.0, 3.0, 3.0)
DEFAULT_TORSO_DRAG_DAMPING = 5.0
DEFAULT_HEAD_DRAG_DAMPING = (3.0, 3.0)
DEFAULT_MAX_GRAVITY_TORQUE_NM = (18.0, 18.0, 8.0, 8.0, 4.0)
DEFAULT_TORSO_MAX_GRAVITY_TORQUE_NM = 6.0
DEFAULT_HEAD_MAX_GRAVITY_TORQUE_NM = (4.0, 2.0)
# Official upper-body gains aligned with config.yaml motion_recorder.
DEFAULT_TORSO_PLAYBACK_STIFFNESS = 200.0
DEFAULT_TORSO_PLAYBACK_DAMPING = 3.0
DEFAULT_HEAD_PLAYBACK_STIFFNESS = (100.0, 100.0)
DEFAULT_HEAD_PLAYBACK_DAMPING = (3.0, 3.0)
DEFAULT_PLAYBACK_STIFFNESS = {
    "left": (30.0, 30.0, 15.0, 30.0, 15.0),
    "right": (40.0, 40.0, 20.0, 40.0, 20.0),
    "arms": (30.0, 30.0, 15.0, 30.0, 15.0, 40.0, 40.0, 20.0, 40.0, 20.0),
    "upper_body": (
        DEFAULT_TORSO_PLAYBACK_STIFFNESS,
        30.0, 30.0, 15.0, 30.0, 15.0,
        40.0, 40.0, 20.0, 40.0, 20.0,
        *DEFAULT_HEAD_PLAYBACK_STIFFNESS,
    ),
}
DEFAULT_PLAYBACK_DAMPING = (1.0, 1.0, 1.0, 1.0, 1.0)
DEFAULT_SOFT_LIMIT_MARGIN_RAD = 0.10
DEFAULT_LIMIT_MARGIN_RAD = 0.03
# Conservative human-safe teaching playback limits in deg/s (never raw motor maximums).
DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S = (90.0, 90.0, 120.0, 90.0, 120.0)
DEFAULT_TORSO_VELOCITY_LIMIT_DEG_S = 60.0
DEFAULT_HEAD_VELOCITY_LIMIT_DEG_S = (60.0, 90.0)
DEFAULT_MAX_DRAG_SPEED_RAD_S = 3.0
DEFAULT_MAX_TILT_RAD = 0.25
# [estimated] 20 ms trajectory sampling period for C1 PCHIP interpolation.
DEFAULT_RECORD_HZ = 50.0
# [vendor_baseline] Matches motion_recorder playback_rate_hz and control.override_rate_hz.
DEFAULT_CONTROL_RATE_HZ = 100.0
# [estimated] Low-speed fraction of teach velocity limits when approaching trajectory start.
DEFAULT_RETURN_SPEED_PCT = 15.0
# [measured] Approach arrival cap for kp=15 T800 yaw stiction (Shanghai 008 d5 stalled > 5 deg).
DEFAULT_APPROACH_TOLERANCE_DEG = 8.0
# [estimated] Optional cosine entry blend for recorded playback residual; defaults off (0.0)
# until verified on T800 hardware (opt-in via plugins.arm_teach.entry_blend_sec).
DEFAULT_ENTRY_BLEND_SEC = 0.0
# [estimated] Cosine weight fade-out (1->0) verified snap-free on Shanghai 008 T800 US1 handback.
DEFAULT_RELEASE_RAMP_SEC = 1.2
# [estimated] Stall/obstruction abort guard (~3.4x worst 4.41 deg measured 13-DOF error on US1).
DEFAULT_MAX_TRACKING_ERROR_DEG = 15.0
# [estimated] 500 Hz joint_state watchdog (fails closed within 0.5 s).
DEFAULT_FEEDBACK_TIMEOUT_SEC = 0.50
# [vendor_baseline] Aligned with ros.source_timeout_sec (1.0 s) with StatePlugin imu fallback.
DEFAULT_IMU_TIMEOUT_SEC = 1.0

DEFAULT_URDF_PATH = Path(__file__).resolve().parent / "resource" / "serial_t800.urdf"
_WORLD_GRAVITY = np.array([0.0, 0.0, -9.81], dtype=np.float64)


def validate_side(side: object) -> str:
    if side not in TEACH_GROUPS:
        raise ValueError("请选择 left、right、arms 或 upper_body")
    return str(side)


def group_dof(side: str) -> int:
    return len(TEACH_INDICES[validate_side(side)])


def group_includes_head(side: str) -> bool:
    return validate_side(side) == "upper_body"


def compose_group_vector(
    side: str,
    *,
    left: Sequence[float],
    right: Sequence[float],
    torso: float,
    head: Sequence[float],
) -> tuple[float, ...]:
    group = validate_side(side)
    if group == "left":
        return tuple(float(v) for v in left)
    if group == "right":
        return tuple(float(v) for v in right)
    if group == "arms":
        return tuple(float(v) for v in (*left, *right))
    return tuple(float(v) for v in (torso, *left, *right, *head))


def default_max_gravity_torque(side: str) -> tuple[float, ...]:
    return compose_group_vector(
        side,
        left=DEFAULT_MAX_GRAVITY_TORQUE_NM,
        right=DEFAULT_MAX_GRAVITY_TORQUE_NM,
        torso=DEFAULT_TORSO_MAX_GRAVITY_TORQUE_NM,
        head=DEFAULT_HEAD_MAX_GRAVITY_TORQUE_NM,
    )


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
    """Analytic single-arm, dual-arm, and 13-DOF upper-body gravity compensation & soft-limit model."""

    def __init__(self, urdf_path: str | Path = DEFAULT_URDF_PATH):
        path = Path(urdf_path)
        if not path.is_file():
            raise FileNotFoundError(f"T800 URDF not found: {path}")
        self._urdf_path = path
        self._chains, self._limits_rad = self._parse_urdf(path)

    @staticmethod
    def _extract_chain(
        by_child: dict[str, _ChainStep],
        tip: str,
        expected_revolute: tuple[str, ...],
        label_name: str,
    ) -> tuple[_ChainStep, ...]:
        chain: list[_ChainStep] = []
        cursor = tip
        while cursor in by_child and cursor != BASE_LINK:
            step = by_child[cursor]
            chain.append(step)
            cursor = step.parent
        if cursor != BASE_LINK:
            raise ValueError(f"URDF chain for {label_name} does not reach {BASE_LINK}")
        chain.reverse()
        revolute = [step for step in chain if step.joint_type == "revolute"]
        if tuple(step.joint_name for step in revolute) != expected_revolute:
            raise ValueError(f"unexpected {label_name} URDF chain: {[s.joint_name for s in revolute]}")
        return tuple(chain)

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
        torso_limit: tuple[float, float] = T800_JOINT_POSITION_LIMITS[TORSO_JOINT_INDEX]

        for side, tip in ARM_TIP_LINKS.items():
            chain = T800ArmGravityModel._extract_chain(
                by_child, tip, (TORSO_JOINT_NAME, *ARM_JOINT_NAMES[side]), f"{side} arm"
            )
            revolute = [step for step in chain if step.joint_type == "revolute"]
            if revolute[0].lower is not None and revolute[0].upper is not None:
                torso_limit = (revolute[0].lower, revolute[0].upper)
            side_limits = []
            for step, index in zip(revolute[1:], ARM_INDICES[side]):
                if step.lower is None or step.upper is None:
                    side_limits.append(T800_JOINT_POSITION_LIMITS[index])
                else:
                    side_limits.append((step.lower, step.upper))
            chains[side] = chain
            limits[side] = tuple(side_limits)

        head_chain = T800ArmGravityModel._extract_chain(
            by_child, HEAD_TIP_LINK, (TORSO_JOINT_NAME, *HEAD_JOINT_NAMES), "head"
        )
        head_revolute = [step for step in head_chain if step.joint_type == "revolute"]
        head_limits = tuple(
            (step.lower, step.upper) if step.lower is not None and step.upper is not None else T800_JOINT_POSITION_LIMITS[index]
            for step, index in zip(head_revolute[1:], HEAD_INDICES)
        )
        chains["head"] = head_chain
        limits["arms"] = limits["left"] + limits["right"]
        limits["upper_body"] = (torso_limit, *limits["left"], *limits["right"], *head_limits)
        return chains, limits

    @staticmethod
    def _eval_chain_frames(
        steps: Sequence[_ChainStep],
        q_map: dict[str, float],
        start_pos: np.ndarray,
        start_rot: np.ndarray,
    ) -> list[tuple[str, str, np.ndarray, np.ndarray | None, float, np.ndarray]]:
        pos = start_pos.copy()
        rot = start_rot.copy()
        frames: list[tuple[str, str, np.ndarray, np.ndarray | None, float, np.ndarray]] = []
        for step in steps:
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
        return frames

    @staticmethod
    def _branch_torques(
        frames: Sequence[tuple[str, str, np.ndarray, np.ndarray | None, float, np.ndarray]],
        g_base: np.ndarray,
    ) -> list[float]:
        torques: list[float] = []
        for idx, (joint_name, joint_type, origin_p, z_axis, _mass, _com) in enumerate(frames):
            if joint_type != "revolute" or joint_name == TORSO_JOINT_NAME:
                continue
            tau_grav = 0.0
            for _name, _jtype, _p, _z, link_mass, com_world in frames[idx:]:
                tau_grav += float(np.dot(z_axis, np.cross(com_world - origin_p, link_mass * g_base)))
            torques.append(-tau_grav)
        return torques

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
        """Compute static joint holding torques (N·m) that balance gravity for the selected group."""
        side = validate_side(side)
        dof = group_dof(side)
        if len(q_arm_rad) != dof:
            raise ValueError(f"expected {dof} joint angles for {side}")
        q_vals = [float(v) for v in q_arm_rad]
        scalars = [float(torso_yaw_rad), float(imu_roll_rad), float(imu_pitch_rad)]
        if not all(math.isfinite(v) for v in (*q_vals, *scalars)):
            raise ValueError("joint and IMU inputs must be finite")

        torso_yaw = q_vals[0] if side == "upper_body" else scalars[0]
        g_base = _rpy_to_rot(scalars[1], scalars[2], 0.0).T @ _WORLD_GRAVITY

        if side in ARM_SIDES:
            q_map = {TORSO_JOINT_NAME: torso_yaw}
            for name, value in zip(ARM_JOINT_NAMES[side], q_vals):
                q_map[name] = value
            frames = self._eval_chain_frames(
                self._chains[side], q_map, np.zeros(3, dtype=np.float64), np.eye(3, dtype=np.float64)
            )
            return self._branch_torques(frames, g_base)

        if side == "arms":
            left_tau = self.gravity_torques("left", q_vals[:ARM_DOF], torso_yaw, scalars[1], scalars[2])
            right_tau = self.gravity_torques("right", q_vals[ARM_DOF:], torso_yaw, scalars[1], scalars[2])
            return [*left_tau, *right_tau]

        # side == "upper_body": J12 torso yaw + left arm (5) + right arm (5) + head (2).
        q_map = {TORSO_JOINT_NAME: torso_yaw}
        for name, value in zip(TEACH_JOINT_NAMES["upper_body"], q_vals):
            q_map[name] = value

        torso_step = self._chains["left"][0]
        pos_12 = torso_step.xyz.copy()
        rot_12 = torso_step.rot_offset @ _axis_angle_rot(torso_step.axis, torso_yaw)
        z_12 = rot_12 @ torso_step.axis
        com_waist = pos_12 + rot_12 @ torso_step.com_local

        left_frames = self._eval_chain_frames(self._chains["left"][1:], q_map, pos_12, rot_12)
        right_frames = self._eval_chain_frames(self._chains["right"][1:], q_map, pos_12, rot_12)
        head_frames = self._eval_chain_frames(self._chains["head"][1:], q_map, pos_12, rot_12)

        tau_torso_grav = float(np.dot(z_12, np.cross(com_waist - pos_12, torso_step.mass * g_base)))
        for branch in (left_frames, right_frames, head_frames):
            for _name, _jtype, _p, _z, link_mass, com_world in branch:
                tau_torso_grav += float(np.dot(z_12, np.cross(com_world - pos_12, link_mass * g_base)))

        return [
            -tau_torso_grav,
            *self._branch_torques(left_frames, g_base),
            *self._branch_torques(right_frames, g_base),
            *self._branch_torques(head_frames, g_base),
        ]

    def drag_feedforward(
        self,
        side: str,
        q_arm_rad: Sequence[float],
        torso_yaw_rad: float = 0.0,
        imu_roll_rad: float = 0.0,
        imu_pitch_rad: float = 0.0,
        *,
        scale: float = DEFAULT_GRAVITY_SCALE,
        max_torque_nm: Sequence[float] | None = None,
        soft_limit_margin_rad: float = DEFAULT_SOFT_LIMIT_MARGIN_RAD,
    ) -> tuple[list[float], list[bool], list[bool]]:
        """Compute bounded gravity-compensation feed-forward torques for hand drag."""
        side = validate_side(side)
        dof = group_dof(side)
        caps = default_max_gravity_torque(side) if max_torque_nm is None else max_torque_nm
        if not math.isfinite(scale) or scale < 0.0:
            raise ValueError("scale must be finite and non-negative")
        if len(caps) != dof or any(not math.isfinite(float(v)) or float(v) <= 0.0 for v in caps):
            raise ValueError(f"max_torque_nm must contain {dof} positive finite values")
        tau_g = self.gravity_torques(side, q_arm_rad, torso_yaw_rad, imu_roll_rad, imu_pitch_rad)
        limits = self._limits_rad[side]
        q_vals = [float(v) for v in q_arm_rad]
        ff: list[float] = []
        soft_clipped = [False] * dof
        torque_clamped = [False] * dof
        for i in range(dof):
            val = float(scale) * tau_g[i]
            lo, hi = limits[i]
            if (q_vals[i] < lo + soft_limit_margin_rad and val < 0.0) or (
                q_vals[i] > hi - soft_limit_margin_rad and val > 0.0
            ):
                val = 0.0
                soft_clipped[i] = True
            cap = float(caps[i])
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
        max_torque_nm: Sequence[float] | None = None,
    ) -> list[float]:
        """Compute bounded gravity feed-forward torques for trajectory playback/hold."""
        side = validate_side(side)
        dof = group_dof(side)
        caps = default_max_gravity_torque(side) if max_torque_nm is None else max_torque_nm
        if not math.isfinite(scale) or scale < 0.0:
            raise ValueError("scale must be finite and non-negative")
        if len(caps) != dof or any(not math.isfinite(float(v)) or float(v) <= 0.0 for v in caps):
            raise ValueError(f"max_torque_nm must contain {dof} positive finite values")
        tau_g = self.gravity_torques(side, q_arm_rad, torso_yaw_rad, imu_roll_rad, imu_pitch_rad)
        out: list[float] = []
        for i in range(dof):
            val = float(scale) * tau_g[i]
            cap = float(caps[i])
            if abs(val) > cap:
                val = math.copysign(cap, val)
            out.append(val)
        return out

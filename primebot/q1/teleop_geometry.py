"""Rotation and relative pose mapping for controller-driven teleoperation."""
from __future__ import annotations

import copy
import math
from typing import Sequence

import numpy as np

from common.control import rotation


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
        forward = rotation.quat_rotate(frame["head_reference"]["orientation_xyzw"], [1.0, 0.0, 0.0])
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
            delta = rotation.quat_rotate(
                alignment,
                [float(cur["position"][k]) - float(start["position"][k]) for k in range(3)],
            )
            rot_delta = rotation.quat_mul(cur["orientation_xyzw"], rotation.quat_inverse(start["orientation_xyzw"]))
            aligned_rot = rotation.quat_mul(rotation.quat_mul(alignment, rot_delta), rotation.quat_inverse(alignment))
            target_pos = [float(robot[k]) + self.scale * delta[k] for k in range(3)]
            target_quat = list(rotation.normalize(rotation.quat_mul(aligned_rot, robot[3:7])))
            out[side] = (target_pos, target_quat)
        return out

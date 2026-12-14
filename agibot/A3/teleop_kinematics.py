"""用 A3 Ultra 的 URDF 将手柄位姿变化转换为双臂关节目标。"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

from common.control.rotation import angle_between
from teleop_trajectory import MAX_JOINT_EXCURSION, TargetLimit, beyond_limit


TORSO_LINK = "torso_Link"
POSITION_SCALE = 0.5
MAX_TRANSLATION_M = 0.12
MAX_ROTATION_RAD = 0.35
POSITION_RESIDUAL_M = 0.004
ROTATION_RESIDUAL_RAD = 0.025


def _skew(axis):
    x, y, z = axis
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def _rotation(axis, angle):
    cross = _skew(axis)
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def _quaternion_rotation(quaternion):
    normalized = np.asarray(quaternion, dtype=float)
    normalized /= np.linalg.norm(normalized)
    x, y, z, w = normalized
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def _rotation_error(target, current):
    delta = target @ current.T
    skew = np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0],
                     delta[1, 0] - delta[0, 1]]) / 2
    cosine = float(np.clip((np.trace(delta) - 1) / 2, -1, 1))
    sine = np.linalg.norm(skew)
    if cosine < 0 and sine < 1e-6:
        raise ValueError("orientation_outside_local_ik")
    return skew if sine < 1e-6 else skew * (math.atan2(sine, cosine) / sine)


def _triple(element, attribute):
    value = "0 0 0" if element is None else element.get(attribute, "0 0 0")
    return np.array([float(component) for component in value.split()])


@dataclass(frozen=True)
class _Joint:
    offset: np.ndarray
    rotation: np.ndarray
    axis: np.ndarray
    skew: np.ndarray
    skew_squared: np.ndarray


class ArmChain:
    """从躯干到腕部建链，避免用猜测的腰部角度参与求解。"""

    def __init__(self, joints, names, limits):
        chain = []
        lower, upper = [], []
        parent = TORSO_LINK
        for name in names:
            joint = joints[name]
            if joint.get("type") != "revolute" or joint.find("parent").get("link") != parent:
                raise ValueError(f"URDF 关节链不匹配：{name}")
            parent = joint.find("child").get("link")
            origin = joint.find("origin")
            roll, pitch, yaw = _triple(origin, "rpy")
            rotation = (_rotation((0, 0, 1), yaw) @ _rotation((0, 1, 0), pitch)
                        @ _rotation((1, 0, 0), roll))
            axis = _triple(joint.find("axis"), "xyz")
            axis_length = np.linalg.norm(axis)
            if not math.isfinite(axis_length) or axis_length < 1e-6:
                raise ValueError(f"URDF 关节轴无效：{name}")
            # 关节轴固定，在加载模型时预计算罗德里格斯公式的常量项。
            axis = axis / axis_length
            skew = _skew(axis)
            chain.append(_Joint(_triple(origin, "xyz"), rotation, axis, skew, skew @ skew))
            model_limit = joint.find("limit")
            low, high = limits[name]
            lower.append(max(low, float(model_limit.get("lower"))))
            upper.append(min(high, float(model_limit.get("upper"))))
        self._chain = tuple(chain)
        self._identity = np.eye(3)
        self._damping = 0.01**2 * np.eye(6)
        self.lower = np.array(lower)
        self.upper = np.array(upper)
        if np.any(self.lower >= self.upper):
            raise ValueError("URDF 和接口的关节限位不相容")

    def _forward(self, angles):
        position = np.zeros(3)
        rotation = self._identity
        origins, axes = [], []
        for joint, angle in zip(self._chain, angles):
            position = position + rotation @ joint.offset
            rotation = rotation @ joint.rotation
            origins.append(position)
            axes.append(rotation @ joint.axis)
            rotation = rotation @ (self._identity + math.sin(angle) * joint.skew
                                   + (1 - math.cos(angle)) * joint.skew_squared)
        return position, rotation, np.asarray(origins), np.asarray(axes)

    def forward(self, angles):
        position, rotation, _, _ = self._forward(angles)
        return position, rotation

    def checked_angles(self, values):
        angles = np.asarray(values, dtype=float)
        if (angles.shape != self.lower.shape or not np.all(np.isfinite(angles))
                or np.any(angles < self.lower) or np.any(angles > self.upper)):
            raise ValueError("joint_feedback_out_of_limits")
        return angles

    def inverse(self, target, seed, origin=None):
        angles = self.checked_angles(seed)
        if origin is not None:
            origin = self.checked_angles(origin)
        lower, upper = self.lower, self.upper
        limit = None
        for iteration in range(13):
            position, rotation, origins, axes = self._forward(angles)
            translation = target[0] - position
            orientation = _rotation_error(target[1], rotation)
            if (np.linalg.norm(translation) <= POSITION_RESIDUAL_M
                    and np.linalg.norm(orientation) <= ROTATION_RESIDUAL_RAD):
                # 只有硬限位内已收敛的解能证明请求越界。投影后的解仍须在原迭代预算内
                # 同时满足位置和姿态残差，不能直接把裁剪后的角度交给控制器。
                if origin is not None and limit is None:
                    offsets = np.abs(angles - origin)
                    index = int(np.argmax(offsets))
                    excursion = float(offsets[index])
                    if beyond_limit(excursion, MAX_JOINT_EXCURSION):
                        limit = TargetLimit("joint_excursion_exceeded", joint_index=index,
                                            excursion_rad=excursion, max_excursion_rad=MAX_JOINT_EXCURSION)
                        lower = np.maximum(self.lower, origin - MAX_JOINT_EXCURSION)
                        upper = np.minimum(self.upper, origin + MAX_JOINT_EXCURSION)
                        angles = np.clip(angles, lower, upper)
                        continue
                return tuple(float(angle) for angle in angles)
            if iteration == 12:
                break
            jacobian = np.vstack((np.cross(axes, position - origins).T, axes.T))
            error = np.concatenate((translation, orientation))
            try:
                update = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + self._damping, error)
            except np.linalg.LinAlgError as exc:
                raise ValueError("arm_ik_singular") from exc
            angles = np.clip(angles + np.clip(update, -0.08, 0.08), lower, upper)
        if limit is not None:
            raise limit
        raise ValueError("arm_ik_unreachable")


class DualArmKinematics:
    def __init__(self, urdf_path, arm_joints, joint_limits):
        root = ET.parse(urdf_path).getroot()
        joints = {joint.get("name"): joint for joint in root.findall("joint")}
        self.chains = {side: ArmChain(joints, names, joint_limits)
                       for side, names in arm_joints.items()}

    @staticmethod
    def alignment(head_orientation):
        forward = _quaternion_rotation(head_orientation)[:, 0]
        if math.hypot(float(forward[0]), float(forward[1])) < 0.25:
            raise ValueError("head_forward_unavailable")
        return _rotation((0, 0, 1), -math.atan2(forward[1], forward[0]))

    @staticmethod
    def target(robot_origin, controller_delta, alignment):
        translation = alignment @ np.asarray(controller_delta.position) * POSITION_SCALE
        distance = float(np.linalg.norm(translation))
        if not math.isfinite(distance) or not all(map(math.isfinite, controller_delta.orientation)):
            raise ValueError("arm_target_unavailable")
        angle = angle_between(controller_delta.orientation, (0., 0., 0., 1.))
        if beyond_limit(distance, MAX_TRANSLATION_M) or beyond_limit(angle, MAX_ROTATION_RAD):
            raise TargetLimit("teleop_workspace_exceeded", translation_m=distance, rotation_rad=angle,
                              max_translation_m=MAX_TRANSLATION_M, max_rotation_rad=MAX_ROTATION_RAD)
        rotation = alignment @ _quaternion_rotation(controller_delta.orientation) @ alignment.T
        return robot_origin[0] + translation, rotation @ robot_origin[1]

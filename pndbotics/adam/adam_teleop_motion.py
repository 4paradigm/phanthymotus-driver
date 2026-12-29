"""Torso-frame Adam Pro wrist IK. The visualization URDF lacks both roll axes."""

import math

import numpy as np

from common.control.rotation import quat_xyzw_to_rot, rot_to_quat_xyzw

SIDES = ("left", "right")
SLICES = (slice(17, 24), slice(24, 31))
NAMES = ("shoulderPitch", "shoulderRoll", "shoulderYaw", "elbow", "wristYaw", "wristPitch", "wristRoll")
ARM_NAMES = tuple(f"{joint}_{side.title()}" for side in SIDES for joint in NAMES)

# pndbotics/pnd_mujoco 84873eb3, adam_pro.xml, torso -> wristRoll.
# wristPitch and wristRoll share a pivot. Use the studio palm lever (m)
# to weight angular residuals, without assuming a calibrated contact TCP.
PALM_LENGTH = 0.105
SHOULDER_Y = 0.165094
AXIS_INDEX = (1, 0, 2, 1, 2, 1, 0)
# Same normal-equation regularization as adam-studio/motion.solve_delta.
DAMPING_SQ = 0.00005


def rotation(axis, theta):
    x, y, z = axis
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(theta) * k + (1 - math.cos(theta)) * (k @ k)


def quaternion(pose):
    return np.asarray(quat_xyzw_to_rot(pose["orientation_xyzw"]))


def heading(frame):
    forward = quaternion(frame["head_reference"])[:, 0]
    if math.hypot(*forward[:2]) < 1e-3:  # A3 horizontal heading convention
        raise ValueError("head_heading_unavailable")
    return rotation((0, 0, 1), -math.atan2(forward[1], forward[0]))


def rotvec(matrix):
    x, y, z, w = rot_to_quat_xyzw(matrix)
    v = np.array([x, y, z])
    length = np.linalg.norm(v)
    if length < 1e-12:
        return 2 * v
    return v * (2 * math.atan2(length, abs(w)) / length) * (-1 if w < 0 else 1)


# Plausibility of *held* joints in LowState order. Source: controller
# joints_info for Adam Pro, including the negative knee zero allowance.
HOLD_LIMITS = (
    (-2.164, 2.164),
    (-0.733, 1.605),
    (-0.785, 0.785),
    (-0.052, 2.391),
    (-1.0, 0.35),
    (-0.3491, 0.3491),
    (-2.164, 2.164),
    (-1.605, 0.733),
    (-0.785, 0.785),
    (-0.052, 2.391),
    (-1.0, 0.35),
    (-0.3491, 0.3491),
    (-0.279, 0.279),
    (-0.663, 1.361),
    (-0.829, 0.829),
    (-1.571, 1.571),
    (-0.873, 0.873),
)


class Chain:
    def __init__(self, sign):
        self.sign = sign
        self.offsets = np.array(
            [
                [0, sign * SHOULDER_Y, 0.25923],
                [0.0362, sign * 0.0435, 0],
                [-0.0362, sign * 0.034, -0.0797],
                [0, -sign * 0.0285, -0.18295],
                [-0.025, sign * 0.0285, -0.0729],
                [0, 0, -0.2017],
                [0, 0, 0],
            ]
        )
        tilt = np.asarray(quat_xyzw_to_rot([sign * 0.173648, 0, 0, 0.984808]))
        self.tilt = tilt
        self.posture = abs(self.offsets[2, 1]) * np.eye(7)[2:4]
        self.damping = {size: DAMPING_SQ * np.eye(size) for size in (5, 8)}
        # Shoulder pitch and roll intersect here. Forward and lateral moves
        # near extension must not ask the solver to lengthen the arm.
        self.center = self.offsets[0] + tilt @ [0.0, self.offsets[1, 1], 0.0]
        self.upper = -self.offsets[2:4, 2].sum()
        self.lower = -self.offsets[4:6, 2].sum()
        # Intersection of the controller's adam_sp_pro URDF and device
        # joints_info (2026-12-11). The shoulder pitch lower bound differs.
        self.lo = np.array([-1.047, -0.575, -1.6, -2.0, -2.617, -0.907, -0.907])
        self.hi = np.array([1.989, 2.74, 1.6, 0.0, 2.617, 0.907, 0.907])
        if sign < 0:
            self.lo[1], self.hi[1] = -self.hi[1], -self.lo[1]

    def fk(self, q, *, jacobian=True):
        """Wrist pivot, absolute orientation and optional spatial Jacobian."""
        p, rot = self.offsets[0].copy(), self.tilt
        if jacobian:
            axes = np.empty((7, 3))
            origins = np.empty_like(axes)
        for i, axis in enumerate(AXIS_INDEX):
            if i:
                p += rot @ self.offsets[i]
                if i == 1:
                    rot = rot @ self.tilt.T
            if jacobian:
                origins[i], axes[i] = p, rot[:, axis]
            # All seven joint axes are canonical in their local frames.
            # Rotate just the other two basis vectors, avoiding seven
            # Rodrigues matrix constructions per FK.
            c, s = math.cos(q[i]), math.sin(q[i])
            j, k = (axis + 1) % 3, (axis + 2) % 3
            r = np.eye(3)
            r[j, j] = r[k, k] = c
            r[j, k], r[k, j] = -s, s
            rot = rot @ r
        if not jacobian:
            return p, rot, None
        return p, rot, np.vstack((np.cross(axes, p - origins).T, axes.T))

    def step(self, q, target, orientation, max_step, reference):
        start, initial = reference
        p, rot, jac = self.fk(q)
        delta = target - self.center
        base = start - self.center
        reach_sq = base @ base + 2 * self.upper * self.lower * (1 - math.cos(initial[3]))
        goal = self.center + delta * min(1.0, math.sqrt(reach_sq / max(delta @ delta, 1e-12)))
        # Zero wrist scale explicitly freezes the three wrist joints.
        if orientation is None:
            jac, error = jac[:3, :4], goal - p
        else:
            jac[3:] *= PALM_LENGTH
            error = np.concatenate((goal - p, PALM_LENGTH * rotvec(orientation @ rot.T)))
        # At extension the elbow Jacobian cannot select a flexion branch.
        # Use the change in squared shoulder-to-wrist distance (cosine rule)
        # to prefer bending over twisting the upper arm. These are soft
        # objectives, with weight from the lateral yaw offset in metres.
        change = (goal - self.center) @ (goal - self.center) - base @ base
        bend = -math.acos(min(1.0, max(-1.0, math.cos(initial[3]) + change / (2 * self.upper * self.lower))))
        weight = abs(self.offsets[2, 1])
        jac = np.vstack((jac, self.posture[:, : jac.shape[1]]))
        error = np.concatenate((error, weight * ([initial[2], bend] - q[2:4])))
        # Remove joints pushing out of a limit and solve again for the rest.
        move = np.zeros(7)
        free = np.arange(jac.shape[1])
        while len(free):
            a = jac[:, free]
            move[free] = a.T @ np.linalg.solve(a @ a.T + self.damping[len(error)], error)
            blocked = ((q[free] <= self.lo[free]) & (move[free] < 0)) | (
                (q[free] >= self.hi[free]) & (move[free] > 0)
            )
            if not blocked.any():
                break
            move[free[blocked]] = 0.0
            free = free[~blocked]
        move *= min(1.0, max_step / max(1e-12, abs(move).max()))
        out = np.clip(q + move, self.lo, self.hi)
        wrist, _, _ = self.fk(out, jacobian=False)
        if self.sign * wrist[1] < SHOULDER_Y:
            raise ValueError("wrist_inside_keepout")
        return out, float(np.linalg.norm(target - wrist))


class Motion:
    def __init__(self, scale, wrist_scale, names):
        if tuple(names[17:]) != ARM_NAMES:
            raise ValueError("unexpected_arm_order")
        self.arms = [Chain(1), Chain(-1)]
        self.scale, self.wrist_scale = scale, wrist_scale
        self.errors = [0.0, 0.0]

    def validate_seed(self, q):
        for chain, side, sl in zip(self.arms, SIDES, SLICES):
            a = q[sl]
            if np.any(a < chain.lo) or np.any(a > chain.hi):
                raise ValueError(side + "_start_outside_bounds")

    def rebase(self, frame, q):
        self.validate_seed(q)
        self.origin = []
        self.errors = [0.0, 0.0]
        for chain, side, sl in zip(self.arms, SIDES, SLICES):
            a = q[sl]
            wrist, rot, _ = chain.fk(a, jacobian=False)
            if chain.sign * wrist[1] < SHOULDER_Y:
                raise ValueError(side + "_start_inside_keepout")
            self.origin.append((wrist, rot, frame[side], a.copy()))
        self.last = frame

    def limit_elapsed(self, target, q, align, limit):
        """Short writer intervals can require a smaller step than the worker planned."""
        delta = target - q
        peak = abs(delta).max()
        if peak <= limit + 1e-8:
            return target
        out = q + delta * (limit / peak)
        for i, (side, sl, chain) in enumerate(zip(SIDES, SLICES, self.arms)):
            wrist, _, _ = chain.fk(out[sl], jacobian=False)
            if chain.sign * wrist[1] < SHOULDER_Y:
                raise ValueError("wrist_inside_keepout")
            start, _, ref, _ = self.origin[i]
            offset = align @ (np.asarray(self.last[side]["position"]) - ref["position"]) * self.scale
            self.errors[i] = float(np.linalg.norm(start + offset - wrist))
        return out

    def step(self, frame, q, align, max_step):
        if frame is self.last:
            self.errors = [0.0, 0.0]
            return q.copy()
        out = q.copy()
        for i, (side, sl, chain) in enumerate(zip(SIDES, SLICES, self.arms)):
            start, orientation, ref, initial = self.origin[i]
            hand, last = frame[side], self.last[side]
            pos = np.asarray(hand["position"])
            rot = quaternion(hand)
            if (
                np.linalg.norm(pos - last["position"]) > PALM_LENGTH
                or np.linalg.norm(rotvec(rot @ quaternion(last).T)) > chain.hi[6]
            ):
                raise ValueError(side + "_tracking_jump")
            offset = align @ (pos - ref["position"]) * self.scale
            # Keep relative travel within adam_follow.Kinematics.ik's local
            # move envelope. Regrip to move the origin for a longer move.
            if np.linalg.norm(offset) > 0.18:
                raise ValueError(side + "_outside_workspace")
            if (
                not offset.any()
                and np.array_equal(q[sl], initial)
                and (not self.wrist_scale or np.array_equal(rot, quaternion(ref)))
            ):
                self.errors[i] = 0.0
                continue
            goal = None
            if self.wrist_scale:
                delta = rotvec(align @ rot @ quaternion(ref).T @ align.T)
                angle = np.linalg.norm(delta)
                if angle > math.pi / 2:
                    raise ValueError(side + "_recenter_wrist")
                goal = orientation
                if angle:
                    goal = rotation(delta / angle, self.wrist_scale * angle) @ orientation
            out[sl], self.errors[i] = chain.step(q[sl], start + offset, goal, max_step, (start, initial))
        if not np.isfinite(out).all() or abs(out - q).max() > max_step + 1e-8:
            raise ValueError("invalid_joint_step")
        self.last = frame
        return out

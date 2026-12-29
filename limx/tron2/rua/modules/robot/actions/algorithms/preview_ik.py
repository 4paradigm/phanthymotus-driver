"""Local MoveP feasibility check for DACH_TRON2A, in base_Link millimetres.

Predicts one continuous IK branch. It neither models collisions or loads nor
predicts which redundant solution the firmware will select. Never sends joints.
"""

from __future__ import annotations

import math

import numpy as np

from ... import rotation
from ...constants import ARM_LOWER_RAD, ARM_UPPER_RAD, MOVE_P_BOUNDS_M
from ...controller import ANGULAR_STEP_RAD, LINEAR_STEP_M


# LimX Dynamics tron2-robot-description @ f547f5bc949f2a4c98e076e61cf6d3ca73d179a0
# tron2a/DACH_TRON2A/urdf/robot.urdf, proximal_pitch through wrist_roll.
# All origins have zero RPY. The right arm mirrors Y and the first axis tilt.
_LEFT_ORIGINS = np.array([
    [-.44, 91.78, 54.74], [-32., 75.8, -6.63], [32., 0., -137.4],
    [4., 29.72, -212.6], [-4., -29.72, -68.5], [0., 36.7, -174.3],
    [31.7, -36.7, 0.],
])
# Reported MoveP TCP relative to wrist_roll_*_Link, verified against paired
# joint and TCP telemetry on both arms. Fingers point along -Z.
_TCP = np.array([-33.8, 0., -212.5])
_MIN_MARGIN_DEG = 4.
_MAX_STEP_DEG = 10.


class _Chain:
    def __init__(self, arm):
        sign = 1 if arm == "left" else -1
        self.origins = _LEFT_ORIGINS * [1., sign, 1.]
        self.axes = np.array([
            [0., .9961947268929313, -.0871554135479712 * sign],
            [1., 0., 0.], [0., 0., 1.], [0., 1., 0.],
            [0., 0., 1.], [0., 1., 0.], [1., 0., 0.],
        ])
        # Rodrigues rotation generators for all seven joints.
        self.skew = np.cross(self.axes[:, None, :], np.eye(3)).transpose(0, 2, 1)
        self.skew2 = self.skew @ self.skew
        side = slice(0, 7) if arm == "left" else slice(7, 14)
        self.lower = np.array(ARM_LOWER_RAD[side])
        self.upper = np.array(ARM_UPPER_RAD[side])

    def margin(self, q):
        return math.degrees(np.min(np.minimum(q - self.lower, self.upper - q)))

    def forward(self, q):
        """Return the MoveP pose and geometric Jacobian for seven joint radians."""
        theta = q[:, None, None]
        local = np.eye(3) + np.sin(theta) * self.skew + (1. - np.cos(theta)) * self.skew2
        frames = np.empty((8, 3, 3))
        frames[0] = np.eye(3)
        for i in range(7):
            frames[i + 1] = frames[i] @ local[i]
        origins = np.cumsum(np.einsum("ijk,ik->ij", frames[:-1], self.origins), axis=0)
        axes = np.einsum("ijk,ik->ij", frames[:-1], self.axes)
        tip = origins[-1] + frames[-1] @ _TCP
        jacobian = np.vstack((np.cross(axes, tip - origins).T, axes.T))
        return tip, frames[-1], jacobian

    def step(self, q, target, orientation):
        """Damped least squares from the preceding sample, no branch restarts."""
        for _ in range(8):
            pos, rot, jac = self.forward(q)
            delta = target - pos
            # Each MoveP sample rotates by at most 0.1 rad. The vector part
            # of the shortest relative quaternion times two is ~axis*angle.
            error_q = rotation.matrix_to_quat(orientation @ rot.T)
            angular = 2. * np.asarray(error_q[:3])
            if delta @ delta <= .1**2 and angular @ angular <= .001**2:
                return q
            # Weight rotations by a 160 mm lever and damp near singularities.
            jac[3:] *= 160.
            residual = np.concatenate((delta, 160. * angular))
            q = q + jac.T @ np.linalg.solve(jac @ jac.T + 4. * np.eye(6), residual)
        return None


def _vector(raw, size):
    values = np.asarray(raw, dtype=float)
    if values.shape != (size,) or not np.isfinite(values).all():
        raise ValueError
    return values


def preview(arm, joints_deg, waypoints):
    """Check [(xyz_mm, quat_xyzw), ...] from one arm's seven measured angles.

    min_margin_deg includes the initial state. max_step_deg is the largest
    change on any single joint per controller sample, not per waypoint.
    waypoint_index identifies the first rejected waypoint, starting at zero.
    """
    steps = 0
    margin, peak, index = None, 0., None

    def result(reason=""):
        return dict(
            ok=not reason,
            reason=reason,
            steps=steps,
            min_margin_deg=None if margin is None else round(margin, 2),
            max_step_deg=round(peak, 2),
            waypoint_index=index if reason else None,
        )

    if arm not in ("left", "right"):
        return result("invalid_arm")
    chain = _Chain(arm)
    bounds = np.asarray(MOVE_P_BOUNDS_M[arm]) * 1000.
    try:
        q = np.deg2rad(_vector(joints_deg, 7))
        margin = chain.margin(q)
        if margin < _MIN_MARGIN_DEG:
            return result("joint_limit_margin")
        start, rot, _ = chain.forward(q)
        previous = rotation.matrix_to_quat(rot)
        for index, waypoint in enumerate(waypoints):
            xyz, quat = waypoint
            target, goal = _vector(xyz, 3), _vector(quat, 4)
            if not rotation.is_unit(goal):
                return result("invalid_quaternion")
            if np.any(target < bounds[:, 0]) or np.any(target > bounds[:, 1]):
                return result("outside_workspace")

            # Match MoveP straight segments and shortest-arc orientation steps.
            angle = rotation.angle_between(previous, goal)
            count = max(
                1.,
                math.dist(start, target) / (1000. * LINEAR_STEP_M),
                angle / ANGULAR_STEP_RAD,
            )
            for i in range(1, math.ceil(count) + 1):
                fraction = min(1., i / count)
                point = start + (target - start) * fraction
                sample, _ = rotation.slerp_limit(previous, goal, fraction * angle)
                candidate = chain.step(q, point, np.asarray(rotation.quat_to_matrix(sample)))
                steps += 1
                if candidate is None or not np.isfinite(candidate).all():
                    return result("ik_not_converged")
                margin = min(margin, chain.margin(candidate))
                peak = max(peak, math.degrees(np.max(np.abs(candidate - q))))
                if margin < _MIN_MARGIN_DEG:
                    return result("joint_limit_margin")
                if peak > _MAX_STEP_DEG:
                    return result("joint_discontinuity")
                q = candidate
            start, previous = target, goal
    except (TypeError, ValueError, OverflowError, np.linalg.LinAlgError):
        return result("invalid_ik_input")
    return result() if steps else result("empty_path")


# Measured empty side-park joints, TCP (470, ±280, -178), away from both supports.
# Keep the redundant elbow on the same branch over repeated return trips.
LEFT_PARK_DEG = (-22.08, 58.83, -42.55, -96.45, 58.62, -11.25, .25)
RIGHT_PARK_DEG = (-22.08, -58.83, 42.55, -96.45, -58.62, -11.25, -.25)
PARK_DEG = {"left": LEFT_PARK_DEG, "right": RIGHT_PARK_DEG}


def park_transition(joints_deg, arm: str = "left"):
    """Only a local change at the empty side station, never a general reset."""
    if arm not in PARK_DEG:
        return None
    target_deg = PARK_DEG[arm]
    sign = 1 if arm == "left" else -1
    delta = np.max(abs(_vector(joints_deg, 7) - target_deg))
    if delta <= 2:
        return False
    if delta > 26:
        return None
    chain = _Chain(arm)
    for q in np.deg2rad(np.linspace(joints_deg, target_deg, 27)):
        pos, rot, _ = chain.forward(q)
        tip = pos - 56 * rot[:, 2]
        if (
            chain.margin(q) < 6
            or math.dist(pos, [470, 280 * sign, -175]) > 15
            or tip[0] > 535
            or sign * tip[1] < 230
            or tip[2] < -208
        ):
            return None
    return True

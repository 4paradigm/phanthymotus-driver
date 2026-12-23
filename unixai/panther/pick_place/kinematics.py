"""One Panther arm as a serial chain read from the robot's live URDF.

Forward kinematics, a damped least-squares inverse solution and straight
Cartesian paths. Pure numpy: no MoveIt or vendor IK exists on the robot.
Every pose here is expressed in the chain's base link (``body_link``), the
link both the head camera and the arms are mounted on.
"""

from __future__ import annotations

import copy
import math
import xml.etree.ElementTree as ET

import numpy as np


class IKError(ValueError):
    """No joint solution inside the limits reaches the requested pose."""


def _floats(text, default):
    if text is None:
        return np.asarray(default, dtype=float)
    values = np.asarray([float(item) for item in text.split()], dtype=float)
    if values.shape != (3,) or not np.isfinite(values).all():
        raise ValueError(f"invalid URDF vector: {text!r}")
    return values


def rpy_matrix(roll, pitch, yaw):
    """URDF fixed-axis roll, pitch, yaw (R = Rz * Ry * Rx)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_rotation(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1 - c
    return np.array([[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                     [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                     [t * x * z - s * y, t * y * z + s * x, t * z * z + c]])


def rotation_error(current, target):
    """Rotation vector taking ``current`` to ``target`` (both 3x3, base frame)."""
    relative = target @ current.T
    cosine = float(np.clip((np.trace(relative) - 1) / 2, -1.0, 1.0))
    angle = math.acos(cosine)
    if angle < 1e-9:
        return np.zeros(3)
    if math.pi - angle < 1e-6:
        # Half-turn: recover the axis from the symmetric part.
        axis = np.sqrt(np.maximum((np.diag(relative) + 1) / 2, 0))
        index = int(np.argmax(axis))
        column = relative[:, index] + np.eye(3)[:, index]
        axis = column / np.linalg.norm(column)
        return axis * angle
    vector = np.array([relative[2, 1] - relative[1, 2],
                       relative[0, 2] - relative[2, 0],
                       relative[1, 0] - relative[0, 1]])
    return vector * (angle / (2 * math.sin(angle)))


def top_down_rotation(closing_axis):
    """Tool orientation for a vertical top grasp.

    At Panther's zero pose the hand hangs straight down: fingertips lie along
    the tool's -Z and the two fingers close along the tool's Y. A top grasp
    therefore keeps tool Z on the base +Z and turns tool Y onto the horizontal
    closing direction.
    """
    closing = np.asarray(closing_axis, dtype=float)
    closing = closing - np.array([0.0, 0.0, closing[2]])
    length = np.linalg.norm(closing)
    if length < 1e-9:
        raise ValueError("closing axis must have a horizontal component")
    y_axis = closing / length
    z_axis = np.array([0.0, 0.0, 1.0])
    x_axis = np.cross(y_axis, z_axis)
    return np.column_stack((x_axis, y_axis, z_axis))


def side_rotation(approach, closing_axis):
    """Tool orientation for a level side grasp.

    Fingertips (tool -Z) point along the horizontal ``approach`` and the
    fingers close (tool Y) along the horizontal ``closing_axis``.
    """
    z_axis = -np.asarray(approach, dtype=float)
    z_axis = z_axis - np.array([0.0, 0.0, z_axis[2]])
    length = np.linalg.norm(z_axis)
    if length < 1e-9:
        raise ValueError("approach must have a horizontal component")
    z_axis /= length
    y_axis = np.asarray(closing_axis, dtype=float)
    y_axis = y_axis - np.array([0.0, 0.0, y_axis[2]])
    y_axis = y_axis - z_axis * (y_axis @ z_axis)
    length = np.linalg.norm(y_axis)
    if length < 1e-9:
        raise ValueError("closing axis must be horizontal and across the approach")
    y_axis /= length
    return np.column_stack((np.cross(y_axis, z_axis), y_axis, z_axis))


class Chain:
    """Movable joints between ``base`` and ``tip`` in the order given by ``joints``.

    ``joint_zero`` (radians) is added to every joint reading before the URDF
    geometry is applied. Joint vectors and limits stay in robot readings.
    """

    def __init__(self, urdf: str, base: str, tip: str, joints, tool_offset=(0.0, 0.0, 0.0), joint_zero=None):
        root = ET.fromstring(urdf)
        by_child = {}
        for joint in root.findall("joint"):
            child = joint.find("child")
            if child is not None:
                by_child[child.get("link")] = joint
        elements = []
        link = tip
        while link != base:
            joint = by_child.get(link)
            if joint is None:
                raise ValueError(f"URDF has no joint chain from {base} to {tip}")
            elements.append(joint)
            link = joint.find("parent").get("link")
        elements.reverse()
        self.base, self.tip = base, tip
        self.segments = []
        movable = []
        for joint in elements:
            kind = joint.get("type")
            origin = joint.find("origin")
            xyz = _floats(origin.get("xyz") if origin is not None else None, (0, 0, 0))
            rpy = _floats(origin.get("rpy") if origin is not None else None, (0, 0, 0))
            transform = np.eye(4)
            transform[:3, :3] = rpy_matrix(*rpy)
            transform[:3, 3] = xyz
            if kind in ("revolute", "continuous"):
                axis_element = joint.find("axis")
                axis = _floats(axis_element.get("xyz") if axis_element is not None else None, (1, 0, 0))
                norm = np.linalg.norm(axis)
                if norm < 1e-9:
                    raise ValueError(f"joint {joint.get('name')} has a zero axis")
                self.segments.append((transform, axis / norm, len(movable)))
                movable.append(joint.get("name"))
            elif kind == "fixed":
                self.segments.append((transform, None, None))
            else:
                # The live URDF freezes the lift; anything else movable here
                # would need state this chain does not read.
                raise ValueError(f"unsupported joint type {kind!r} for {joint.get('name')}")
        self.joints = tuple(joints)
        if tuple(movable) != self.joints:
            raise ValueError(f"chain {base}->{tip} moves {movable}, expected {list(self.joints)}")
        self.tool = np.eye(4)
        self.tool[:3, 3] = np.asarray(tool_offset, dtype=float)
        self.joint_zero = np.zeros(len(self.joints)) if joint_zero is None else np.asarray(joint_zero, dtype=float)
        if self.joint_zero.shape != (len(self.joints),) or not np.isfinite(self.joint_zero).all():
            raise ValueError(f"joint_zero needs {len(self.joints)} finite values")

    def shifted(self, across_m):
        """The same chain with the tool point moved along the closing axis (tool y)."""
        moved = copy.copy(self)
        moved.tool = self.tool.copy()
        moved.tool[1, 3] += across_m
        return moved

    def frames(self, q):
        """Base-frame tip pose plus each movable joint's axis and origin."""
        q = np.asarray(q, dtype=float)
        if q.shape != (len(self.joints),) or not np.isfinite(q).all():
            raise ValueError("joint vector does not match the chain")
        q = q + self.joint_zero
        pose = np.eye(4)
        axes, origins = [], []
        for transform, axis, index in self.segments:
            pose = pose @ transform
            if axis is not None:
                axes.append(pose[:3, :3] @ axis)
                origins.append(pose[:3, 3].copy())
                motion = np.eye(4)
                motion[:3, :3] = axis_rotation(axis, q[index])
                pose = pose @ motion
        return pose @ self.tool, np.array(axes), np.array(origins)

    def fk(self, q):
        return self.frames(q)[0]

    def jacobian(self, q):
        pose, axes, origins = self.frames(q)
        linear = np.cross(axes, pose[:3, 3] - origins)
        return pose, np.vstack((linear.T, axes.T))

    def solve(self, target, seed, limits, *, rest=None, position_tolerance=0.0005,
              angle_tolerance=math.radians(0.5), iterations=400):
        """Joint vector reaching ``target`` (4x4) inside ``limits``; raises IKError.

        Damped least squares with an adaptive damping factor. A joint resting
        on a limit and pushed further out is dropped from that step, so the
        others take over instead of the solver stalling against the bound.
        """
        lower = np.array([limits[name][0] for name in self.joints], dtype=float)
        upper = np.array([limits[name][1] for name in self.joints], dtype=float)
        margin = np.minimum(math.radians(0.5), (upper - lower) / 4)
        low, high = lower + margin, upper - margin
        q = np.clip(np.asarray(seed, dtype=float), low, high)
        rest = None if rest is None else np.clip(np.asarray(rest, dtype=float), low, high)
        target = np.asarray(target, dtype=float)

        def evaluate(values):
            pose, jacobian = self.jacobian(values)
            position_error = target[:3, 3] - pose[:3, 3]
            angle_error = rotation_error(pose[:3, :3], target[:3, :3])
            # Weight orientation so 0.1 rad counts like 10 mm.
            return np.concatenate((position_error, 0.1 * angle_error)), jacobian, position_error, angle_error

        error, jacobian, position_error, angle_error = evaluate(q)
        damping = 0.05
        for _ in range(iterations):
            if (np.linalg.norm(position_error) <= position_tolerance
                    and np.linalg.norm(angle_error) <= angle_tolerance):
                return q
            weighted = np.vstack((jacobian[:3], 0.1 * jacobian[3:]))
            free = np.ones(len(q), dtype=bool)
            for _attempt in range(len(q)):
                active = weighted * free
                inverse = active.T @ np.linalg.inv(active @ active.T + damping ** 2 * np.eye(6))
                step = inverse @ error
                if rest is not None:
                    null = np.eye(len(q)) - inverse @ active
                    step += (null @ (0.05 * (rest - q))) * free
                blocked = free & (((q <= low + 1e-9) & (step < 0)) | ((q >= high - 1e-9) & (step > 0)))
                if not blocked.any():
                    break
                free &= ~blocked
            largest = float(np.max(np.abs(step)))
            if largest > 0.2:
                step *= 0.2 / largest
            candidate = np.clip(q + step, low, high)
            new_error, new_jacobian, new_position, new_angle = evaluate(candidate)
            if np.linalg.norm(new_error) < np.linalg.norm(error):
                q, error, jacobian, position_error, angle_error = (
                    candidate, new_error, new_jacobian, new_position, new_angle)
                damping = max(0.002, damping * 0.5)
            else:
                damping = min(1.0, damping * 3)
                if damping >= 1.0:
                    break
        residual = np.linalg.norm(position_error) * 1000
        raise IKError(f"no joint solution within limits (closest {residual:.1f} mm, "
                      f"{math.degrees(np.linalg.norm(angle_error)):.1f} deg)")


def straight_path(chain, start_q, start_pose, end_pose, limits, *, step_m=0.01, step_rad=math.radians(3),
                  max_joint_step=0.2):
    """Joint waypoints for a straight tool line with interpolated yaw.

    Each waypoint is solved from the previous one, so the arm cannot jump to
    another configuration mid-line; a large joint step rejects the path.
    """
    start_pose = np.asarray(start_pose, dtype=float)
    end_pose = np.asarray(end_pose, dtype=float)
    distance = float(np.linalg.norm(end_pose[:3, 3] - start_pose[:3, 3]))
    turn = rotation_error(start_pose[:3, :3], end_pose[:3, :3])
    angle = float(np.linalg.norm(turn))
    count = max(1, int(math.ceil(max(distance / step_m, angle / step_rad))))
    q = np.asarray(start_q, dtype=float)
    waypoints = []
    for index in range(1, count + 1):
        fraction = index / count
        pose = np.eye(4)
        pose[:3, 3] = start_pose[:3, 3] + fraction * (end_pose[:3, 3] - start_pose[:3, 3])
        pose[:3, :3] = (axis_rotation(turn / angle, angle * fraction) @ start_pose[:3, :3]
                        if angle > 1e-9 else end_pose[:3, :3])
        solved = chain.solve(pose, q, limits, rest=q)
        if float(np.max(np.abs(solved - q))) > max_joint_step:
            raise IKError("straight path needs a joint flip; choose another target")
        waypoints.append(solved)
        q = solved
    return waypoints


def timed(waypoints, start_q, *, max_joint_speed, path_length=None, linear_speed=None, minimum_s=1.0):
    """Waypoint times with slow start and stop (smoothstep in path fraction).

    Positions-only trajectories are interpolated linearly by the controller;
    spacing the times this way keeps both ends gentle without velocities.
    """
    points = [np.asarray(start_q, dtype=float)] + [np.asarray(p, dtype=float) for p in waypoints]
    steps = [float(np.max(np.abs(b - a))) for a, b in zip(points, points[1:])]
    total = sum(steps)
    duration = max(minimum_s, 1.5 * total / max_joint_speed)
    if path_length is not None and linear_speed:
        duration = max(duration, 1.5 * path_length / linear_speed)

    def inverse_smoothstep(value):
        low, high = 0.0, 1.0
        for _ in range(40):
            middle = (low + high) / 2
            if 3 * middle ** 2 - 2 * middle ** 3 < value:
                low = middle
            else:
                high = middle
        return (low + high) / 2

    while True:
        fractions = np.cumsum(steps) / total if total > 0 else np.linspace(1, 1, len(steps))
        times = [duration * inverse_smoothstep(float(f)) for f in fractions]
        times[-1] = duration
        for index in range(1, len(times)):
            # The controller needs strictly increasing times.
            times[index] = max(times[index], times[index - 1] + 0.01)
        previous, fastest = 0.0, 0.0
        for step, moment in zip(steps, times):
            interval = moment - previous
            if step > 0:
                fastest = max(fastest, step / max(interval, 1e-6))
            previous = moment
        if fastest <= max_joint_speed * 1.0001:
            return times
        duration *= fastest / max_joint_speed * 1.05

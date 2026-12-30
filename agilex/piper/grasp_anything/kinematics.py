"""PiPER six-axis URDF chain. Positions in mm, joint angles in radians."""

from math import cos, sin
from pathlib import Path
from xml.etree import ElementTree

import numpy as np


def _origin(joint):
    origin = joint.find("origin")
    if joint.find("axis").get("xyz") != "0 0 1" or joint.get("type") != "revolute":
        raise ValueError("Expected six local Z revolute joints")
    x, y, z = map(float, origin.get("rpy").split())
    rx = [[1, 0, 0], [0, cos(x), -sin(x)], [0, sin(x), cos(x)]]
    ry = [[cos(y), 0, sin(y)], [0, 1, 0], [-sin(y), 0, cos(y)]]
    rz = [[cos(z), -sin(z), 0], [sin(z), cos(z), 0], [0, 0, 1]]
    return np.fromstring(origin.get("xyz"), sep=" ") * 1000, np.array(rz) @ ry @ rx


_model = ElementTree.parse(Path(__file__).parents[1] / "resource/upstream/piper_description.urdf")
_joints = [_model.find(f"joint[@name='joint{i}']") for i in range(1, 7)]
ORIGINS = [_origin(j) for j in _joints]
LOW, HIGH, SPEED = np.array(
    [[float(j.find("limit").get(k)) for k in ("lower", "upper", "velocity")] for j in _joints]
).T
HOME = np.radians([28, 55, -65, 18, 50, -12])
# Virtual pad centre, 10 mm behind the finger origins. Not a calibrated TCP.
TCP = np.array([0.0, 0.0, 125.8])


def fk(q):
    """Base and six link frames. Each rotation maps local columns into base."""
    p, r = np.zeros(3), np.eye(3)
    points, rotations = [p], [r]
    for (t, m), angle in zip(ORIGINS, q, strict=True):
        c, s = cos(angle), sin(angle)
        p = p + r @ t
        r = r @ m @ [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        points.append(p)
        rotations.append(r)
    return np.array(points), np.array(rotations)


def batch_fk(q):
    """Same chain for many simultaneous interval clearance checks."""
    p = np.zeros((len(q), 7, 3))
    r = np.empty((len(q), 7, 3, 3))
    r[:, 0] = np.eye(3)
    spin = np.broadcast_to(np.eye(3), (len(q), 3, 3)).copy()
    for j, (offset, mount) in enumerate(ORIGINS):
        spin[:, 0, 0] = spin[:, 1, 1] = np.cos(q[:, j])
        spin[:, 1, 0] = np.sin(q[:, j])
        spin[:, 0, 1] = -spin[:, 1, 0]
        p[:, j + 1] = p[:, j] + r[:, j] @ offset
        r[:, j + 1] = r[:, j] @ mount @ spin
    return p, r


def tip(points, rotations):
    return points[-1] + rotations[-1] @ TCP


def quaternion(r):
    """Unit xyzw, including rotations near pi."""
    tr = np.trace(r)
    if tr > 0:
        q = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], 1 + tr])
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        q = np.empty(4)
        q[i] = 1 + 2 * r[i, i] - tr
        q[j], q[k] = r[j, i] + r[i, j], r[k, i] + r[i, k]
        q[3] = r[k, j] - r[j, k]
    return q / np.linalg.norm(q) * (-1 if q[3] < 0 else 1)


def solve_pose(goal, attitude, seed, iterations=42):
    """Geometric Jacobian from the figure-eight solver, with damped steps.

    Use the short rotation error even when the desired tool is flipped.
    Never return a clipped, unconverged iterate as a valid goal.
    """
    q = np.clip(np.asarray(seed, dtype=float), LOW, HIGH)
    for _ in range(iterations):
        points, rotations = fk(q)
        p = tip(points, rotations)
        delta = goal - p
        rot = quaternion(attitude @ rotations[-1].T)
        if np.linalg.norm(delta) < 0.01 and np.linalg.norm(rot[:3]) < 1e-5:
            return q
        axes = rotations[1:, :, 2]
        jac = np.column_stack((np.cross(axes, p - points[1:]), 100 * axes)).T
        error = np.concatenate((delta, 200 * rot[:3]))
        step = np.linalg.solve(jac.T @ jac + 4 * np.eye(6), jac.T @ error)
        proposed = np.clip(q + step / max(1.0, np.max(np.abs(step)) / 0.26), LOW, HIGH)
        if np.max(np.abs(q - proposed)) < 1e-8:
            break
        q = proposed
    return None

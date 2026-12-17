"""Dependency-free arm FK and damped-least-squares IK for Kuavo 5-W.

Preview mode loads the checked-in URDF; live mode (`live.py`) rebuilds the model
from the robot's runtime URDF and uses `solve()` to turn PICO poses into the arm
targets it streams. This module publishes nothing itself and does no collision
checking: joint limits, slew and tracking guards live in `live.py`.
"""
from __future__ import annotations

import hashlib
import math
import time
from pathlib import Path
import xml.etree.ElementTree as ET


ARM_NAMES = {side: tuple(f"zarm_{letter}{i}_joint" for i in range(1, 8))
             for side, letter in (("left", "l"), ("right", "r"))}
END_LINKS = {"left": "zarm_l7_end_effector", "right": "zarm_r7_end_effector"}
HEAD_NAMES = ("zhead_1_joint", "zhead_2_joint")  # yaw, pitch in the v63 model
BODY_NAMES = ("knee_joint", "leg_joint", "waist_pitch_joint", "waist_yaw_joint")
SIDES = ("left", "right")


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def norm(v):
    return math.sqrt(dot(v, v))


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def transpose(a):
    return [list(row) for row in zip(*a)]


def multiply(a, b):
    return [[dot(row, column) for column in zip(*b)] for row in a]


def rotate(r, v):
    return [dot(row, v) for row in r]


def identity():
    return [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]


def axis_rotation(axis, angle):
    length = norm(axis)
    if length < 1e-12:
        raise ValueError("zero_joint_axis")
    x, y, z = [v / length for v in axis]
    c, s, d = math.cos(angle), math.sin(angle), 1-math.cos(angle)
    return [[c+x*x*d, x*y*d-z*s, x*z*d+y*s],
            [y*x*d+z*s, c+y*y*d, y*z*d-x*s],
            [z*x*d-y*s, z*y*d+x*s, c+z*z*d]]


def rpy_matrix(roll, pitch, yaw):
    return multiply(multiply(axis_rotation([0, 0, 1], yaw),
                             axis_rotation([0, 1, 0], pitch)),
                    axis_rotation([1, 0, 0], roll))


def quaternion_matrix(q):
    if (len(q) != 4 or any(type(v) not in (int, float) or not math.isfinite(v) for v in q)
            or abs(dot(q, q)-1) > .002):
        raise ValueError("invalid_quaternion")
    length = norm(q)
    x, y, z, w = [v/length for v in q]
    return [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]


def matrix_quaternion(r):
    # Choose the largest diagonal term, including w, to handle pi rotations.
    candidates = [1+r[0][0]-r[1][1]-r[2][2], 1-r[0][0]+r[1][1]-r[2][2],
                  1-r[0][0]-r[1][1]+r[2][2], 1+r[0][0]+r[1][1]+r[2][2]]
    index = max(range(4), key=candidates.__getitem__)
    s = 2*math.sqrt(max(candidates[index], 0.))
    if index == 0:
        q = [s/4, (r[0][1]+r[1][0])/s, (r[0][2]+r[2][0])/s, (r[2][1]-r[1][2])/s]
    elif index == 1:
        q = [(r[0][1]+r[1][0])/s, s/4, (r[1][2]+r[2][1])/s, (r[0][2]-r[2][0])/s]
    elif index == 2:
        q = [(r[0][2]+r[2][0])/s, (r[1][2]+r[2][1])/s, s/4, (r[1][0]-r[0][1])/s]
    else:
        q = [(r[2][1]-r[1][2])/s, (r[0][2]-r[2][0])/s, (r[1][0]-r[0][1])/s, s/4]
    length = norm(q)
    return [v/length * (-1 if q[3] < 0 else 1) for v in q]


def rotation_error(target, current):
    q = matrix_quaternion(multiply(target, transpose(current)))
    length = norm(q[:3])
    if length < 1e-10:
        return [2*v for v in q[:3]]
    angle = 2*math.atan2(length, q[3])
    return [v*angle/length for v in q[:3]]


def solve_linear(a, b):
    """Small pivoted solve for the damped 6x6 normal equations."""
    rows = [list(row)+[value] for row, value in zip(a, b)]
    n = len(b)
    for i in range(n):
        pivot = max(range(i, n), key=lambda k: abs(rows[k][i]))
        if abs(rows[pivot][i]) < 1e-14:
            raise ValueError("singular_ik_system")
        rows[i], rows[pivot] = rows[pivot], rows[i]
        divisor = rows[i][i]
        rows[i] = [v/divisor for v in rows[i]]
        for j in range(n):
            if j != i:
                factor = rows[j][i]
                rows[j] = [a-factor*b for a, b in zip(rows[j], rows[i])]
    return [row[-1] for row in rows]


class PreviewModel:
    """FK and bounded damped-least-squares IK for preview and live targets."""

    def __init__(self, path=None, *, urdf=None):
        self.path = Path(path) if path else Path(__file__).resolve().parents[1] / "resource/kuavo5w_model.urdf"
        data = urdf.encode('utf-8') if urdf is not None else self.path.read_bytes()
        self.runtime = urdf is not None
        self.background_q = {}
        root = ET.fromstring(data)
        self.sha256 = hashlib.sha256(data).hexdigest()
        self.joints = {j.attrib["name"]: j for j in root.findall("joint")}
        self.parents = {j.find("child").attrib["link"]: j for j in self.joints.values()}
        self.names = {s: list(ARM_NAMES[s]) for s in SIDES}
        self.chains = {s: self._chain(END_LINKS[s]) for s in SIDES}
        # URDF geometry is fixed: parse it once, outside the 30 Hz IK loop.
        self.geometry = {}
        for side, chain in self.chains.items():
            self.geometry[side] = []
            for joint in chain:
                origin = joint.find('origin')
                xyz = [float(v) for v in origin.attrib.get('xyz', '0 0 0').split()] if origin is not None else [0.]*3
                rpy = [float(v) for v in origin.attrib.get('rpy', '0 0 0').split()] if origin is not None else [0.]*3
                axis = joint.find('axis')
                self.geometry[side].append((joint.attrib['name'], joint.attrib['type'], xyz,
                                            rpy_matrix(*rpy),
                                            [float(v) for v in axis.attrib['xyz'].split()] if axis is not None else None))
        self.solve_budget_s = None  # live sessions set a per-arm wall-clock budget
        self.limits = {name: (float(j.find("limit").attrib["lower"]),
                              float(j.find("limit").attrib["upper"]))
                       for name, j in self.joints.items() if j.attrib["type"] == "revolute"}
        for names in (*self.names.values(), HEAD_NAMES):
            for name in names:
                if name not in self.limits:
                    raise ValueError("missing_arm_joint:" + name)

    def _chain(self, link):
        chain, seen = [], set()
        while link in self.parents:
            if link in seen:
                raise ValueError("cyclic_urdf")
            seen.add(link)
            joint = self.parents[link]
            chain.append(joint)
            link = joint.find("parent").attrib["link"]
        if link != "base_link":
            raise ValueError("unexpected_model_root")
        return list(reversed(chain))

    @staticmethod
    def neutral():
        return {s: [0., 0., 0., -.4, 0., .4, 0.] for s in SIDES}

    def _fk(self, side, q):
        names = self.names[side]
        if len(q) != 7 or any(type(v) not in (int, float) or not math.isfinite(v) for v in q):
            raise ValueError("invalid_arm_configuration")
        values = {**self.background_q, **dict(zip(names, q))}
        r, p, axes, origins, points = identity(), [0., 0., 0.], {}, {}, []
        for name, kind, xyz, origin_r, axis in self.geometry[side]:
            p = [a+b for a, b in zip(p, rotate(r, xyz))]
            r = multiply(r, origin_r)
            if kind in ('revolute', 'continuous'):
                if name in names:
                    axes[name], origins[name] = rotate(r, axis), list(p)
                    points.append(list(p))
                elif name not in BODY_NAMES:
                    raise ValueError('unsupported_joint_in_arm_chain:' + name)
                r = multiply(r, axis_rotation(axis, values.get(name, 0.)))
        points.append(list(p))
        jacobian = transpose([cross(axes[n], [a-b for a, b in zip(p, origins[n])])+axes[n]
                              for n in names])
        return p, r, points, jacobian

    def forward(self, side, q):
        p, r, points, _ = self._fk(side, q)
        return p+matrix_quaternion(r), points

    def solve(self, side, target, seed):
        if len(target) != 7 or any(not math.isfinite(v) for v in target):
            raise ValueError("invalid_target")
        target_r = quaternion_matrix(target[3:])
        q = list(seed)
        bounds = [self.limits[n] for n in self.names[side]]
        if len(q) != 7 or any(not low <= v <= high for v, (low, high) in zip(q, bounds)):
            raise ValueError("invalid_ik_seed")
        deadline = time.monotonic() + self.solve_budget_s if self.solve_budget_s else None
        for iteration in range(81):
            p, r, points, j = self._fk(side, q)
            ep = [a-b for a, b in zip(target[:3], p)]
            er = rotation_error(target_r, r)
            position, orientation = norm(ep), norm(er)
            if ((position < .003 and orientation < .03) or iteration == 80
                    or (deadline is not None and time.monotonic() >= deadline)):
                return {"converged": position < .003 and orientation < .03,
                        "joints": q, "points": points, "position_error_m": position,
                        "orientation_error_rad": orientation, "iterations": iteration}
            normal = multiply(j, transpose(j))
            for i in range(6):
                normal[i][i] += .03**2
            delta = rotate(transpose(j), solve_linear(normal, ep+er))
            q = [min(high, max(low, v+min(.12, max(-.12, d))))
                 for v, d, (low, high) in zip(q, delta, bounds)]

    def head(self, rotation, baseline=None):
        # v63 has yaw then pitch. Headset roll is diagnostic only; there is no
        # roll motor, and the fixed camera tilt is not a head-joint offset.
        pitch = math.asin(max(-1., min(1., -rotation[2][0])))
        roll = math.atan2(rotation[2][1], rotation[2][2])
        yaw = math.atan2(rotation[1][0], rotation[0][0])
        requested = [v+b for v, b in zip((yaw, pitch), baseline or (0., 0.))]
        limited = [min(self.limits[n][1], max(self.limits[n][0], v))
                   for n, v in zip(HEAD_NAMES, requested)]
        return {"joint_names": list(HEAD_NAMES), "radians": limited,
                "ignored_roll_rad": roll,
                "limited": any(abs(a-b) > 1e-9 for a, b in zip(limited, requested))}

    def description(self):
        return {"frame": "base_link", "sha256": self.sha256,
                "robot": "kuavo5w", "reference_version": 63,
                "joint_names": {**self.names, "head": list(HEAD_NAMES)},
                "end_links": dict(END_LINKS),
                "geometry": "runtime_urdf" if self.runtime else "checked_in_monitor_urdf_unverified_on_hardware",
                "baseline": "measured_joints" if self.runtime else "synthetic_bent_arms_with_zero_waist_and_legs",
                "collision_checked": False, "hardware_calibrated": False}

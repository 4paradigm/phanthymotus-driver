"""Offline URDF FK and explicit NumPy reference IK; optional shared ArmChain backend."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import tempfile

import numpy as np


def xyz(text):
    return np.array([float(x) for x in (text or "0 0 0").split()])


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def interpolate_joint_state(start, end, fraction):
    """Interpolate validated endpoints without floating-point overshoot."""
    state = {}
    for name, first in start.items():
        last = end[name]
        value = first + (last - first) * fraction
        state[name] = min(max(value, min(first, last)), max(first, last))
    return state


def rotation_error(target, current):
    r = target @ current.T
    angle = math.acos(float(np.clip((np.trace(r) - 1) / 2, -1, 1)))
    if angle < 1e-9:
        return np.zeros(3)
    if math.pi - angle < 1e-5:
        _, vectors = np.linalg.eigh((r + r.T) / 2)
        return vectors[:, -1] * angle
    return np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) * angle / (2 * math.sin(angle))


class A3Model:
    def __init__(self, side="right", urdf=None):
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        self.path = Path(urdf or Path(__file__).resolve().parents[1] / "resource/a3_ultra.urdf")
        if urdf is None:
            try:
                from ..joint_model import build_urdf_root
            except ImportError:
                from joint_model import build_urdf_root
            tree = build_urdf_root(self.path.parent)
        else:
            tree = ET.parse(self.path).getroot()
        self.xml = ET.tostring(tree, encoding="unicode")
        self.links = {v.get("name") for v in tree.findall("link")}
        self.joints = []
        children = set()
        self.limits = {}
        self.mimics = {}
        for item in tree.findall("joint"):
            name, kind = item.get("name"), item.get("type")
            if kind not in ("fixed", "revolute"):
                raise ValueError("unsupported joint type")
            origin = item.find("origin")
            transform = np.eye(4)
            if origin is not None:
                transform[:3, 3] = xyz(origin.get("xyz"))
                r, p, y = xyz(origin.get("rpy"))
                transform[:3, :3] = rotation([0, 0, 1], y) @ rotation([0, 1, 0], p) @ rotation([1, 0, 0], r)
            axis = item.find("axis")
            parent, child = item.find("parent").get("link"), item.find("child").get("link")
            children.add(child)
            self.joints.append((name, kind, parent, child, transform, xyz(axis.get("xyz")) if axis is not None else np.array([1., 0, 0])))
            if kind != "fixed":
                limit = item.find("limit")
                self.limits[name] = (float(limit.get("lower")), float(limit.get("upper")))
                mimic = item.find("mimic")
                if mimic is not None:
                    self.mimics[name] = (mimic.get("joint"), float(mimic.get("multiplier", "1")), float(mimic.get("offset", "0")))
        roots = self.links - children
        if len(roots) != 1:
            raise ValueError("URDF must have one root")
        self.root = roots.pop()
        self.arm = tuple(f"{side}_{v}_joint" for v in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"))
        self.tip = f"{side}_hand_palm_Link"
        self.side = side
        self.hand_names = {n for n in self.limits if n.startswith(("L_", "R_")) and n not in self.mimics}
        assert self.tip in self.links and all(n in self.limits for n in self.arm)

    def validate(self, q):
        if set(q) != set(self.limits):
            raise ValueError(f"complete named {len(self.limits)}-joint snapshot required; no implicit zero body pose")
        for name, (lo, hi) in self.limits.items():
            value = q[name]
            if isinstance(value, bool) or not isinstance(value, (int, float, np.floating)) or not math.isfinite(value) or not lo <= value <= hi:
                raise ValueError("joint limit or invalid value: " + name)
        for name, (source, multiplier, offset) in self.mimics.items():
            if abs(q[name] - (q[source] * multiplier + offset)) > 1e-7:
                raise ValueError("inconsistent mimic state: " + name)

    def expand(self, q):
        """Fill only declared mimic joints, never missing body/hand measurements."""
        if set(q) != set(self.limits) - set(self.mimics):
            raise ValueError("independent named joints are missing, duplicated or unknown")
        result = dict(q)
        for name, (source, multiplier, offset) in self.mimics.items():
            result[name] = result[source] * multiplier + offset
        self.validate(result)
        return result

    def forward(self, q):
        self.validate(q)
        poses, axes = {self.root: np.eye(4)}, {}
        remaining = self.joints[:]
        while remaining:
            progressed = False
            for joint in remaining[:]:
                name, kind, parent, child, origin, axis = joint
                if parent not in poses:
                    continue
                world = poses[parent] @ origin
                axes[name] = (world[:3, 3], world[:3, :3] @ axis)
                move = np.eye(4)
                if kind != "fixed":
                    move[:3, :3] = rotation(axis, q[name])
                poses[child] = world @ move
                remaining.remove(joint)
                progressed = True
            if not progressed:
                raise ValueError("URDF graph is disconnected")
        return poses, axes

    def solve(self, target, seed, *, backend="numpy_reference", max_iterations=150):
        self.validate(seed)
        if type(max_iterations) is not int or not 0 <= max_iterations <= 1000:
            raise ValueError("invalid IK iteration bound")
        target = np.asarray(target, dtype=float)
        if target.shape != (4, 4) or not np.isfinite(target).all():
            raise ValueError("finite rigid target matrix required")
        if not np.allclose(target[3], [0, 0, 0, 1]) or not np.allclose(target[:3, :3].T @ target[:3, :3], np.eye(3), atol=1e-6) or np.linalg.det(target[:3, :3]) < .999:
            raise ValueError("target must be a proper rigid transform")
        q = dict(seed)
        if backend == "common":
            from common.control.kinematics import ArmChain
            with tempfile.TemporaryDirectory(prefix="a3-merged-ik-") as folder:
                merged_path = Path(folder) / "merged.urdf"
                merged_path.write_text(self.xml, encoding="utf-8")
                chain = ArmChain(str(merged_path), tip_link=self.tip, joint_names=self.arm)
            pin = chain._pin  # Shared solver owns quaternion conventions.
            quat = pin.Quaternion(target[:3, :3]).coeffs()
            pose = [*target[:3, 3], *quat]
            extra = {n: v for n, v in q.items() if n not in self.arm}
            values, position, angle, iterations = chain.solve(pose, [q[n] for n in self.arm], extra)
            q.update(zip(self.arm, map(float, values)))
        elif backend == "numpy_reference":
            for iterations in range(max_iterations + 1):
                poses, axes = self.forward(q)
                actual = poses[self.tip]
                error = np.r_[target[:3, 3] - actual[:3, 3], rotation_error(target[:3, :3], actual[:3, :3])]
                position, angle = float(np.linalg.norm(error[:3])), float(np.linalg.norm(error[3:]))
                if position <= 1e-3 and angle <= 1e-3 or iterations == max_iterations:
                    break
                jacobian = np.array([np.r_[np.cross(axes[n][1], actual[:3, 3] - axes[n][0]), axes[n][1]] for n in self.arm]).T
                step = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + .0001 * np.eye(6), error)
                step *= min(1., .1 / max(float(np.max(np.abs(step))), 1e-12))
                for name, delta in zip(self.arm, step):
                    lo, hi = self.limits[name]
                    q[name] = float(np.clip(q[name] + delta, lo, hi))
        else:
            raise ValueError("unknown IK backend; no silent fallback")
        self.validate(q)
        return {"converged": position <= 1e-3 and angle <= 1e-3, "joint_state": q,
                "position_residual_m": position, "rotation_residual_rad": angle,
                "iterations": iterations, "backend": backend, "tip_link": self.tip, "root_frame": self.root}

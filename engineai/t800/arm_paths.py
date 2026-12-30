"""Position-only drawing with the T800 wrist frames and a shared arm clock."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from arm_actions import MAX_SECONDS
from arm_clearance import ArmClearance
from teleop_kinematics import ARM_JOINTS, T800ArmKinematics

# A bent elbow keeps both inward and outward corners reachable in the waist frame.
READY = np.array([-.4, .37, 0., -1.65, 0., -.4, -.37, 0., -1.65, 0.])
MARGIN = .01


@dataclass
class Plan:
    samples: np.ndarray
    approach: int
    cycle_ticks: int
    planned_speed_scale: float
    speed_limited: bool
    clearance: float


def _smooth(t):
    return t**3 * (10 - 15*t + 6*t**2)


def _edges(points, t):
    """Interpolate *in Cartesian space*. Stop with zero v and a at each corner."""
    phase = t * (len(points) - 1)
    index = np.minimum(phase.astype(int), len(points) - 2)
    return points[index] + _smooth(phase - index)[:, None] * (points[index + 1] - points[index])


def _curve_phase(t, laps):
    # Meet constant phase speed at a quarter lap, with no restart between laps.
    u = np.minimum(t, laps - t) * 4
    eased = u**3 * (6 - 8*u + 3*u**2) / 4
    return np.where(u >= 1, t, np.where(t < .5, eased, laps - eased))


def _offsets(spec, side, t):
    name = spec.names[side]
    phase = t % 1 if spec.cyclic else t
    if spec.points is not None:
        return _edges(spec.points[:, side], phase)
    if name == "hold":
        return np.zeros((len(t), 3))
    if name in ("square", "triangle", "custom"):
        vertices = spec.outlines[side]
        if name == "square":
            vertices = np.array([[0., 0.], [1., 0.], [1., 1.], [0., 1.]])
        elif name == "triangle":
            vertices = np.array([[0., 0.], [1., 0.], [.5, 1.]])
        vertices = vertices - (vertices.max(axis=0) + vertices.min(axis=0)) / 2
        y, z = _edges(np.vstack([vertices, vertices[0]]), phase).T
    else:
        a = 2 * np.pi * _curve_phase(t, spec.laps)
        if name == "heart":
            y = .5 * np.sin(a)**3
            z = (13*np.cos(a) - 5*np.cos(2*a) - 2*np.cos(3*a) - np.cos(4*a) + 2.5384) / 28.9232
        elif name == "figure8":
            y, z = .5 * np.cos(a), .5 * np.sin(2*a)
        else:
            y, z = .5 * np.cos(a), .5 * np.sin(a)
    return np.column_stack([np.zeros_like(t), y if side else -y, z]) * (spec.sizes_cm[side] / 100)


def _check_cancel(cancel):
    if cancel.is_set():
        raise ValueError("planning cancelled")


class Planner:
    def __init__(self, descriptor, hz):
        if descriptor["joint_names"] != list(ARM_JOINTS["left"] + ARM_JOINTS["right"]):
            raise ValueError("unexpected T800 arm order")
        self.hz = hz
        limits = descriptor["limits"]
        self.lower, self.upper = np.array(limits["lower"]), np.array(limits["upper"])
        self.speed = np.minimum(limits["max_velocity"], np.array(limits["max_delta_per_step"]) * hz)
        self.model = T800ArmKinematics()
        self.checker = ArmClearance()

    def pose(self, q):
        q = np.asarray(q).reshape(2, 5)
        return np.stack([self.model.wrist_jacobians(side, row[None])[0][0]
                         for side, row in zip(("left", "right"), q)])

    def _solve(self, side, seed, offsets, cancel):
        # Use the same seed on each sample. This keeps the two redundant
        # degrees of freedom on a repeatable branch, including lap seams.
        q = np.tile(seed, (len(offsets), 1))
        if not np.any(offsets):
            return q
        origin = self.model.wrist_jacobians(side, seed[None])[0]
        for _ in range(16):
            _check_cancel(cancel)
            xyz, jac = self.model.wrist_jacobians(side, q)
            error = origin + offsets - xyz
            if np.max(abs(error)) < 1e-9:
                return q
            jt = jac.transpose(0, 2, 1)
            step = jt @ np.linalg.solve(jac @ jt + .01**2 * np.eye(3), error[..., None])
            q += step[..., 0]
        raise ValueError(f"{side} wrist IK unreachable or singular")

    def _sample(self, spec, seed, ticks, cancel):
        if ticks * spec.laps > MAX_SECONDS * self.hz:
            raise ValueError(f"path exceeds {MAX_SECONDS} s, reduce size or laps")
        t = np.arange(ticks * spec.laps + 1) / ticks
        path = np.hstack([self._solve(side, seed[i], _offsets(spec, i, t), cancel)
                          for i, side in enumerate(("left", "right"))])
        if (not np.isfinite(path).all() or np.any(path < self.lower) or np.any(path > self.upper)):
            raise ValueError("wrist path exceeds joint limits")
        return path

    def _stretch(self, q):
        # Include the entry and exit from rest. Slow both arms by the worst
        # velocity, acceleration or jerk ratio instead of clipping an angle.
        padded = np.pad(q, ((3, 3), (0, 0)), mode="edge")
        v = np.diff(padded, axis=0) * self.hz
        a = np.diff(v, axis=0) * self.hz
        j = np.diff(a, axis=0) * self.hz
        return max(np.max(abs(v) / (.95 * self.speed)),
                   np.sqrt(np.max(abs(a) / (3 * self.speed))),
                   np.cbrt(np.max(abs(j) / (20 * self.speed))))

    def plan(self, q, body, spec, cancel, *, baseline=None):
        _check_cancel(cancel)
        measured = np.asarray(q, dtype=float).reshape(2, 5)
        start = measured.ravel() if baseline is None else np.asarray(baseline, dtype=float)
        seed = READY.reshape(2, 5).copy() if spec.origin == "ready" else measured.copy()
        for i, name in enumerate(spec.names):
            if name == "hold":
                seed[i] = start.reshape(2, 5)[i]
        # Sample every square corner exactly, also when the other hand draws
        # a smooth curve or a different polygon.
        edges = [len(spec.points) - 1] if spec.points is not None else [
            len(outline) if name == "custom" else {"square": 4, "triangle": 3}.get(name, 1)
            for name, outline in zip(spec.names, spec.outlines)]
        quantum = math.lcm(*edges)

        def align(ticks):
            return math.ceil(ticks / quantum) * quantum

        trial = align(max(3.3 * self.hz, max(edges) * 30))
        path = self._sample(spec, seed, trial, cancel)
        minimum = trial * self._stretch(path)
        # Leave headroom for a faster request. The approach never speeds up.
        normal = max(trial, minimum * 1.35)
        requested = align(normal / spec.speed_scale)
        ticks = max(requested, align(minimum * 1.01))
        for _ in range(5):
            if ticks != trial:
                path = self._sample(spec, seed, ticks, cancel)
            stretch = self._stretch(path)
            if stretch <= 1:
                break
            ticks = align(ticks * stretch * 1.02)
        else:
            raise ValueError("unable to satisfy velocity, acceleration and jerk limits")

        delta = path[0] - start
        distance = abs(delta) / self.speed
        seconds = max(np.max(1.875 * distance / .75), np.sqrt(np.max(5.774 * distance / 3)),
                      np.cbrt(np.max(60 * distance / 20)))
        n = math.ceil(seconds * self.hz)
        if n + len(path) - 1 > MAX_SECONDS * self.hz:
            raise ValueError(f"trajectory including approach exceeds {MAX_SECONDS} s, reduce size or laps")
        u = np.linspace(0., 1., n, endpoint=False)[:, None]
        samples = np.vstack([start + _smooth(u) * delta, path])
        if (not np.isfinite(samples).all() or np.any(samples < self.lower)
                or np.any(samples > self.upper) or self._stretch(samples) > 1.00001):
            raise ValueError("approach exceeds joint or motion limits")

        gap = self.checker.clearance(measured.ravel(), body)
        for i in range(0, len(samples), 512):
            _check_cancel(cancel)
            gaps = self.checker.clearances(samples[i:i+512], body)
            gap = min(gap, float(gaps.min()))
            if gap < MARGIN or not np.isfinite(gaps).all():
                raise ValueError(f"self_collision: arm clearance {gap*1000:.1f} mm")
        return Plan(samples, n, ticks if spec.cyclic else 0, float(normal / ticks), ticks > requested, gap)

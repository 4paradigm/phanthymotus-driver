"""Position-only drawing with the T800 wrist frames and a shared arm clock."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from arm_actions import MAX_SECONDS, SPEED_SCALE
from arm_clearance import ArmClearance
from teleop_kinematics import ARM_JOINTS, T800ArmKinematics

# A bent elbow keeps both inward and outward corners reachable in the waist frame.
READY = np.array([-.4, .37, 0., -1.65, 0., -.4, -.37, 0., -1.65, 0.])
MARGIN = .01
# Engineering budgets for preflighted paths only. They do not describe motor ratings.
IK_SPEED = 1.6
IK_ACCEL = 12.
IK_JERK = 200.
MAX_STEP = .016
CHECK_STEP = .005  # Keep at least the original 100 Hz, 0.5 rad/s clearance resolution.
MAX_SCALE = int(SPEED_SCALE[1])


@dataclass
class Plan:
    samples: np.ndarray
    velocities: np.ndarray
    approach: int
    cycle_ticks: int
    planned_speed_scale: float
    speed_limited: bool
    clearance: float
    peak_speed: float


def _smooth(t):
    return t**3 * (10 - 15*t + 6*t**2)


def _vertices(spec, side):
    """Cartesian offsets of mandatory stops. Smooth curves have no internal stops."""
    if spec.points is not None:
        return spec.points[:, side]
    name = spec.names[side]
    if name == "square":
        vertices = np.array([[0., 0.], [1., 0.], [1., 1.], [0., 1.]])
    elif name == "triangle":
        vertices = np.array([[0., 0.], [1., 0.], [.5, 1.]])
    elif name == "custom":
        vertices = spec.outlines[side]
    else:
        return None
    vertices = vertices - (vertices.max(axis=0) + vertices.min(axis=0)) / 2
    y, z = np.vstack([vertices, vertices[0]]).T
    return np.column_stack([np.zeros_like(y), y if side else -y, z]) * (spec.sizes_cm[side] / 100)


def _edges(points, ramps, durations):
    """Integrate a raised-cosine velocity ramp, optional cruise and mirrored stop."""
    total = sum(durations)
    edge = np.repeat(np.arange(len(durations)), durations)
    t = (np.arange(total) - np.r_[0, np.cumsum(durations)][edge]) / durations[edge]
    r = ramps[edge]
    u = np.minimum(t, 1 - t)
    distance = np.where(u < r, .5 * (u - r / np.pi * np.sin(np.pi * u / r)), u - .5*r)
    phase = distance / (1 - r)
    phase = np.where(t <= .5, phase, 1 - phase)
    offsets = points[edge] + phase[:, None] * (points[edge + 1] - points[edge])
    return np.vstack([offsets, points[-1]])


def _curve(spec, side, ticks):
    name = spec.names[side]
    t = np.arange(ticks * spec.laps + 1) / ticks
    if name == "hold":
        return np.zeros((len(t), 3))
    # Meet constant phase speed at a quarter lap, with no restart between laps.
    u = np.minimum(t, spec.laps - t) * 4
    eased = u**3 * (6 - 8*u + 3*u**2) / 4
    phase = np.where(u >= 1, t, np.where(t < .5, eased, spec.laps - eased))
    a = 2 * np.pi * phase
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


def _stretch(q, hz, speed, acceleration, jerk, velocity=None):
    """Time dilation required to meet the three derivative bounds, including rest."""
    def demand(v):
        a = np.diff(v, axis=0) * hz
        j = np.diff(a, axis=0) * hz
        return max(np.max(abs(v) / (.95 * speed)),
                   np.sqrt(np.max(abs(a)) / acceleration),
                   np.cbrt(np.max(abs(j)) / jerk))

    factor = demand(np.diff(np.pad(q, ((3, 3), (0, 0)), mode="edge"), axis=0) * hz)
    if velocity is not None:
        # Setting the feed-forward to zero at each vertex can increase jerk
        # even when the position differences are within budget.
        factor = max(factor, demand(np.pad(velocity, ((2, 2), (0, 0)), mode="edge")))
    return factor


@dataclass
class _Stroke:
    points: np.ndarray
    ramps: np.ndarray
    intervals: np.ndarray

    def deadlines(self, ticks):
        # Round cumulative deadlines independently for each arm. Every vertex
        # gets a real frame, even for polygons with coprime edge counts.
        return np.rint(np.cumsum(self.intervals) * (ticks / self.intervals.sum())).astype(int)

    def sample(self, ticks):
        return _edges(self.points, self.ramps, np.diff(self.deadlines(ticks), prepend=0))


class Planner:
    def __init__(self, descriptor, hz, acceleration=IK_ACCEL, jerk=IK_JERK):
        if descriptor["joint_names"] != list(ARM_JOINTS["left"] + ARM_JOINTS["right"]):
            raise ValueError("unexpected T800 arm order")
        self.hz = hz
        limits = descriptor["limits"]
        self.lower, self.upper = np.array(limits["lower"]), np.array(limits["upper"])
        self.speed = np.minimum(limits["max_velocity"], np.array(limits["max_delta_per_step"]) * hz)
        self.acceleration, self.jerk = acceleration, jerk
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

    def _timing(self, spec, seed, cancel):
        # Build the reference at the fast end of the dial using the same
        # kinematics on every request. A lower deployment cap cannot move 1x.
        ticks = math.ceil(self.hz * (.6 if spec.points is None else .35))
        strokes = []
        for i, side in enumerate(("left", "right")):
            points = _vertices(spec, i)
            if points is None:
                strokes.append(None)
                trial = 160
                q = self._solve(side, seed[i], _curve(spec, i, trial), cancel)
                factor = _stretch(q, self.hz, IK_SPEED, IK_ACCEL, IK_JERK)
                ticks = max(ticks, math.ceil(trial * factor) + 1)
                continue

            # Estimate ramp time from peak acceleration and jerk of a
            # half-cosine rise to cruise speed. Short edges are all ramp.
            stops = self._solve(side, seed[i], points, cancel)
            cruise = np.max(abs(np.diff(stops, axis=0)), axis=1) / IK_SPEED
            rise = np.pi * max(IK_SPEED / (2 * IK_ACCEL), math.sqrt(IK_SPEED / (2 * IK_JERK)))
            ramps = np.clip(rise / (rise + cruise), .25, .5)
            trial = 96
            offsets = _edges(points, ramps, np.full(len(ramps), trial))
            q = self._solve(side, seed[i], offsets, cancel)
            intervals = []
            for j in range(0, len(q) - 1, trial):
                factor = _stretch(q[j:j+trial+1], self.hz, IK_SPEED, IK_ACCEL, IK_JERK)
                intervals.append(max(12, math.ceil(trial * factor)))
            strokes.append(_Stroke(points, ramps, np.array(intervals)))

        if spec.points is not None:
            # A follow_path row is a pair of simultaneous wrist positions.
            shared = np.maximum(strokes[0].intervals, strokes[1].intervals)
            for stroke in strokes:
                stroke.intervals = shared
        for stroke in strokes:
            if stroke is not None:
                ticks = max(ticks, int(stroke.intervals.sum()))
        return strokes, ticks

    def _sample(self, spec, seed, strokes, ticks, cancel):
        if ticks * spec.laps > MAX_SECONDS * self.hz:
            raise ValueError(f"path exceeds {MAX_SECONDS} s, reduce size or laps")
        arms = []
        for i, side in enumerate(("left", "right")):
            stroke = strokes[i]
            if stroke is None:
                q = self._solve(side, seed[i], _curve(spec, i, ticks), cancel)
            else:
                q = self._solve(side, seed[i], stroke.sample(ticks), cancel)
                if spec.laps > 1:
                    q = np.vstack([np.tile(q[:-1], (spec.laps, 1)), q[-1]])
            arms.append(q)
        path = np.hstack(arms)
        if not np.isfinite(path).all() or np.any(path < self.lower) or np.any(path > self.upper):
            raise ValueError("wrist path exceeds joint limits")
        # Compute feed-forward on the planned clock, independently of OS jitter.
        velocity = np.gradient(path, axis=0) * self.hz
        velocity[[0, -1]] = 0.
        for i, stroke in enumerate(strokes):
            if stroke is not None:
                stops = np.arange(spec.laps)[:, None] * ticks + stroke.deadlines(ticks)
                velocity[stops.ravel(), 5*i:5*i+5] = 0.
        return path, velocity

    def _fit(self, spec, seed, strokes, ticks, cancel, speed, acceleration, jerk):
        for _ in range(6):
            path, velocity = self._sample(spec, seed, strokes, ticks, cancel)
            stretch = _stretch(path, self.hz, speed, acceleration, jerk, velocity)
            if stretch <= 1:
                return ticks, path, velocity
            ticks = math.ceil(ticks * stretch * 1.01)
        raise ValueError("unable to satisfy velocity, acceleration and jerk limits")

    def _clearance(self, measured, samples, body, cancel):
        gap = self.checker.clearance(measured, body)
        for i in range(0, len(samples) - 1, 256):
            _check_cancel(cancel)
            block = samples[i:i+257]
            subdivisions = max(1, math.ceil(np.max(abs(np.diff(block, axis=0))) / CHECK_STEP))
            steps = np.linspace(block[:-1], block[1:], subdivisions, endpoint=False)
            gaps = self.checker.clearances(np.vstack([steps.reshape(-1, 10), block[-1]]), body)
            gap = min(gap, float(gaps.min()))
            if gap < MARGIN or not np.isfinite(gaps).all():
                raise ValueError(f"self_collision: arm clearance {gap*1000:.1f} mm")
        return gap

    def plan(self, q, body, spec, cancel, *, baseline=None):
        _check_cancel(cancel)
        measured = np.asarray(q, dtype=float).reshape(2, 5)
        start = measured.ravel() if baseline is None else np.asarray(baseline, dtype=float)
        seed = READY.reshape(2, 5).copy() if spec.origin == "ready" else measured.copy()
        for i, name in enumerate(spec.names):
            if name == "hold":
                seed[i] = start.reshape(2, 5)[i]

        strokes, estimate = self._timing(spec, seed, cancel)
        # Check the complete fast reference, including joins between edges
        # and laps, before deriving the common time base for every speed.
        fastest, path, velocity = self._fit(spec, seed, strokes, estimate, cancel,
                                            IK_SPEED, IK_ACCEL, IK_JERK)
        normal = fastest * MAX_SCALE
        requested = math.ceil(normal / spec.speed_scale)
        ticks = fastest
        if (requested != fastest or np.any(self.speed < IK_SPEED)
                or self.acceleration < IK_ACCEL or self.jerk < IK_JERK):
            ticks, path, velocity = self._fit(spec, seed, strokes, requested, cancel,
                                              self.speed, self.acceleration, self.jerk)

        # The approach always uses a separate, slower minimum-jerk move.
        delta = path[0] - start
        distance = abs(delta)
        seconds = max(np.max(1.875 * distance / np.minimum(.9*self.speed, 1.)),
                      np.sqrt(np.max(5.774 * distance / min(self.acceleration, 2.5))),
                      np.cbrt(np.max(60 * distance / min(self.jerk, 15.))))
        n = math.ceil(seconds * self.hz)
        if n + len(path) - 1 > MAX_SECONDS * self.hz:
            raise ValueError(f"trajectory including approach exceeds {MAX_SECONDS} s, reduce size or laps")
        u = np.linspace(0., 1., n, endpoint=False)[:, None]
        samples = np.vstack([start + _smooth(u) * delta, path])
        if n:
            approach_velocity = np.gradient(samples[:n+1], axis=0)[:-1] * self.hz
            approach_velocity[0] = 0.
            velocity = np.vstack([approach_velocity, velocity])
        if (not np.isfinite(samples).all() or np.any(samples < self.lower)
                or np.any(samples > self.upper)
                or _stretch(samples, self.hz, self.speed, self.acceleration, self.jerk, velocity) > 1):
            raise ValueError("approach exceeds joint or motion limits")

        gap = self._clearance(measured.ravel(), samples, body, cancel)
        peak = float(np.max(abs(np.diff(samples, axis=0))) * self.hz)
        return Plan(samples, velocity, n, ticks if spec.cyclic else 0, normal / ticks,
                    ticks > requested, gap, peak)

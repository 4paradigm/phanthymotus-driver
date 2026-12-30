"""One clock for two G1-23 hands. Coordinates are in the torso frame."""
from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

from .collision import CollisionChecker
from .kinematics import KinematicTree
from .qp_solver import TaskTarget, WholeBodyQPSolver


PARTS = ("arm_l", "arm_r")
READY = np.array([-.50, .97, 0., 0., 0., -.50, -.97, 0., 0., 0.])
SHAPES = ("circle", "square", "triangle", "heart", "figure8", "custom")
SIZE_CM = (2, 30)
SPEED_SCALE = (.5, 2.)
COMPACT_CM = 10
MAX_SECONDS = 100
MARGIN = .02
DRAW_PERIOD = 3.3  # Target seconds per lap. Retime both arms together to respect limits.
RAMP_SECONDS = 1.
WRISTS = ("left_wrist_roll_rubber_hand", "right_wrist_roll_rubber_hand")


def _with_hand_frames(xml):
    """Use each fixed rubber hand's URDF mass centre as a tracking point.

    Only the local solver gets these fixed children. The external descriptor,
    wrist frames and motor order stay unchanged. This also gives the mesh-only
    hands a wrist-to-centre segment for the #558 collision model.
    """
    root = ET.fromstring(xml)
    for wrist in WRISTS:
        origin = root.find(f"./link[@name='{wrist}']/inertial/origin")
        tip = wrist + "_center"
        ET.SubElement(root, "link", name=tip)
        joint = ET.SubElement(root, "joint", name=tip + "_joint", type="fixed")
        ET.SubElement(joint, "parent", link=wrist)
        ET.SubElement(joint, "child", link=tip)
        ET.SubElement(joint, "origin", xyz=origin.attrib["xyz"])
    return ET.tostring(root, encoding="unicode")


@dataclass
class MotionRequest:
    offsets: np.ndarray
    cyclic: bool
    laps: int
    start: np.ndarray | None
    speed_scale: float
    sizes_cm: tuple[float, float] | None = None


@dataclass
class Plan:
    samples: np.ndarray
    approach: int
    laps: int
    clearance: float
    cycle_ticks: int = 0
    planned_speed_scale: float = 1.
    speed_limited: bool = False


def _draw_start(names, sizes_cm):
    if max(sizes_cm) <= COMPACT_CM:
        return READY
    # In torso coordinates the old outer points are only 27 cm from
    # the midline. At 30 cm, start ~40 cm out, lower for shapes that
    # start on their bottom edge. Mirror shoulder roll/yaw for the right.
    def outer(name):
        if name in ("custom", "triangle"):
            return [-.12, .93, 0., .70, 0.]
        if name == "square":
            return [-.12, .93, 0., .65, 0.]
        return [-.32, 1.16, .20, .58, 0.]

    wide = np.array([outer(names[0]), outer(names[1])])
    wide[1, 1:3] *= -1
    blend = np.maximum(0., np.asarray(sizes_cm) - COMPACT_CM) / (SIZE_CM[1] - COMPACT_CM)
    return READY + np.repeat(blend, 5) * (wide.ravel() - READY)


def _points(raw, field, rows, cols, low, high):
    # Canvas text inputs sometimes encode the whole array once. Never eval.
    if isinstance(raw, str):
        if len(raw) > 4096:
            raise ValueError(f"{field} too long")
        raw = json.loads(raw)
    if not isinstance(raw, list) or not rows[0] <= len(raw) <= rows[1]:
        raise ValueError(f"{field} needs {rows[0]}..{rows[1]} rows")
    if any(not isinstance(row, list) or len(row) != cols or
           any(type(v) not in (int, float) or not low <= v <= high for v in row) for row in raw):
        raise ValueError(f"each {field} row needs {cols} finite numbers in [{low}, {high}]")
    return np.array(raw, dtype=float)


def _outline(raw, count):
    """Fit the longer dimension to size_cm, keeping aspect and vertex order."""
    points = _points(raw, "outline", (3, 16), 2, 0, 1)
    if np.array_equal(points[0], points[-1]):
        points = points[:-1]
    points -= points.min(axis=0)
    span = points.max()
    if span < 1e-6 or np.linalg.matrix_rank(points - points[0]) < 2:
        raise ValueError("outline needs at least three non-collinear vertices")
    points /= span
    # Start near the outer lower corner of the drawing box. Round the
    # arc-length allocation while keeping at least one knot for every edge.
    points = np.roll(points, -np.argmin(np.linalg.norm(points, axis=1)), axis=0)
    closed = np.vstack((points, points[0]))
    lengths = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    if np.any(lengths < 1e-6):
        raise ValueError("remove repeated adjacent outline vertices")
    distance = np.r_[0., np.cumsum(lengths)]
    indices = np.arange(len(closed)) + np.rint((count - len(points)) * distance / distance[-1])
    knots = np.column_stack([np.interp(np.arange(count), indices, axis) for axis in closed.T])
    extent = np.ptp(points, axis=0)
    return _fit_extent(knots, extent, extent / 2)


def _fit_extent(knots, extent, centre=None):
    # Measure the rounded contour before IK. Limit compensation for sharp
    # vertices and run all joint/collision checks on the compensated path.
    smooth = _sample(knots, np.arange(0., len(knots), .125))
    gain = np.minimum(extent / np.ptp(smooth, axis=0), 1.2)
    middle = (smooth.max(axis=0) + smooth.min(axis=0)) / 2
    return ((knots - middle) * gain + (middle if centre is None else centre)).T


def _shape(name, side, count, outline=None):
    # Positive horizontal offsets move inwards for either hand.
    if name != "custom" and outline is not None and outline != "":
        raise ValueError("use custom for the hand with an outline")
    t = np.arange(count) / count
    a = 2 * np.pi * t
    if name == "custom":
        y, z = _outline(outline, count)
    elif name == "circle":
        # Compensate the fundamental attenuation of the quintic B-spline.
        gain = (66 + 52 * np.cos(a[1]) + 2 * np.cos(a[2])) / 120
        y, z = .5 * (1 - np.cos(a)) / gain, .5 * np.sin(a) / gain
    elif name == "figure8":
        y, z = .5 * (1 - np.cos(a)), .5 * np.sin(2 * a)
    elif name == "heart":
        b = a + np.pi / 2
        y = .5 * (1 - np.sin(b)**3)
        z = (13*np.cos(b) - 5*np.cos(2*b) - 2*np.cos(3*b) - np.cos(4*b) - 4) / 30
    elif name in ("square", "triangle"):
        vertices = ([(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)] if name == "square"
                    else [(0, 0), (1, 0), (.5, 1), (0, 0)])
        u = np.linspace(0., 1., len(vertices))
        y, z = (np.interp(t, u, v) for v in zip(*vertices))
    else:
        raise ValueError(f"unknown shape {name!r}")
    if name in ("triangle", "heart", "figure8"):
        y, z = _fit_extent(np.column_stack((y, z)), 1.)
    return np.column_stack((np.zeros_like(y), side * y, z))


def _waypoints(raw):
    points = _points(raw, "points_cm", (2, 25), 6, -15, 15).reshape(-1, 2, 3) / 100
    if np.any(points[0]) or np.any(np.linalg.norm(points, axis=2) > .15):
        raise ValueError("start at six zeros, keep each hand within 15 cm of its origin")
    distances = np.linalg.norm(np.diff(points, axis=0), axis=2).max(axis=1)
    steps = np.ceil(distances / .015).astype(int)
    if not np.all(steps) or steps.sum() > 60:
        raise ValueError("remove repeated points or shorten the path")
    knots = np.concatenate([np.linspace(a, b, n, endpoint=False)
                            for a, b, n in zip(points, points[1:], steps)])
    cyclic = not np.any(points[-1])
    if cyclic and len(knots) < 4:
        # Even a short out-and-back needs enough samples to round its turns.
        knots = np.stack((knots, (knots + np.roll(knots, -1, axis=0)) / 2), axis=1).reshape(-1, 2, 3)
    return (knots if cyclic else np.vstack((knots, points[-1:]))), cyclic


def request(action, args):
    """Validate the complete request before claiming a job or issuing output."""
    keys = {"draw": {"left", "right", "left_outline", "right_outline", "size_cm", "left_size_cm", "right_size_cm"},
            "follow_path": {"points_cm", "origin"}}
    unexpected = set(args) - keys[action] - {
        "laps", "speed_scale", "preview", "_tool_name", "_trace_id", "instance_id", "concurrent"}
    if "_trace_id" not in args and (args.get("instance_id") or args.get("_tool_name") == "arm_servo"):
        # Actuator clicks may omit instance_id and include hidden selects.
        # Ignore fields for other actions without changing bindings or gear.
        unexpected -= keys["draw"] | keys["follow_path"] | {"input_topic"}
    if unexpected or type(args.get("preview", False)) is not bool:
        raise ValueError("unexpected arguments or non-boolean preview")
    laps = args.get("laps", 3 if action == "draw" else 1)
    if type(laps) is not int or not 1 <= laps <= 5:
        raise ValueError("laps must be an integer from 1 to 5")
    scale = args.get("speed_scale", 1.)
    if type(scale) not in (int, float) or not SPEED_SCALE[0] <= scale <= SPEED_SCALE[1]:
        raise ValueError(f"speed_scale must be {SPEED_SCALE[0]}..{SPEED_SCALE[1]}")
    if action == "draw":
        size = args.get("size_cm", 8)
        sizes = args.get("left_size_cm", size), args.get("right_size_cm", size)
        for field, value in zip(("size_cm", "left_size_cm", "right_size_cm"), (size, *sizes)):
            if type(value) not in (int, float) or not SIZE_CM[0] <= value <= SIZE_CM[1]:
                raise ValueError(f"{field} must be {SIZE_CM[0]}..{SIZE_CM[1]}")
        names = args.get("left", "circle"), args.get("right", "square")
        count = 12 if all(n in ("circle", "square") for n in names) else 24
        left = _shape(names[0], -1, count, args.get("left_outline"))
        right = _shape(names[1], 1, count, args.get("right_outline"))
        offsets = np.stack((left * (sizes[0] / 100), right * (sizes[1] / 100)), axis=1)
        return MotionRequest(offsets, True, laps, _draw_start(names, sizes), scale, sizes)
    points, cyclic = _waypoints(args.get("points_cm"))
    origin = args.get("origin", "current")
    if origin not in ("current", "ready") or (not cyclic and laps != 1):
        raise ValueError("use current/ready origin and only repeat closed paths")
    return MotionRequest(points, cyclic, laps, READY if origin == "ready" else None, scale)


def _spline(knots, cyclic, laps, ticks, ramp):
    """C4 quintic B-spline. Ease only at the two ends of the entire job."""
    if not cyclic:
        knots = np.pad(knots, ((4, 4), (0, 0)), mode="edge")
    total = ticks * laps
    ramp = min(total, ramp)
    time = np.arange(total + ramp + 1, dtype=float) - ramp / 2
    u = np.arange(ramp) / ramp
    # Integral of quintic smoothstep. No restarts at corners or lap seams.
    time[:ramp] = ramp * u**4 * (2.5 - 3*u + u**2)
    time[-ramp:] = total - time[:ramp][::-1]
    n = len(knots)
    phase = time * n / ticks if cyclic else 2 + time * (n - 5) / ticks
    return _sample(knots, phase)


def _sample(knots, phase):
    n = len(knots)
    center = np.floor(phase).astype(int)
    samples = np.zeros((len(phase), knots.shape[1]))
    for offset in range(-2, 4):
        index = center + offset
        x = 3 - abs(phase - index)
        weight = (x**5 - 6*np.maximum(x-1, 0)**5 + 15*np.maximum(x-2, 0)**5) / 120
        samples += knots[index % n] * weight[:, None]
    return samples


class Planner:
    def __init__(self, xml, descriptor):
        self.tree = KinematicTree(_with_hand_frames(xml), descriptor)
        if (list(self.tree.act_joint_names) != descriptor["joint_names"]
                or self.tree.dof != 10 or set(self.tree.parts) != set(PARTS)):
            raise ValueError("standalone IK requires the G1-23 dual-arm descriptor")
        self.hz = descriptor["rate"]["expected_hz"]
        self.step = np.array(descriptor["limits"]["max_delta_per_step"])
        self.checker = CollisionChecker(self.tree, margin_m=MARGIN, enabled=True)
        if self.hz != 30 or not self.checker.check_pairs:
            raise ValueError("expected G1 30 Hz and active self-collision model")
        self.solver = WholeBodyQPSolver(self.tree, self.checker, posture_weight=0.)

    def pose(self, q, obs, *, wrists=False):
        fk = self.tree.forward_kinematics(q, obs)
        torso = fk["torso_link"]
        tips = np.array([fk[k][:3, 3] for k in WRISTS] if wrists else
                        [self.tree.part_pose(k, fk)[0] for k in PARTS])
        return (tips - torso[:3, 3]) @ torso[:3, :3]

    def clearance(self, q, obs, *, margin_only=False):
        fk = self.tree.forward_kinematics(q, obs)
        # Playback needs the same hard margin but not the additional nearby
        # pairs and normals used to steer the QP. Outside the search window
        # evaluate() may return its threshold as a lower bound on clearance.
        gap = self.checker.evaluate(fk, activation_dist_m=0. if margin_only else .08)[1]
        if not math.isfinite(gap):
            raise ValueError("invalid collision model clearance")
        return gap

    def _solve(self, start, obs, offsets, cyclic, cancelled):
        fk = self.tree.forward_kinematics(start, obs)
        origins = np.array([self.tree.part_pose(k, fk)[0] for k in PARTS])
        # A custom contour need not touch the corner of its bounding box.
        # Solve its actual first point and close the loop on that solution.
        knots = []
        q = start
        for i, offset in enumerate(offsets):
            if cancelled.is_set():
                raise ValueError("planning cancelled")
            if i == 0 and np.max(abs(offset)) < 1e-10:
                knots.append(q)
                continue
            if cyclic and i:
                q = q + (knots[0] - q) / (len(offsets) - i + 1)
            goals = origins + offset @ fk["torso_link"][:3, :3].T
            tasks = [TaskTarget(part=k, mode="pose", position=goal) for k, goal in zip(PARTS, goals)]
            for _ in range(24):
                step = self.solver.step(q, tasks, dt=.12, q_obs=obs)
                if not step.feasible or not np.isfinite(step.q_next).all():
                    raise ValueError(f"dual-arm IK infeasible at point {i}")
                q = step.q_next
                actual = self.tree.forward_kinematics(q, obs)
                err = [np.linalg.norm(self.tree.part_pose(k, actual)[0] - goal)
                       for k, goal in zip(PARTS, goals)]
                if max(err) <= .0003:
                    break
            else:
                raise ValueError(f"{PARTS[np.argmax(err)]} point {i} residual {max(err)*1000:.2f} mm")
            knots.append(q)
        return np.asarray(knots)

    def _timed(self, knots, cyclic, laps, ticks):
        # Increase duration rather than clipping one arm or dropping a waypoint.
        v = np.minimum(.44 * self.tree.act_max_vel, self.step * self.hz)
        for _ in range(8):
            if ticks * laps > MAX_SECONDS * self.hz:
                break
            q = _spline(knots, cyclic, laps, ticks, round(RAMP_SECONDS * self.hz))
            velocity = np.diff(q, axis=0) * self.hz
            acceleration = np.diff(velocity, axis=0) * self.hz
            jerk = np.diff(acceleration, axis=0) * self.hz
            # Keep the #558 speed and acceleration caps. Also allow at
            # least 0.25 s to change acceleration by its full magnitude.
            factor = max(np.max(abs(velocity) / v),
                         np.sqrt(np.max(abs(acceleration) / (2*v))),
                         np.cbrt(np.max(abs(jerk) / (8*v))))
            if factor <= 1:
                return q, ticks
            ticks = math.ceil(ticks * factor * 1.01)
        raise ValueError(f"path cannot fit within {MAX_SECONDS} s at safe speeds, reduce size or laps")

    def _playback(self, knots, spec):
        # Apply the multiplier to the feasible 1x trajectory. Scaling just
        # the 3.3 s seed would make even half speed ineffective on long paths.
        seed = math.ceil(self.hz * (DRAW_PERIOD if spec.cyclic else RAMP_SECONDS))
        body, ticks = self._timed(knots, spec.cyclic, spec.laps, seed)
        # Keep the old small-gesture timing. Budget one extra second per cm
        # beyond 10 cm at 1x, leaving headroom for faster large drawings.
        extra_cm = max(0., max(spec.sizes_cm) - COMPACT_CM) if spec.sizes_cm else 0.
        normal = max(ticks, seed + math.ceil(self.hz * extra_cm))
        requested = math.ceil(normal / spec.speed_scale)
        # A path already retimed by the joint limits cannot be sped past
        # those limits. Short paths may run faster than the original seed.
        target = max(requested, ticks) if ticks > seed else requested
        if target != ticks:
            scaled, fitted = self._timed(knots, spec.cyclic, spec.laps, target)
            if target > ticks or fitted < ticks:
                body, ticks = scaled, fitted
        return body, ticks, normal / ticks, ticks > requested

    def plan(self, measured, baseline, obs, spec, cancelled):
        start = spec.start if spec.start is not None else np.asarray(measured)
        if self.clearance(start, obs) < MARGIN:
            raise ValueError("self_collision margin at start, check arm clearance and requested origin")
        knots = self._solve(start, obs, spec.offsets, spec.cyclic, cancelled)
        body, ticks, scale, limited = self._playback(knots, spec)
        # Minimum-jerk move from the held command to the actual rounded start.
        delta = body[0] - baseline
        speed = np.minimum(.30 * self.tree.act_max_vel, self.step * self.hz)
        seconds = max(np.max(1.875 * abs(delta) / speed),
                      np.sqrt(np.max(5.774 * abs(delta) / (2 * speed))),
                      np.cbrt(np.max(60 * abs(delta) / (8 * speed))))
        n = math.ceil(seconds * self.hz)
        t = np.linspace(0., 1., n, endpoint=False)[:, None]
        approach = baseline + (t**3 * (10 - 15*t + 6*t**2)) * delta
        path = np.vstack((approach, body))
        if len(path) > MAX_SECONDS * self.hz:
            raise ValueError(f"trajectory including approach exceeds {MAX_SECONDS} s, reduce size or laps")
        if (not np.isfinite(path).all() or np.any(path < self.tree.act_lower) or np.any(path > self.tree.act_upper)
                or np.any(abs(np.diff(path, axis=0)) > self.step)):
            raise ValueError("trajectory exceeds joint limits")
        # As in #558, a parked shoulder inside the model margin may only
        # recover monotonically. The entire gesture requires full clearance.
        floor = min(MARGIN, self.clearance(np.asarray(measured), obs))
        clearance = math.inf
        previous = None
        stride = max(.005, min(.05, .5*MARGIN/max(.25, self.tree.max_reach_m)))
        for i, sample in enumerate(path):
            if cancelled.is_set():
                raise ValueError("planning cancelled")
            if (i not in (0, n, len(path)-1) and np.max(abs(sample-previous)) < stride):
                continue
            gap = self.clearance(sample, obs)
            if i >= n:
                clearance = min(clearance, gap)
            if not math.isfinite(gap) or gap < (MARGIN if i >= n else floor - .0001):
                raise ValueError(f"self_collision at frame {i}, clearance {gap*1000:.1f} mm")
            floor = min(MARGIN, max(floor, gap))
            previous = sample
        return Plan(path, n, spec.laps, clearance, ticks if spec.cyclic else 0, scale, limited)

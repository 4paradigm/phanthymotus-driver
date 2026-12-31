"""Offline only. Solve and check the full path before ranking a grasp."""

from dataclasses import asdict

import numpy as np

from .candidates import OPEN_LIMIT, propose
from .collision import check_path
from .kinematics import (
    HIGH,
    HOME,
    LOW,
    SPEED,
    TCP,
    batch_fk,
    fk,
    quaternion,
    solve_pose,
    tip,
)
from .scene import estimate


class Rejected(Exception):
    def __init__(self, reason, phase, **details):
        self.details = dict(reason=reason, phase=phase, **details)


def _solve(point, attitude, seed, phase):
    q = solve_pose(point, attitude, seed, iterations=15)
    if q is None:
        raise Rejected("IK_UNREACHABLE", phase, at_mm=point)
    if max(abs(q - seed)) > 0.22:
        raise Rejected("IK_BRANCH_JUMP", phase, at_mm=point)
    if min(abs(q[4]), abs(seed[4])) < np.radians(1) or q[4] * seed[4] < 0:
        raise Rejected("WRIST_SINGULARITY", phase, at_mm=point)
    return q


def _line(q, start, end, rotation, phase):
    steps = int(np.ceil(np.linalg.norm(end - start) / 5))
    keys = [q]
    for point in np.linspace(start, end, steps + 1)[1:]:
        q = _solve(point, rotation, q, phase)
        keys.append(q)
    return np.array(keys)


def _pregrasp(grasp, home):
    radial = np.arctan2(*grasp.pre[1::-1])
    posture = [95, -35, 0, -42, 0] if grasp.rotation[2, 2] > -0.9 else [95, -60, 0, 58, 0]
    seeds = (np.r_[radial, np.radians(posture)], home)
    for seed in seeds:
        q = solve_pose(grasp.pre, grasp.rotation, seed)
        if q is not None:
            return q
    raise Rejected("IK_UNREACHABLE", "transit", at_mm=grasp.pre)


def _trajectory(grasp, home, lift, width, opening):
    if grasp.opening > opening[1] or grasp.width < opening[0]:
        raise Rejected("WIDTH_EXCEEDED", "open")
    pre = _pregrasp(grasp, home)
    approach = _line(pre, grasp.pre, grasp.point, grasp.rotation, "approach")
    rise = _line(approach[-1], grasp.point, grasp.point + [0, 0, lift], grasp.rotation, "lift")
    # Visualise joint-space travel with sufficient intermediate poses. All
    # intervals, including those between these knots, are checked separately.
    n = max(2, int(np.ceil(max(abs(pre - home)) / 0.035)) + 1)
    reach = np.linspace(home, pre, n)
    return {
        "open": np.array([np.r_[home, width], np.r_[home, grasp.opening]]),
        "transit": np.column_stack((reach, np.full(n, grasp.opening))),
        "approach": np.column_stack((approach, np.full(len(approach), grasp.opening))),
        "close": np.array([np.r_[approach[-1], w] for w in (grasp.opening, grasp.width)]),
        "lift": np.column_stack((rise, np.full(len(rise), grasp.width))),
    }


def _assess(scene, grasp, home, lift, width, opening, low, high):
    stages = _trajectory(grasp, home, lift, width, opening)
    checks = {}
    for phase, states in stages.items():
        if (states[:, :6] < low).any() or (states[:, :6] > high).any():
            raise Rejected("JOINT_LIMIT", phase)
        ok, report = check_path(scene, grasp.rotation, states, phase)
        if not ok:
            loc = report["segment"]
            i = int(loc)
            at = states[i] + (loc - i) * (states[i + 1] - states[i])
            raise Rejected(**report, at_mm=tip(*fk(at[:6])), joints_rad=at[:6], width_mm=at[6])
        checks[phase] = report
    nearest = min(checks.values(), key=lambda c: c["gap_mm"])
    joints = np.vstack(list(stages.values()))[:, :6]
    length = np.linalg.norm(np.diff(joints, axis=0), axis=1).sum()
    room = np.minimum(joints - low, high - joints).min()
    score = 0.2 * min(10, nearest["gap_mm"]) + room - 0.35 * length
    return stages, {
        "score": score,
        "closest": nearest,
        "checks": checks,
        "joint_margin_rad": room,
        "joint_travel_rad": length,
    }


def _timeline(stages):
    path, t = [], 0.0
    for phase, states in stages.items():
        p, r = batch_fk(states[:, :6])
        tcp = p[:, -1] + r[:, -1] @ TCP
        for i, state in enumerate(states):
            if i:
                # Joint-linear intervals. Display timing only, not a controller profile.
                delta = np.abs(state - states[i - 1])
                t += max(
                    np.max(delta[:6] / np.minimum(SPEED, 0.85)),
                    delta[6] / 65,
                    np.linalg.norm(tcp[i] - tcp[i - 1]) / 125,
                    0.015,
                )
            elif path:
                continue
            path.append(
                {
                    "t_s": t,
                    "phase": phase,
                    "joints_rad": state[:6],
                    "width_mm": state[6],
                    "tcp_mm": tcp[i],
                    "quaternion_xyzw": quaternion(r[i, -1]),
                }
            )
    return path


def preview(
    frame, *, home=HOME, lift_mm=72.0, initial_width=0.0, opening=(0.0, OPEN_LIMIT), joint_limits=None
):
    """Return the preview, including every rejected candidate. No dispatch."""
    scene = estimate(frame)
    home = np.asarray(home, float)
    if not 0 <= opening[0] <= initial_width <= opening[1] <= OPEN_LIMIT:
        raise ValueError("Invalid opening or feedback")
    low, high = LOW, HIGH
    if joint_limits is not None:
        limits = np.asarray(joint_limits, float)
        if limits.shape != (6, 2) or not np.isfinite(limits).all():
            raise ValueError("Invalid joint limits")
        low, high = np.maximum(LOW, limits[:, 0]), np.minimum(HIGH, limits[:, 1])
    if home.shape != (6,) or not np.isfinite(home).all() or (home < LOW).any() or (home > HIGH).any():
        raise ValueError("Invalid starting joints in radians")
    if not 1 <= lift_mm <= 200:
        raise ValueError("Expected lift in [1, 200] mm")
    candidates, paths = [], {}
    for index, grasp in enumerate(propose(scene)):
        item = dict(index=index, **grasp.describe())
        try:
            stages, metrics = _assess(scene, grasp, home, lift_mm, initial_width, opening, low, high)
            paths[index] = stages
            item.update(feasible=True, ik_path_found=True, **metrics)
        except Rejected as exc:
            # Collision checks run only after solving the entire trajectory.
            ik = "segment" in exc.details if exc.details["reason"] != "WIDTH_EXCEEDED" else None
            item.update(feasible=False, ik_path_found=ik, **exc.details)
        candidates.append(item)
    result = {
        "executable": False,
        "executed": False,
        "frame": "base_link",
        "scene": asdict(scene),
        "lift_mm": lift_mm,
        "home_rad": home,
        "candidates": candidates,
        "ranked": sorted(paths, key=lambda i: candidates[i]["score"], reverse=True),
        "selected": None,
        "path": [],
    }
    if not paths:
        return dict(result, state="NO_FEASIBLE_PATH")
    winner = result["ranked"][0]
    path = _timeline(paths[winner])
    # Convert the local fractional segment into a timestamp for the replay.
    closest = candidates[winner]["closest"]
    offset = next(i for i, knot in enumerate(path[1:]) if knot["phase"] == closest["phase"])
    closest["t_s"] = float(
        np.interp(offset + closest["segment"], np.arange(len(path)), [k["t_s"] for k in path])
    )
    return dict(result, state="PREVIEW", selected=winner, path=path)

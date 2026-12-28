"""Plan recovery from verified feedback; never issue actuator commands here."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from numbers import Real


@dataclass(frozen=True)
class RetractStep:
    action: str
    q: tuple[float, ...]


@dataclass(frozen=True)
class RetractPlan:
    """Empty steps mean hold still. Only open_gripper permits a release."""

    steps: tuple[RetractStep, ...]
    manual_unload_required: bool
    reason: str = ""


def _pose(q, size=None):
    values = tuple(q)
    if not values or (size is not None and len(values) != size) or not all(
        isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x) for x in values
    ):
        raise ValueError("expected a finite joint vector of consistent size")
    return tuple(map(float, values))


def _delta(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def _vertical(guard, hover, lower):
    """Check the actual interpolated TCP path, not just its endpoints."""
    import numpy as np

    link = guard.tcp_links[guard.held_object.arm]
    start = guard.fk(hover)[link]
    z = start[2, 3]
    count = max(2, math.ceil(_delta(hover, lower) / 0.05))
    for q in np.linspace(hover, lower, count + 1)[1:]:
        tcp = guard.fk(q)[link]
        if not (tcp[2, 3] <= z and np.isfinite(tcp).all()
                and np.linalg.norm(tcp[:2, 3] - start[:2, 3]) <= 0.001
                and np.allclose(tcp[:3, :3], start[:3, :3], atol=1e-4)):
            return False
        z = tcp[2, 3]
    return z < start[2, 3]


def _after_release(guard, lower):
    """Place the payload in a private scene before checking the unloaded path."""
    from copy import copy

    from .collision_guard import ContactableObject

    held = guard.held_object
    tcp = guard.fk(lower)[guard.tcp_links[held.arm]]
    center = tcp[:3, 3] + tcp[:3, :3] @ held.offset_in_tcp
    half_extents = abs(tcp[:3, :3] @ held.half_axis(guard.held_axis_in_tcp)) + held.radius
    placed = ContactableObject("released_payload", center, half_extents)
    scene = copy(guard)
    scene.set_holding(None)
    scene.set_contactable((*guard.contactable, placed))
    return scene


class SafeBreadcrumbRetractor:
    """Bounded reverse route. Caller serializes recording and planning."""

    def __init__(self, max_points=256, min_delta_rad=0.035):
        if max_points < 1 or not math.isfinite(min_delta_rad) or min_delta_rad < 0:
            raise ValueError("invalid breadcrumb capacity or spacing")
        self._history = deque(maxlen=max_points)
        self._min_delta = min_delta_rad

    def __len__(self):
        return len(self._history)

    def clear(self):
        self._history.clear()

    def record(self, q, holding=False):
        """Record fresh measured poses from admitted steps, never requested targets. Recheck before replay."""
        if not isinstance(holding, bool):
            raise ValueError("holding must be boolean")
        pose = _pose(q, len(self._history[-1][0]) if self._history else None)
        if self._history:
            previous, loaded = self._history[-1]
            if loaded == holding and _delta(pose, previous) < self._min_delta:
                return
        self._history.append((pose, holding))

    def plan_retract(self, current_q, holding, collision_guard, safe_home,
                     low_table_release_pose_fn=None) -> RetractPlan:
        """Plan all legs or return no motion. Recheck feedback before execution.

        Only a trusted calibrated callback may certify a supported low-table
        release: given a hover q it returns the lowered q, or None outside the
        safe zone. A collision-free pose alone does not establish support.
        """
        def clear(a, b, loaded, scene=collision_guard):
            result = scene.check_trajectory((a, b), holding=loaded)
            if result.kind == "dynamic_intrusion":
                raise ValueError("dynamic intrusion: hold")
            return result.safe is True and result.kind == "safe"

        try:
            if holding is not (collision_guard.held_object is not None):
                return RetractPlan((), True, "unverified payload state")
            current = _pose(current_q)
            home = _pose(safe_home, len(current))
            route = [current]
            for q, _ in reversed(self._history):
                if route[-1] == home:
                    break
                if q != route[-1]:
                    if not clear(route[-1], q, holding):
                        break
                    route.append(q)

            if holding and low_table_release_pose_fn is not None:
                for i, hover in enumerate(route):
                    candidate = low_table_release_pose_fn(hover)
                    if candidate is None:
                        continue
                    lower = _pose(candidate, len(current))
                    if not clear(hover, lower, True) or not _vertical(collision_guard, hover, lower):
                        continue
                    scene = _after_release(collision_guard, lower)
                    if clear(lower, hover, False, scene) and clear(hover, home, False, scene):
                        steps = [RetractStep("move", q) for q in route[1:i + 1]]
                        steps.extend((RetractStep("lower_to_release", lower),
                                      RetractStep("open_gripper", lower),
                                      RetractStep("lift", hover),
                                      RetractStep("move_to_safe_home", home)))
                        return RetractPlan(tuple(steps), False)

            # Never return a partial route. Skip stale history only via a
            # checked shortcut; keep the gripper closed all the way home.
            for i in reversed(range(len(route))):
                if clear(route[i], home, holding):
                    steps = [RetractStep("move", q) for q in route[1:i + 1] if q != home]
                    steps.append(RetractStep("move_to_safe_home", home))
                    return RetractPlan(tuple(steps), holding)
            return RetractPlan((), holding, "no verified route to safe home")
        except Exception as exc:
            return RetractPlan((), holding is not False, f"recovery unavailable: {exc}")

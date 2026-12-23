"""Offline DACH arm IK and geometric planning in base_Link, SI units."""
from copy import copy
from dataclasses import dataclass
import math

import numpy as np

from common.control.collision_guard import ContactableObject, HeldObjectSpec
from safety_model import DachFK


@dataclass(frozen=True)
class IKResult:
    success: bool
    q: tuple
    pos_error_m: float
    rot_error_rad: float
    reason: str


def _side(arm):
    if arm not in ("left", "right"):
        raise ValueError("arm must be left or right")
    return 1 if arm == "left" else -1


def _array(value, shape):
    a = np.asarray(value)
    if a.shape != shape or a.dtype.kind not in "iuf" or not np.isfinite(a).all():
        raise ValueError(f"Expected finite numeric array of shape {shape}")
    return a.astype(float, copy=False)


def compute_adaptive_side_grasp_rot(target_xy_m, arm="left"):
    """Orient TCP -Z from the neutral shoulder roll pivot, X up, jaws along Y."""
    x, y = _array(target_xy_m, (2,))
    yaw = math.atan2(y - _side(arm) * .16758, x)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[0., -s, -c], [0., c, -s], [1., 0., 0.]])


def _rotation_vector(r):
    """SO(3) logarithm in base coordinates, including a half-turn."""
    axis = np.array([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]])
    norm = np.linalg.norm(axis)
    angle = math.atan2(norm, r.trace() - 1.)
    if norm > 1e-8:
        return axis * (angle / norm)
    if angle < 1e-7:
        return axis * .5
    # At pi the antisymmetric part vanishes; R + I = 2*u*u.T.
    u = (r + np.eye(3))[:, r.diagonal().argmax()]
    return u * (math.copysign(angle, u @ axis) / np.linalg.norm(u))


def solve_tcp_ik(arm, target_pos_m, target_rot, q_seed, *, fk=None, collision_guard=None,
                 holding=None, pos_tol_m=.004, rot_tol_rad=.03, max_iters=80):
    """Project only the active arm. Check endpoints here; planners must sweep edges."""
    sign = _side(arm)
    active = slice(0, 7) if sign == 1 else slice(7, 14)
    pos, rot = _array(target_pos_m, (3,)), _array(target_rot, (3, 3))
    seed = _array(q_seed, (16,))
    if not np.allclose(rot.T @ rot, np.eye(3), atol=1e-7, rtol=0) or np.linalg.det(rot) < 0:
        raise ValueError("Expected a proper rotation matrix")
    if (type(max_iters) is not int or max_iters < 1 or
            any(type(t) not in (int, float) or not math.isfinite(t) or t <= 0
                for t in (pos_tol_m, rot_tol_rad))):
        raise ValueError("Invalid IK tolerance or iteration budget")
    if fk is None:
        fk = collision_guard.fk if collision_guard is not None else DachFK()
    lo, hi = fk.ik_lower, fk.ik_upper
    if ((seed < lo) | (seed > hi)).any():
        raise ValueError("Seed violates joint limits")
    links = [child for _, child, i, _ in fk.frames if i is not None and active.start <= i < active.stop]
    skew = fk.skew[active]
    axes = skew[:, [2, 0, 1], [1, 2, 0]]
    # Distinct elbow and shoulder swivel starts avoid straight-arm singularities.
    starts = [seed[active], [.3, .14*sign, 0, -1.8, .1*sign, 0, 0],
              [.1, .7*sign, -1.2*sign, -2., -.8*sign, 0, 0],
              [-.5, .5*sign, -.55*sign, -1.5, -.6*sign, .3, 0]]
    best = math.inf
    residual = (math.inf, math.inf)
    reason = "IK did not converge"
    for start in starts:
        q = seed.copy()
        q[active] = np.clip(start, lo[active], hi[active])
        for iteration in range(max_iters + 1):
            frames = fk(q)
            tcp = frames[arm + "_tcp"]
            dp = pos - tcp[:3, 3]
            dr = _rotation_vector(rot @ tcp[:3, :3].T)
            pe, re = float(np.linalg.norm(dp)), float(np.linalg.norm(dr))
            score = max(pe / pos_tol_m, re / rot_tol_rad)
            if score < best:
                best, residual = score, (pe, re)
            if score <= 1:
                if collision_guard is not None:
                    verdict = collision_guard.check_pose(q, holding=holding)
                    if not verdict.safe:
                        reason = verdict.reason or verdict.kind
                        if verdict.kind == "dynamic_intrusion":
                            return IKResult(False, (), pe, re, reason)
                        break
                return IKResult(True, tuple(q.tolist()), pe, re, "")
            if iteration == max_iters:
                break
            # World revolute axes are unchanged by their own rotation.
            joints = np.array([frames[name] for name in links])
            w = np.einsum("ijk,ik->ij", joints[:, :3, :3], axes)
            v = np.cross(w, tcp[:3, 3] - joints[:, :3, 3])
            jac = np.vstack((v.T, .25 * w.T))
            error = np.concatenate((dp, .25 * dr))
            step = jac.T @ np.linalg.solve(jac @ jac.T + .0004 * np.eye(6), error)
            step *= min(1., .35 / max(abs(step).max(), 1e-12))
            q[active] = np.clip(q[active] + step, lo[active], hi[active])
    return IKResult(False, (), *residual, reason)


def _support_surface(x, y, z, footprint):
    """Known level tops only. The actual chord footprint is smaller than its OBBs."""
    from common.control.collision_guard import StaticObstacle
    from safety_model import _counter

    if abs(z + .435) < 1e-9 and abs(x - .50) + footprint < .26 and abs(y) + footprint < .55:
        return (StaticObstacle("low_table", (.50, 0, -.455), (.26, .55, .02)),)
    radial = math.hypot(x + 1.57, y)
    if (abs(z + .09) < 1e-9 and 2.08 + footprint < radial < 2.42 * math.cos(.024) - footprint
            and abs(math.atan2(y, x + 1.57)) + math.asin(footprint / radial) < 12 * .048):
        counter = _counter((-1.57, 0), (2.08, 2.42), (-.14, -.09), .048, 24,
                           2.34, -.67, (.028, .0562, .53))
        return tuple(o for o in counter if o.name.startswith("marble_overhang_"))
    raise ValueError("bottle footprint outside calibrated support")


def check_support_trajectory(guard, q_waypoints, holding, support_xyz_m):
    """Offline only: certify a short vertical stroke, NOT a driver authorization.

    Robot vs all geometry and full held capsule vs all but the exact support
    use M0. Only the bottle vs that top uses its physical flat bottom.
    """
    from dataclasses import replace
    from common.control.collision_guard import CollisionGuard, SafetyCheckResult

    pair = ("held_object", "support")
    try:
        x, y, z = _array(support_xyz_m, (3,))
        if not isinstance(holding, HeldObjectSpec) or not isinstance(guard.fk, DachFK):
            raise ValueError("DACH FK and held geometry required")
        if guard.held_object is not None and guard.held_object != holding:
            raise ValueError("conflicting held geometry")
        side = _side(holding.arm)
        radius, half = holding.radius, holding.half_length
        surface = _support_surface(x, y, z, radius + .0005 + .002 * half)
        if not all(guard.static_obstacles.count(o) == 1 for o in surface):
            raise ValueError("missing calibrated support")
        pair = ("held_object", "low_table" if len(surface) == 1 else "marble_overhang")
        if not 2 <= len(q_waypoints) <= 256:
            raise ValueError("expected a short support stroke")
        qs = _array(q_waypoints, (len(q_waypoints), 16))
        fixed = qs[:, 7:] if side == 1 else qs[:, np.r_[0:7, 14:16]]
        if np.any(fixed != fixed[0]):
            raise ValueError("other arm or head moved during support stroke")

        # Along a linear joint step, each rotated chain vector has second
        # derivative bounded by length * sum(abs(dq))**2. Thus any bottle
        # point deviates from its chord by at most L * sum(abs(dq))**2 / 8.
        # DACH sum of joint offsets through TCP < 1.1 m on either side.
        length = 1.1 + np.linalg.norm(holding.offset_in_tcp) + half + radius
        limit = .015
        bound = length * limit**2 / 8
        counts = np.maximum(1, np.ceil(np.abs(np.diff(qs, axis=0)).sum(axis=1) / limit))
        if counts.sum() > 512:
            raise ValueError("excessive support excursion")
        path = [qs[0]]
        for a, b, count in zip(qs, qs[1:], counts):
            path.extend(np.linspace(a, b, int(count) + 1)[1:])
        robot = guard.check_trajectory(path, holding=False)
        if not robot.safe:
            return robot

        axis = np.asarray(holding.axis_in_tcp or guard.held_axis_in_tcp)
        axis = axis / np.linalg.norm(axis)
        tcp_name = guard.tcp_links[holding.arm]
        gaps = []
        for q in path:
            tcp = guard.fk(q)[tcp_name]
            center = tcp[:3, 3] + tcp[:3, :3] @ holding.offset_in_tcp
            direction = tcp[:3, :3] @ axis
            tilt = math.hypot(*direction[:2])
            if (tilt + limit**2 / 8 > .002 or direction[2] <= 0 or
                    math.hypot(center[0] - x, center[1] - y) + bound > .0005):
                raise ValueError("expected upright vertical support stroke")
            gaps.append(center[2] - z - half * direction[2] - radius * tilt)
        rising = gaps[-1] > gaps[0]
        if (min(gaps) < bound or min(gaps[0], gaps[-1]) > .0005 or max(gaps) > .065
                or np.any(np.diff(gaps if rising else gaps[::-1]) < -1e-9)):
            raise ValueError("support stroke penetrates, misses or reverses above the surface")
        boundary = guard.check_pose(path[-1] if rising else path[0], holding=holding)
        if not boundary.safe:
            return boundary

        other = tuple(o for o in guard.static_obstacles if o not in surface)
        loaded = CollisionGuard(guard.capsules, guard.fk, guard.ignore_pairs, other, guard.contactable,
                                tcp_links=guard.tcp_links, held_ignore_links=guard.held_ignore_links,
                                held_axis_in_tcp=guard.held_axis_in_tcp,
                                dynamic_intrusion_provider=guard.dynamic_intrusion_provider)
        carried = loaded.check_trajectory(path, holding=holding)
        if not carried.safe:
            return carried
        best = min((robot, carried), key=lambda r: r.min_clearance_m)
        if min(gaps) - bound < best.min_clearance_m:
            best = replace(best, min_clearance_m=float(min(gaps) - bound), closest_pair=pair)
        return best
    except (ValueError, KeyError, TypeError, OverflowError) as exc:
        return SafetyCheckResult(False, "held_object_collision", 0., pair, reason=str(exc))


@dataclass(frozen=True)
class BottleStage:
    """Both paths include the shared boundary. All q rows are native radians."""
    name: str
    q_waypoints: tuple
    holding: HeldObjectSpec | None
    contactable: tuple
    support_xyz_m: tuple | None = None
    support_steps: int = 0  # positive prefix during pickup, negative suffix on landing

    @property
    def q(self):
        return self.q_waypoints[-1]

    @property
    def support_waypoints(self):
        n = self.support_steps
        if not n:
            return ()
        return self.q_waypoints[:n + 1] if n > 0 else self.q_waypoints[n - 1:]

    @property
    def transit_waypoints(self):
        n = self.support_steps
        return self.q_waypoints[n:] if n >= 0 else self.q_waypoints[:n]


@dataclass(frozen=True)
class BottlePlan:
    """Offline geometric result, not a driver command or live safety authorization."""
    success: bool
    reason: str
    stages: tuple = ()
    driver_authorized = False


def plan_bottle_pick_and_place(bottle_xyz_m, place_xyz_m, q_start, collision_guard, *,
                               arm="left", bottle_radius_m=.0335, bottle_height_m=.231,
                               low_table_z_m=-.435):
    """Transfer between physical centre poses on the low table and marble."""
    return _bottle_plan(bottle_xyz_m, place_xyz_m, q_start, collision_guard, arm,
                        bottle_radius_m, bottle_height_m, low_table_z_m, returning=False)


def plan_bottle_return_to_low_table(high_bottle_xyz_m, low_target_xy_m, q_start, collision_guard, *,
                                    arm="left", bottle_radius_m=.0335, bottle_height_m=.231,
                                    low_table_z_m=-.435):
    """Reverse transfer; low target z follows the supplied height and table top."""
    return _bottle_plan(low_target_xy_m, high_bottle_xyz_m, q_start, collision_guard, arm,
                        bottle_radius_m, bottle_height_m, low_table_z_m, returning=True)


def _bottle_plan(low, high, start, guard, arm, radius, height, table_z, returning):
    try:
        sign = _side(arm)
        start = tuple(_array(start, (16,)).tolist())
        if guard.held_object is not None:
            raise ValueError("Cannot pick up while already holding an object")
        if any(type(n) not in (int, float) or not math.isfinite(n) for n in (radius, height, table_z)):
            raise ValueError("Invalid bottle or table dimensions")
        if height <= 0:
            raise ValueError("Invalid bottle height")
        held = HeldObjectSpec(arm, (0., 0., -.041), height / 2, radius, (1., 0., 0.))
        if returning:
            low = np.r_[_array(low, (2,)), table_z + height / 2]
        else:
            low = _array(low, (3,))
        high = _array(high, (3,))
        if abs(high[2] - height / 2 + .09) > 1e-9:
            raise ValueError("High bottle centre does not match marble height")
        if abs(low[2] - height / 2 - table_z) > 1e-9:
            raise ValueError("Low bottle centre does not match table height")
        scene = copy(guard)
        objects = scene.contactable
        source, dest = (high, low) if returning else (low, high)

        def bottle(p):
            return objects + (ContactableObject("transfer_bottle", tuple(p), (radius, height)),)

        def require(result):
            if not result.safe:
                raise ValueError(result.reason or result.kind)

        scene.set_contactable(bottle(source))
        require(scene.check_trajectory([start]))

        def seed(row):
            q = list(start)
            i = 0 if sign > 0 else 7
            q[i:i + 7] = row
            return tuple(q)

        def solve(q, p, rot):
            tcp = p - rot @ held.offset_in_tcp
            ik = solve_tcp_ik(arm, tcp, rot, q, fk=scene.fk, pos_tol_m=1e-5, rot_tol_rad=4e-5)
            if not ik.success:
                raise ValueError(f"{ik.reason} at bottle centre {p}")
            return ik.q

        # Build one continuous IK branch from the constrained high wrist down.
        # Seeds are not commands. Every resulting segment is swept below in the
        # requested direction, with the applicable grasp/release overlays.
        def upright(yaw):
            c, s = math.cos(yaw), math.sin(yaw)
            return np.array([[0., -s, -c], [0., c, -s], [1., 0., 0.]])

        yaw = -1.2 * sign
        high_rot = upright(yaw)
        low_rot = compute_adaptive_side_grasp_rot(low[:2], arm)
        low_yaw = math.atan2(-low_rot[1, 2], -low_rot[0, 2])
        q = seed([-1.28, .56*sign, -.54*sign, -1.14, .79*sign, .61, -1.12*sign])
        support_steps = 10
        gap = .00035  # flat base stays just above the verified support plane
        path = []
        for dz in np.linspace(gap, .060, support_steps + 1):
            q = solve(q, high + [0., 0., dz], high_rot)
            path.append(q)
        # Travel over the lip, descend inside its radius, turn to the radial
        # low grasp, then slide under the edge at full capsule clearance.
        above = high + [0., 0., .065]
        inside = np.array([.40, .12 * sign, above[2]])
        inward = np.array([min(low[0], .405), low[1], low[2] + .050])
        turn = np.array([inside[0], inside[1], low[2] + .080])
        bridge = []
        for p in np.linspace(above, inside, 9):
            q = solve(q, p, high_rot)
            bridge.append(q)
        path.append(bridge[0])
        lower = [bridge[-1]]
        for p in np.linspace(inside, turn, 19)[1:]:
            q = solve(q, p, high_rot)
            lower.append(q)
        for t in np.linspace(.05, 1., 20):
            q = solve(q, (1-t)*turn + t*inward, upright((1-t)*yaw + t*low_yaw))
            lower.append(q)
        for p in np.linspace(inward, low + [0., 0., .050], 6)[1:]:
            q = solve(q, p, low_rot)
            lower.append(q)
        for dz in np.linspace(.050, gap, support_steps + 1)[1:]:
            q = solve(q, low + [0., 0., dz], low_rot)
            lower.append(q)

        if returning:
            lift, over, place = path, bridge, lower
            approach, withdraw = high_rot, low_rot
        else:
            lift, over, place = lower[::-1], bridge[::-1], path[::-1]
            approach, withdraw = low_rot, high_rot
        pre = solve(lift[0], source + [0., 0., gap] + .04*approach[:, 2], approach)
        retreat = solve(place[-1], dest + [0., 0., gap] + (.04 if returning else .08)*withdraw[:, 2], withdraw)
        ingress = [start, pre]
        check = scene.check_trajectory(ingress)
        if not check.safe:
            if check.kind == "dynamic_intrusion":
                require(check)
            # Fold the elbow behind the skirt before raising the gripper.
            ingress = [start, seed([1.2, .25*sign, 0., -2.35, 0., -.45, 0.])]
            if returning:
                ingress.append(bridge[-1])
            ingress.append(pre)

        stages = []

        def add(name, rows, payload=None, support=None, steps=0):
            anchor = tuple(support - [0., 0., height/2]) if support is not None else None
            stage = BottleStage(name, tuple(rows), payload, scene.contactable, anchor, steps)
            if steps:
                require(check_support_trajectory(scene, stage.support_waypoints, payload, anchor))
            require(scene.check_trajectory(stage.transit_waypoints, holding=payload))
            stages.append(stage)

        add("pre_grasp", ingress)
        add("grasp", [pre, lift[0]])
        scene.set_contactable(objects)
        add("lift_clear_overhang", lift, held, source, support_steps)
        add("over_high_counter", over, held)
        add("place", place, held, dest, -support_steps)
        scene.set_contactable(bottle(dest))
        add("retreat", [place[-1], retreat])
        return BottlePlan(True, "", tuple(stages))
    except (ValueError, TypeError, np.linalg.LinAlgError) as exc:
        return BottlePlan(False, str(exc))

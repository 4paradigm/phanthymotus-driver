"""Collision-checked staged planning for arm_point (planner environment only)."""

import json
import math
import sys

import numpy as np
import pinocchio as pin
import pink
from pink.tasks import FrameTask, PostureTask

from arm_collision import ARM_JOINTS, PantherCollision, collision_enabled
from arm_ik import _build, _pose_at


def _collision(request):
    settings = request["collision"]
    return PantherCollision(request["urdf"], settings["clearance_m"], settings["floor_z_m"])


def _target_joints(request, values):
    names = ARM_JOINTS[request["side"]]
    if len(values) != len(names):
        raise ValueError("expected eight arm target angles")
    result = {}
    for name, value in zip(names, values):
        low, high = request["limits"][name]
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"target outside joint limits: {name}")
        result[name] = value
    return result


def _arm_path(start, target, height, names, step):
    initial = np.array([start[name] for name in names])
    delta = np.array([target[name] for name in names]) - initial
    count = max(1, math.ceil(np.max(np.abs(delta)) / step))
    return [{"joints_rad": {**start, **dict(zip(names, initial + delta * i / count))},
             "lifting_m": height} for i in range(1, count)] + [
                 {"joints_rad": {**start, **target}, "lifting_m": height}]


def _cartesian(request, checker, height, start, target, yaw, step):
    names = ARM_JOINTS[request["side"]]
    model, data, q, order, frame = _build(dict(request, measured=start, lifting_m=height))
    low, high = model.lowerPositionLimit, model.upperPositionLimit
    # At neutral the connector +Z points up and finger spread is along Y.
    # A quarter-turn about base Z preserves downward approach and aligns Y to X.
    rotation = pin.exp3(np.array([0., 0., yaw]))
    start_pose = _pose_at(model, data, q, frame).copy()
    above = target + np.array([0., 0., float(request["approach_m"])])
    task = FrameTask(frame, position_cost=1.0, orientation_cost=0.4, lm_damping=0.002)
    posture = PostureTask(cost=0.02)
    conf = pink.Configuration(model, data, q.copy())
    path = []
    current = dict(start)
    box_min, box_max = np.array(request["box_min"]), np.array(request["box_max"])

    for a, b, ra, rb in ((start_pose.translation, above, start_pose.rotation, rotation),
                          (above, target, rotation, rotation)):
        turn = pin.log3(ra.T @ rb)
        count = max(1, math.ceil(np.linalg.norm(b - a) / .025),
                    math.ceil(np.linalg.norm(turn) / math.radians(10)))
        for i in range(1, count + 1):
            t = i / count
            pos, rot = a + (b - a) * t, ra @ pin.exp3(turn * t)
            if np.any(pos < box_min) or np.any(pos > box_max):
                raise ValueError("approach path outside configured XYZ workspace")
            task.set_target(pin.SE3(rot, pos))
            before = q.copy()
            best_sigma = None
            for _ in range(65):
                conf.update(q)
                pose = conf.get_transform_frame_to_world(frame)
                j = conf.get_frame_jacobian(frame).copy()
                j[3:] *= .20  # compare linear and angular rows at a characteristic length
                _, singular, vh = np.linalg.svd(j, full_matrices=False)
                sigma = float(singular[-1])
                if best_sigma is None:
                    best_sigma = sigma
                if (np.linalg.norm(pose.translation - pos) < .0015
                        and np.linalg.norm(pin.log3(rot.T @ pose.rotation)) < .025):
                    if (sigma < .012 and sigma + 1e-4 < best_sigma) or (i == count and rb is rotation and sigma < .005):
                        raise ValueError("approach enters a near-singular configuration")
                    break
                weights = singular**2 / (singular**2 + .025**2)
                projector = np.eye(model.nv) - (vh.T * weights) @ vh
                bias = projector @ (.15 * ((low + high) / 2 - q) + .5 * (before - q))
                posture.set_target(np.clip(q + bias, low, high))
                velocity = pink.solve_ik(conf, [task, posture], .025, solver="daqp",
                                         damping=.002 if sigma < .025 else .0001)
                delta = np.clip(velocity * .025, -.04, .04)
                q = np.clip(pin.integrate(model, q, delta), low, high)
            else:
                raise ValueError("incremental IK could not follow the approach path")
            if np.max(np.abs(q - before)) > step:
                raise ValueError("incremental IK would change joint branch")
            new_state = {**current, **dict(zip(names, q[order]))}
            waypoint = {"joints_rad": new_state, "lifting_m": height}
            if checker is not None:
                checker.check_path(current, height, [waypoint])
            path.append(waypoint)
            current = new_state
    return path


def plan_staged(request):
    checker = _collision(request) if collision_enabled(request["collision"]) else None
    start = request["collision_joints_rad"]
    height = request["lifting_m"]
    names = ARM_JOINTS[request["side"]]
    low, high = request["lifting_limits_m"]
    step = math.radians(request["max_step_deg"])
    if not 0 <= low <= height <= high <= .8 or not 0 < step <= math.radians(15):
        raise ValueError("invalid staged motion limits or current lift feedback")
    for name in names:
        lower, upper = request["limits"][name]
        if not lower - .001 <= start[name] <= upper + .001:
            raise ValueError(f"current feedback outside joint limits: {name}")
    if checker is not None:
        checker.check_state(start, height)

    def lift(joints, before, after):
        if abs(after - before) <= 1e-6:
            return []
        if checker is not None:
            checker.check_path(joints, before, [{"joints_rad": joints, "lifting_m": after}])
        return [{"type": "lift", "lifting_m": after}]

    def arm(points, at_height):
        return [{"type": "arm", "lifting_m": at_height,
                 "positions_rad": [[p["joints_rad"][name] for name in names] for p in points]}]

    failures = []
    if request["mode"] == "return":
        goal_h = request["target_lifting_m"]
        if not low <= goal_h <= high:
            raise ValueError("return lifting target outside configured SDK limits")
        target = _target_joints(request, request["target_joints_rad"])
        for lift_first in (True, False):
            try:
                at = goal_h if lift_first else height
                points = _arm_path(start, target, at, names, step)
                pre = lift(start, height, goal_h) if lift_first else []
                if checker is not None:
                    checker.check_path(start, at, points)
                post = [] if lift_first else lift({**start, **target}, height, goal_h)
                return {"stages": pre + arm(points, at) + post, "lifting_m": goal_h}
            except ValueError as exc:
                failures.append(str(exc))
    elif request["mode"] == "move":
        target = np.asarray(request["target_position"], dtype=float)
        if target.shape != (3,) or not np.isfinite(target).all():
            raise ValueError("invalid XYZ target")
        if not 0 < request["approach_m"] <= .20:
            raise ValueError("invalid vertical approach distance")
        # Discrete search over lift height jointly with the entire arm path;
        # favor retaining the current lift and check each actual lift-first stage.
        heights = sorted({height, *np.linspace(low, high, 9)}, key=lambda h: abs(h - height))
        for candidate in heights:
            try:
                pre = lift(start, height, candidate)
            except ValueError as exc:
                failures.append(str(exc))
                continue
            for yaw in (math.pi / 2, -math.pi / 2):
                try:
                    path = _cartesian(request, checker, candidate, start, target, yaw, step)
                    return {"stages": pre + arm(path, candidate), "lifting_m": candidate}
                except (ValueError, pink.exceptions.PinkError) as exc:
                    failures.append(str(exc))
            # A fully extended/downward arm can start at a singularity. Try a
            # checked elbow-bent transition before the incremental Cartesian leg.
            preferred_yaw = math.pi / 2 if request["side"] == "left" else -math.pi / 2
            try:
                bent = _target_joints(request, (0., .2, 0., 0., -.45, preferred_yaw, 0., .25))
                transition = _arm_path(start, bent, candidate, names, step)
                if checker is not None:
                    checker.check_path(start, candidate, transition)
            except (ValueError, pink.exceptions.PinkError) as exc:
                failures.append(str(exc))
                continue
            for yaw in (preferred_yaw, -preferred_yaw):
                try:
                    path = _cartesian(request, checker, candidate, {**start, **bent}, target, yaw, step)
                    return {"stages": pre + arm(transition + path, candidate), "lifting_m": candidate}
                except (ValueError, pink.exceptions.PinkError) as exc:
                    failures.append(str(exc))
    else:
        raise ValueError("unknown staged planning mode")
    raise ValueError("no valid staged path: " + "; ".join(list(dict.fromkeys(failures))[:5]))


def main():
    request = json.loads(sys.stdin.readline())
    if request.get("mode") == "monitor":
        try:
            checker = _collision(request) if collision_enabled(request["collision"]) else None
        except (ValueError, RuntimeError) as exc:
            print(json.dumps({"error": str(exc)}), flush=True)
            return
        for line in sys.stdin:
            if checker is None:
                print(json.dumps({"collision_check": "disabled"}), flush=True)
                continue
            reply = {"clear": True}
            try:
                state = json.loads(line)
                checker.check_state(state["joints_rad"], state["lifting_m"])
            except Exception as exc:
                reply = {"error": str(exc)}
            print(json.dumps(reply, allow_nan=False), flush=True)
        return
    try:
        reply = plan_staged(request)
    except Exception as exc:
        reply = {"error": f"{type(exc).__name__}: {exc}"}
    print(json.dumps(reply, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()

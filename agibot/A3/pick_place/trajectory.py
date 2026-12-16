"""Time-parameterized offline joint trajectories; all output points are checked."""
from copy import deepcopy
import hashlib
import json
import math
import numpy as np

from .model import interpolate_joint_state, rotation_error


def fingerprint(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()).hexdigest()


def timing_limits(period_s, speed_rad_s, accel_rad_s2):
    for value, lo, hi in ((period_s, .005, .05), (speed_rad_s, .001, 1.), (accel_rad_s2, .01, 4.)):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError("invalid offline timing/velocity/acceleration limit")


def compile_trajectory(checks, start, model, checker, *, period_s=.01, speed_rad_s=.25, accel_rad_s2=1.):
    if not checks.get("checks_passed") or len(checks.get("results", [])) != len(checker.segments):
        raise ValueError("all IK/collision segments must pass before trajectory construction")
    timing_limits(period_s, speed_rad_s, accel_rad_s2)
    model.validate(start)
    previous = dict(start)
    elapsed = 0.
    frames = []
    for (expected, waypoint), stage in zip(checker.segments, checks["results"]):
        if ((stage["phase"], stage.get("waypoint", stage["phase"])) != (expected, waypoint)
                or not stage["ik"]["converged"] or not stage["collision"]["clear"]):
            raise ValueError("invalid or out-of-order checked stage")
        end = stage["ik"]["joint_state"]
        model.validate(end)
        target = np.asarray(stage["target_pose"], dtype=float)
        if target.shape != (4, 4) or not np.isfinite(target).all():
            raise ValueError("invalid IK target evidence")
        actual = model.forward(end)[0][model.tip]
        if (stage["ik"]["tip_link"] != model.tip or stage["ik"]["root_frame"] != model.root
                or np.linalg.norm(actual[:3, 3] - target[:3, 3]) > .001000001
                or np.linalg.norm(rotation_error(target[:3, :3], actual[:3, :3])) > .001000001):
            raise ValueError("IK endpoint does not match checked target")
        distance = max(abs(end[n] - previous[n]) for n in previous)
        # Quintic interpolation: max |s'|=1.875, max |s''|<6.
        duration = max(period_s, 1.875 * distance / speed_rad_s, math.sqrt(6 * distance / accel_rad_s2))
        count = max(1, math.ceil(duration / period_s))
        if len(frames) + count > 20000:
            raise ValueError("offline trajectory exceeds frame budget")
        duration = count * period_s
        for index in range(1, count + 1):
            u = index / count
            s = 10*u**3 - 15*u**4 + 6*u**5
            ds = 30*u*u*(1-u)*(1-u) / duration
            dds = (60*u-180*u*u+120*u**3) / duration**2
            q = interpolate_joint_state(previous, end, s)
            dq = {n: (end[n]-previous[n])*ds for n in previous}
            ddq = {n: (end[n]-previous[n])*dds for n in previous}
            model.validate(q)
            if checker.check(q, stay_in_front=waypoint == "table_entry"):
                raise ValueError("collision in emitted trajectory: " + expected)
            if max(map(abs, dq.values())) > speed_rad_s + 1e-9 or max(map(abs, ddq.values())) > accel_rad_s2 + 1e-9:
                raise ValueError("time-parameterized trajectory violates its limits")
            event = None
            if index == count and expected in ("grasp", "place"):
                event = "close" if expected == "grasp" else "release"
            frames.append({"time_s": elapsed + index*period_s, "phase": expected,
                           "waypoint": waypoint, "q": q, "dq": dq, "event": event})
        previous = dict(end)
        elapsed += duration
    if checker.check(start, stay_in_front=checker.table is not None):
        raise ValueError("initial state is in collision")
    payload = {"schema": "a3.offline.trajectory/1", "start": deepcopy(start), "frames": frames,
               "period_s": period_s, "speed_rad_s": speed_rad_s, "accel_rad_s2": accel_rad_s2,
               "source_checks_sha256": fingerprint(checks), "scene_sha256": fingerprint(checker.scene), "model_sha256": fingerprint(model.xml),
               "motion_ready": False, "scope": "offline_sampled_proxy_path_only"}
    return {**payload, "trajectory_id": fingerprint(payload)}


def validate_trajectory(trajectory, model, checker):
    """Revalidate bytes and geometry at ownership acquisition, before any send."""
    payload = {k: v for k, v in trajectory.items() if k != "trajectory_id"}
    if trajectory.get("schema") != "a3.offline.trajectory/1" or trajectory.get("motion_ready") is not False:
        raise ValueError("only the offline trajectory contract is accepted")
    timing_limits(trajectory["period_s"], trajectory["speed_rad_s"], trajectory["accel_rad_s2"])
    if trajectory.get("trajectory_id") != fingerprint(payload):
        raise ValueError("trajectory changed after checking")
    if trajectory["model_sha256"] != fingerprint(model.xml) or trajectory["scene_sha256"] != fingerprint(checker.scene):
        raise ValueError("model or scene changed after checking")
    model.validate(trajectory["start"])
    if checker.check(trajectory["start"], stay_in_front=checker.table is not None):
        raise ValueError("start collision")
    last = 0.
    previous = trajectory["start"]
    previous_dq = {n: 0. for n in previous}
    events = []
    last_segment = -1
    for index, frame in enumerate(trajectory["frames"]):
        if frame["time_s"] <= last:
            raise ValueError("nonmonotonic trajectory")
        dt = frame["time_s"] - last
        if abs(dt - trajectory["period_s"]) > 1e-8:
            raise ValueError("unexpected trajectory interval")
        last = frame["time_s"]
        model.validate(frame["q"])
        waypoint = frame.get("waypoint", frame["phase"])
        if checker.check(frame["q"], stay_in_front=waypoint == "table_entry"):
            raise ValueError("trajectory collision")
        if set(frame["dq"]) != set(previous) or any(isinstance(v, bool) or not math.isfinite(v) for v in frame["dq"].values()):
            raise ValueError("invalid velocities")
        if max(abs(frame["dq"][n]) for n in previous) > trajectory["speed_rad_s"] + 1e-8:
            raise ValueError("velocity limit exceeded")
        if max(abs(frame["q"][n] - previous[n])/dt for n in previous) > trajectory["speed_rad_s"] + 1e-8:
            raise ValueError("inter-frame speed exceeded")
        if max(abs(frame["dq"][n] - previous_dq[n])/dt for n in previous) > trajectory["accel_rad_s2"] + 1e-8:
            raise ValueError("acceleration limit exceeded")
        segment = checker.segments.index((frame["phase"], waypoint))
        if segment < last_segment or segment > last_segment + 1:
            raise ValueError("invalid phase order")
        last_segment = segment
        if frame.get("event"):
            event = frame["event"]
            if (frame["phase"], event) not in (("grasp", "close"), ("place", "release")):
                raise ValueError("invalid gripper surrogate event")
            if index + 1 < len(trajectory["frames"]) and trajectory["frames"][index + 1]["phase"] == frame["phase"]:
                raise ValueError("surrogate hand event must be at a stopped stage endpoint")
            if max(map(abs, frame["dq"].values())) > 1e-8:
                raise ValueError("hand event while arm is moving")
            events.append(event)
        previous, previous_dq = frame["q"], frame["dq"]
    if events != ["close", "release"] or last_segment != len(checker.segments) - 1:
        raise ValueError("incomplete checked trajectory")
    return deepcopy(trajectory)

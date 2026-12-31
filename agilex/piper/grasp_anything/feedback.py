"""Offline evidence checks. All thresholds are synthetic fixture values only."""

from dataclasses import dataclass
from math import isfinite

import numpy as np

from .kinematics import fk, tip


@dataclass(frozen=True)
class Sample:
    now: float
    stamp: float
    joints: tuple
    width: float
    effort: float
    # Independently observed object displacement from its pre-lift position.
    object_delta: tuple | None
    object_stamp: float | None
    cancelled: bool = False
    fault: bool = False


def fresh(sample, last):
    return (
        last < sample.stamp <= sample.now
        and sample.now - sample.stamp <= 0.15
        and len(sample.joints) == 6
        and np.isfinite(sample.joints).all()
        and 0 <= sample.width <= 70
        and isfinite(sample.effort)
    )


def stationary(samples, after, evidence):
    """Require a new stationary window after interruption. No retries or release."""
    start = None
    last = after
    for s in samples:
        if not fresh(s, last) or s.stamp - last > 0.15 or s.fault:
            return False
        evidence.append({"t_s": s.stamp, "joints_rad": list(s.joints), "width_mm": s.width})
        last = s.stamp
        if start is None:
            start = s
        if (
            np.max(np.abs(np.subtract(start.joints, s.joints))) > 0.001
            or abs(start.width - s.width) > 0.2
        ):
            return False
        if last - start.stamp >= 0.2:
            return True
    return False


def assess(plan, source):
    """Consume one simulated sample per requested checkpoint, stopping on first failure.

    The source has no control interface. The only operation after a failure is
    observing additional feedback to determine whether motion ceased.
    """
    trace = []
    contact = lifted = possible = False
    open_width = contact_width = None
    last = last_vision = -float("inf")
    stage = "checking"

    def finish(reason):
        success = reason == "HOLD_VERIFIED"
        blocked = stage == "checking"
        stop_trace = []
        stopped = None if blocked or success else stationary(source.after_stop(), last, stop_trace)
        return {
            "simulated": True,
            "executed": False,
            "executable": False,
            "stage": stage,
            "reason": reason,
            "contact_confirmed": contact,
            "lift_verified": lifted,
            "hold_verified": success,
            "holding_object_possible": possible,
            "stop_confirmed": stopped,
            "recovery_required": not (success or blocked) and (possible or not stopped),
            "trace": trace,
            "stop_trace": stop_trace,
        }

    if (
        plan["state"] != "PREVIEW"
        or plan["selected"] is None
        or not plan["path"]
        or plan["executed"] is not False
        or plan["executable"] is not False
        or not 1 <= plan["lift_mm"] <= 200
    ):
        return finish("NO_PREVIEW")
    grasp = plan["candidates"][plan["selected"]]
    width = grasp["contact_mm"]
    path = plan["path"]
    if (
        not grasp["feasible"]
        or sum(k["phase"] == "close" for k in path) != 1
        or list(dict.fromkeys(k["phase"] for k in path))
        != ["open", "transit", "approach", "close", "lift"]
    ):
        return finish("INVALID_PATH")
    origin = np.asarray(grasp["tcp_mm"])
    end = origin + [0, 0, plan["lift_mm"]]
    for stage, goal, count in checkpoints(path):
        window = []
        if stage == "close":
            possible = True
        for _ in range(count):
            s = source.read(stage, goal)
            if s is None:
                return finish("DISCONNECTED")
            if not fresh(s, last) or (trace and s.stamp - last > 0.15):
                return finish("INVALID_FEEDBACK")
            last = s.stamp
            tcp = tip(*fk(s.joints))
            delta = tcp - origin
            trace.append(
                {
                    "stage": stage,
                    "cancelled": s.cancelled,
                    "fault": s.fault,
                    "t_s": s.stamp,
                    "width_mm": s.width,
                    "effort_nm": s.effort,
                    "tcp_mm": tcp.tolist(),
                    "tcp_rise_mm": float(delta[2]),
                    "object_delta_mm": s.object_delta,
                    "object_stamp": s.object_stamp,
                }
            )
            if s.cancelled or s.fault:
                return finish("CANCELLED" if s.cancelled else "FAULT")
            if (
                np.max(abs(np.subtract(s.joints, goal["joints_rad"]))) > 0.01
                or np.linalg.norm(tcp - goal["tcp_mm"]) > 1
            ):
                return finish("TRACKING_ERROR")
            if not possible:
                if abs(s.width - goal["width_mm"]) > 1 or abs(s.effort) > 0.2:
                    return finish("PREGRASP_BLOCKED")
                open_width = s.width
                continue
            torque = abs(s.effort)
            if torque > 1.2:
                return finish("OVERLOAD")
            if stage == "close":
                if s.width < width - 2:
                    return finish("EMPTY_OR_UNDERSIZE")
                if s.width > width + 2 and torque >= 0.25:
                    return finish("EARLY_CONTACT")
                if abs(s.width - width) > 2 or torque < 0.25:
                    window.clear()
                    continue
            else:
                if (
                    contact_width is None
                    or abs(s.width - width) > 2
                    or abs(s.width - contact_width) > 1
                    or torque < 0.25
                ):
                    return finish("GRIP_LOST")
                if (
                    s.object_delta is None
                    or len(s.object_delta) != 3
                    or not np.isfinite(s.object_delta).all()
                    or s.object_stamp is None
                    or not last_vision < s.object_stamp <= s.now
                    or s.now - s.object_stamp > 0.1
                ):
                    return finish("FOLLOW_UNKNOWN")
                last_vision = s.object_stamp
                if np.linalg.norm(delta - s.object_delta) > min(2, plan["lift_mm"] * 0.25):
                    return finish("OBJECT_NOT_FOLLOWING")
                if stage == "lift":
                    if goal is path[-1]:
                        if np.linalg.norm(tcp - end) > 1 or delta[2] < 0.95 * plan["lift_mm"]:
                            return finish("LIFT_INCOMPLETE")
                        lifted = True
                    continue
            window.append(s)
            if np.ptp([v.width for v in window]) > 0.4 or np.ptp([abs(v.effort) for v in window]) > 0.15:
                if stage == "hold":
                    return finish("HOLD_UNSTABLE")
                window = [s]
            if stage == "close" and s.stamp - window[0].stamp >= 0.2:
                if open_width is None or open_width - s.width < 4:
                    return finish("NO_CLOSURE")
                contact = True
                contact_width = s.width
                last_vision = s.stamp
                break
            if stage == "hold" and s.stamp - window[0].stamp >= 1:
                return finish("HOLD_VERIFIED" if lifted else "LIFT_INCOMPLETE")
        if stage == "close" and not contact:
            return finish("CONTACT_UNCONFIRMED")
    return finish("HOLD_UNCONFIRMED")


def checkpoints(path):
    for knot in path:
        if knot["phase"] == "close":
            yield "close", knot, 20
        else:
            yield knot["phase"], knot, 1
    yield "hold", path[-1], 30

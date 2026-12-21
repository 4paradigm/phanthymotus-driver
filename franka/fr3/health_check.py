"""Passive diagnostics for existing local FCI sessions and PNP streams."""
from common.vendor_runtime import action_schema, tool
from franka.fr3.hardware import TERMINAL_STATUSES

DESCRIPTION = "FR3 arm and Hand diagnostics from active sessions only. No motion or connection attempts."
COMMON = ("state", "connected", "data_age_ms", "error", "control_ready", "control_error")
ARM = ("robot_mode", "current_errors", "O_T_EE", "tau_J", "rt_kernel", "sched_fifo",
       "capture_gap_ms", "capture_to_publish_ms", "publish_to_python_ms")
HAND = ("width", "max_width", "is_grasped", "temperature")


def _report(sample, fields):
    fresh = sample.get("connected") is True
    out = {key: sample.get(key) for key in COMMON}
    out.update({key: sample.get(key) if fresh else None for key in fields})
    out["state"] = sample.get("state", "no_active_session")
    out["connected"] = fresh
    status = (sample.get("motion") or {}).get("status")
    out["motion_status"] = status
    out["control_ready"] = fresh and sample.get("control_ready") is True
    return out


def _available(report):
    status = report["motion_status"]
    return (report["control_ready"] and not report["control_error"]
            and (status == "idle" or status in TERMINAL_STATUSES))


class HealthCheck:
    def __init__(self, arms, hands, controller=None):
        self.arms, self.hands, self.controller = arms, hands, controller

    def get_tools(self):
        schema = action_schema({
            "summary": ([], "Read current diagnostics without opening a connection."),
            "info": ([], "Read the same cached diagnostics."),
            "start": ([], "Activate read-only diagnostics."),
            "stop": ([], "Leave the shared driver running."),
        }, {})
        return [tool("health_check", "actuator", DESCRIPTION, schema)]

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action in ("start", "stop"):
            return {"state": "started" if action == "start" else "stopped"}
        if action not in ("summary", "info"):
            raise ValueError("Unknown health_check action")
        return self.summary()

    def summary(self):
        sides = {}
        if self.controller is not None:
            try:
                _, binding, _, _ = self.controller.snapshot()
            except RuntimeError:
                return {"ready": False, "robots": [], "reason": "Controller binding unavailable"}
            sides = {address: side for side, address in binding.items()}
        arms = self.arms.active_snapshots()
        hands = self.hands.active_snapshots()
        addresses = set(sides) if self.controller is not None else arms.keys() | hands.keys()
        robots = []
        for ip in sorted(addresses):
            arm = _report(arms.get(ip, {}), ARM)
            hand = _report(hands.get(ip, {}), HAND)
            maximum = hand["max_width"]
            hand["homed"] = None if maximum is None else maximum > 0
            hand["ready"] = _available(hand) and hand["homed"] is True
            ready = (_available(arm) and
                     arm["robot_mode"] == 1 and arm["current_errors"] is False)
            robots.append({"robot_ip": ip, "side": sides.get(ip), "arm": arm,
                           "hand": hand, "ready": ready})
        return {"robots": robots, "ready": bool(robots) and all(r["ready"] for r in robots),
                "reason": None if robots else "Start joint_states for the target robot first"}

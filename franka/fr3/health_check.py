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
    out["control_ready"] = sample.get("control_ready") if fresh else False
    return out


def _available(report):
    status = report["motion_status"]
    return (report["control_ready"] and not report["control_error"]
            and (status == "idle" or status in TERMINAL_STATUSES))


def _arm_readiness(arm, source):
    if source == "none":
        return False, "No arm session. Start joint_states for this robot."
    if not arm["connected"]:
        return False, arm["error"] or "Check arm feedback and connection."
    if source == "pnp_stream":
        return None, "PNP provides joint positions only. Inspect a local FCI session for control readiness."
    if arm["current_errors"] is True:
        return False, "FR3 reports active errors. Check the controller."
    if arm["control_error"] or arm["control_ready"] is False:
        return False, arm["control_error"] or "FCI control is unavailable."
    if arm["robot_mode"] is not None and arm["robot_mode"] != 1:
        return False, "Robot is not in idle mode."
    if arm["motion_status"] not in (None, "idle") and arm["motion_status"] not in TERMINAL_STATUSES:
        return False, "Motion is active or stopping."
    if not _available(arm) or arm["robot_mode"] is None or arm["current_errors"] is not False:
        return None, "Incomplete FCI feedback. Check reader version and session state."
    return True, None


class HealthCheck:
    def __init__(self, arms, hands, controller=None):
        self.arms, self.hands, self.controller = arms, hands, controller
        self._state = "idle"

    def get_tools(self):
        schema = action_schema({
            "summary": ([], "Read current diagnostics without opening a connection."),
            "info": ([], "Read the diagnostic card lifecycle state."),
            "start": ([], "Activate read-only diagnostics."),
            "stop": ([], "Leave the shared driver running."),
        }, {})
        return [tool("health_check", "actuator", DESCRIPTION, schema)]

    def start(self):
        pass

    def stop(self):
        self._state = "idle"

    def dispatch(self, action, args):
        if action == "start":
            self._state = "ready"
        elif action == "stop":
            self.stop()
        if action in ("info", "start", "stop"):
            return {"state": self._state}
        if action != "summary":
            raise ValueError("Unknown health_check action")
        return self.summary()

    def summary(self):
        sides = {}
        if self.controller is not None:
            try:
                _, binding, _, _ = self.controller.snapshot()
            except RuntimeError as exc:
                reason = str(exc)
                if not reason.startswith(("No trusted PNP controller", "Discovering the PNP controller")):
                    reason = "Controller binding unavailable. Check controller_configuration."
                return {"ready": False, "robots": [], "reason": reason}
            sides = {address: side for side, address in binding.items()}
        arms = self.arms.active_snapshots()
        hands = self.hands.active_snapshots()
        addresses = set(sides) if self.controller is not None else arms.keys() | hands.keys()
        robots = []
        for ip in sorted(addresses):
            sample = arms.get(ip, {})
            source = sample.get("readiness_source", "local_fci" if sample else "none")
            arm = _report(sample, ARM)
            hand = _report(hands.get(ip, {}), HAND)
            maximum = hand["max_width"]
            hand["homed"] = None if maximum is None else maximum > 0
            hand["ready"] = _available(hand) and hand["homed"] is True
            ready, reason = _arm_readiness(arm, source)
            robots.append({"robot_ip": ip, "side": sides.get(ip), "arm": arm,
                           "hand": hand, "ready": ready, "reason": reason,
                           "readiness_source": source})
        if not robots:
            return {"robots": [], "ready": False, "reason": "Start joint_states for the target robot first"}
        # A known blocker takes precedence over missing evidence on another arm.
        for verdict in (False, None):
            for robot in robots:
                if robot["ready"] is verdict:
                    return {"robots": robots, "ready": verdict, "reason": robot["reason"]}
        return {"robots": robots, "ready": True, "reason": None}

"""Read-only diagnostics on the existing SocketCAN receiver."""
from common.vendor_runtime import action_schema, tool
from agilex.piper.control import ready_to_move
from agilex.piper.intent_control import public_error

DESCRIPTION = "Check PiPER CAN freshness, six motors, gripper and motion prerequisites without sending commands."


class HealthCheck:
    def __init__(self, runtime):
        self.runtime = runtime
        self._state = "idle"

    def get_tools(self):
        schema = action_schema({
            "summary": ([], "Read current diagnostics without opening a connection."),
            "info": ([], "Read the diagnostic card lifecycle state."),
            "start": ([], "Activate read-only diagnostics."),
            "stop": ([], "Leave the shared driver running."),
        }, {})
        schema["additionalProperties"] = False
        action = schema["properties"]["action"]
        action.update(default="summary", oneOf=[{"const": a, "title": a.capitalize()}
                                                for a in action["enum"]])
        return [tool("health_check", "actuator", DESCRIPTION, schema)]

    def start(self):
        self._state = "ready"

    def stop(self):
        self._state = "idle"

    def dispatch(self, action, args):
        extra = set(args) - {"_tool_name", "instance_id", "action"}
        if args.get("input_topic") == "":
            extra.discard("input_topic")
        if extra:
            raise ValueError("health_check does not accept action parameters")
        if action == "start":
            self.start()
        elif action == "stop":
            self.stop()
        if action in ("info", "start", "stop"):
            return {"state": self._state}
        if action != "summary":
            raise ValueError("Unknown health_check action")
        return self.summary()

    def summary(self):
        runtime = self.runtime
        blockers = []
        result = dict(ready=False, connected=False, fresh=False, can_interface=runtime.config.get("can_interface", "can0"),
                      motion_enabled=None, busy=None,
                      firmware=None, control_mode=None, teach_status=None, arm_status=None,
                      error_code=None, motor_faults=None, motors=None, gripper=None,
                      frame_age_ms={}, blockers=blockers)
        snapshot = runtime.read_health_snapshot()
        reasons = snapshot["reasons"]
        if "connection" in reasons:
            blockers.append(public_error(reasons["connection"]))
            return result
        result.update(connected=True, firmware=snapshot["firmware"], gripper=snapshot["gripper"],
                      motion_enabled=snapshot["motion_enabled"], busy=snapshot["busy"])
        if "gripper" in reasons:
            blockers.append("Gripper: " + public_error(reasons["gripper"]))
        elif result["gripper"]["error_code"]:
            blockers.append("Check gripper fault status")
        if "feedback" in reasons:
            blockers.append("Arm: " + public_error(reasons["feedback"]))
        else:
            state, motors, ages = snapshot["arm"]
            result.update(fresh=True, frame_age_ms=ages, motors=motors,
                          control_mode=state.control_mode, teach_status=state.teach_status,
                          arm_status=state.arm_status, error_code=state.error_code,
                          motor_faults=list(state.motor_faults))
            try:
                ready_to_move(state)
            except RuntimeError as exc:
                blockers.append("Arm: " + public_error(exc))
        if not result["motion_enabled"]:
            blockers.append("Motion permission is off")
        if result["busy"]:
            blockers.append("Arm is busy")
        result["ready"] = not blockers
        return result

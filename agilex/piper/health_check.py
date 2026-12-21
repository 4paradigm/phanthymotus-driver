"""Read-only diagnostics on the existing SocketCAN receiver."""
from common.vendor_runtime import action_schema, tool
from agilex.piper.control import ready_to_move
from agilex.piper.intent_control import public_error
from agilex.piper.monitor import fresh_gripper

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
        pass

    def stop(self):
        self._state = "idle"

    def dispatch(self, action, args):
        if set(args) - {"_tool_name", "instance_id", "action"}:
            raise ValueError("health_check does not accept action parameters")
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
        runtime = self.runtime
        blockers = []
        result = dict(ready=False, connected=False, fresh=False, can_interface=runtime.config.get("can_interface", "can0"),
                      motion_enabled=None, busy=None,
                      firmware=None, control_mode=None, teach_status=None, arm_status=None,
                      error_code=None, motor_faults=None, motors=None, gripper=None,
                      frame_age_ms={}, blockers=blockers)
        if not runtime.connection_lock.acquire(blocking=False):
            blockers.append("Connection changing; retry later")
            return result
        try:
            driver = runtime.driver
            if runtime.closed or driver is None:
                blockers.append("No active CAN connection; check arm_control")
                return result
            result.update(connected=True, firmware=runtime.firmware_version)
            if not result["firmware"]:
                try:
                    result["firmware"] = driver.firmware(query=False)
                except (AttributeError, RuntimeError):
                    # Firmware is optional and must never trigger a CAN query.
                    pass
            try:
                grip = fresh_gripper(driver.get_gripper())
                result["gripper"] = grip
                if not grip["enabled"] or grip["error_code"]:
                    blockers.append("Check gripper enable and fault status")
            except Exception as exc:
                blockers.append("Gripper: " + public_error(exc))
            try:
                state, motors, ages = driver.health_feedback()
                result.update(fresh=True, frame_age_ms=ages, motors=motors,
                              control_mode=state.control_mode, teach_status=state.teach_status,
                              arm_status=state.arm_status, error_code=state.error_code,
                              motor_faults=list(state.motor_faults))
                ready_to_move(state)
            except Exception as exc:
                blockers.append("Arm: " + public_error(exc))
            result.update(motion_enabled=runtime.motion_enabled, busy=runtime.gate.locked())
            if not result["motion_enabled"]:
                blockers.append("Motion permission is off")
            if result["busy"]:
                blockers.append("Arm is busy")
            result["ready"] = not blockers
            return result
        finally:
            runtime.connection_lock.release()

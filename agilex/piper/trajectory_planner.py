"""MoveIt-style Cartesian goal card for PiPER.

The adapter owns no inverse kinematics and no collision scene: it converts a
base-frame gripper-tip pose, a speed percentage and an action mode into the
already-guarded ``arm_control`` task API.  The SDK path planner behind that
card generates the actual joint trajectory; this module deliberately stays
thin so the existing permission, teaching-exit, limit and cancellation
contracts are reused unchanged.
"""
from __future__ import annotations

import math

from common.vendor_runtime import action_schema, tool
from agilex.piper.intent_control import CONTROL
from agilex.piper.unified_control import UnifiedControlPlugin

CARD = "trajectory_planner"
MODES = ("reset", "run", "stop")
POSE_FIELDS = ("x_mm", "y_mm", "z_mm", "roll_deg", "pitch_deg", "yaw_deg")
OFFICIAL_ZERO_JOINTS = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def enabled(config: dict) -> bool:
    """The card is opt-in, like the other hardware-touching extensions."""
    return (config.get(CARD) or {}).get("enabled", False) is True


def map_speed(percent: int) -> int:
    """Map the public 0-100 input onto the SDK's permitted 1-10 percent.

    0 is the slowest allowed speed and 100 the fastest; the relationship is
    linear and monotonic.  Stop is a separate mode, so 0 never means halt.
    """
    if isinstance(percent, bool) or not isinstance(percent, int) or not 0 <= percent <= 100:
        raise ValueError("speed_percent must be an integer from 0 to 100.")
    return 1 + (percent * 9) // 100


def _validate_speed(value) -> int:
    """Keep the public 0-100 value; translation performs the single mapping."""
    if isinstance(value, bool):
        raise ValueError("speed_percent must be an integer from 0 to 100.")
    if isinstance(value, str) and value.strip().isdigit():
        value = int(value.strip())
    if isinstance(value, float) and value.is_integer():
        value = int(value)
    if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 100:
        raise ValueError("speed_percent must be an integer from 0 to 100.")
    return value


def _parse_number(value, name: str, low: float, high: float) -> float:
    if value is None or value == "" or isinstance(value, bool):
        raise ValueError(f"{name} must be a finite number.")
    if isinstance(value, str):
        try:
            value = float(value)
        except ValueError as exc:
            raise ValueError(f"{name} must be a finite number.") from exc
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number.")
    if not low <= value <= high:
        raise ValueError(f"{name} must be within [{low:g}, {high:g}].")
    return float(value)


def translate(args: dict) -> tuple[str, dict]:
    """Pure adapter: public card arguments -> arm_control task arguments."""
    mode = args["mode"]
    if mode not in MODES:
        raise ValueError("mode must be reset, run or stop.")
    if mode == "stop":
        return "stop_motion", {}
    speed = map_speed(args["speed_percent"])
    if mode == "reset":
        # Ignore every supplied pose field.  A fixed official-zero target is
        # used even when an operator recorded a different Reset preset.
        return "set_joints", {"joints_deg": list(OFFICIAL_ZERO_JOINTS),
                              "joint_mode": "absolute", "speed_percent": speed}
    pose = [args[name] for name in POSE_FIELDS]
    return "pose", {"pose_mm_deg": pose, "motion_mode": "linear", "speed_percent": speed}


def planner_tool():
    actions = {
        "execute": (["mode", *POSE_FIELDS, "speed_percent"],
                    "Plan and execute the selected mode: reset to zero, run to the base-frame pose, or stop the active trajectory."),
        "start": ([], "Start the card; no connection, enable or motion."),
        "stop": ([], "Stop this card; do not release motor torque."),
        "info": ([], "Read the measured state and the last task result."),
    }
    props = {
        "mode": {"type": "string", "enum": list(MODES), "default": "run", "title": "模式",
                 "oneOf": [{"const": "reset", "title": "回零（reset）"},
                           {"const": "run", "title": "执行位姿（run）"},
                           {"const": "stop", "title": "停止运动（stop）"}]},
        "x_mm": {"type": "number", "minimum": -1000, "maximum": 1000, "title": "基座 X（mm）",
                 "description": "Gripper-tip target along the base X axis."},
        "y_mm": {"type": "number", "minimum": -1000, "maximum": 1000, "title": "基座 Y（mm）",
                 "description": "Gripper-tip target along the base Y axis."},
        "z_mm": {"type": "number", "minimum": -1000, "maximum": 1000, "title": "基座 Z（mm）",
                 "description": "Gripper-tip target along the base Z axis."},
        "roll_deg": {"type": "number", "minimum": -180, "maximum": 180, "title": "Roll（°）"},
        "pitch_deg": {"type": "number", "minimum": -180, "maximum": 180, "title": "Pitch（°）"},
        "yaw_deg": {"type": "number", "minimum": -180, "maximum": 180, "title": "Yaw（°）"},
        "speed_percent": {"type": "integer", "minimum": 0, "maximum": 100, "title": "速度（%）",
                          "description": "0 = slowest SDK setting, 100 = fastest; internally mapped to 1-10%."},
    }
    schema = action_schema(actions, props)
    schema["properties"]["action"].update(title="操作", default="execute",
        oneOf=[{"const": a, "title": text} for a, (_, text) in actions.items()])
    schema.update({"additionalProperties": False, "x-manual-execution": True,
                   "x-resource": "arm", "x-is-dangerous": True,
                   "x-hooks": {hook: {"action": "execute", "params": {"mode": "stop"}}
                               for hook in ("on_interrupt_motion", "on_interrupt_all")},
                   "x-completion": {"actions": ["execute"], "timeout": 90}})
    definition = tool(CARD, "actuator",
        "Trajectory planner: a base-frame gripper-tip goal (mm/deg), speed 0-100% and mode reset/run/stop. "
        "Requires a calibrated and verified gripper-tip TCP. Planning, limits, permission and cancellation "
        "are delegated to the existing Arm control card; there is no obstacle avoidance or strict straight-line guarantee.",
        schema)
    definition["title"] = "运动轨迹规划器"
    return definition


class TrajectoryPlannerPlugin(UnifiedControlPlugin):
    """Adapter plugin.  It shares one runtime with Arm control, so a planner
    run is cancelled by the same Stop path and appears in the same task log.
    """

    def get_tools(self):
        tools = [item for item in super().get_tools() if item["name"] != CARD]
        tools.append(planner_tool())
        return tools

    def _args(self, name, action, args):
        if name != CARD:
            return super()._args(name, action, args)
        schema = planner_tool()["inputSchema"]
        if action not in schema["properties"]["action"]["enum"]:
            raise ValueError("This action is not supported by the trajectory planner.")
        declared = set(schema["properties"])
        meta = {"action", "_tool_name", "instance_id"}
        unknown = set(args) - declared - meta
        if unknown:
            raise ValueError("Unexpected parameters for this action: " + ", ".join(sorted(unknown)))
        if action != "execute":
            return {k: v for k, v in args.items() if k not in meta}
        mode = args.get("mode") or schema["properties"]["mode"]["default"]
        if mode not in MODES:
            raise ValueError("mode must be reset, run or stop.")
        if mode == "stop":
            # Reset/stop deliberately ignore every supplied pose field.
            return {"mode": "stop"}
        result = {"mode": mode, "speed_percent": _validate_speed(args.get("speed_percent"))}
        if mode == "run":
            bounds = {"x_mm": (-1000, 1000), "y_mm": (-1000, 1000), "z_mm": (-1000, 1000),
                      "roll_deg": (-180, 180), "pitch_deg": (-180, 180), "yaw_deg": (-180, 180)}
            for key in POSE_FIELDS:
                low, high = bounds[key]
                result[key] = _parse_number(args.get(key), key, low, high)
        return result

    @staticmethod
    def _decorate(result, args, delegated, delegated_args):
        if not isinstance(result, dict):
            return result
        planner = {"card": CARD, "mode": args["mode"], "delegated_action": delegated,
                   "speed_requested_percent": args.get("speed_percent"),
                   "speed_effective_percent": delegated_args.get("speed_percent")}
        if args["mode"] == "run":
            planner["target_pose_mm_deg"] = list(delegated_args["pose_mm_deg"])
        elif args["mode"] == "reset":
            planner["target_joints_deg"] = list(delegated_args["joints_deg"])
        return {**result, "planner": planner}

    def dispatch(self, action, args):
        args = dict(args)
        if args.get("_tool_name", CARD) != CARD:
            return super().dispatch(action, args)
        checked = self._args(CARD, action, args)
        if action == "execute":
            if checked["mode"] == "stop":
                delegated, delegated_args = translate(checked)
                result = super().dispatch("stop_motion", {"_tool_name": CONTROL})
                return self._decorate(result, checked, delegated, delegated_args)
            # Keep the public operation/completion identity as
            # trajectory_planner/execute: the ACP callback and last_actions must
            # name the card the caller invoked, not the delegated arm_control
            # action.  public_call makes the shared runtime own the gate under
            # arm_control, so Stop still cancels this task; only the synchronous
            # worker (dispatch_sync) delegates to arm_control.
            if not self.config.get("async_actions", True):
                return self.dispatch_sync("execute", checked)
            previous = getattr(self.worker_context, "public_call", None)
            self.worker_context.public_call = (CONTROL, "execute")
            try:
                return self.run_async(CARD, "execute", checked)
            finally:
                self.worker_context.public_call = previous
        if action == "start":
            self.start(CARD)
            return {"state": "ready", "executed": False}
        if action == "stop":
            # Lifecycle stop must halt this card only.  request_stop(CARD) marks
            # the planner stopped without revoking Arm control's permission;
            # stop_motion() still cancels a shared in-flight arm task (the
            # runtime gate is owned by arm_control during execute).
            stopped = self.request_stop(CARD)
            motion = self.stop_motion()
            return {**stopped, "motion": motion}
        return super().dispatch(action, {**checked, "_tool_name": CONTROL})

    def dispatch_sync(self, action, args):
        if args.get("_tool_name", CARD) == CARD and action == "execute":
            checked = self._args(CARD, action, args)
            delegated, delegated_args = translate(checked)
            # Async worker: the outer run_async reserved the shared gate under
            # arm_control and set reserved=(CARD, execute); present that same
            # identity so the inner arm_control operation is nested and reuses
            # the held gate instead of acquiring a second one.
            # Synchronous path (async_actions: false): no gate is held yet, so
            # present the arm_control identity directly.  The gate must be owned
            # by arm_control for execute(mode="stop") to cancel an in-flight run.
            if getattr(self.worker_context, "reserved", None) == (CARD, "execute"):
                public_identity = (CARD, "execute")
            else:
                public_identity = (CONTROL, "execute")
            previous = getattr(self.worker_context, "public_call", None)
            previous_object = getattr(self.worker_context, "operation_object", None)
            self.worker_context.public_call = public_identity
            self.worker_context.operation_object = "arm"
            try:
                result = super().dispatch_sync(delegated, {**delegated_args, "_tool_name": CONTROL})
            except BaseException as exc:
                # Preserve planner metadata on cancelled/error ACP records: the
                # completion layer folds this payload into its terminal result.
                if not isinstance(getattr(exc, "completion_result", None), dict):
                    exc.completion_result = self._decorate({}, checked, delegated, delegated_args)
                raise
            finally:
                self.worker_context.public_call = previous
                self.worker_context.operation_object = previous_object
            return self._decorate(result, checked, delegated, delegated_args)
        return super().dispatch_sync(action, args)

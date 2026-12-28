"""Absolute single-joint targets through the Q1 custom upper-body controller."""
import math

from acp import PipeAction
from common.vendor_runtime import action_schema, tool
from loco import MotionCard
import waist

TOOL = "joint_command"
ACTION = "move_joint"
LIMITS_DEG = {
    "left_shoulder_pitch_joint": (-180, 90),
    "left_shoulder_roll_joint": (-5, 160),
    "left_shoulder_yaw_joint": (-90, 90),
    "left_elbow_joint": (-50, 95),
    "right_shoulder_pitch_joint": (-180, 90),
    "right_shoulder_roll_joint": (-160, 5),
    "right_shoulder_yaw_joint": (-90, 90),
    "right_elbow_joint": (-50, 95),
    **{name: tuple(sorted((sign * low, sign * high)))
       for name, _, low, high, sign in waist.WAIST.values()},
}

CONTROLS = {
    "start": ([], "启用单关节控制卡"),
    "stop": ([], "停用本卡并结束正在执行的单关节动作"),
    "stop_move": ([], "结束正在执行的单关节动作"),
    "info": ([], "查看状态"),
    "status": ([], "查看状态"),
}


def parameters(args):
    name = args.get("name")
    if not isinstance(name, str) or name not in LIMITS_DEG:
        raise ValueError("name 必须是受支持的腰部或手臂关节名称")
    unit, angle = args.get("unit", "deg"), args.get("angle")
    if unit not in ("deg", "rad"):
        raise ValueError("unit 只能是 deg 或 rad")
    low, high = LIMITS_DEG[name]
    if unit == "rad":
        low, high = math.radians(low), math.radians(high)
    if type(angle) not in (float, int) or not low <= angle <= high:
        raise ValueError(f"{name} 的目标角度应在 {low:g} 到 {high:g} {unit} 之间")
    result = {"name": name, "angle_rad": math.radians(angle) if unit == "deg" else float(angle)}
    for key, low, high, default in (
        ("duration_s", 0.5, waist.MAX_DURATION_S, waist.DEFAULT_DURATION_S),
        ("hold_s", 0, waist.MAX_HOLD_S, waist.DEFAULT_HOLD_S),
    ):
        value = args.get(key, default)
        if type(value) not in (float, int) or not low <= value <= high:
            raise ValueError(f"{key} 应在 {low:g} 到 {high:g} 秒之间")
        result[key] = float(value)
    return result


class JointCommandAction(PipeAction):
    """Report the single-joint motion after returning from custom upper mode."""


class JointCommandCard(MotionCard):
    PREFIX = TOOL
    ACTION_CLASS = JointCommandAction
    DISABLED_MESSAGE = "单关节控制卡已停用"

    def get_tool(self):
        schema = action_schema({
            ACTION: (["name", "angle", "unit", "duration_s", "hold_s", "confirm"],
                     "转到指定绝对角度，保持后回到起始姿态"),
            **CONTROLS,
        }, {
            "name": {"type": "string", "enum": list(LIMITS_DEG)},
            "angle": {"type": "number", "description": "按关节原始坐标定义的绝对目标角度"},
            "unit": {"type": "string", "enum": ["deg", "rad"], "default": "deg"},
            "duration_s": {"type": "number", "minimum": 0.5, "maximum": waist.MAX_DURATION_S,
                           "default": waist.DEFAULT_DURATION_S},
            "hold_s": {"type": "number", "minimum": 0, "maximum": waist.MAX_HOLD_S,
                       "default": waist.DEFAULT_HOLD_S},
            "confirm": {"type": "boolean", "description": "确认机器人已站稳且周围无障碍"},
        })
        schema["allOf"] = [{
            "if": {"properties": {"action": {"const": ACTION}}},
            "then": {"required": ["name", "angle", "confirm"],
                     "properties": {"confirm": {"const": True}}},
        }]
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["base", "waist", "arm_l", "arm_r"]
        schema["x-completion"] = {"actions": [ACTION], "timeout": 120}
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_move"},
                             "on_interrupt_all": {"action": "stop_move"}}
        return tool(TOOL, "actuator", "Q1 单关节控制。支持腰部和双臂的 10 个关节。"
                    "到达目标并保持后回到起始姿态，再恢复走跑模式。默认停用，需先 start。", schema)

    def dispatch(self, action, args):
        if action in (TOOL, "status"):
            action = "info"
        if action in CONTROLS:
            return self.request(action, {"_tool_name": TOOL})
        if action != ACTION:
            return None
        if args.get("confirm") is not True:
            return {"state": "rejected", "accepted": False, "error": "需要显式传入 confirm=true"}
        try:
            values = parameters(args)
        except ValueError as exc:
            return {"state": "rejected", "accepted": False, "error": str(exc)}
        return self.accept(ACTION, values, TOOL, ACTION)

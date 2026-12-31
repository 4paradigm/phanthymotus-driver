"""Absolute joint targets and a bounded right wrist circle on Q1's motion worker."""
import math
from threading import Event
from xml.etree.ElementTree import ParseError

from acp import PipeAction
from common.vendor_runtime import action_schema, tool
from loco import MotionCard
import waist

TOOL = "joint_command"
ACTION = "move_joint"
CIRCLE = "draw_right_circle"
PREVIEW = "preview_right_circle"
DEFAULT_RADIUS_MM = 6
MAX_RADIUS_MM = 100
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
    "stop": ([], "停用本卡并结束当前动作"),
    "stop_move": ([], "结束本卡的单关节动作或画圆"),
    "circle_trace": ([], "读取最近一次右手画圆的关节和腕部反馈"),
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


def checked_upper(model, positions):
    """Validate all ten values before holding any of them as commands."""
    import numpy as np

    values = np.asarray([positions[name] for name in waist.UPPER_JOINTS], dtype=float)
    for name, value in zip(waist.UPPER_JOINTS, values):
        low, high = model.upper_body_limits[name]
        if not low <= value <= high:
            raise ValueError(f"实测关节超限：{name}")
    return values


def circle_radius(args):
    radius = args.get("radius_mm", DEFAULT_RADIUS_MM)
    if type(radius) not in (int, float) or not DEFAULT_RADIUS_MM <= radius <= MAX_RADIUS_MM:
        raise ValueError(f"radius_mm 必须为 {DEFAULT_RADIUS_MM} 到 {MAX_RADIUS_MM} 之间的数字（毫米）")
    return radius


def prepare_circle(urdf_path, positions, cancel, radius_mm):
    from q1_ik import plan_command_circle
    from teleop_kinematics import Q1ArmKinematics

    model = Q1ArmKinematics(urdf_path)
    if not model.from_urdf:
        raise ValueError("未加载本机 Q1 URDF，无法画圆")
    held = checked_upper(model, positions)
    return model, (held, plan_command_circle(model, held[6:], held[:2], cancel, radius_mm / 1000))


class JointCommandAction(PipeAction):
    """Report the action after returning from custom upper mode."""


class JointCommandCard(MotionCard):
    PREFIX = TOOL
    ACTION_CLASS = JointCommandAction
    DISABLED_MESSAGE = "单关节控制卡已停用"

    def __init__(self, link, read_joints=None, urdf_path=None):
        super().__init__(link)
        self._read_joints = read_joints
        self._urdf_path = urdf_path

    def _preview(self, radius_mm):
        from joints import JOINT_NAMES
        from q1_ik import RATE_HZ

        if self._read_joints is None:
            return {"ok": False, "error": "关节反馈未连接"}
        q, error, age = self._read_joints()
        if error or q is None or len(q) != len(JOINT_NAMES) or age is None or not 0 <= age < waist.JOINT_FRESH_S:
            return {"ok": False, "error": error or "关节反馈不可用或已过期"}
        try:
            model, (held, path) = prepare_circle(self._urdf_path, dict(zip(JOINT_NAMES, q)), Event(), radius_mm)
        except (ValueError, RuntimeError, OSError, KeyError, ParseError) as exc:
            return {"ok": False, "error": str(exc)}
        entry = model.fk_arm("right", path.frames[path.approach_steps], waist=held[:2])
        return {"ok": True, "radius_mm": radius_mm, "radius_m": path.radius_m,
                "frame": "pelvis", "plane": "xy", "center_m": path.center.tolist(),
                "circle_start_m": entry["position"], "steps": len(path.frames),
                "approach_s": round(path.approach_steps / RATE_HZ, 2),
                "duration_s": round(len(path.frames) / RATE_HZ, 2), "start_rad": held[6:].tolist()}

    def get_tool(self):
        schema = action_schema({
            ACTION: (["name", "angle", "unit", "duration_s", "hold_s", "confirm"],
                     "转到指定绝对角度，保持后回到起始姿态"),
            PREVIEW: (["radius_mm"], "预检起手、右腕水平画圆和返回轨迹，不接管电机"),
            CIRCLE: (["radius_mm", "confirm"], "右腕移至起点，水平画一圈后返回原姿态"),
            **CONTROLS,
        }, {
            "name": {"type": "string", "enum": list(LIMITS_DEG)},
            "angle": {"type": "number", "description": "按关节原始坐标定义的绝对目标角度"},
            "unit": {"type": "string", "enum": ["deg", "rad"], "default": "deg"},
            "duration_s": {"type": "number", "minimum": 0.5, "maximum": waist.MAX_DURATION_S,
                           "default": waist.DEFAULT_DURATION_S},
            "hold_s": {"type": "number", "minimum": 0, "maximum": waist.MAX_HOLD_S,
                       "default": waist.DEFAULT_HOLD_S},
            "radius_mm": {"type": "number", "minimum": DEFAULT_RADIUS_MM, "maximum": MAX_RADIUS_MM,
                          "default": DEFAULT_RADIUS_MM, "description": "右腕画圆半径（毫米，6～100），大圆会先抬臂再画圆"},
            "confirm": {"type": "boolean", "description": "确认机器人已站稳且周围无障碍"},
        })
        schema["allOf"] = [{
            "if": {"properties": {"action": {"const": ACTION}}},
            "then": {"required": ["name", "angle", "confirm"],
                     "properties": {"confirm": {"const": True}}},
        }, {
            "if": {"properties": {"action": {"const": CIRCLE}}},
            "then": {"required": ["confirm"], "properties": {"confirm": {"const": True}}},
        }]
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["base", "waist", "arm_l", "arm_r"]
        schema["x-completion"] = {"actions": [ACTION, CIRCLE], "timeout": 240}
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_move"},
                             "on_interrupt_all": {"action": "stop_move"}}
        return tool(TOOL, "actuator", "Q1 单关节控制与右手画圆。支持腰部和双臂的 10 个关节。"
                    "默认停用，执行动作前需先 start。", schema)

    def dispatch(self, action, args):
        if action in (TOOL, "status"):
            action = "info"
        if action in CONTROLS:
            return self.request(action, {"_tool_name": TOOL})
        if action in (PREVIEW, CIRCLE):
            try:
                radius = circle_radius(args)
            except ValueError as exc:
                return {"ok": False, "state": "rejected", "accepted": False, "error": str(exc)}
            if action == PREVIEW:
                return self._preview(radius)
        if action not in (ACTION, CIRCLE):
            return None
        if args.get("confirm") is not True:
            return {"state": "rejected", "accepted": False, "error": "需要显式传入 confirm=true"}
        if action == CIRCLE:
            return self.accept(CIRCLE, {"urdf_path": self._urdf_path, "radius_mm": radius}, TOOL, CIRCLE)
        try:
            values = parameters(args)
        except ValueError as exc:
            return {"state": "rejected", "accepted": False, "error": str(exc)}
        return self.accept(ACTION, values, TOOL, ACTION)

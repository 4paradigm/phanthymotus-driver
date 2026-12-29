"""Motus actions for the Q1 walking controller and waist.

WaistCard lives here because the vendor subprocess imports waist.py, which must
stay free of ROS and driver runtime dependencies.
"""
import math
import multiprocessing
import os
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from acp import LocoAction, WaistAction
from servo_limits import MAX_VX_M_S, MAX_VY_M_S, MAX_YAW_RAD_S, MIN_LINEAR_M_S, MIN_YAW_RAD_S
import waist

# Per-axis software input floors. The timed card takes yaw in degrees/s.
MIN_YAW_DEG_S = math.degrees(MIN_YAW_RAD_S)
MAX_YAW_DEG_S = math.degrees(MAX_YAW_RAD_S)
MIN_FORWARD_M = 0.30

FIELDS = {
    "vx": ("前进速度（m/s，负值后退）", -MAX_VX_M_S, MAX_VX_M_S, 0),
    "vy": ("左移速度（m/s，负值右移）", -MAX_VY_M_S, MAX_VY_M_S, 0),
    "vyaw": ("左转角速度（°/s，负值右转）", -MAX_YAW_DEG_S, MAX_YAW_DEG_S, 0),
    "duration": ("名义时长（秒），标定速度下按方向调整发令时长，最长 5 秒", 0.1, 5, 1),
}
RELATIVE_TOOL = "loco_relative_move"
TIMED = {"move": (list(FIELDS), "定时移动")}
RELATIVE = {
    "move_distance": (["x_m", "y_m"], f"保持朝向移动。纯前进至少 {MIN_FORWARD_M:.2f} m，其他方向至少 0.10 m"),
    "rotate": (["angle_deg"], "原地定角"),
}
CONTROLS = {
    "stop_move": ([], "停止本卡移动"),
    "status": ([], "查看移动状态"),
    "info": ([], "查看移动指令状态"),
    "start": ([], "启用移动卡"),
    "stop": ([], "停用移动卡；若当前任务属于本卡则取消"),
}


def timed_publish_duration(vx, vy, vyaw, duration):
    """Map nominal seconds to command seconds at the calibrated single-axis speeds."""
    if vy or (vx and vyaw):
        return duration
    if abs(vyaw) == 45:
        key, default = ("Q1_LEFT_TURN_SCALE", 1.24) if vyaw > 0 else ("Q1_RIGHT_TURN_SCALE", 1.30)
        scale = float(os.getenv(key) or default)
        if not math.isfinite(scale) or scale < 0.1:
            raise ValueError(f"{key} must be finite and at least 0.1")
        return min(5.0, max(0.1, duration * scale))
    if abs(vx) != 0.20:
        return duration

    # The middle anchor is 49 cm forward or 80 cm backward at 0.20 m/s.
    if vx > 0:
        key, middle, default = "Q1_FORWARD_TIMES_S", 2.45, "1.565,2,4.468"
    else:
        key, middle, default = "Q1_REVERSE_TIMES_S", 4.0, "2.573,4.133333333333333,5"
    first, mid, last = map(float, (os.getenv(key) or default).split(","))
    if not 0.1 <= first <= mid <= last <= 5:
        raise ValueError(f"{key} must contain three nondecreasing times in [0.1, 5]")
    if duration > middle:
        return mid + (last - mid) * (duration - middle) / (5 - middle)

    # Extend the first segment to 1 s, then taper to the minimum command at 0.1 s.
    slope = (mid - first) / (middle - 2)
    if duration < 1:
        at_one = max(0.1, first - slope)
        return 0.1 + (at_one - 0.1) * (duration - 0.1) / 0.9
    return max(0.1, first + slope * (duration - 2))


def move_parameters(args):
    values = {}
    for key, (label, minimum, maximum, default) in FIELDS.items():
        value = args.get(key, default)
        if type(value) not in (int, float) or not minimum <= value <= maximum:
            raise ValueError(f"{label}应在 {minimum} 到 {maximum} 之间")
        if key != "duration":
            threshold = MIN_YAW_DEG_S if key == "vyaw" else MIN_LINEAR_M_S
            if 0 < abs(value) < threshold:
                raise ValueError(f"{label}应为 0 或绝对值至少 {threshold}")
        values[key] = float(value)
    if not any(values[key] for key in ("vx", "vy", "vyaw")):
        raise ValueError("至少填写一个非零速度，停车请使用 stop_move")
    values["publish_duration"] = timed_publish_duration(**values)
    return values


class MotionCard:
    """What the cards on the one motion worker share: the link request and the lifecycle."""

    ACTION_CLASS: type
    DISABLED_MESSAGE: str

    def __init__(self, link):
        self.link = link

    def start(self):
        pass

    def stop(self):
        pass

    def request(self, action, values):
        result = self.link.request("locomotion", (action, values), 2)
        if result.get("disabled"):
            result = {key: value for key, value in result.items() if key != "disabled"}
            result["error"] = self.DISABLED_MESSAGE
            return result
        if "message" in result and "error" not in result and result.get("state") in {"initializing", "unknown"}:
            return {**result, "error": result["message"]}
        return result

    def response_sent(self, action_id):
        if isinstance(action_id, self.ACTION_CLASS):
            action_id.notify_completion()

    def accept(self, action, values, tool_name, label):
        """Hand *action* to the worker with a completion pipe; an accepted one gets an ACP id."""
        receiver, sender = multiprocessing.Pipe(duplex=False)
        try:
            with sender:
                reply = self.request(action, {**values, "_tool_name": tool_name, "_completion": sender})
            if reply.get("accepted"):
                action_id = self.ACTION_CLASS(f"q1_{tool_name}_{uuid4().hex}", receiver, tool_name, label)
                return {**reply, "action_id": action_id}
        except BaseException:
            receiver.close()
            raise
        receiver.close()
        return reply


class LocoCard(MotionCard):
    PREFIX = "loco"
    ACTION_CLASS = LocoAction
    DISABLED_MESSAGE = "移动卡已停用"

    def get_tools(self):
        timed = action_schema({**TIMED, **CONTROLS}, {
            key: {"type": "number", "description": label, "minimum": low, "maximum": high, "default": default}
            for key, (label, low, high, default) in FIELDS.items()
        })
        relative = action_schema({**RELATIVE, **CONTROLS}, {
            "x_m": {"type": "number", "description": f"起步机身系前后目标（m，正前负后。y_m 为 0 时，前进至少 {MIN_FORWARD_M:.2f} m）",
                    "minimum": -1, "maximum": 1, "default": 0},
            "y_m": {"type": "number", "description": "起步机身系左右目标（m，正左负右）",
                    "minimum": -1, "maximum": 1, "default": 0},
            "angle_deg": {"type": "number", "description": "原地旋转角度（°，正左负右，绝对值至少 5）",
                          "minimum": -180, "maximum": 180},
        })
        for schema, actions in ((timed, TIMED), (relative, RELATIVE)):
            schema["x-resource"] = "base"
            schema["x-completion"] = {"actions": list(actions), "timeout": 90}
        return [tool("loco", "actuator", "Q1 速度与时间开环移动，收步后上报完成。", timed),
                tool(RELATIVE_TOOL, "actuator", "Q1 里程计闭环平移与原地转向。", relative)]

    def dispatch(self, action, args):
        tool_name = args["_tool_name"]
        if action in (tool_name, "status"):
            action = "info"
        if action in CONTROLS:
            return self.request(action, {"_tool_name": tool_name})
        if tool_name == self.PREFIX and action in TIMED:
            values = move_parameters(args)
        elif tool_name == RELATIVE_TOOL and action == "rotate":
            angle = args.get("angle_deg")
            if type(angle) not in (int, float) or not 5 <= abs(angle) <= 180:
                raise ValueError("原地转角的绝对值应在 5 到 180 度之间")
            values = {"angle_deg": angle}
        elif tool_name == RELATIVE_TOOL and action == "move_distance":
            x, y = args.get("x_m", 0), args.get("y_m", 0)
            if type(x) not in (int, float) or type(y) not in (int, float):
                raise ValueError("目标坐标 x_m、y_m 必须为数字")
            if y == 0 and 0 < x < MIN_FORWARD_M:
                raise ValueError(f"纯前进距离至少为 {MIN_FORWARD_M:.2f} m，请增大 x_m")
            if not 0.10 <= math.hypot(x, y) <= 1.0:
                raise ValueError("目标点 (x_m, y_m) 到起点的直线距离应在 0.10 到 1.00 米之间")
            values = {"x_m": x, "y_m": y}
        else:
            return None

        return self.accept(action, values, tool_name, action)


class WaistCard(MotionCard):
    """Waist turns share the base's motion worker, so they exclude loco and presets."""

    PREFIX = waist.TOOL
    ACTION_CLASS = WaistAction
    CONTROLS = {
        "stop_move": ([], "停止腰部转动并回正"),
        "status": ([], "查看腰部转动状态"),
        "info": ([], "查看腰部指令状态"),
        "start": ([], "启用腰部卡"),
        "stop": ([], "停用腰部卡；若当前任务属于本卡则取消"),
    }
    DISABLED_MESSAGE = "腰部卡已停用"

    def get_tools(self):
        properties = {key: {"type": "number", "description": label, "minimum": low, "maximum": high,
                            "default": 0}
                      for key, (_, label, low, high, _sign) in waist.WAIST.items()}
        properties["hold_s"] = {"type": "number", "description": "到位后保持时长（秒）；为 0 时回报的实测角度是转动途中的值",
                                "minimum": 0, "maximum": waist.MAX_HOLD_S, "default": waist.DEFAULT_HOLD_S}
        properties["duration_s"] = {
            "type": "number", "minimum": 0.5, "maximum": waist.MAX_DURATION_S,
            "default": waist.DEFAULT_DURATION_S,
            "description": "单程过渡时长（秒），只能放慢；角度大时按限速自动延长"}
        properties["keep"] = {"type": "boolean", "default": False,
                              "description": "到位后一直保持不回正；保持中再发 turn 按相对角度转动，用 center 回正"}
        properties["confirm"] = {"type": "boolean", "description": "确认现场条件后必须显式传 true；腰部和双臂会动"}
        schema = action_schema({**waist.TURN, **waist.CENTER, **self.CONTROLS}, properties)
        schema["allOf"] = [{
            "if": {"properties": {"action": {"enum": list(waist.TURN)}}, "required": ["action"]},
            "then": {"required": ["confirm"], "properties": {"confirm": {"const": True}}},
        }]
        # BIPED_CUSTOM_UPPER takes both arms as well, and the base must stand still.
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["base", "waist", "arm_l", "arm_r"]
        schema["x-completion"] = {"actions": list(waist.TURN) + list(waist.CENTER), "timeout": 120}
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_move"},
                             "on_interrupt_all": {"action": "stop_move"}}
        return [tool(waist.TOOL, "actuator",
                     "Q1 腰部转动：切到官方二开上肢模式，手臂保持原位，腰部平滑转到目标；keep 为 false 时"
                     "保持后回正并恢复走跑模式，keep 为 true 时到位后一直保持，期间可按相对角度继续转动，center 回正。",
                     schema)]

    def dispatch(self, action, args):
        if action in (waist.TOOL, "status"):
            action = "info"
        if action in self.CONTROLS:
            return self.request(action, {"_tool_name": waist.TOOL})
        if action in waist.CENTER:
            return self.accept(action, {}, waist.TOOL, action)
        if action != "turn":
            return None
        if args.get("confirm") is not True:
            return {"state": "idle", "accepted": False,
                    "error": "腰部转动需要显式传入布尔值 confirm=true；请先确认机器人周围无障碍，未发送任何指令"}
        return self.accept(waist.ACTION, waist.turn_parameters(args), waist.TOOL, waist.ACTION)

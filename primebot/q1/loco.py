"""Motus actions for the Q1 walking controller."""
import math
import multiprocessing
from threading import RLock
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from acp import LocoAction

MIN_YAW_DEG_S = math.degrees(0.2)
MAX_YAW_DEG_S = math.degrees(1.0)
MIN_FORWARD_M = 0.30

FIELDS = {
    "vx": ("前进速度（m/s，负值后退）", -0.5, 0.5, 0),
    "vy": ("左移速度（m/s，负值右移）", -0.5, 0.5, 0),
    "vyaw": ("左转角速度（°/s，负值右转）", -MAX_YAW_DEG_S, MAX_YAW_DEG_S, 0),
    "duration": ("持续时间（秒）", 0.1, 5, 1),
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
    "stop": ([], "停用移动卡并取消当前任务"),
}


def move_parameters(args):
    values = {}
    for key, (label, minimum, maximum, default) in FIELDS.items():
        value = args.get(key, default)
        if type(value) not in (int, float) or not minimum <= value <= maximum:
            raise ValueError(f"{label}应在 {minimum} 到 {maximum} 之间")
        if key != "duration":
            threshold = MIN_YAW_DEG_S if key == "vyaw" else 0.2
            if 0 < abs(value) < threshold:
                raise ValueError(f"{label}应为 0 或绝对值至少 {threshold}")
        values[key] = float(value)
    if not any(values[key] for key in ("vx", "vy", "vyaw")):
        raise ValueError("至少填写一个非零速度，停车请使用 stop_move")
    return values


class LocoCard:
    PREFIX = "loco"

    def __init__(self, link):
        self.link = link
        self.handoff_lock = RLock()
        self._servo = None
        self._motion_may_be_active = False

    def bind_servo(self, servo):
        self._servo = servo

    def servo_start_error(self):
        # The caller holds handoff_lock through the subscription setup. Query
        # the motion worker after an attempted move, including an uncertain IPC
        # reply. A robot connection is optional for a fresh dry-run session.
        if not self._motion_may_be_active:
            return None
        status = self.request("info", {"_tool_name": self.PREFIX})
        if status.get("busy") is False and not status.get("error"):
            self._motion_may_be_active = False
            return None
        if status.get("busy") is True:
            return {"state": "busy", "message": "底盘移动尚未结束，暂不能启动速度流空跑"}
        return {"state": "error", "message": "暂无法确认底盘移动已结束"}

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

    def start(self):
        pass

    def stop(self):
        pass

    def response_sent(self, action_id):
        if isinstance(action_id, LocoAction):
            action_id.notify_completion()

    def dispatch(self, action, args):
        tool_name = args["_tool_name"]
        if action in (tool_name, "status"):
            action = "info"
        if action in CONTROLS:
            if action in ("stop", "stop_move") and self._servo is not None:
                with self.handoff_lock:
                    self._servo.stop()
                    return self.request(action, {"_tool_name": tool_name})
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

        receiver, sender = multiprocessing.Pipe(duplex=False)
        try:
            with sender, self.handoff_lock:
                if self._servo is not None:
                    self._servo.stop()
                self._motion_may_be_active = True
                reply = self.request(action, {**values, "_tool_name": tool_name, "_completion": sender})
            if reply.get("accepted"):
                action_id = f"q1_{tool_name}_{uuid4().hex}"
                return {**reply, "action_id": LocoAction(action_id, receiver, tool_name, action)}
        except BaseException:
            receiver.close()
            raise
        receiver.close()
        return reply

    def request(self, action, values):
        result = self.link.request("locomotion", (action, values), 2)
        if "message" in result and "error" not in result and result.get("state") in {"initializing", "unknown"}:
            return {**result, "error": result["message"]}
        return result

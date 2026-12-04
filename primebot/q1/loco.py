"""Motus actions for the Q1 walking controller."""
import json
import math
import multiprocessing
import os
import ssl
import time
import urllib.request
from threading import Lock, Thread
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from acp import after_mcp_response

MIN_YAW_DEG_S = math.degrees(0.2)
MAX_YAW_DEG_S = math.degrees(1.0)

FIELDS = {
    "vx": ("前进速度（m/s，负值后退）", -0.5, 0.5, 0),
    "vy": ("左移速度（m/s，负值右移）", -0.5, 0.5, 0),
    "vyaw": ("左转角速度（°/s，负值右转）", -MAX_YAW_DEG_S, MAX_YAW_DEG_S, 0),
    "duration": ("持续时间（秒）", 0.1, 5, 1),
}
RELATIVE_TOOL = "loco_relative_move"
TIMED = {"move": (list(FIELDS), "定时移动")}
RELATIVE = {
    "move_distance": (["x_m", "y_m"], "保持朝向，移动到相对目标点"),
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


def report_completion(receiver, action_id, tool_name, action):
    # The motion worker owns the only writer after acceptance. EOF also reports
    # a reader-process exit to Core, which is waiting in a separate process.
    with receiver:
        try:
            result = receiver.recv()
        except (EOFError, OSError):
            result = {"state": "failed", "busy": False, "action": action,
                      "message": "Q1 运控进程在返回动作结果前退出"}
    status = {"completed": "completed", "stopped": "cancelled", "failed": "error"}[result["state"]]
    payload = {"tool": tool_name, "action_id": action_id, "status": status,
               "result": result, "ts": time.time()}
    endpoint = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    req = urllib.request.Request(endpoint + "/api/acp/complete", data=json.dumps(payload).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=3, context=ssl._create_unverified_context()) as response:
            if json.load(response).get("ok") is not True:
                raise ValueError("Core did not accept completion")
    except (OSError, ValueError) as exc:
        print(f"[loco] ACP {action_id}: {exc}", flush=True)


class LocoCard:
    PREFIX = "loco"

    def __init__(self):
        self.commands, self.robot_end = multiprocessing.get_context("spawn").Pipe()
        self.lock = Lock()
        self.request_id = 0

    def get_tools(self):
        timed = action_schema({**TIMED, **CONTROLS}, {
            key: {"type": "number", "description": label, "minimum": low, "maximum": high, "default": default}
            for key, (label, low, high, default) in FIELDS.items()
        })
        relative = action_schema({**RELATIVE, **CONTROLS}, {
            "x_m": {"type": "number", "description": "起步机身系前后目标（m，正前负后）",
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
                tool(RELATIVE_TOOL, "actuator", "Q1 里程计闭环平移（直线目标距离 0.10–1.00 m）与原地转向。", relative)]

    def start(self):
        pass

    def stop(self):
        # Keep the vendor endpoint available for a restarted DDS reader until shutdown.
        with self.lock:
            self.commands.close()
            self.robot_end.close()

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
            if (type(x) not in (int, float) or type(y) not in (int, float)
                    or not 0.10 <= math.hypot(x, y) <= 1.0):
                raise ValueError("目标点 (x_m, y_m) 到起点的直线距离应在 0.10 到 1.00 米之间")
            values = {"x_m": x, "y_m": y}
        else:
            return None

        receiver, sender = multiprocessing.Pipe(duplex=False)
        try:
            with sender:
                reply = self.request(action, {**values, "_tool_name": tool_name, "_completion": sender})
            if reply.get("accepted"):
                action_id = f"q1_{tool_name}_{uuid4().hex}"
                def start_notifier():
                    try:
                        Thread(target=report_completion, args=(receiver, action_id, tool_name, action), daemon=False).start()
                    except RuntimeError:
                        report_completion(receiver, action_id, tool_name, action)

                after_mcp_response(start_notifier)
                return {**reply, "action_id": action_id}
        except BaseException:
            receiver.close()
            raise
        receiver.close()
        return reply

    def request(self, action, values):
        with self.lock:
            self.request_id += 1
            deadline = time.monotonic() + 2
            try:
                self.commands.send((self.request_id, deadline, action, values))
                while self.commands.poll(max(0, deadline - time.monotonic())):
                    request_id, result = self.commands.recv()
                    if request_id == self.request_id:
                        return result
            except (EOFError, OSError):
                return {"error": "Q1 运控进程已断开"}
            return {"error": "等待 Q1 运控进程超时，请查看 info"}

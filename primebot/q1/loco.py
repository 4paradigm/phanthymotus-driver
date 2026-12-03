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

from common.vendor_runtime import action_schema, after_mcp_response, tool

MIN_YAW_DEG_S = math.degrees(0.2)
MAX_YAW_DEG_S = math.degrees(1.0)

FIELDS = {
    "vx": ("前进速度（m/s，负值后退）", -0.5, 0.5, 0),
    "vy": ("左移速度（m/s，负值右移）", -0.5, 0.5, 0),
    "vyaw": ("左转角速度（°/s，负值右转）", -MAX_YAW_DEG_S, MAX_YAW_DEG_S, 0),
    "duration": ("持续时间（秒）", 0.1, 5, 1),
}
TARGETS = {
    "move_distance": ("distance_m", "前进距离（m，负值后退）", 1.0, 0.10),
    "rotate": ("angle_deg", "左转角度（°，负值右转）", 180.0, 5.0),
}
ACTIONS = {
    "move": (list(FIELDS), "定时移动"),
    "move_distance": (["distance_m"], "前后定距"),
    "rotate": (["angle_deg"], "原地定角"),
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


def report_completion(receiver, action_id, action):
    # The motion worker owns the only writer after acceptance. EOF also reports
    # a reader-process exit to Core, which is waiting in a separate process.
    with receiver:
        try:
            result = receiver.recv()
        except (EOFError, OSError):
            result = {"state": "failed", "busy": False, "action": action,
                      "message": "Q1 运控进程在返回动作结果前退出"}
    status = {"completed": "completed", "stopped": "cancelled", "failed": "error"}[result["state"]]
    payload = {"tool": "loco", "action_id": action_id, "status": status,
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

    def get_tool(self):
        schema = action_schema(ACTIONS, {
            key: {"type": "number", "description": label, "minimum": low, "maximum": high, "default": default}
            for key, (label, low, high, default) in FIELDS.items()
        })
        schema["x-resource"] = "base"
        schema["x-completion"] = {"actions": ["move", *TARGETS], "timeout": 90}
        for field, label, limit, minimum in TARGETS.values():
            schema["properties"][field] = {"type": "number", "description": f"{label}，绝对值至少 {minimum:g}",
                                           "minimum": -limit, "maximum": limit}
        return tool(self.PREFIX, "actuator", "Q1 定时移动、前后定距和原地定角：稳定站立时自动准备行走模式，折叠或未就绪时返回原因。动作结束后自动上报结果，可用 status 查询或用 stop_move 中止。", schema)

    def start(self):
        pass

    def stop(self):
        # Keep the vendor endpoint available for a restarted DDS reader until shutdown.
        with self.lock:
            self.commands.close()
            self.robot_end.close()

    def dispatch(self, action, args):
        if action in (self.PREFIX, "status"):
            action = "info"
        if action not in ACTIONS:
            return None
        values = move_parameters(args) if action == "move" else {}
        if action in TARGETS:
            field, label, limit, minimum = TARGETS[action]
            value = args.get(field)
            if type(value) not in (int, float) or not minimum <= abs(value) <= limit:
                raise ValueError(f"{label}的绝对值应在 {minimum:g} 到 {limit:g} 之间")
            values = {field: float(value)}
        if action != "move" and action not in TARGETS:
            return self.request(action, values)

        receiver, sender = multiprocessing.Pipe(duplex=False)
        try:
            with sender:
                reply = self.request(action, {**values, "_completion": sender})
            if reply.get("accepted"):
                action_id = f"q1_loco_{uuid4().hex}"
                def start_notifier():
                    try:
                        Thread(target=report_completion, args=(receiver, action_id, action), daemon=False).start()
                    except RuntimeError:
                        report_completion(receiver, action_id, action)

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

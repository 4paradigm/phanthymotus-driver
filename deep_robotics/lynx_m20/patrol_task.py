"""M20 Pro sequential patrol over basic_server."""
import copy
import json
import math
import threading
import time

from common.vendor_runtime import action_schema, tool

GAIT = {"agile_flat": 0x3002, "agile_stairs": 0x3003}
OPTIONS = {"point_type": [1, 0, 3], "gait": list(GAIT), "speed": [0, 1, 2],
           "manner": [0, 1], "obs_mode": [0, 1], "nav_mode": [1, 0]}
FIELDS = {k: {"type": "number"} for k in ("x", "y", "yaw")}
FIELDS["timeout"] = {"type": "number", "exclusiveMinimum": 0, "default": 120}
for key, choices in OPTIONS.items():
    FIELDS[key] = {"type": "string" if key == "gait" else "integer",
                   "enum": choices, "default": choices[0]}


def waypoint(p):
    if not isinstance(p, dict) or p.keys() - FIELDS.keys():
        raise ValueError("invalid waypoint")
    v = {"timeout": 120, **{k: a[0] for k, a in OPTIONS.items()}, **p}
    for k in ("x", "y", "yaw", "timeout"):
        if type(v.get(k)) not in (int, float) or not math.isfinite(v[k]):
            raise ValueError(k)
    if v["timeout"] <= 0:
        raise ValueError("timeout")
    for k, choices in OPTIONS.items():
        if type(v[k]) is not type(choices[0]) or v[k] not in choices:
            raise ValueError(k)
    return v["timeout"], dict(Value=0, MapID=0, PosX=v["x"], PosY=v["y"], PosZ=0,
                              AngleYaw=v["yaw"], PointInfo=v["point_type"], Gait=GAIT[v["gait"]],
                              Speed=v["speed"], Manner=v["manner"], ObsMode=v["obs_mode"],
                              NavMode=v["nav_mode"])


def code(value):
    if type(value) is int:
        return value
    if isinstance(value, str):
        return int(value, 16 if value.lower().startswith("0x") else 10)
    raise ValueError("invalid native feedback")


class PatrolTask:
    def __init__(self, nodes, namespace):
        self.nodes = nodes
        self.topic = f"/{namespace}/lynx_m20/patrol_task/state"
        self.lock = threading.RLock()
        self.done = threading.Event()
        self.worker = None
        self.publisher = None
        self.interrupt = threading.Event()
        self.active = False
        self.report = dict(state="idle", index=None, results=[], reason=None)

    def get_tool(self):
        actions = {"start": (["waypoints"], "顺序执行航点，立即移动"),
                   "pause": ([], "取消当前目标并保留进度"), "resume": ([], "重新下发当前点"),
                   "cancel": ([], "终止巡检"), "status": ([], "读取任务状态")}
        schema = action_schema(actions, {"waypoints": {"type": "array", "minItems": 1,
            "items": {"type": "object", "required": ["x", "y", "yaw"],
                      "additionalProperties": False, "properties": FIELDS}}})
        return tool("patrol_task", "actuator", "M20 Pro 多点顺序巡检，坐标 m，偏航 rad，超时 s",
                    schema, topic_out=[{"topic": self.topic, "format": "data/json"}])

    def prepare(self):
        from std_msgs.msg import String
        self.message = String
        self.publisher = self.nodes.core.create_publisher(String, self.topic, 1)

    def start(self):
        self.worker = threading.Thread(target=self.run, daemon=True, name="m20-patrol")
        self.worker.start()

    def run(self):
        while not self.done.wait(0.25):
            self.tick()

    def stop(self):
        self.done.set()
        with self.lock:
            if self.active or self.report["state"] == "paused":
                self.finish("cancelled", "shutdown")
        if self.worker:
            self.worker.join(timeout=2)

    def publish(self):
        if self.publisher:
            try:
                self.publisher.publish(self.message(data=json.dumps(self.report)))
            except Exception as exc:
                self.report["publish_error"] = str(exc)

    def request(self, kind, cmd=1, items=None):
        return self.nodes.native.request(kind, cmd, items)["PatrolDevice"]["Items"]

    def guard(self):
        if self.interrupt.is_set():
            raise ValueError("soft_estop")
        basic = self.request(1002, 6)
        basic = basic.get("BasicStatus", basic)
        if code(basic["HES"]) != 0:
            raise ValueError("hard_estop")
        if code(basic["ControlUsageMode"]) != 1:
            raise ValueError("navigation_mode_required")
        pose = self.request(1007, 2)
        if code(pose.get("ErrorCode", 0)) or code(pose["Location"]):
            raise ValueError("localization")
        self.nodes.check_patrol_motion()

    def feedback(self):
        data = self.request(1007)
        self.record(data)
        return code(data["Status"]), code(data["ErrorCode"])

    def record(self, data):
        self.report.update(status=data.get("Status"), error_code=data.get("ErrorCode"))
        self.current.update(status=data.get("Status"), error_code=data.get("ErrorCode"))
        if code(data.get("Value", 0)) != 0:
            raise ValueError("unexpected_target")

    def send(self):
        i = self.report["index"]
        self.current = self.report["results"][i]
        self.current.update(state="running", reason=None)
        self.report.update(state="running", reason=None, status=None, error_code=None)
        self.guard()
        status, error = self.feedback()
        if status not in (0, 4) or error not in (0, 0x2300, 0x2302):
            raise ValueError("navigation_unavailable")
        duration, items = self.route[i]
        if self.interrupt.is_set():
            raise ValueError("soft_estop")
        if self.done.is_set():
            raise ValueError("shutdown")
        self.deadline = time.monotonic() + duration
        self.active = True
        ack = self.request(1003, 1, items)
        self.record(ack)
        if code(ack["ErrorCode"]) != 0 or code(ack.get("Status", 0)) not in range(6):
            raise ValueError("goal_rejected")
        self.seen = code(ack.get("Status", 0)) in (1, 2, 3, 5)

    def finish(self, state, reason=None):
        if self.active:
            try:
                reply = self.request(1004)
                self.report["cancel_code"] = reply.get("ErrorCode")
                if code(reply["ErrorCode"]) != 0:
                    raise ValueError("cancel_rejected")
                data = self.request(1007)
                if code(data["Status"]) not in (0, 4) or code(data["ErrorCode"]) not in (0, 0x2302):
                    raise ValueError("still_active")
                self.active = False
            except Exception as exc:
                state = "failed"
                reason = f"{reason or state}: cancel_unconfirmed ({exc})"
        self.current.update(state=state, reason=reason)
        self.report.update(state=state, reason=reason, stop_unconfirmed=self.active)
        self.publish()

    def tick(self):
        with self.lock:
            if self.report["state"] != "running":
                return
            try:
                if time.monotonic() >= self.deadline:
                    raise ValueError("timeout")
                self.guard()
                status, error = self.feedback()
                if time.monotonic() >= self.deadline:
                    raise ValueError("timeout")
                if error not in (0, 0x2300) or status not in range(6):
                    raise ValueError("target_failed")
                if status in (1, 2, 3, 5) and error == 0:
                    self.seen = True
                elif self.seen and (status == 4 or error == 0x2300):
                    self.active = False
                    self.current["state"] = "completed"
                    if self.report["index"] + 1 == len(self.route):
                        self.report["state"] = "completed"
                    else:
                        self.report["index"] += 1
                        self.send()
                elif self.seen:
                    raise ValueError("unexpected_idle")
                self.publish()
            except Exception as exc:
                self.finish("failed", str(exc) or type(exc).__name__)

    def dispatch(self, action, args):
        with self.lock:
            state = self.report["state"]
            if action == "info" or (action == "start" and "waypoints" not in args):
                return {"state": "ready" if action == "info" else "running",
                        "topic_out": self.get_tool()["topic_out"]}
            if action == "status":
                return copy.deepcopy(self.report)
            if action in ("cancel", "stop"):
                if self.active or state == "paused":
                    self.finish("cancelled")
            elif action == "pause" and state == "running":
                self.finish("paused")
            elif (action == "start" and not self.active and state != "paused") or (
                    action == "resume" and state == "paused"):
                if action == "start":
                    points = args.get("waypoints")
                    if not isinstance(points, list) or not points:
                        raise ValueError("waypoints required")
                    self.route = [waypoint(p) for p in points]
                    self.interrupt.clear()
                    self.report = dict(index=0, results=[dict(state="pending") for _ in points])
                try:
                    self.send()
                    self.publish()
                except Exception as exc:
                    self.finish("failed", str(exc) or type(exc).__name__)
            else:
                raise ValueError(f"cannot {action} while {state}")
            return copy.deepcopy(self.report)

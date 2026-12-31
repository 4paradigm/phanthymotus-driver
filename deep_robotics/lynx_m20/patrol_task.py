"""M20 Pro sequential patrol over basic_server."""
import copy
import json
import math
import threading
import time
from uuid import uuid4

from common.snapshot_archive import acp_notify

from common.vendor_runtime import action_schema, tool

GAIT = {"agile_flat": 0x3002, "agile_stairs": 0x3003}
OPTIONS = {"point_type": [1, 0], "gait": list(GAIT), "speed": [0, 1, 2],
           "manner": [0, 1], "obs_mode": [0, 1], "nav_mode": [1, 0]}
# Recording tolerances in m/s and rad/s, not calibrated hardware limits.
MARK_SPEED_LIMIT = 0.08
MARK_YAW_LIMIT = 0.1
MAX_POINTS = 26
MAX_TIMEOUT = 600
IDLE_CODES = (0, 0x2300, 0x2302)
FIELDS = {k: {"type": "number"} for k in ("x", "y", "yaw")}
FIELDS["timeout"] = {"type": "number", "exclusiveMinimum": 0, "maximum": MAX_TIMEOUT, "default": 120}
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
    if not 0 < v["timeout"] <= MAX_TIMEOUT:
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


class StopRequested(ValueError):
    """A waiting control request interrupted goal submission."""


class PatrolAction(str):
    """The runtime returns this same object after writing the MCP reply."""
    response_mark = True

    def __init__(self, value):
        self.sent = False
        self.terminal = None

    def notify_if_ready(self):
        # Both callers hold the patrol lock. Never wait for HTTP under it.
        if self.sent and self.terminal is not None:
            status, result = self.terminal
            self.terminal = None
            threading.Thread(target=acp_notify, args=(str(self), status, result, "patrol_task"),
                             kwargs={"retries": 2}, daemon=True, name="patrol-acp").start()


class PatrolTask:
    def __init__(self, nodes, namespace):
        self.nodes = nodes
        self.topic = f"/{namespace}/lynx_m20/patrol_task/state"
        self.lock = threading.RLock()
        self.done = threading.Event()
        self.worker = None
        self.publisher = None
        self.interrupt = threading.Event()
        self.stop_requested = threading.Event()
        self.active = False
        self.action_id = None
        self.marks = []
        self.report = dict(state="idle", index=None, results=[], reason=None)

    def get_tool(self):
        # Canvas hides lifecycle actions and submits text inputs as strings.
        actions = {
            "status": ([], "读取任务状态"),
            "mark_here": ([], "遥控到目标位置，停稳后记录当前点"),
            "undo_mark": ([], "撤销最后一个标点"),
            "clear_marks": ([], "清空本次标点"),
            "run_marked": (["route_mode", "same_map"], "按标点开始低速巡检，立即移动"),
            "run_patrol": (["waypoints_json"], "开始巡检，执行后立即移动"),
            "pause": ([], "取消当前目标并保留进度"),
            "resume": ([], "重新下发当前点"),
            "cancel": ([], "终止巡检"),
            "start": (["waypoints"], "通过 MCP 数组顺序执行航点"),
        }
        schema = action_schema(actions, {
            "route_mode": {"type": "string", "enum": ["one_way", "round_trip"],
                           "description": "one_way 按顺序，round_trip 按原顺序到终点再逆序返回"},
            "same_map": {"type": "string", "enum": ["check_map", "confirmed"],
                         "description": "核对所有点与当前地图一致、路径安全后选择 confirmed，执行即移动"},
            "waypoints_json": {"type": "string", "description": "粘贴航点 JSON 数组，每点必填 x、y、yaw。执行后立即移动。"},
            "waypoints": {"type": "array", "minItems": 1, "maxItems": MAX_POINTS,
                          "items": {"type": "object", "required": ["x", "y", "yaw"],
                                    "additionalProperties": False, "properties": FIELDS}},
        })
        schema["x-resource"] = ["base", "map"]
        schema["x-completion"] = {
            "actions": ["run_marked", "run_patrol", "start", "resume"],
            # JSON routes can take 26 x 600s, marked round trips 51 x 120s.
            "timeout": MAX_POINTS * MAX_TIMEOUT + 300,
        }
        schema["x-hooks"] = {
            "on_interrupt_patrol_pause": {"action": "pause"},
            "on_interrupt_patrol_cancel": {"action": "cancel"},
            "on_interrupt_all": {"action": "cancel"},
        }
        labels = {
            "status": "查看状态与标点", "mark_here": "记录当前位置", "undo_mark": "撤销最后一点",
            "clear_marks": "清空标点", "run_marked": "按标点巡检", "run_patrol": "JSON 巡检",
            "pause": "暂停", "resume": "继续", "cancel": "终止巡检", "start": "开始",
            "one_way": "单程", "round_trip": "往返", "check_map": "请先核对地图与路径",
            "confirmed": "已确认同一地图且路径安全",
        }
        for key in ("action", "route_mode", "same_map"):
            prop = schema["properties"][key]
            prop["oneOf"] = [{"const": v, "title": labels[v]} for v in prop["enum"]]
        return tool("patrol_task", "actuator", "M20 Pro 多点顺序巡检，坐标 m，偏航 rad，超时 s",
                    schema, topic_out=[{"topic": self.topic, "format": "data/json"}])

    def response_sent(self, action_id):
        if isinstance(action_id, PatrolAction):
            with self.lock:
                action_id.sent = True
                action_id.notify_if_ready()

    def complete_action(self):
        action = self.action_id
        if action is None:
            return
        self.action_id = None
        state = self.report["state"]
        status = {"completed": "completed", "failed": "error",
                  "paused": "cancelled", "cancelled": "cancelled"}[state]
        result = {k: self.report.get(k) for k in ("state", "index", "reason", "stop_unconfirmed")}
        action.terminal = status, result
        action.notify_if_ready()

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
        body = self.nodes.native.request(kind, cmd, items)["PatrolDevice"]
        if (body["Type"], body["Command"]) != (kind, cmd) or not isinstance(body["Items"], dict):
            raise ValueError("invalid_native_reply")
        return body["Items"]

    def pushed(self, command):
        stamp, payload = self.nodes.native.report(1002, command)
        if stamp is None or not 0 <= time.monotonic() - stamp <= 3:
            raise ValueError(f"stale_native_push_1002_{command}")
        body = payload["PatrolDevice"]
        if (body["Type"], body["Command"]) != (1002, command) or not isinstance(body["Items"], dict):
            raise ValueError("invalid_native_push")
        return stamp, body["Items"]

    def guard(self, *, recording=False):
        if not recording and self.interrupt.is_set():
            raise ValueError("soft_estop")
        _, items = self.pushed(6)
        basic = items["BasicStatus"]
        if code(basic["HES"]) != 0:
            raise ValueError("hard_estop")
        if code(basic["ControlUsageMode"]) not in ((0, 1) if recording else (1,)):
            raise ValueError("navigation_mode_required")
        if (basic.get("Version") != "PRO" or code(basic["MotionState"]) != 17
                or code(basic["Charge"]) != 0 or code(basic["Sleep"]) != 0):
            raise ValueError("awake_standing_pro_required")
        _, items = self.pushed(7)
        pose = items["LocationStatus"]
        if code(pose.get("ErrorCode", 0)) or code(pose["Location"]) or any(
                type(pose.get(k)) not in (int, float) or not math.isfinite(pose[k])
                for k in ("PosX", "PosY", "Yaw")):
            raise ValueError("localization")
        self.nodes.check_patrol_motion()
        return pose, items["NavStatus"]

    def stationary_pose(self, *, recording=False):
        pose, nav = self.guard(recording=recording)
        if code(nav["Status"]) not in (0, 4) or code(nav["ErrorCode"]) not in IDLE_CODES:
            raise ValueError("navigation_unavailable")
        with self.nodes.lock:
            motion = self.nodes.values.get("motion_info", {}).get("data")
            if not isinstance(motion, dict):
                raise ValueError("missing_motion")
            velocities = [motion.get(k) for k in ("vel_x", "vel_y", "vel_yaw")]
        if any(type(v) not in (float, int) or not math.isfinite(v) for v in velocities):
            raise ValueError("missing_velocity")
        if math.hypot(*velocities[:2]) > MARK_SPEED_LIMIT or abs(velocities[2]) > MARK_YAW_LIMIT:
            raise ValueError("stop_before_marking_or_running")
        return dict(x=pose["PosX"], y=pose["PosY"], yaw=pose["Yaw"])

    @staticmethod
    def nearby(a, b):
        return math.hypot(a["x"] - b["x"], a["y"] - b["y"]) < 0.15

    def edit_marks(self, action):
        if action == "clear_marks":
            self.marks.clear()
        elif action == "undo_mark":
            if not self.marks:
                raise ValueError("no_marks")
            self.marks.pop()
        else:
            if len(self.marks) >= MAX_POINTS:
                raise ValueError("mark_limit")
            point = self.stationary_pose(recording=True)
            if self.marks and self.nearby(point, self.marks[-1]):
                raise ValueError("too_close_to_previous_mark")
            self.marks.append(dict(name=chr(ord("A") + len(self.marks)), **point))
        self.report["marks"] = list(self.marks)
        self.publish()

    def notify_estop(self):
        # Replace the latch so an in-flight start can clear only an older stop.
        stop = threading.Event()
        stop.set()
        self.interrupt = stop

    def marked_route(self, args, previous_stop):
        if args.get("same_map") != "confirmed":
            raise ValueError("confirm_same_map_before_running")
        mode = args.get("route_mode")
        if mode not in ("one_way", "round_trip"):
            raise ValueError("invalid_route_mode")
        if len(self.marks) < 2:
            raise ValueError("at_least_two_marks_required")
        previous_stop.clear()
        here = self.stationary_pose()
        if self.interrupt.is_set():
            raise ValueError("soft_estop")
        route = list(self.marks)
        if mode == "round_trip":
            route.extend(self.marks[-2::-1])
        if self.nearby(here, route[0]):
            route.pop(0)
        return route

    def feedback(self):
        stamp, items = self.pushed(7)
        data = items["NavStatus"]
        self.record(data)
        return stamp, code(data["Status"]), code(data["ErrorCode"])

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
        _, status, error = self.feedback()
        # A 1002/7 push can still describe the previous point after 1007/1
        # confirmed completion. Recheck before handing off, never retry a goal.
        if i and status in (1, 2, 3, 5) and error == 0:
            data = self.request(1007)
            self.record(data)
            status, error = code(data["Status"]), code(data["ErrorCode"])
            self.guard()
        if status not in (0, 4) or error not in IDLE_CODES:
            raise ValueError(f"navigation_unavailable: status={status}, code={error}")
        duration, items = self.route[i]
        if self.interrupt.is_set():
            raise ValueError("soft_estop")
        if self.done.is_set():
            raise ValueError("shutdown")
        self.deadline = time.monotonic() + duration
        self.seen = False

        def submit():
            # A write may take effect before raising; retain active ownership
            # for the subsequent guarded cancellation.
            if self.interrupt.is_set():
                raise ValueError("soft_estop")
            if self.stop_requested.is_set():
                raise StopRequested("stop_requested")
            self.active = True
            return self.nodes.native.submit_patrol_goal(items)

        result = self.nodes.run_motion(submit)
        if isinstance(result, dict) and result.get("state") == "precondition_failed":
            raise ValueError(result["reason"])
        self.current["request_id"] = result
        self.record({})

    def finish(self, state, reason=None):
        if self.active:
            try:
                cancel_at = time.monotonic()
                reply = self.request(1004)
                self.report["cancel_code"] = reply.get("ErrorCode")
                if self.report["cancel_code"] is None:
                    raise ValueError("missing_cancel_error_code")
                if code(self.report["cancel_code"]) != 0:
                    raise ValueError("cancel_rejected")
                deadline = time.monotonic() + 3.0
                while True:
                    stamp, items = self.pushed(7)
                    data = items["NavStatus"]
                    if (stamp > cancel_at and code(data["Status"]) in (0, 4)
                            and code(data["ErrorCode"]) in IDLE_CODES):
                        self.active = False
                        break
                    if time.monotonic() >= deadline:
                        raise ValueError("still_active_or_stale_cancel")
                    time.sleep(0.1)
            except Exception as exc:
                state = "failed"
                reason = f"{reason or state}: cancel_unconfirmed ({exc})"
        self.current.update(state=state, reason=reason)
        self.report.update(state=state, reason=reason, stop_unconfirmed=self.active)
        self.complete_action()
        self.publish()

    def tick(self):
        with self.lock:
            if self.stop_requested.is_set() or self.report["state"] != "running":
                return
            try:
                if time.monotonic() >= self.deadline:
                    raise ValueError("timeout")
                self.guard()
                data = self.request(1007)
                self.record(data)
                status, error = code(data["Status"]), code(data["ErrorCode"])
                self.guard()
                if time.monotonic() >= self.deadline:
                    raise ValueError("timeout")
                # The waiting caller owns cancellation and its confirmed result.
                if self.stop_requested.is_set():
                    return
                if error not in (0, 0x2300) or status not in range(6):
                    raise ValueError("target_failed")
                if status in (1, 2, 3, 5) and error == 0:
                    self.seen = True
                elif self.seen and (status == 4 or error == 0x2300):
                    self.active = False
                    self.current["state"] = "completed"
                    if self.report["index"] + 1 == len(self.route):
                        self.report["state"] = "completed"
                        self.complete_action()
                    else:
                        self.report["index"] += 1
                        self.send()
                elif self.seen:
                    raise ValueError("unexpected_idle")
                self.publish()
            except StopRequested:
                # Previous goal completed. Keep the next index for pause/resume.
                return
            except Exception as exc:
                self.finish("failed", str(exc) or type(exc).__name__)

    def cancel_navigation(self, cancel_native):
        return self.request_stop("cancel", cancel_native)

    def request_stop(self, action, cancel_native=None):
        # Signal before waiting for a poll. Only the lock owner sends 1004.
        self.stop_requested.set()
        with self.lock:
            self.stop_requested.clear()
            state = self.report["state"]
            if cancel_native is not None and not self.active and state != "running":
                return cancel_native()
            if action == "pause":
                if state != "running":
                    raise ValueError(f"cannot pause while {state}")
                self.finish("paused")
            elif self.active or state in ("running", "paused"):
                self.finish("cancelled")
            if action == "stop" and not self.active:
                return {"state": "idle"}
            return copy.deepcopy(self.report)

    def dispatch(self, action, args):
        if action in ("pause", "cancel", "stop"):
            return self.request_stop(action)
        previous_stop = self.interrupt
        with self.lock:
            state = self.report["state"]
            if action == "info" or (action == "start" and "waypoints" not in args):
                return {"state": "ready",
                        "topic_out": self.get_tool()["topic_out"]}
            if action == "status":
                return copy.deepcopy(self.report)
            if action in ("mark_here", "undo_mark", "clear_marks", "run_marked"):
                if self.active or state in ("running", "paused") or self.done.is_set():
                    raise ValueError("patrol_busy")
                if action != "run_marked":
                    self.edit_marks(action)
                    return copy.deepcopy(self.report)
                route = self.marked_route(args, previous_stop)
                args = {"waypoints": [dict(x=m["x"], y=m["y"], yaw=m["yaw"],
                                           speed=1, obs_mode=0, nav_mode=1) for m in route]}
            if (action in ("run_patrol", "start", "run_marked") and not self.active and state not in ("running", "paused")) or (
                    action == "resume" and state == "paused"):
                if action != "resume":
                    field = "waypoints_json" if action == "run_patrol" else "waypoints"
                    points = args.get(field)
                    if action == "run_patrol":
                        if not isinstance(points, str):
                            raise ValueError("waypoints_json required")
                        try:
                            points = json.loads(points)
                        except json.JSONDecodeError as exc:
                            raise ValueError(f"invalid waypoints_json: {exc}") from exc
                    if not isinstance(points, list) or not points:
                        raise ValueError(f"{field} requires a non-empty array")
                    if action != "run_marked" and len(points) > MAX_POINTS:
                        raise ValueError(f"{field} exceeds {MAX_POINTS} waypoints")
                    try:
                        self.route = [waypoint(p) for p in points]
                    except ValueError as exc:
                        raise ValueError(f"{field}: {exc}") from exc
                    if action != "run_marked":
                        previous_stop.clear()
                    self.report = dict(index=0, results=[dict(state="pending") for _ in points])
                    if self.marks:
                        self.report["marks"] = list(self.marks)
                    if action == "run_marked":
                        self.report["route_names"] = [m["name"] for m in route]
                try:
                    self.send()
                    self.action_id = PatrolAction("patrol_" + uuid4().hex)
                    self.publish()
                    return dict(copy.deepcopy(self.report), action_id=self.action_id)
                except Exception as exc:
                    self.finish("failed", str(exc) or type(exc).__name__)
            else:
                raise ValueError(f"cannot {action} while {state}")
            return copy.deepcopy(self.report)

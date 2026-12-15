"""MCP actuator card for the four-axis Helios waist."""

from __future__ import annotations

import concurrent.futures
import json
import math
import os
import ssl
import threading
import time
import urllib.parse
from urllib.request import Request, urlopen
from uuid import uuid4

from common.vendor_runtime import action_schema, tool

from .controller import InexWaistController, WaistMotionCancelled


ANGLES = ("j1", "j2", "j3", "j4")
ACTIONS = (
    "info",
    "status",
    "move_waist",
    "rel_waist",
    "stop_motion",
    "power_on",
    "power_off",
    "start",
    "stop",
)
MOVES = ("move_waist", "rel_waist")
POWER_ACTIONS = ("power_on", "power_off")
LONG_ACTIONS = (*MOVES, *POWER_ACTIONS)


class _MarkedActionId(str):
    """String action id that asks vendor_runtime for the response-sent hook."""

    response_mark = True


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class WaistCard:
    PREFIX = "waist"

    def __init__(self, config, notify=None):
        self.config = config
        self.control = InexWaistController(config)
        self.notify = notify
        self.default_speed = int(config.get("default_speed_percent", 5))
        self.max_speed = int(config.get("max_speed_percent", 10))
        self.min_speed = 5
        self.max_delta = float(config.get("max_delta_deg", 20))
        self.auto_power_on = bool(config.get("auto_power_on", False))
        self.async_actions = bool(config.get("async_actions", True))
        self.motion_timeout = float(config.get("motion_timeout_s", 60))
        self._lock = threading.Lock()
        self._accepting = True
        self._active = False
        self._cancel = threading.Event()
        self._pool = None
        self._job = None

    def get_tool(self):
        properties = {
            field: {
                "type": "number",
                "description": f"body_joint_{index} 目标角度（度）；"
                               f"move_waist 为绝对值，rel_waist 为相对偏移",
            }
            for index, field in enumerate(ANGLES, 1)
        }
        properties.update(
            {
                "speed": {
                    "type": "integer",
                    "minimum": self.min_speed,
                    "maximum": self.max_speed,
                    "default": self.default_speed,
                    "description": f"速度百分比 {self.min_speed}–{self.max_speed}%，默认 {self.default_speed}%",
                },
                "confirm_move": {
                    "type": "boolean",
                    "description": "必须手动输入 true，确认本次运动或上下电操作",
                },
            }
        )
        schema = action_schema(
            {
                "info": ([], "查看腰部卡功能、参数、限位和安全说明"),
                "status": ([], "只读查看腰部角度、速度、上电、模式、急停和控制权"),
                "move_waist": (
                    [*ANGLES, "speed", "confirm_move"],
                    "绝对角度（度），至少填写一轴；留空保持当前角度",
                ),
                "rel_waist": (
                    [*ANGLES, "speed", "confirm_move"],
                    "相对角度（度），至少填写一轴；留空按 0，最终目标须在软限位内",
                ),
                "stop_motion": ([], "停止腰部当前运动并等待停稳"),
                "power_on": (["confirm_move"], "腰部上电，不改变机器人模式"),
                "power_off": (["confirm_move"], "腰部下电"),
                "start": ([], "启动腰部卡，不发送运动指令"),
                "stop": ([], "停止腰部卡"),
            },
            properties,
        )
        schema["x-resource"] = "waist"
        schema["x-is-dangerous"] = True
        schema["x-completion"] = {
            "actions": list(LONG_ACTIONS),
            "timeout": self.motion_timeout + 45,
        }
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stop_motion", "params": {}}
        }
        schema["x-action-params"] = {
            "info": {"params": []},
            "status": {"params": [], "description": "只读状态"},
            "move_waist": {
                "params": [*ANGLES, "speed", "confirm_move"],
                "description": "绝对角度运动",
            },
            "rel_waist": {
                "params": [*ANGLES, "speed", "confirm_move"],
                "description": "相对角度运动",
            },
            "stop_motion": {"params": [], "description": "停止腰部运动"},
            "power_on": {"params": ["confirm_move"], "description": "腰部上电"},
            "power_off": {"params": ["confirm_move"], "description": "腰部下电"},
            "start": {"params": []},
            "stop": {"params": []},
        }
        return tool(
            self.PREFIX,
            "actuator",
            "ROKAE Helios 四轴腰部：绝对/相对关节运动、停止、上下电和只读状态；"
            "目标受 iNex 软限位约束，单次最多移动 "
            f"{self.max_delta:.0f}°，速度上限 {self.max_speed}%。",
            schema,
        )

    def start(self):
        with self._lock:
            self._accepting = True
            if self.async_actions and self._pool is None:
                self._pool = concurrent.futures.ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix="helios-waist")
        return {"state": "ready"}

    def stop(self):
        with self._lock:
            self._accepting = False
            job = self._job
            if job is not None and job["action"] not in POWER_ACTIONS:
                job["cancel"].set()
            elif self._active and job is None:
                self._cancel.set()
            pool, self._pool = self._pool, None
        if pool is not None:
            pool.shutdown(wait=True, cancel_futures=True)
        with self._lock:
            active = self._active
        if not active:
            self.control.release()
        return {"state": "idle"}

    def dispatch(self, action, args):
        if action in ("info", "waist"):
            return self.get_tool()
        if action == "status":
            return self._status()
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "stop_motion":
            return self._stop_motion()
        if action in MOVES:
            self._validate_move_args(action, args)
            if self.async_actions:
                return self._start_job(action, args)
            return self._move(action, args)
        if action in ("power_on", "power_off"):
            self._validate_power_args(args)
            if self.async_actions:
                return self._start_job(action, args)
            return self._power(action == "power_on", args)
        # Unknown actions follow the driver plugin contract: returning None lets
        # the runtime report an unsupported action (-32601). Invalid arguments
        # to a known action still raise ValueError above (-32602).
        return None

    def _status(self):
        result = dict(self.control.status())
        with self._lock:
            accepting = self._accepting
            active = self._active
        result["accepting"] = accepting
        result["active_job"] = active
        if result.get("cleanup_error"):
            result["state"] = "error"
            result["not_ready"] = result["cleanup_error"]
        if not accepting:
            result["state"] = "stopped"
        return result

    def _validate_move_args(self, action, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for each motion request")
        speed = args.get("speed", self.default_speed)
        if type(speed) is not int or not self.min_speed <= speed <= self.max_speed:
            raise ValueError(
                f"speed must be an integer between {self.min_speed} and {self.max_speed}")
        requested = [field for field in ANGLES if args.get(field) is not None]
        if not requested:
            raise ValueError("at least one of j1..j4 is required")
        for field in requested:
            if not _finite(args[field]):
                raise ValueError(f"{field} must be a finite number of degrees")

    def _validate_power_args(self, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for power changes")

    def _start_job(self, action, args):
        with self._lock:
            if not self._accepting:
                raise RuntimeError("waist card is stopped")
            if self._active:
                raise RuntimeError("another waist action is active")
            self._active = True
            self._cancel = threading.Event()
            job = {
                "action": action,
                "args": dict(args),
                "cancel": self._cancel,
                "action_id": f"rokae_waist_{action}_{uuid4().hex}",
                "response_sent": threading.Event(),
            }
            self._job = job
            if self._pool is None:
                self._pool = concurrent.futures.ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix="helios-waist")
            self._pool.submit(self._run_job, job)
        return {"state": "running", "action_id": _MarkedActionId(job["action_id"])}

    def response_sent(self, action_id):
        with self._lock:
            job = self._job
        if job is not None and job["action_id"] == action_id:
            job["response_sent"].set()

    def _run_job(self, job):
        action, args, cancel = job["action"], job["args"], job["cancel"]
        status, result = "error", {}
        try:
            if action in MOVES:
                result = self._execute_move(action, args, cancel)
            else:
                result = self._execute_power(action == "power_on")
            status = "completed"
        except Exception as exc:
            status = "cancelled" if isinstance(exc, WaistMotionCancelled) else "error"
            result = {"error": str(exc) or type(exc).__name__}
        # Do not report an ACP completion before the MCP response carrying the
        # action id has been sent. Tests inject notify and bypass this wait.
        if self.notify is None:
            job["response_sent"].wait(10)
        with self._lock:
            if self._job is job:
                self._job = None
            self._active = False
        self._deliver(job["action_id"], status, result)

    def _stop_motion(self):
        with self._lock:
            job = self._job
            if job is None and not self._active:
                return {"state": "idle", "reason": "no_active_motion"}
            if job is not None:
                if job["action"] in POWER_ACTIONS:
                    return {"state": "running", "reason": "power action is not cancellable"}
                job["cancel"].set()
            else:
                self._cancel.set()
            return {"state": "stopping"}

    def _power(self, on, args):
        with self._lock:
            if not self._accepting:
                raise RuntimeError("waist card is stopped")
            if self._active:
                raise RuntimeError("a waist motion is active")
            self._active = True
        try:
            return self._execute_power(on)
        finally:
            with self._lock:
                self._active = False

    def _execute_power(self, on):
        try:
            self.control.acquire()
            sample = self.control.power(on)
            return {
                "state": "completed",
                "powered": sample.powered,
                "angles_deg": [round(v, 4) for v in sample.angles_deg],
            }
        finally:
            self.control.release()

    def _move(self, action, args):
        with self._lock:
            if not self._accepting:
                raise RuntimeError("waist card is stopped")
            if self._active:
                raise RuntimeError("another waist action is active")
            self._active = True
            self._cancel = threading.Event()
            cancel = self._cancel
        try:
            return self._execute_move(action, args, cancel)
        finally:
            with self._lock:
                self._active = False

    def _execute_move(self, action, args, cancel):
        speed = args.get("speed", self.default_speed)
        try:
            self.control.acquire()
            sample = self.control.feedback()
            if not sample.powered:
                if not self.auto_power_on:
                    raise RuntimeError("body is not powered; run power_on first")
                sample = self.control.power(True)
            limits = self.control.soft_limits()
            target = []
            for index, field in enumerate(ANGLES):
                value = args.get(field)
                goal = sample.angles_deg[index] if value is None else float(value)
                if action == "rel_waist" and value is not None:
                    goal = sample.angles_deg[index] + float(value)
                low, high = limits[index]
                if not low <= goal <= high:
                    raise ValueError(
                        f"{field} target {goal:.3f} deg is outside soft limits "
                        f"[{low:.3f}, {high:.3f}]")
                target.append(goal)
            delta = max(abs(goal - current) for goal, current in zip(target, sample.angles_deg))
            if delta > self.max_delta + 1e-6:
                raise ValueError(
                    f"requested move {delta:.2f} deg exceeds the {self.max_delta:.0f} deg "
                    "single-request limit")
            if delta <= float(self.config.get("target_tolerance_deg", 1.0)):
                return {
                    "state": "completed",
                    "reason": "already_at_target",
                    "angles_deg": [round(v, 4) for v in sample.angles_deg],
                }
            result = self.control.move(target, speed, cancel)
            result.update({
                "target_deg": [round(v, 4) for v in target],
                "speed_percent": speed,
            })
            return result
        finally:
            self.control.release()

    def _deliver(self, action_id, status, result):
        if self.notify is not None:
            self.notify(action_id, status, result)
            return
        ca = os.environ.get("AGENT_CORE_CA_CERT")
        if not ca:
            print(f"[waist] AGENT_CORE_CA_CERT missing; {action_id} not reported", flush=True)
            return
        url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
        if urllib.parse.urlsplit(url).scheme != "https":
            print(f"[waist] AGENT_CORE_URL must use https; {action_id} not reported", flush=True)
            return
        context = ssl.create_default_context(cafile=ca)
        context.check_hostname = False
        payload = {"action_id": action_id, "status": status, "result": result,
                   "tool": self.PREFIX, "ts": time.time()}
        request = Request(url + "/api/acp/complete", data=json.dumps(payload).encode(),
                          headers={"Content-Type": "application/json"}, method="POST")
        for attempt in range(3):
            try:
                with urlopen(request, timeout=5, context=context) as response:
                    acknowledgement = json.load(response)
                if (acknowledgement.get("ok") is not True
                        or acknowledgement.get("action_id") != action_id):
                    raise RuntimeError("Agent Core did not acknowledge this action_id")
                return
            except Exception:
                if attempt == 2:
                    print(f"[{self.PREFIX}] ACP report failed for {action_id}", flush=True)
                time.sleep(0.3)

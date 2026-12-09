"""MCP actuator card for the four-axis Helios waist."""

from __future__ import annotations

import math
import threading

from common.vendor_runtime import action_schema, tool

from .controller import InexWaistController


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


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class WaistCard:
    def __init__(self, config):
        self.config = config
        self.control = InexWaistController(config)
        self.default_speed = int(config.get("default_speed_percent", 5))
        self.max_speed = int(config.get("max_speed_percent", 10))
        self.min_speed = 5
        self.max_delta = float(config.get("max_delta_deg", 20))
        self.auto_power_on = bool(config.get("auto_power_on", False))
        self._lock = threading.Lock()
        self._accepting = True
        self._active = False
        self._cancel = threading.Event()

    def get_tool(self):
        properties = {
            field: {
                "type": "number",
                "description": f"body_joint_{index} 角度（度），留空保持当前角度",
            }
            for index, field in enumerate(ANGLES, 1)
        }
        for index, field in enumerate(ANGLES, 1):
            properties[field]["description"] = (
                f"body_joint_{index} 目标角度（度）；"
                f"move_waist 为绝对值，rel_waist 为相对偏移"
            )
        properties.update(
            {
                "speed": {
                    "type": "integer",
                    "minimum": 5,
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
            "waist",
            "actuator",
            "ROKAE Helios 四轴腰部：绝对/相对关节运动、停止、上下电和只读状态；"
            "目标受 iNex 软限位约束，单次最多移动 "
            f"{self.max_delta:.0f}°，速度上限 {self.max_speed}%。",
            schema,
        )

    def start(self):
        with self._lock:
            self._accepting = True
        return {"state": "ready"}

    def stop(self):
        with self._lock:
            self._accepting = False
            if self._active:
                self._cancel.set()
        return {"state": "idle"}

    def dispatch(self, action, args):
        if action in ("info", "waist"):
            return self.get_tool()
        if action == "status":
            return self.control.status()
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "stop_motion":
            return self._stop_motion()
        if action in MOVES:
            return self._move(action, args)
        if action in ("power_on", "power_off"):
            return self._power(action == "power_on", args)
        raise ValueError(f"unsupported waist action: {action}")

    def _stop_motion(self):
        with self._lock:
            if not self._active:
                return {"state": "idle", "reason": "no_active_motion"}
            self._cancel.set()
            return {"state": "stopping"}

    def _power(self, on, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for power changes")
        with self._lock:
            if not self._accepting:
                raise RuntimeError("waist card is stopped")
            if self._active:
                raise RuntimeError("a waist motion is active")
            self._active = True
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
            with self._lock:
                self._active = False

    def _move(self, action, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for each motion request")
        speed = args.get("speed", self.default_speed)
        if type(speed) is not int or not self.min_speed <= speed <= self.max_speed:
            raise ValueError(
                f"speed must be an integer between {self.min_speed} and {self.max_speed}"
            )
        requested = [field for field in ANGLES if args.get(field) is not None]
        if not requested:
            raise ValueError("at least one of j1..j4 is required")
        for field in requested:
            if not _finite(args[field]):
                raise ValueError(f"{field} must be a finite number of degrees")
        with self._lock:
            if not self._accepting:
                raise RuntimeError("waist card is stopped")
            if self._active:
                raise RuntimeError("another waist action is active")
            self._active = True
            self._cancel = threading.Event()
            cancel = self._cancel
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
                        f"[{low:.3f}, {high:.3f}]"
                    )
                target.append(goal)
            delta = max(abs(goal - current) for goal, current in zip(target, sample.angles_deg))
            if delta > self.max_delta:
                raise ValueError(
                    f"requested move {delta:.2f} deg exceeds the {self.max_delta:.0f} deg "
                    "single-request limit"
                )
            if delta <= float(self.config.get("target_tolerance_deg", 1.0)):
                return {
                    "state": "completed",
                    "reason": "already_at_target",
                    "angles_deg": [round(v, 4) for v in sample.angles_deg],
                }
            result = self.control.move(target, speed, cancel)
            result.update(
                {
                    "target_deg": [round(v, 4) for v in target],
                    "speed_percent": speed,
                }
            )
            return result
        finally:
            self.control.release()
            with self._lock:
                self._active = False

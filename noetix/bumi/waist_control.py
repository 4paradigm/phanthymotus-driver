"""Bumi waist actuator. Simulation is the default backend."""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from uuid import uuid4


CARD = "waist_control"

# Right-positive absolute targets. Only the simulation consumes these plans.
LOOKS = {
    "look_left": ("向左看", "“往左边看看”“转头看向左边”时用，向机器人自身左侧看", (-30.,)),
    "look_right": ("向右看", "“往右边看看”“转头看向右边”时用，向机器人自身右侧看", (30.,)),
    "look_around": ("环视周围", "“环视周围”“左右看看”时调用一次，依次左看、右看、回正", (-30., 30., 0.)),
    "look_forward": ("看向前方", "“看向正前方”“把头转回来”时用，朝前看", (0.,)),
}


def preview_angles(action, args):
    if action in LOOKS:
        return LOOKS[action][2]
    return (target_angle(action, args.get("angle_deg")),)


def target_angle(mode, value):
    if mode == "reset":
        return 0.0
    if mode != "run":
        raise ValueError("action must be run or reset")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("angle_deg must be a number")
    angle = float(value)
    if not math.isfinite(angle) or not -90 <= angle <= 90:
        raise ValueError("angle_deg must be finite and within [-90, 90]")
    return angle


class WaistControlPlugin:
    PREFIX = CARD

    def __init__(self, plugin_config, namespace, executor, high_ctrl=None,
                 *, chassis_busy=None):
        self._chassis_busy = chassis_busy
        self._backend = plugin_config.get("backend", "simulation")
        if self._backend not in ("simulation", "sdk"):
            raise ValueError("waist backend must be simulation or sdk")
        # Never reinterpret a legacy hardware configuration as a simulation.
        if self._backend == "sdk":
            self._backend = "read_only"
        self._high = high_ctrl
        self._lock = threading.RLock()
        self._pending_replies = {}
        self._busy = False
        self._action_id = None
        self._state = "idle"
        self._last = None
        self._check_cancel = None
        self._last_check = None

    def get_tool(self):
        tool = {
            "name": self.PREFIX, "title": "Bumi 转腰（只读检查与模拟）", "type": "actuator",
            "multiInstance": False, "topic_in": [], "topic_out": [],
            "description": ("Bumi 转腰看向指定方向，当前仅模拟，不驱动真机、不采集画面。"
                            "仅响应明确的朝向请求，不用于否定、询问能力、走动或整机转向。"
                            "每次动作自动检查静止站姿，失败时说明原因，不改用底盘或自动起身。"),
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["run", "reset", "check", "info", "start", "stop"],
                               "oneOf": [{"const": key, "title": key + " · " + label}
                                         for key, label in (
                                             ("run", "模拟转腰，不驱动真机"),
                                             ("reset", "模拟回正，不驱动真机"),
                                             ("check", "真机只读检查，不动作"),
                                             ("info", "状态"), ("start", "准备"), ("stop", "停止"))]},
                    "angle_deg": {"type": "number", "minimum": -90, "maximum": 90,
                                  "description": "绝对腰角 −90° 至 90°，右转为正"},
                },
                "x-action-params": {
                    "check": {"params": [], "description": "仅读取关节与 IMU，约 4 秒，不驱动机器人"},
                    "info": {"params": [], "description": "查看后端、只读腰部反馈、当前动作和上次结果"},
                    "start": {"params": [], "description": "准备卡片，不执行动作"},
                    "stop": {"params": [], "description": "取消当前检查或模拟"},
                    "run": {"params": ["angle_deg"], "required": ["angle_deg"],
                            "description": "仅模拟指定的绝对腰角，右正左负，不驱动真机"},
                    "reset": {"params": [], "description": "仅模拟回正到 0°，不驱动真机"},
                },
                "x-completion": {"actions": ["check"], "timeout": 15},
                "x-is-dangerous": True, "x-resource": ["base", "joints", "waist"],
                "x-hooks": {"on_interrupt_all": {"action": "stop"},
                            "on_interrupt_motion": {"action": "stop"}},
            },
        }
        if self._backend == "simulation":
            schema = tool["inputSchema"]
            actions = schema["properties"]["action"]
            params = schema["x-action-params"]
            for name, (title, description, _) in LOOKS.items():
                actions["enum"].append(name)
                actions["oneOf"].append({"const": name, "title": f"{name} · 模拟{title}"})
                params[name] = {"params": [], "description": f"仅模拟，须静止站立。{description}。不驱动真机，不报告已转头或看到画面。"}
            schema["x-completion"]["actions"].extend(["run", "reset", *LOOKS])
        if self._backend == "read_only":
            tool["description"] = "旧 SDK 写入配置已停用。请选择 check，只读检查真机反馈。"
            schema = tool["inputSchema"]
            schema["properties"].pop("angle_deg")
            actions = schema["properties"]["action"]
            actions["enum"] = ["check", "info", "start", "stop"]
            actions["oneOf"] = [a for a in actions["oneOf"] if a["const"] in actions["enum"]]
            for key in ("run", "reset"):
                del schema["x-action-params"][key]
        return tool

    def start(self):
        with self._lock:
            if self._state == "idle":
                self._state = "ready"
            return self._status()

    def _status(self):
        return {"state": self._state, "backend": self._backend,
                "control_scope": self._backend,
                "hardware_command": False, "last_result": self._last,
                "active_action_id": self._action_id, "topic_in": [], "topic_out": []}

    def _waist_feedback(self):
        """Read only the existing HighController buffer. Never infer freshness or balance."""
        data = {"position_verified": False, "standing_waist_supported": False}
        if self._high is None:
            return {**data, "available": False, "reason": "未连接高层控制器，无法读取实际腰角。"}
        try:
            mode = self._high.get_mode()
            if type(mode) is int:
                data["workmode"] = mode
            states = list(self._high.get_joint_state())
            if len(states) != 21 or {s.motor_id for s in states} != set(range(21)):
                raise ValueError("incomplete joint IDs")
            waist = next(s for s in states if s.motor_id == 20)
            data["raw_error"] = int(waist.error)
            if data["raw_error"] != 0:
                return {**data, "available": False,
                        "reason": f"腰关节状态码 {data['raw_error']}，未采用角度读数。"}
            raw = float(waist.pos)
            if not math.isfinite(raw) or abs(raw) > 1.58:
                raise ValueError("invalid waist feedback")
            return {**data, "available": True, "raw_joint_rad": raw,
                    "right_positive_deg": -math.degrees(raw), "timestamp_available": False,
                    "message": "20 号腰关节缓存读数，时效和方向待核实。地面站立转腰未启用。"}
        except Exception:
            return {**data, "available": False, "reason": "无法读取有效的 21 关节反馈。"}

    def _detail(self, feedback, last, check):
        # Canvas displays info.description but not arbitrary structured fields.
        parts = [self.get_tool()["description"]]
        if check:
            parts.insert(0, f"上次检查（{check['state']}）" + check["message"])
        if last and last.get("state") == "simulated":
            path = " → ".join(f"{v:.2f}°" for v in last["sequence_deg"])
            parts.append(f"上次模拟目标 {path}（{last['action']}），未驱动真机。")
        elif last and last.get("error"):
            parts.append(f"上次请求未执行：{last['error']}")
        if check:
            return " ".join(parts)
        if "workmode" in feedback:
            parts.append(f"读取时控制模式 {feedback['workmode']}。")
        if feedback["available"]:
            parts.append(f"腰部缓存角度（右正）{feedback['right_positive_deg']:.2f}°。")
            parts.append(feedback["message"])
        else:
            parts.append(feedback["reason"])
        return " ".join(parts)

    def stop(self):
        with self._lock:
            if self._check_cancel is not None:
                self._check_cancel.set()
            self._last_check = None
            self._state = "idle"
        return {"state": "idle", "hardware_command": False,
                "control_released": True, "position_verified": False}

    @staticmethod
    def _notify(*args, **kwargs):
        # Local simulations do not need the bundle's ACP library.
        from common.snapshot_archive import acp_notify
        return acp_notify(*args, **kwargs)

    def response_sent(self, action_id):
        with self._lock:
            event = self._pending_replies.get(action_id)
            if event is not None:
                event.set()

    def _complete(self, action_id, status, result):
        # Keep distinct replies even when a second capture finishes quickly.
        with self._lock:
            event = self._pending_replies[action_id]
        sent = event.wait(timeout=8)
        with self._lock:
            del self._pending_replies[action_id]
        if not sent:
            print(f"[{CARD}] MCP reply timeout for {action_id}", file=sys.stderr, flush=True)
            return
        try:
            self._notify(action_id, status, result, CARD)
        except Exception as exc:
            print(f"[{CARD}] ACP callback failed for {action_id}: {exc}", file=sys.stderr, flush=True)

    def _conflict(self):
        # External state can veto, never authorise, a preview. No mode changes.
        try:
            if self._chassis_busy is not None and self._chassis_busy() is not False:
                return "底盘或身体动作占用中"
            if self._high is not None:
                mode = self._high.get_mode()
                if type(mode) is not int or mode != 2:
                    return "高层控制器未处于模式 2"
        except Exception:
            return "无法核对底盘状态"
        return None

    def _capture_for(self, action, angles):
        # The diagnostic and every Canvas/DecisionCore preview share one slot.
        # No previous check, controller cache or caller-supplied posture is trusted.
        flags = {"action": action, "hardware_command": False,
                 "position_verified": False, "standing_waist_supported": False}
        with self._lock:
            if self._busy:
                return {"state": "busy", "message": "卡片正在执行。", **flags}
            self._busy = True
            self._check_cancel = cancel = threading.Event()
            self._last_check = None
            self._state = "running"
            if angles:
                self._last = None
                flags["backend"] = "simulation"
            prefix = "waist_preview" if angles else "waist"
            self._action_id = action_id = f"{prefix}_{action}_{uuid4().hex}"
            self._pending_replies[action_id] = threading.Event()
            try:
                threading.Thread(target=self._read_status,
                                 args=(action_id, cancel, flags, angles),
                                 name=action_id, daemon=False).start()
            except Exception:
                del self._pending_replies[action_id]
                self._check_cancel = self._action_id = None
                self._busy = False
                self._state = "error"
                return {"state": "error", "error": "无法启动只读检查。未下发动作。", **flags}
            message = ("正在检查站姿，通过后仅模拟。不会驱动机器人或获取画面。"
                       if angles else "正在只读检查，不发动作。")
            return {"message": message + "约 4 秒后点卡片右上角详情查看结果。",
                    "state": "queued", "action_id": action_id, **flags}

    def _preview(self, report, angles, cancel):
        screen = report.get("standing_screen") or {}

        def refuse(reason, detail):
            return {"state": "error", "reason": reason,
                    "error": f"{detail.rstrip('。')}。未完成模拟，未驱动真机。"}

        if report.get("state") != "sampled":
            return {"state": "error", "reason": report.get("reason", "STANDING_REQUIRED"),
                    "error": report.get("message") or "反馈质量不合格，未驱动真机。"}
        if screen.get("passed") is not True:
            return refuse("STANDING_REQUIRED", screen.get("reason") or "无法确认站姿")
        received = screen.get("last_arrival_ns")
        for _ in angles:
            if cancel.is_set():
                return {"state": "cancelled"}
            conflict = self._conflict()
            if conflict:
                return refuse("MOTION_CONFLICT", conflict)
            # steady_clock in the Linux reader and time.monotonic_ns use
            # CLOCK_MONOTONIC. Do not interpret the vendor's motor timestamp.
            if type(received) is not int or not 0 <= time.monotonic_ns() - received <= 500_000_000:
                return refuse("STALE_STATUS", "站姿读数过期或时钟异常")
        return {"state": "simulated", "message": "仅模拟，未向机器人发送指令，未验证实际腰角。",
                "verification_source": "simulation", "angle_deg": angles[-1],
                "requested_angle_deg": angles[-1], "sequence_deg": list(angles)}

    def _read_status(self, action_id, cancel, flags, angles):
        try:
            from waist_check import capture
            conflict = self._conflict() if angles else None
            if conflict:
                report = {"state": "unavailable", "reason": "MOTION_CONFLICT",
                          "message": f"{conflict}，未采集。"}
            else:
                report = capture(cancel)
        except Exception:
            report = {"state": "unavailable", "reason": "CHECK_FAILED",
                      "message": "只读检查失败。未下发动作，请核对采集组件。"}
        if angles:
            try:
                preview = self._preview(report, angles, cancel)
            except Exception:
                preview = {"state": "error", "reason": "SIMULATION_FAILED",
                           "error": "站姿检查或模拟异常，未驱动真机。"}
        with self._lock:
            self._check_cancel = self._action_id = None
            self._busy = False
            if cancel.is_set():
                status = "cancelled"
                result = {"state": "cancelled", "message": "已取消，未驱动真机。",
                          "action_id": action_id, **flags}
            else:
                self._last_check = result = {**report, **flags, "action_id": action_id}
                if angles:
                    self._last = result = {**preview, **flags, "action_id": action_id}
                    status = "completed" if result["state"] == "simulated" else "error"
                    self._state = result["state"]
                else:
                    status = "completed" if report["state"] in ("sampled", "attention") else "error"
                    self._state = "ready"
        self._complete(action_id, status, result)

    def dispatch(self, action, args):
        if not isinstance(args, dict):
            raise ValueError("waist arguments must be an object")
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "check":
            return self._capture_for(action, ())
        if action == "info":
            with self._lock:
                status = self._status()
                check = self._last_check
                sampling = self._check_cancel is not None
            # Never substitute a controller cache for a missing, ambiguous or flagged DDS sample.
            if check or sampling:
                feedback = {"available": False, "position_verified": False,
                            "standing_waist_supported": False,
                            "reason": "正在只读采集，请稍后查看结果。" if sampling else "本次以只读检查结果为准。"}
            else:
                feedback = self._waist_feedback()
            return {"description": self._detail(feedback, status["last_result"], check),
                    "last_check": check,
                    "waist_feedback": feedback, **status}
        if action in ("config", "execute"):
            return {"state": "error", "error": "卡片已更新，请刷新并在画布的 action 中选择 run 或 reset。",
                    "position_verified": False, "hardware_command": False}
        if action not in ("run", "reset", *LOOKS):
            return None
        if self._backend == "read_only":
            return {"state": "error", "hardware_command": False, "position_verified": False,
                    "backend": "read_only", "error": "旧 SDK 写入配置已停用，仅支持 check 只读检查。"}
        if args.get("backend", self._backend) != self._backend:
            return {"state": "error", "hardware_command": False, "position_verified": False,
                    "backend": self._backend, "error": "请求的后端不可用。地面站立转腰未启用。"}
        return self._capture_for(action, preview_angles(action, args))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Local simulated Bumi waist card")
    parser.add_argument("--action", "--mode", choices=["run", "reset", *LOOKS], default="run")
    parser.add_argument("--angle-deg", type=float, default=0)
    options = parser.parse_args()
    # Local plan inspection only. Never dispatch to a plugin or open a controller.
    print(json.dumps({"state": "plan_only", "hardware_command": False,
                      "sequence_deg": preview_angles(options.action, vars(options))}))

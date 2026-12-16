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


class SimulatedWaistSession:
    def __init__(self):
        self.angle = 0.0
        self.closed = False

    def move(self, angle):
        if self.closed:
            raise RuntimeError("session is closed")
        self.angle = angle
        return {"state": "simulated", "message": "仅模拟，未向机器人发送指令，未验证实际腰角。",
                "angle_deg": angle, "position_verified": False, "verification_source": "simulation",
                "hardware_command": False}

    def close(self):
        self.closed = True


class WaistControlPlugin:
    PREFIX = CARD

    def __init__(self, plugin_config, namespace, executor, high_ctrl=None,
                 *, session_factory=None, chassis_busy=None):
        self._chassis_busy = chassis_busy
        self._backend = plugin_config.get("backend", "simulation")
        if self._backend not in ("simulation", "sdk"):
            raise ValueError("waist backend must be simulation or sdk")
        # The bundle never injects a session. Keep the asynchronous protocol
        # testable with doubles, but never turn YAML or MCP arguments into a writer.
        if self._backend == "sdk" and session_factory is None:
            # A legacy mount must not take down the other cards or silently
            # turn an intended hardware action into a simulated success.
            self._backend = "read_only"
        self._bench_enabled = plugin_config.get("supported_low_level_bench") is True
        self._high = high_ctrl
        self._session_factory = session_factory if session_factory is not None else SimulatedWaistSession
        self._lock = threading.RLock()
        self._release_lock = threading.Lock()
        self._busy = False
        self._action_id = None
        self._session = None
        self._generation = 0
        self._state = "idle"
        self._last = None
        self._check_cancel = None
        self._last_check = None
        self._trace = None

    def get_tool(self):
        sdk = self._backend == "sdk"
        tool = {
            "name": self.PREFIX, "title": "Bumi 转腰控制", "type": "actuator",
            "multiInstance": False, "topic_in": [], "topic_out": [],
            "description": ("Bumi 转腰控制。输入腰部绝对角度 [-90,90] 度，右转为正。"
                            "当前为 SDK 台架模式，涉及全部 21 个关节，每次执行前须人工确认。"
                            if sdk else
                            "Bumi 转腰看向指定方向，当前仅模拟，不驱动真机、不采集画面。"
                            "仅响应明确的朝向请求，不用于否定、询问能力、走动或整机转向。"
                            "每次动作自动检查静止站姿，失败时说明原因，不改用底盘或自动起身。"),
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["run", "reset", "check", "info", "start", "stop"],
                               "oneOf": [{"const": key, "title": key + " · " + label}
                                         for key, label in (
                                             ("run", "台架转腰" if sdk else "模拟转腰，不驱动真机"),
                                             ("reset", "台架回正" if sdk else "模拟回正，不驱动真机"),
                                             ("check", "真机只读检查，不动作"),
                                             ("info", "状态"), ("start", "准备"), ("stop", "停止"))]},
                    "angle_deg": {"type": "number", "minimum": -90, "maximum": 90,
                                  "description": "绝对腰角 −90° 至 90°，右转为正"},
                },
                "x-action-params": {
                    "check": {"params": [], "description": "仅读取关节与 IMU，约 4 秒，不驱动机器人"},
                    "info": {"params": [], "description": "查看后端、只读腰部反馈、当前动作和上次结果"},
                    "start": {"params": [], "description": "准备卡片，不执行动作"},
                    "stop": {"params": [], "description": "取消当前动作并释放控制"},
                    "run": {"params": ["angle_deg"], "description": "按输入的绝对腰角执行"},
                    "reset": {"params": [], "description": "忽略输入角度并回正到 0°"},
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
            params["run"].update(required=["angle_deg"],
                                 description="仅用于明确指定绝对腰角的模拟请求，右正左负")
            params["reset"]["description"] = "仅用于明确要求重置腰角，模拟回零"
            for name, (title, description, _) in LOOKS.items():
                actions["enum"].append(name)
                actions["oneOf"].append({"const": name, "title": f"{name} · 模拟{title}"})
                params[name] = {"params": [], "description": description}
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
        if sdk:
            schema = tool["inputSchema"]
            schema["properties"]["confirm"] = {
                "type": "boolean", "default": False, "enum": [False, True],
                "oneOf": [{"const": False, "title": "未确认，不执行"},
                          {"const": True, "title": "已人工确认本次台架动作"}],
                "description": "每次执行前均需现场人员确认，回正也需确认。执行后请恢复为未确认。",
            }
            for action in ("run", "reset"):
                schema["x-action-params"][action]["params"].append("confirm")
            schema["x-completion"] = {"actions": ["run", "reset", "check"], "timeout": 60}
        return tool

    def start(self):
        with self._lock:
            if self._state == "idle":
                self._state = "ready"
            return self._status()

    def _status(self):
        return {"state": self._state, "backend": self._backend,
                "control_scope": "all_21_joints" if self._backend == "sdk" else self._backend,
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

    def _release(self, session):
        # stop and the worker may both request shutdown. Keep ownership on
        # failure: until a retry succeeds no replacement sender may start.
        with self._release_lock:
            with self._lock:
                if self._session is not session:
                    return
            session.close()
            with self._lock:
                self._session = None

    def stop(self):
        with self._lock:
            self._generation += 1
            if self._check_cancel is not None:
                self._check_cancel.set()
            self._trace = None
            self._last_check = None
            session = self._session
            self._state = "idle"
        if session is not None:
            try:
                self._release(session)
            except Exception as exc:
                with self._lock:
                    self._state = "error"
                return {"state": "error", "control_released": False, "error": str(exc),
                        "position_verified": False, "hardware_command": None}
        return {"state": "idle", "hardware_command": False,
                "control_released": True, "position_verified": False}

    @staticmethod
    def _notify(*args, **kwargs):
        # Local simulations do not need the bundle's ACP library.
        from common.snapshot_archive import acp_notify
        return acp_notify(*args, **kwargs)

    def _complete(self, response_sent, action_id, status, result):
        # Never hold the plugin lock across the HTTP reply or ACP call.
        if response_sent is not None:
            response_sent.wait()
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

    def _capture_for(self, action, angles, response_sent):
        # The diagnostic and every Canvas/DecisionCore preview share one slot.
        # No previous check, controller cache or caller-supplied posture is trusted.
        flags = {"action": action, "hardware_command": False,
                 "position_verified": False, "standing_waist_supported": False}
        with self._lock:
            if self._busy or (self._backend == "sdk" and self._session is not None):
                return {"state": "busy", "message": "卡片正在执行或尚未释放控制。", **flags}
            self._busy = True
            self._check_cancel = cancel = threading.Event()
            self._last_check = None
            self._trace = None
            self._state = "running"
            if angles:
                self._last = None
                flags["backend"] = "simulation"
            prefix = "waist_preview" if angles else "waist"
            self._action_id = action_id = f"{prefix}_{action}_{uuid4().hex}"
            try:
                threading.Thread(target=self._read_status,
                                 args=(action_id, cancel, flags, response_sent, angles, self._generation),
                                 name=action_id, daemon=False).start()
            except Exception:
                self._check_cancel = self._action_id = None
                self._busy = False
                self._state = "error"
                return {"state": "error", "error": "无法启动只读检查。未下发动作。", **flags}
            message = ("正在检查站姿，通过后仅模拟。不会驱动机器人或获取画面。"
                       if angles else "正在只读检查，不发动作。")
            return {"message": message + "约 4 秒后点卡片右上角详情查看结果。",
                    "state": "queued", "action_id": action_id, **flags}

    def _preview(self, report, angles, cancel, generation):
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
        for angle in angles:
            if cancel.is_set():
                return {"state": "cancelled"}
            conflict = self._conflict()
            if conflict:
                return refuse("MOTION_CONFLICT", conflict)
            # steady_clock in the Linux reader and time.monotonic_ns use
            # CLOCK_MONOTONIC. Do not interpret the vendor's motor timestamp.
            if type(received) is not int or not 0 <= time.monotonic_ns() - received <= 500_000_000:
                return refuse("STALE_STATUS", "站姿读数过期或时钟异常")
            result = self._move(angle, generation)
            if result.get("state") != "simulated" or result.get("hardware_command") is not False:
                return refuse("SIMULATION_FAILED", "模拟失败")
        return {**result, "requested_angle_deg": angles[-1], "sequence_deg": list(angles)}

    def _read_status(self, action_id, cancel, flags, response_sent, angles, generation):
        trace = None
        try:
            from waist_check import capture
            conflict = self._conflict() if angles else None
            if conflict:
                report = {"state": "unavailable", "reason": "MOTION_CONFLICT",
                          "message": f"{conflict}，未采集。"}
            else:
                report, trace = capture(cancel)
        except Exception:
            report = {"state": "unavailable", "reason": "CHECK_FAILED",
                      "message": "只读检查失败。未下发动作，请核对采集组件。"}
        if angles:
            try:
                preview = self._preview(report, angles, cancel, generation)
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
                self._trace = trace
                if angles:
                    self._last = result = {**preview, **flags, "action_id": action_id}
                    status = "completed" if result["state"] == "simulated" else "error"
                    self._state = result["state"]
                else:
                    status = "completed" if report["state"] in ("sampled", "attention") else "error"
                    self._state = "ready"
            # Release private data before waiting for HTTP or the ACP callback.
            trace = None
        self._complete(response_sent, action_id, status, result)

    def dispatch(self, action, args, *, response_sent=None):
        if not isinstance(args, dict):
            raise ValueError("waist arguments must be an object")
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "check":
            return self._capture_for(action, (), response_sent)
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
        if self._backend == "simulation":
            angles = preview_angles(action, args)
            return self._capture_for(action, angles, response_sent)
        if action in LOOKS:
            return {"state": "error", "hardware_command": False, "error": "该动作仅支持模拟。"}
        return self._dispatch_bench(action, args, response_sent)

    def _dispatch_bench(self, action, args, response_sent):
        # Only available to the injected offline protocol tests.
        if self._backend != "sdk":
            raise RuntimeError("unsupported waist backend")
        if args.get("confirm") is not True:
            return {"state": "error", "hardware_command": False,
                    "error": "SDK motion requires explicit human confirmation (confirm=true) for each action"}
        if not self._bench_enabled:
            return {"state": "error", "hardware_command": False,
                    "error": "SDK mode requires supported_low_level_bench=true and exclusive low-level control"}
        if self._high is None:
            return {"state": "error", "hardware_command": False, "error": "controller state unavailable"}
        with self._lock:
            if self._busy:
                return {"state": "busy", "hardware_command": False}
            if self._session is not None:
                return {"state": "error", "control_released": False, "hardware_command": False,
                        "error": "Previous SDK session has not closed. Retry stop before executing."}
            angle = target_angle(action, args.get("angle_deg"))
            generation = self._generation
            self._busy = True
            self._state = "running"
        # Refuse unsafe modes before assigning an ID: a fast refusal
        # must not POST a terminal event before Core registers the action.
        try:
            workmode = self._high.get_mode()
        except Exception:
            workmode = None
        with self._lock:
            if generation != self._generation:
                self._busy = False
                return {"state": "cancelled", "hardware_command": False}
            if type(workmode) is not int or workmode != 0:
                self._busy = False
                self._state = "error"
                return {"state": "error", "hardware_command": False,
                        "error": "supported bench must be in factory enable mode (0)", "workmode": workmode}
            action_id = f"waist_control_{uuid4().hex}"
            self._action_id = action_id
            try:
                threading.Thread(target=self._run,
                                 args=(action, angle, generation, action_id, response_sent),
                                 name=action_id, daemon=False).start()
            except Exception as exc:
                self._busy = False
                self._action_id = None
                self._state = "error"
                return {"state": "error", "hardware_command": False, "error": str(exc)}
            return {"state": "queued", "action_id": action_id, "backend": "sdk",
                    "action": action, "requested_angle_deg": angle, "position_verified": False}

    def _run(self, action, angle, generation, action_id, response_sent=None):
        # This worker alone owns the terminal event. Keep the slot through
        # sender shutdown so a racing stop cannot leave two live senders.
        try:
            result = self._move(angle, generation)
            if result.get("state") not in ("completed", "cancelled", "error"):
                raise RuntimeError("invalid waist worker terminal state")
        except Exception as exc:
            result = {"state": "error", "error": str(exc),
                      "hardware_command": None, "position_verified": False}
        with self._lock:
            release_failed = self._session is not None
            if release_failed:
                result.update(state="error", control_released=False, position_verified=False)
            elif generation != self._generation:
                result = {"state": "cancelled", "hardware_command": None, "position_verified": False}
            result = {**result, "action": action, "requested_angle_deg": angle, "backend": self._backend}
            result["action_id"] = action_id
            if generation == self._generation or release_failed:
                self._state = result["state"]
                self._last = result
            self._busy = False
            self._action_id = None
        self._complete(response_sent, action_id, result["state"], result)

    def _move(self, angle, generation):
        with self._lock:
            if generation != self._generation:
                return {"state": "cancelled", "hardware_command": False}
            if self._session is None:
                try:
                    self._session = self._session_factory()
                except Exception as exc:
                    self._state = "error"
                    return {"state": "error", "hardware_command": False, "error": str(exc)}
            session = self._session
        keep_open = False
        try:
            result = session.move(angle)
            keep_open = self._backend == "simulation" and result.get("state") == "simulated"
            return result
        finally:
            if not keep_open:
                self._release(session)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Local simulated Bumi waist card")
    parser.add_argument("--action", "--mode", choices=["run", "reset", *LOOKS], default="run")
    parser.add_argument("--angle-deg", type=float, default=0)
    options = parser.parse_args()
    # Local plan inspection only. Never dispatch to a plugin or open a controller.
    print(json.dumps({"state": "plan_only", "hardware_command": False,
                      "sequence_deg": preview_angles(options.action, vars(options))}))

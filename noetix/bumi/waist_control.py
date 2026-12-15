"""Bumi waist actuator. Simulation is the default backend."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
from uuid import uuid4


CARD = "waist_control"
RESULT_PREFIX = "BUMI_WAIST_RESULT "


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


class SDKWaistSession:
    """Own the SDK's persistent 500 Hz sender in a terminable child process."""

    def __init__(self, mode_reader):
        self._mode_reader = mode_reader
        self._close_lock = threading.Lock()
        self._messages = queue.Queue()
        self._process = subprocess.Popen(
            [sys.executable, str(Path(__file__).with_name("waist_worker.py"))],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, text=True, encoding="utf-8", bufsize=1,
        )
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self):
        try:
            for line in self._process.stdout:
                if line.startswith(RESULT_PREFIX):
                    try:
                        self._messages.put(json.loads(line[len(RESULT_PREFIX):]))
                    except ValueError:
                        self._messages.put({"state": "error", "error": "invalid worker response"})
        finally:
            self._messages.put({"state": "error", "error": "SDK worker exited"})

    def move(self, angle):
        if self._process.poll() is not None:
            raise RuntimeError("SDK worker is unavailable")
        try:
            self._process.stdin.write(json.dumps({"angle_deg": angle}) + "\n")
            self._process.stdin.flush()
            deadline = time.monotonic() + 25
            while True:
                result = self._messages.get(timeout=max(0, deadline - time.monotonic()))
                if result.get("state") != "check_mode":
                    return result
                # Use the bundle's HighController. Its binding and lowcontrol_py
                # register overlapping global pybind11 types.
                mode = self._mode_reader()
                if type(mode) is not int or mode != 0:
                    raise RuntimeError("factory workmode changed during waist control")
                if time.monotonic() >= deadline:
                    raise RuntimeError("waist command timed out")
                self._process.stdin.write("0\n")
                self._process.stdin.flush()
        except queue.Empty as exc:
            raise RuntimeError("waist command timed out") from exc
        finally:
            # Never leave an unmonitored 21-motor sender holding between calls.
            self.close()

    def close(self):
        with self._close_lock:
            self._close_process()

    def _close_process(self):
        process = self._process
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
        if self._reader is not threading.current_thread():
            self._reader.join(timeout=1)
        for stream in (process.stdin, process.stdout):
            if stream is not None:
                stream.close()


class WaistControlPlugin:
    def __init__(self, plugin_config, namespace, executor, high_ctrl=None,
                 *, session_factory=None):
        self._backend = plugin_config.get("backend", "simulation")
        if self._backend not in ("simulation", "sdk"):
            raise ValueError("waist backend must be simulation or sdk")
        self._bench_enabled = plugin_config.get("supported_low_level_bench") is True
        self._high = high_ctrl
        self._session_factory = session_factory or (
            (lambda: SDKWaistSession(self._high.get_mode))
            if self._backend == "sdk" else SimulatedWaistSession)
        self._lock = threading.RLock()
        self._release_lock = threading.Lock()
        self._busy = False
        self._action_id = None
        if self._backend == "sdk":
            # Packaged with the driver. Standalone simulation needs no bundle imports.
            from common.snapshot_archive import acp_notify
            self._notify = acp_notify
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
            "name": CARD, "title": "Bumi 转腰控制", "type": "actuator",
            "multiInstance": False, "topic_in": [], "topic_out": [],
            "description": ("Bumi 转腰控制。输入腰部绝对角度 [-90,90] 度，右转为正。"
                            "拖入画布后选择 action。check 只读检查真机反馈，run 执行输入角度，reset 回正。"
                            + ("当前为 SDK 台架模式，涉及全部 21 个关节，每次执行前须人工确认。"
                               if sdk else "当前仅模拟，不向机器人发送指令。")),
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
                "x-is-dangerous": True, "x-resource": ["base", "joints"],
                "x-hooks": {"on_interrupt_all": {"action": "stop"},
                            "on_interrupt_motion": {"action": "stop"}},
            },
        }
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
            schema["x-completion"] = {"actions": ["run", "reset"], "timeout": 60}
        return tool

    def start(self):
        with self._lock:
            if self._state == "idle":
                self._state = "ready"
            return self._status()

    def _status(self):
        return {"state": self._state, "backend": self._backend,
                "control_scope": "all_21_joints" if self._backend == "sdk" else "simulation",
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
            parts.insert(0, "上次检查（历史记录）" + check["message"])
        if last and last.get("state") == "simulated":
            parts.append(f"上次模拟目标 {last['requested_angle_deg']:.2f}°。")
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

    def _check(self):
        # A check never acquires a controller. Share admission with both motion
        # actions, including a sender whose close failed and needs another stop.
        flags = {"action": "check", "hardware_command": False,
                 "position_verified": False, "standing_waist_supported": False}
        with self._lock:
            if self._busy or (self._backend == "sdk" and self._session is not None):
                return {"state": "busy", "message": "卡片正在执行或尚未释放控制。", **flags}
            self._busy = True
            self._check_cancel = cancel = threading.Event()
            self._last_check = None
            self._trace = None
        trace = None
        try:
            from waist_check import capture
            report, trace = capture(cancel)
        except Exception:
            report = {"state": "unavailable", "reason": "CHECK_FAILED",
                      "message": "只读检查失败。未下发动作，请核对采集组件。"}
        with self._lock:
            self._check_cancel = None
            self._busy = False
            if cancel.is_set():
                return {"state": "cancelled", "message": "已取消只读检查。", **flags}
            self._last_check = {**report, **flags}
            self._trace = trace
            return self._last_check.copy()

    def dispatch(self, action, args, *, response_sent=None):
        if not isinstance(args, dict):
            raise ValueError("waist arguments must be an object")
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "check":
            return self._check()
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
        if action not in ("run", "reset"):
            return None
        if args.get("backend", self._backend) != self._backend:
            return {"state": "error", "hardware_command": False, "position_verified": False,
                    "backend": self._backend, "error": "请求的后端不可用。地面站立转腰未启用。"}
        if self._backend == "sdk":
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
            if self._backend == "sdk" and self._session is not None:
                return {"state": "error", "control_released": False, "hardware_command": False,
                        "error": "Previous SDK session has not closed. Retry stop before executing."}
            angle = target_angle(action, args.get("angle_deg"))
            generation = self._generation
            self._busy = True
            self._state = "running"
        if self._backend == "sdk":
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
        return self._run(action, angle, generation, None)

    def _run(self, action, angle, generation, action_id, response_sent=None):
        # This worker alone owns the terminal event. Keep the slot through
        # sender shutdown so a racing stop cannot leave two live senders.
        try:
            result = self._move(angle, generation)
            success = "completed" if action_id else "simulated"
            if result.get("state") not in (success, "cancelled", "error"):
                raise RuntimeError("invalid waist worker terminal state")
        except Exception as exc:
            result = {"state": "error", "error": str(exc),
                      "hardware_command": None, "position_verified": False}
        with self._lock:
            release_failed = self._backend == "sdk" and self._session is not None
            if release_failed:
                result.update(state="error", control_released=False, position_verified=False)
            elif generation != self._generation:
                result = {"state": "cancelled", "hardware_command": None, "position_verified": False}
            result = {**result, "action": action, "requested_angle_deg": angle, "backend": self._backend}
            if action_id:
                result["action_id"] = action_id
            if generation == self._generation or release_failed:
                self._state = result["state"]
                self._last = result
            self._busy = False
            self._action_id = None
        if action_id:
            # The sender is already released and no lock is held. Even a
            # fast SDK failure must follow the HTTP reply carrying this ID.
            if response_sent is not None:
                response_sent.wait()
            try:
                self._notify(action_id, result["state"], result, CARD)
            except Exception as exc:
                print(f"[{CARD}] ACP callback failed for {action_id}: {exc}", file=sys.stderr, flush=True)
        return result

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
    parser.add_argument("--action", "--mode", choices=["run", "reset"], default="run")
    parser.add_argument("--angle-deg", type=float, default=0)
    options = parser.parse_args()
    card = WaistControlPlugin({}, "local", None)
    try:
        print(json.dumps(card.dispatch(options.action, {"angle_deg": options.angle_deg}), ensure_ascii=False))
    finally:
        card.stop()

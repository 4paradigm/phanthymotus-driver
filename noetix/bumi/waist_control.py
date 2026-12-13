"""Opt-in Bumi waist actuator. Simulation is the default backend."""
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


CARD = "waist_control"
RESULT_PREFIX = "BUMI_WAIST_RESULT "


def target_angle(mode, value):
    if mode == "reset":
        return 0.0
    if mode != "run":
        raise ValueError("mode must be run or reset")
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
        return {"state": "completed", "angle_deg": angle,
                "position_verified": True, "verification_source": "simulation",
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
        self._mode = plugin_config.get("mode", "run")
        target_angle(self._mode, 0)
        self._backend = plugin_config.get("backend", "simulation")
        if self._backend not in ("simulation", "sdk"):
            raise ValueError("waist backend must be simulation or sdk")
        self._bench_enabled = plugin_config.get("supported_low_level_bench") is True
        self._high = high_ctrl
        self._session_factory = session_factory or (
            (lambda: SDKWaistSession(self._high.get_mode))
            if self._backend == "sdk" else SimulatedWaistSession)
        self._lock = threading.RLock()
        self._command_lock = threading.Lock()
        self._session = None
        self._generation = 0
        self._state = "idle"
        self._last = None

    def get_tool(self):
        return {
            "name": CARD, "title": "Bumi 转腰控制", "type": "actuator",
            "multiInstance": False, "topic_in": [], "topic_out": [],
            "description": "输入腰部绝对角度 [-90,90] 度，右转为正。"
                           "配置 run 后执行角度，reset 后执行回正并忽略角度。"
                           "本地默认模拟。SDK 后端使用全身 21 关节低层控制，需支撑台架。",
            "configSchema": {"type": "object", "properties": {
                "mode": {"type": "string", "enum": ["reset", "run"],
                         "default": "run", "description": "reset 回正，run 执行输入角度"}}},
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["info", "start", "stop", "execute", "config"]},
                    "angle_deg": {"type": "number", "minimum": -90, "maximum": 90,
                                  "default": 0, "description": "绝对腰角，右转为正，reset 时忽略"},
                    "mode": {"type": "string", "enum": ["reset", "run"]},
                },
                "x-action-params": {"execute": {"params": ["angle_deg"], "description": "执行转腰或回正"}},
                "x-is-dangerous": True, "x-resource": ["base", "joints"],
                "x-hooks": {"on_interrupt_all": {"action": "stop"},
                            "on_interrupt_motion": {"action": "stop"}},
            },
        }

    def start(self):
        with self._lock:
            if self._state == "idle":
                self._state = "ready"
        return self.dispatch("info", {})

    def stop(self):
        with self._lock:
            self._generation += 1
            session, self._session = self._session, None
            self._state = "idle"
        if session is not None:
            session.close()
        return {"state": "idle", "hardware_command": False,
                "control_released": True, "position_verified": False}

    def dispatch(self, action, args):
        if not isinstance(args, dict):
            raise ValueError("waist arguments must be an object")
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "info":
            with self._lock:
                return {"state": self._state, "mode": self._mode, "backend": self._backend,
                        "control_scope": "all_21_joints" if self._backend == "sdk" else "simulation",
                        "hardware_command": False, "last_result": self._last,
                        "topic_in": [], "topic_out": []}
        if action == "config":
            mode = args.get("mode")
            target_angle(mode, 0)
            with self._lock:
                self._mode = mode
            return {"state": "configured", "mode": mode, "hardware_command": False}
        if action != "execute":
            return None
        with self._lock:
            mode = self._mode
            generation = self._generation
        angle = target_angle(mode, args.get("angle_deg"))
        if not self._command_lock.acquire(blocking=False):
            return {"state": "busy", "hardware_command": False}
        try:
            return self._execute(mode, angle, generation)
        finally:
            self._command_lock.release()

    def _execute(self, mode, angle, generation):
        if self._backend == "sdk":
            if not self._bench_enabled:
                return {"state": "error", "hardware_command": False,
                        "error": "SDK mode requires supported_low_level_bench=true and exclusive low-level control"}
            if self._high is None:
                return {"state": "error", "hardware_command": False, "error": "controller state unavailable"}
            # Factory actions must be ended by the operator before low-level work.
            try:
                workmode = self._high.get_mode()
            except Exception:
                return {"state": "error", "hardware_command": False, "error": "cannot read workmode"}
            if type(workmode) is not int or workmode != 0:
                return {"state": "error", "hardware_command": False,
                        "error": "supported bench must be in factory enable mode (0)", "workmode": workmode}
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
            self._state = "running"
        try:
            result = session.move(angle)
        except Exception as exc:
            result = {"state": "error", "error": str(exc),
                      "hardware_command": None, "position_verified": False}
        with self._lock:
            if generation != self._generation:
                return {"state": "cancelled", "hardware_command": None, "position_verified": False}
            result = {**result, "mode": mode, "requested_angle_deg": angle, "backend": self._backend}
            self._state = result.get("state", "error")
            self._last = result
            if self._backend == "sdk" or self._state != "completed":
                self._session = None
        if self._backend == "sdk" or result["state"] != "completed":
            session.close()
        return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Local simulated Bumi waist card")
    parser.add_argument("--mode", choices=["run", "reset"], default="run")
    parser.add_argument("--angle-deg", type=float, default=0)
    options = parser.parse_args()
    card = WaistControlPlugin({"mode": options.mode}, "local", None)
    try:
        print(json.dumps(card.dispatch("execute", {"angle_deg": options.angle_deg}), ensure_ascii=False))
    finally:
        card.stop()

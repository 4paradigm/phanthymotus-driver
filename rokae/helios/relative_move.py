"""Closed-loop relative chassis motion through the vendor VMR SDK.

The SDK bindings need CPython 3.12, so each move runs in relative_move_worker.py under the
SDK interpreter (the same runtime sdk_odometry.py uses); SIGTERM cancels it. The worker returns
its result on a dedicated pipe, so its stdout and stderr stay the container log untouched.

Motion is off unless the deployment opts in (HELIOS_CHASSIS_MOTION_ENABLED=1 or
chassis_motion_enabled: true); lateral travel needs HELIOS_CHASSIS_ALLOW_LATERAL=1 as well.
"""

import json
import math
import os
import ssl
import subprocess
import threading
import time
import urllib.request
from pathlib import Path
from uuid import uuid4

from common.vendor_runtime import tool

COMPLETION_TIMEOUT_S = 300
MAX_DISTANCE_M = 5.0
MAX_YAW_DEG = 360.0
# Connecting, settling and up to five corrections, beyond the cruise time.
OVERHEAD_S = 40.0
STOP_GRACE_S = 3.0
DRIVER_ROOT = Path(__file__).resolve().parents[2]  # holds common/ (logsafe) for the worker


def _switch(env_name, config, key):
    """Deployment opt-in: a non-empty environment value wins over config; both default to off.

    deploy/service.yml passes the variable through empty when the host does not set it, so an
    unset deployment override leaves chassis_motion_enabled / chassis_allow_lateral in charge.
    """
    value = os.environ.get(env_name)
    if value is not None and value.strip():
        return value.strip().lower() in ("1", "true", "yes", "on")
    return config.get(key) is True


def _positive(config, key, default):
    value = config.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{key} must be a finite number greater than zero, got {value!r}")
    return float(value)


def acp_notify(action_id, status, result):
    context = ssl.create_default_context()
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE
    body = json.dumps({"action_id": action_id, "status": status, "result": result,
                       "tool": "loco_relative_move", "ts": time.time()}).encode()
    request = urllib.request.Request(
        os.environ.get("AGENT_CORE_URL", "https://localhost:15678") + "/api/acp/complete",
        data=body, headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(request, timeout=5, context=context):
            pass
    except Exception as exc:
        print(f"[helios-move] ACP callback failed for {action_id}: {exc}", flush=True)


def _arg(args, key):
    value = args.get(key)
    if value is None:
        return 0
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{key} must be a finite number")
    return value


class HeliosRelativeMove:

    PREFIX = "loco_relative_move"
    def __init__(self, config, namespace=None, ros2=None, *, popen=subprocess.Popen, notify=acp_notify):
        self._host = config.get("odometry_sdk_host", "192.168.0.100")
        self._port = int(config.get("odometry_sdk_port", 9003))
        self._max_linear = _positive(config, "relative_max_linear_m_s", 0.3)
        self._max_angular = _positive(config, "relative_max_angular_deg_s", 30)
        self._motion_enabled = _switch("HELIOS_CHASSIS_MOTION_ENABLED", config, "chassis_motion_enabled")
        self._lateral_enabled = _switch("HELIOS_CHASSIS_ALLOW_LATERAL", config, "chassis_allow_lateral")
        self._popen, self._notify = popen, notify
        self._lock = threading.Lock()
        self._proc = None
        self._active = None  # {"action_id", "action", "target"} while a move runs
        self._last_result = None

    def get_tools(self):
        distance = {"type": "number", "minimum": -MAX_DISTANCE_M, "maximum": MAX_DISTANCE_M, "default": 0}
        angle = {"type": "number", "minimum": -MAX_YAW_DEG, "maximum": MAX_YAW_DEG, "default": 0}
        move_params = ["x_m", "y_m", "yaw_deg"] if self._lateral_enabled else ["x_m", "yaw_deg"]
        properties = {
            "action": {"type": "string", "enum": ["move", "rotate", "stop_move", "status"]},
            "x_m": {**distance, "description": "Forward metres, starting body frame"},
            # Lateral travel is offered only when the deployment opts in.
            **({"y_m": {**distance, "description": "Left metres, starting body frame"}}
               if self._lateral_enabled else {}),
            "yaw_deg": {**angle, "description": "Final turn in degrees, counterclockwise positive"},
            "angle_deg": {**angle, "description": "Turn in place, degrees, counterclockwise positive"},
        }
        schema = {
            "type": "object",
            "required": ["action"],
            "properties": properties,
            "x-action-params": {
                "move": {"params": move_params,
                         "description": "Move by x_m forward (and y_m left), then turn yaw_deg; closed loop"},
                "rotate": {"params": ["angle_deg"], "description": "Turn in place by angle_deg; closed loop"},
                "stop_move": {"params": [], "description": "Stop the base and cancel the move"},
                "status": {"params": [], "description": "Motion switches, the running move and the last result"},
            },
            "x-resource": "base",
            "x-completion": {"actions": ["move", "rotate"], "timeout": COMPLETION_TIMEOUT_S},
            "x-hooks": {"on_interrupt_motion": {"action": "stop_move"},
                        "on_interrupt_all": {"action": "stop_move"}},
        }
        return [tool("loco_relative_move", "actuator",
                     "Move the base by x_m forward and y_m left, then turn yaw_deg; completes once "
                     "the settled pose is within 3 cm and 1.5° of the target.", schema)]

    def start(self):
        pass

    def stop(self):
        self._stop_move()

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action in ("stop", "stop_move"):
            return {"state": "idle", "stopped": self._stop_move()}
        if action in ("status", "info"):
            return self._status()
        if action == "rotate":
            x, y, yaw = 0, 0, _arg(args, "angle_deg")
        elif action == "move":
            x, y, yaw = (_arg(args, key) for key in ("x_m", "y_m", "yaw_deg"))
        else:
            return None  # driver contract: unknown actions take the bundle's unsupported-action path
        if max(abs(x), abs(y)) > MAX_DISTANCE_M or abs(yaw) > MAX_YAW_DEG:
            raise ValueError(f"x_m/y_m are limited to ±{MAX_DISTANCE_M:g} m and yaw_deg to ±{MAX_YAW_DEG:g}°")
        if not self._motion_enabled:
            raise ValueError("chassis motion is disabled; deploy with HELIOS_CHASSIS_MOTION_ENABLED=1")
        if y and not self._lateral_enabled:
            raise ValueError("lateral travel is disabled; deploy with HELIOS_CHASSIS_ALLOW_LATERAL=1")
        timeout = OVERHEAD_S + 2 * (math.hypot(x, y) / self._max_linear + abs(yaw) / self._max_angular)
        if timeout > COMPLETION_TIMEOUT_S - 2 * STOP_GRACE_S:
            raise ValueError("move would exceed the completion timeout at the configured speeds")
        action_id = f"helios_move_{uuid4().hex[:12]}"
        with self._lock:
            if self._proc is not None:
                return {"error": "the base is already moving; send stop_move first"}
            # The worker writes its one JSON result line to this pipe; its stdout/stderr are
            # inherited so the vendor SDK's native output reaches the container log unchanged.
            result_r, result_w = os.pipe()
            try:
                self._proc = self._popen(
                    ["/opt/sdk-python/bin/python3.12", "-P", str(Path(__file__).with_name("relative_move_worker.py")),
                     self._host, str(self._port), str(x), str(y), str(yaw),
                     str(self._max_linear), str(self._max_angular), str(timeout), str(result_w)],
                    env={**os.environ, "PYTHONPATH": os.pathsep.join(("/opt/vmr-sdk/lib", str(DRIVER_ROOT))),
                         "LD_LIBRARY_PATH": "/opt/vmr-sdk/lib"},
                    pass_fds=(result_w,))
            except BaseException:
                os.close(result_r)
                raise
            finally:
                os.close(result_w)  # the worker holds the only write end: EOF once it exits
            proc = self._proc
            self._active = {"action_id": action_id, "action": action,
                            "target": {"x_m": x, "y_m": y, "yaw_deg": yaw}}
        threading.Thread(target=self._wait, args=(proc, os.fdopen(result_r, "r"), action_id, timeout),
                         daemon=True).start()
        return {"state": "running", "action_id": action_id}

    def _wait(self, proc, results, action_id, timeout):
        try:
            try:
                proc.wait(timeout=timeout + 10)
            except subprocess.TimeoutExpired:
                self._terminate(proc)
                status, result = "error", {"stop_reason": "worker_timeout"}
            else:
                try:
                    reply = json.loads(results.read().strip().splitlines()[-1])
                    status, result = reply["status"], reply["result"]
                except (IndexError, ValueError, KeyError, TypeError):
                    status, result = "error", {"stop_reason": f"worker exited with code {proc.returncode}"}
        finally:
            results.close()
        with self._lock:
            if self._proc is proc:
                self._proc = None
                self._active = None
            self._last_result = {"action_id": action_id, "status": status, **result}
        print(f"[helios-move] {action_id} {status} {json.dumps(result)}", flush=True)
        self._notify(action_id, status, result)

    def _status(self):
        with self._lock:
            running = self._proc is not None and self._proc.poll() is None
            return {"state": "running" if running else "idle",
                    "motion_enabled": self._motion_enabled, "lateral_enabled": self._lateral_enabled,
                    "limits": {"max_linear_m_s": self._max_linear, "max_angular_deg_s": self._max_angular},
                    "active": dict(self._active) if running and self._active else None,
                    "last_result": self._last_result}

    def _stop_move(self):
        with self._lock:
            proc = self._proc
        if proc is None or proc.poll() is not None:
            return False
        threading.Thread(target=self._terminate, args=(proc,), daemon=True).start()
        return True

    @staticmethod
    def _terminate(proc):
        """SIGTERM lets the worker zero the speed and release control; kill if it hangs."""
        try:
            proc.terminate()
            proc.wait(STOP_GRACE_S)
        except subprocess.TimeoutExpired:
            proc.kill()
        except ProcessLookupError:
            pass

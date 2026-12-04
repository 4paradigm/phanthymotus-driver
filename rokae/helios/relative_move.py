"""Closed-loop relative chassis motion through the vendor VMR SDK.

The SDK bindings need CPython 3.12, so each move runs in relative_move_worker.py under the
SDK interpreter (the same runtime sdk_odometry.py uses); SIGTERM cancels it.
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


class HeliosRelativeMove:
    def __init__(self, config, namespace=None, ros2=None, *, popen=subprocess.Popen, notify=acp_notify):
        self._host = config.get("odometry_sdk_host", "192.168.0.100")
        self._port = int(config.get("odometry_sdk_port", 9003))
        self._max_linear = float(config.get("relative_max_linear_m_s", 0.3))
        self._max_angular = float(config.get("relative_max_angular_deg_s", 30))
        self._popen, self._notify = popen, notify
        self._lock = threading.Lock()
        self._proc = None

    def get_tools(self):
        distance = {"type": "number", "minimum": -MAX_DISTANCE_M, "maximum": MAX_DISTANCE_M, "default": 0}
        schema = {
            "type": "object",
            "required": ["action"],
            "properties": {
                "action": {"type": "string", "enum": ["move", "stop_move"]},
                "x_m": {**distance, "description": "Forward metres, starting body frame"},
                "y_m": {**distance, "description": "Left metres, starting body frame"},
                "yaw_deg": {"type": "number", "minimum": -MAX_YAW_DEG, "maximum": MAX_YAW_DEG,
                            "default": 0, "description": "Final turn in degrees, counterclockwise positive"},
            },
            "x-action-params": {"move": {"params": ["x_m", "y_m", "yaw_deg"]}, "stop_move": {"params": []}},
            "x-resource": "base",
            "x-completion": {"actions": ["move"], "timeout": COMPLETION_TIMEOUT_S},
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
        if action != "move":
            raise ValueError(f"unknown action: {action}")
        x, y, yaw = (args.get(key, 0) for key in ("x_m", "y_m", "yaw_deg"))
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                   for v in (x, y, yaw)):
            raise ValueError("x_m, y_m and yaw_deg must be finite numbers")
        if max(abs(x), abs(y)) > MAX_DISTANCE_M or abs(yaw) > MAX_YAW_DEG:
            raise ValueError(f"x_m/y_m are limited to ±{MAX_DISTANCE_M:g} m and yaw_deg to ±{MAX_YAW_DEG:g}°")
        timeout = OVERHEAD_S + 2 * (math.hypot(x, y) / self._max_linear + abs(yaw) / self._max_angular)
        if timeout > COMPLETION_TIMEOUT_S - 2 * STOP_GRACE_S:
            raise ValueError("move would exceed the completion timeout at the configured speeds")
        action_id = f"helios_move_{uuid4().hex[:12]}"
        with self._lock:
            if self._proc is not None:
                return {"error": "the base is already moving; send stop_move first"}
            self._proc = self._popen(
                ["/opt/sdk-python/bin/python3.12", "-P", str(Path(__file__).with_name("relative_move_worker.py")),
                 self._host, str(self._port), str(x), str(y), str(yaw),
                 str(self._max_linear), str(self._max_angular), str(timeout)],
                env={**os.environ, "PYTHONPATH": "/opt/vmr-sdk/lib", "LD_LIBRARY_PATH": "/opt/vmr-sdk/lib"},
                stdout=subprocess.PIPE, text=True)
            proc = self._proc
        threading.Thread(target=self._wait, args=(proc, action_id, timeout), daemon=True).start()
        return {"state": "running", "action_id": action_id}

    def _wait(self, proc, action_id, timeout):
        try:
            output, _ = proc.communicate(timeout=timeout + 10)
            reply = json.loads(output.strip().splitlines()[-1])
            status, result = reply["status"], reply["result"]
        except subprocess.TimeoutExpired:
            self._terminate(proc)
            status, result = "error", {"stop_reason": "worker_timeout"}
        except (IndexError, ValueError, KeyError, TypeError):
            status, result = "error", {"stop_reason": f"worker exited with code {proc.returncode}"}
        with self._lock:
            if self._proc is proc:
                self._proc = None
        print(f"[helios-move] {action_id} {status} {json.dumps(result)}", flush=True)
        self._notify(action_id, status, result)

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

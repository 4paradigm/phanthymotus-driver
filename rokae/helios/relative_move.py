"""Closed-loop relative chassis motion through the vendor VMR SDK.

The SDK bindings need CPython 3.12, so each move runs in relative_move_worker.py under the
SDK interpreter (the same runtime sdk_odometry.py uses); SIGTERM cancels it. The worker returns
its result on a dedicated pipe, so its stdout and stderr stay the container log untouched.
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
# A stopping worker may first have to finish one blocked SDK call (3 s call timeout) before it
# zeroes the speed and releases control.
STOP_GRACE_S = 5.0
DRIVER_ROOT = Path(__file__).resolve().parents[2]  # holds common/ (logsafe) for the worker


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
        self._popen, self._notify = popen, notify
        self._lock = threading.Lock()
        self._proc = None
        self._outcomes = {}  # proc -> (threading.Event, [status, result]) until stop_move reads it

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
            return self._stop_move()
        if action != "move":
            return None  # driver contract: unknown actions take the bundle's unsupported-action path
        x, y, yaw = (_arg(args, key) for key in ("x_m", "y_m", "yaw_deg"))
        if max(abs(x), abs(y)) > MAX_DISTANCE_M or abs(yaw) > MAX_YAW_DEG:
            raise ValueError(f"x_m/y_m are limited to ±{MAX_DISTANCE_M:g} m and yaw_deg to ±{MAX_YAW_DEG:g}°")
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
            self._outcomes[proc] = (threading.Event(), [None, None])
        threading.Thread(target=self._wait, args=(proc, os.fdopen(result_r, "r"), action_id, timeout),
                         daemon=True).start()
        return {"state": "running", "action_id": action_id}

    def _wait(self, proc, results, action_id, timeout):
        try:
            try:
                proc.wait(timeout=timeout + 10)
            except subprocess.TimeoutExpired:
                confirmed = self._terminate(proc)
                status, result = "error", {"stop_reason": "worker_timeout", "stop_confirmed": confirmed}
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
            done, outcome = self._outcomes.pop(proc, (threading.Event(), [None, None]))
        outcome[:] = [status, result]
        done.set()
        print(f"[helios-move] {action_id} {status} {json.dumps(result)}", flush=True)
        self._notify(action_id, status, result)

    def _stop_move(self):
        """Stop and answer only once the worker has zeroed the speed and released control.

        The worker does that in its own exit path after SIGTERM. If it has not exited within
        STOP_GRACE_S it is killed, which skips that path: the answer is then an error, not idle,
        because the base may still hold the last speed until the vendor's speed watchdog drops it.
        """
        with self._lock:
            proc = self._proc
            done, outcome = self._outcomes.get(proc, (None, None))
        if proc is None or proc.poll() is not None:
            return {"state": "idle", "stopped": False}
        if not self._terminate(proc):
            return {"state": "error", "stopped": False,
                    "error": "the move worker did not exit after SIGTERM and was killed; zero speed and "
                             "speed-control release are unconfirmed, check the base"}
        # The worker exited by itself; idle only if it reports the zero speed and the release as
        # accepted by the SDK.
        if done is not None and done.wait(STOP_GRACE_S) and (outcome[1] or {}).get("stop_confirmed") is True:
            return {"state": "idle", "stopped": True}
        return {"state": "error", "stopped": False,
                "error": "the move worker could not confirm zero speed and speed-control release; "
                         "check the base", "result": outcome[1] if outcome else None}

    @staticmethod
    def _terminate(proc):
        """SIGTERM lets the worker zero the speed and release control; kill if it hangs.

        Returns True when the worker exited by itself (its stop path ran)."""
        try:
            proc.terminate()
            proc.wait(STOP_GRACE_S)
            return True
        except ProcessLookupError:
            return True
        except subprocess.TimeoutExpired:
            proc.kill()
            return False

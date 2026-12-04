"""Worker lifecycle, guarded action admission and completion for relative motion."""

from __future__ import annotations

import json
import math
import os
import ssl
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
from uuid import uuid4

from .chassis_startup import START_GRACE_S

MOVE_COMPLETION_TIMEOUT_S = 3600
MOVE_COMPLETION_GRACE_S = 10.0
HARD_MAX_LINEAR_M_S = 3.0
HARD_MAX_ANGULAR_DEG_S = 180.0
WORKER_READY_TIMEOUT_S = 8.0
# The vendor SDK has no synchronous getter for the exception level, only the
# exception_state subscription; a move waits this long for its first report.
EXCEPTION_STATE_TIMEOUT_S = 3.0
# Allow the child to release control and deliver its result after the controller deadline.
WATCHDOG_MARGIN_S = 3.0
# Before the worker reports move_acquired it may still be retrying set_third_speed_ctrl
# while the chassis wakes its motors (3 attempts x 3 s RPC timeout, see the worker).
ACQUIRE_BUDGET_S = 10.0
# Reserve acquisition, steering, watchdog and ACP delivery time within Core's one-hour barrier.
MOVE_MAX_DURATION_S = (MOVE_COMPLETION_TIMEOUT_S - ACQUIRE_BUDGET_S - START_GRACE_S
                       - WATCHDOG_MARGIN_S - MOVE_COMPLETION_GRACE_S)


def acp_notify(action_id, status, result, tool_name="loco_relative_move"):
    """Report an asynchronous terminal result to Agent Core (same API as G1/Bunker)."""
    url = os.environ.get("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
    body = json.dumps({"action_id": action_id, "status": status, "result": result,
                       "tool": tool_name, "ts": time.time()}).encode()
    request = urllib.request.Request(url + "/api/acp/complete", data=body,
                                     headers={"Content-Type": "application/json"}, method="POST")
    context = ssl.create_default_context()
    if url.startswith(("https://localhost:", "https://127.0.0.1:")):
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
    try:
        with urllib.request.urlopen(request, timeout=5, context=context):
            pass
    except Exception as exc:
        # Agent Core keeps the action pending until its timeout: name it so the log line can be
        # matched to the stuck action.
        print(f"[helios-move] ACP completion callback failed for action_id={action_id} "
              f"status={status} url={url}/api/acp/complete ({type(exc).__name__}: {exc})", flush=True)


def _number(args, name, default=0.0):
    value = args.get(name, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


class SdkWorkerLink:
    """Owns the vendor SDK worker process and its JSON-lines protocol."""

    def __init__(self, config, on_move_done, popen=subprocess.Popen, on_move_acquired=None):
        self._config = config
        self._on_move_done = on_move_done
        self._on_move_acquired = on_move_acquired or (lambda move_id: None)
        self._popen = popen
        self._lock = threading.Lock()
        self._proc = None
        self._ready = threading.Event()
        self._fatal = None
        self.exception_level = None
        self.exception_supported = None  # worker reports whether the SDK has an exception device
        self._exception_seen = threading.Event()
        self.exceptions = []  # last reported [{"module", "code"}] from the chassis
        self.relative_progress = {}

    def sdk_status(self):
        sdk_dir = self._config.get("chassis_sdk_dir", "")
        lib_dir = os.path.join(sdk_dir, self._config.get("chassis_sdk_lib_subdir", "lib"))
        if not sdk_dir or not os.path.isdir(lib_dir):
            return False, f"vendor chassis SDK missing from image at {lib_dir}; rebuild the driver image with the pinned SDK"
        return True, lib_dir

    def ensure_started(self, timeout_s=WORKER_READY_TIMEOUT_S):
        with self._lock:
            if self._proc is not None and self._proc.poll() is None and self._ready.is_set():
                return
            if self._proc is not None:
                self._terminate_locked()
            available, lib_dir = self.sdk_status()
            if not available:
                raise RuntimeError(lib_dir)
            env = dict(os.environ)
            # Only the vendor modules and this repository: the ROS Humble (CPython 3.10)
            # site-packages must not leak into the SDK interpreter.
            repo_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            env["PYTHONPATH"] = os.pathsep.join((lib_dir, repo_root))
            env["LD_LIBRARY_PATH"] = os.pathsep.join(p for p in (lib_dir, env.get("LD_LIBRARY_PATH", "")) if p)
            worker_config = json.dumps({
                "host": os.environ.get("HELIOS_CHASSIS_SDK_HOST", self._config["chassis_sdk_host"]),
                "port": int(os.environ.get("HELIOS_CHASSIS_SDK_PORT", self._config["chassis_sdk_port"])),
                "relative_confidence_min": self._config.get("relative_confidence_min", 0.5),
                "rate_hz": float(self._config.get("chassis_command_hz", 50)),
            })
            python = self._config.get("chassis_sdk_python") or sys.executable
            if not (os.path.isfile(python) or shutil.which(python)):
                raise RuntimeError(f"chassis SDK Python interpreter not found: {python}")
            self._ready.clear()
            self._fatal = None
            self.exception_level = None
            self.exception_supported = None
            self._exception_seen.clear()
            # Protocol events travel on a dedicated pipe. The vendor SDK's native code writes
            # diagnostics straight to fd 1 (for example "Operation aborted"), sometimes without a
            # newline, so the worker's stdout cannot carry the protocol; it is left to the logs.
            read_fd, write_fd = os.pipe()
            try:
                worker_config = json.dumps({**json.loads(worker_config), "event_fd": write_fd})
                self._proc = self._popen(
                    [python, "-m", "rokae.helios.relative_sdk", worker_config],
                    stdin=subprocess.PIPE, stdout=None, stderr=None,
                    text=True, bufsize=1, env=env, pass_fds=(write_fd,))
            except BaseException:
                os.close(read_fd)
                raise
            finally:
                os.close(write_fd)  # the worker holds the only write end: EOF when it exits
            events = os.fdopen(read_fd, "r", encoding="utf-8")
            threading.Thread(target=self._read_events, args=(events,), daemon=True,
                             name="helios-chassis-sdk-events").start()
        if not self._ready.wait(timeout_s):
            self.close()
            raise RuntimeError(self._fatal or "chassis SDK worker did not become ready")
        if self._fatal:
            raise RuntimeError(self._fatal)

    def _read_events(self, events):
        last_move_id = None
        for line in events:
            try:
                event = json.loads(line)
            except ValueError:
                continue
            kind = event.get("event")
            if kind == "move_started":
                last_move_id = event.get("id")
            elif kind == "ready":
                self.exception_supported = bool(event.get("exception_state"))
                self._ready.set()
            elif kind == "fatal":
                self._fatal = event.get("message", "chassis SDK worker failed")
                self._ready.set()
            elif kind == "exception":
                self.exception_level = event.get("level")
                self.exceptions = event.get("exceptions") or []
                self._exception_seen.set()
            elif kind == "relative_progress":
                self.relative_progress = {"action_id": event["id"], **event["result"]}
            elif kind == "move_acquired":
                self._on_move_acquired(event.get("id"))
            elif kind == "move_done":
                self._on_move_done(event.get("id"), event.get("status", "error"), event.get("message", ""),
                                   details=event.get("relative_result"))
        # Correlate EOF with this worker's move; a late EOF must not finish a new
        # worker's action. If it died before move_started, the watchdog handles it.
        if last_move_id is not None:
            self._on_move_done(last_move_id, "error", self._fatal or "chassis SDK worker exited")

    def wait_exception_state(self, timeout_s=EXCEPTION_STATE_TIMEOUT_S):
        """True once the chassis has reported its exception level since the worker started."""
        return self._exception_seen.wait(timeout_s)

    def send(self, message):
        with self._lock:
            proc = self._proc
            if proc is None or proc.poll() is not None:
                raise RuntimeError("chassis SDK worker is not running")
            proc.stdin.write(json.dumps(message) + "\n")
            proc.stdin.flush()

    def running(self):
        proc = self._proc
        return proc is not None and proc.poll() is None and self._ready.is_set() and not self._fatal

    def _terminate_locked(self):
        proc, self._proc = self._proc, None
        if proc is None:
            return
        try:
            if proc.poll() is None:
                proc.stdin.write(json.dumps({"op": "quit"}) + "\n")
                proc.stdin.flush()
                proc.stdin.close()
                proc.wait(timeout=3)
        except Exception:
            pass
        if proc.poll() is None:
            proc.kill()
            try:
                proc.wait(timeout=2)
            except Exception:
                pass

    def kill(self):
        """Last resort: the vendor stops the base when commands stop arriving."""
        with self._lock:
            proc = self._proc
            if proc is not None and proc.poll() is None:
                proc.kill()
                proc.wait(timeout=2)
            # Do not discard a live process if termination/wait failed.
            self._proc = None

    def close(self):
        with self._lock:
            self._terminate_locked()


class RelativeMotionRuntime:

    def __init__(self, config, link=None, notify=acp_notify, clock=time.monotonic):
        self._config = config
        self._notify = notify
        self._clock = clock
        self._lock = threading.Lock()
        self._active = None  # {"id", "deadline"}
        self._admission = threading.Lock()
        self._stop_generation = 0
        self.last_relative = None
        self._watchdog_stop = threading.Event()
        self._watchdog = None
        self._max_linear = float(config.get("chassis_max_linear_m_s", HARD_MAX_LINEAR_M_S))
        self._max_angular_deg = float(config.get("chassis_max_angular_deg_s", HARD_MAX_ANGULAR_DEG_S))
        if not 0 < self._max_linear <= HARD_MAX_LINEAR_M_S:
            raise ValueError(f"chassis_max_linear_m_s must be in (0, {HARD_MAX_LINEAR_M_S}]")
        if not 0 < self._max_angular_deg <= HARD_MAX_ANGULAR_DEG_S:
            raise ValueError(f"chassis_max_angular_deg_s must be in (0, {HARD_MAX_ANGULAR_DEG_S}]")
        lateral = os.environ.get("HELIOS_CHASSIS_ALLOW_LATERAL")
        # Swerve-base sideways motion: off unless the deployment opts in, like movement itself.
        self._allow_lateral = (lateral == "1") if lateral is not None else bool(config.get("chassis_allow_lateral", False))
        enabled = os.environ.get("HELIOS_CHASSIS_MOTION_ENABLED")
        # Off unless the deployment opts in: charging interlock, controller command timeout and
        # obstacle-avoidance behaviour under SDK speed control are not yet verified.
        self._enabled = (enabled == "1") if enabled is not None else bool(config.get("chassis_motion_enabled", False))
        for key, default in (("chassis_linear_decel_m_s2", 0.5), ("chassis_angular_decel_deg_s2", 60.0)):
            value = _number(config, key, default)
            if value <= 0:
                raise ValueError(f"{key} must be positive")
        self.link = link or SdkWorkerLink(config, self._on_move_done, on_move_acquired=self._on_move_acquired)

    def start(self):
        # Do not connect or acquire speed control at Driver startup.
        pass

    def stop(self):
        self._stop_motion()
        self._watchdog_stop.set()
        self.link.close()

    def submit_motion(self, command):
        if not self._enabled:
            raise RuntimeError("chassis movement is disabled (HELIOS_CHASSIS_MOTION_ENABLED)")
        if not self._admission.acquire(blocking=False):
            return {"error": "a base move is starting"}
        try:
            return self._submit(command)
        finally:
            self._admission.release()

    def _submit(self, command):
        with self._lock:
            if self._active is not None:
                return {"error": "a relative move is already running; send stop first"}
            generation = self._stop_generation
        self.link.ensure_started()
        # Fail closed: never drive a chassis whose exception level is unknown.
        if not self.link.exception_supported:
            raise RuntimeError("chassis SDK has no exception device; cannot confirm the chassis is "
                               "safe to move, movement refused")
        if not self.link.wait_exception_state():
            raise RuntimeError("chassis exception state not received yet; movement refused, retry shortly")
        level = self.link.exception_level
        if level != 0:
            raise RuntimeError(f"chassis reports exception level {level} "
                               f"{getattr(self.link, 'exceptions', [])}; movement refused")
        duration = command["duration_s"]
        expected = duration + ACQUIRE_BUDGET_S + START_GRACE_S + WATCHDOG_MARGIN_S
        action_id = f"helios_move_{uuid4().hex[:12]}"
        with self._lock:
            if generation != self._stop_generation:
                return {"error": "move interrupted during startup"}
            self._active = {"id": action_id, "duration": duration,
                            "deadline": self._clock() + expected}
            try:
                self.link.send({**command, "id": action_id})
            except Exception:
                self._active = None
                raise
        self._ensure_watchdog()
        return {"state": "running", "action_id": action_id, "expected_duration_s": expected}

    def _finish(self, action_id, status, result):
        with self._lock:
            active = self._active
            if active is None or (action_id is not None and active["id"] != action_id):
                return
            if active.get("watchdog_expired"):
                status = "error"
                result.update(error="move completion watchdog expired", stop_reason="watchdog")
            if active.get("stop_timeout"):
                status = "error"
                result.update(error="stop completion timed out; SDK worker terminated",
                              stop_reason="stop_timeout")
            if "start_pose" not in result:
                # Even process death gets a structured result. Preserve the last
                # live observation as progress; there is no confirmed final pose.
                progress = getattr(self.link, "relative_progress", {})
                if progress.get("action_id") != active["id"]:
                    progress = {}
                result.update(message=result.pop("error", result.get("message", "")),
                              start_pose=progress.get("start_pose"), final_pose=None, error=None,
                              target=progress.get("target"), pose_source=progress.get("pose_source"),
                              confidence=progress.get("confidence"), phases=progress.get("phases", {}),
                              corrections=progress.get("corrections", 0))
            result.setdefault("stop_reason", status)
            self._active = None
            record = {"action_id": active["id"], "status": status,
                      "finished": time.strftime("%H:%M:%S"), **result}
            self.last_relative = record
        print("[helios-relative-move] " + json.dumps(record, separators=(",", ":")), flush=True)
        self._notify(active["id"], status, result)

    def _on_move_acquired(self, action_id):
        """Speed control acquired: the move runs for its duration from now."""
        with self._lock:
            active = self._active
            if active is not None and active["id"] == action_id:
                active["deadline"] = self._clock() + START_GRACE_S + active["duration"] + WATCHDOG_MARGIN_S

    def _on_move_done(self, action_id, status, message, details=None):
        result = {"message": message} if message else {}
        if details:
            result.update(details)
        if status == "error" and message and "pose_source" not in result:
            result["tracking_error"] = result.get("error")
            result["error"] = message
        self._finish(action_id, status, result)

    def _stop_motion(self):
        with self._lock:
            self._stop_generation += 1
            active = self._active
            try:
                if active is not None and self.link.running():
                    self.link.send({"op": "stop"})
            except Exception:
                self.link.kill()
        if active is not None:
            # Keep the action/watchdog alive until move_done or confirmed process exit.
            timer = threading.Timer(2.0, self._stop_timeout, args=(active["id"],))
            timer.daemon = True
            timer.start()
        return {"stopped": active is None, "stop_requested": True,
                "cancelled_move": active["id"] if active else None}

    def _stop_timeout(self, action_id):
        with self._lock:
            if self._active is None or self._active["id"] != action_id:
                return  # A late timer must never kill a subsequent move's worker.
            self._active["stop_timeout"] = True
            # Hold the action lock through kill/wait so EOF cannot report completion
            # before the process has exited. If kill fails, keep the watchdog active.
            self.link.kill()
        self._finish(action_id, "error", {})

    def _ensure_watchdog(self):
        with self._lock:
            if self._watchdog is not None and self._watchdog.is_alive():
                return
            self._watchdog_stop.clear()
            self._watchdog = threading.Thread(target=self._watch, daemon=True, name="helios-move-watchdog")
            self._watchdog.start()

    def _watch(self):
        while not self._watchdog_stop.wait(0.2):
            with self._lock:
                active = self._active
                if active is None:
                    self._watchdog = None
                    return
                if self._clock() <= active["deadline"]:
                    continue
                # Kill only this action's worker while its slot is still held.
                active["watchdog_expired"] = True
                self.link.kill()
            self._finish(active["id"], "error", {"error": "move completion watchdog expired"})

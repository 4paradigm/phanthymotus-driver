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
from dataclasses import dataclass, field
from pathlib import Path
from uuid import uuid4

from common.vendor_runtime import tool

COMPLETION_TIMEOUT_S = 300
RESPONSE_WAIT_S = 5.0  # longest wait for response_sent before posting a completion anyway
MAX_DISTANCE_M = 5.0
MAX_YAW_DEG = 360.0
# Connecting, settling and up to five corrections, beyond the cruise time.
OVERHEAD_S = 40.0
# Allow one in-flight SDK call, one zero-speed call and one release (3 s each).
STOP_GRACE_S = 10.0
# Same 30 s drain budget reserved for the servo at shutdown. Waiting never
# extends a motion lease or initiates another SDK request.
SERVO_STOP_WAIT_S = 30.0
DRIVER_ROOT = Path(__file__).resolve().parents[2]  # holds common/ (logsafe) for the worker


def _positive(config, key, default):
    value = config.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{key} must be a finite number greater than zero, got {value!r}")
    return float(value)


class ActionId(str):
    """An action_id the MCP handler hands back to response_sent() once the reply is written.

    It serializes as the plain string; the class attribute is the opt-in mark that
    common.vendor_runtime.marked_strings looks for."""

    __slots__ = ()
    response_mark = "loco_relative_move_action"


def acp_notify(action_id, status, result, tool="loco_relative_move"):
    context = ssl.create_default_context()
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE
    body = json.dumps({"action_id": action_id, "status": status, "result": result,
                       "tool": tool, "ts": time.time()}).encode()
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


@dataclass
class ServoStop:
    action_id: ActionId = field(default_factory=lambda: ActionId(f"helios_stop_{uuid4().hex[:12]}"))
    sent: threading.Event = field(default_factory=threading.Event)
    result: dict | None = None


class BaseControl:
    """One admission lock and servo reservation per physical base, shared before startup."""

    def __init__(self, owner):
        self.lock = threading.Condition()
        self.cards = (owner,)
        self.owner = self.cancel = self.resting = None
        self.servo_running = False
        self.draining = False
        self.waiters = {}  # One request per tool/action in each servo session.

    def interrupt_servo(self):
        # Called with lock held. Never join the owner or queue the user's move.
        if self.cancel is None:
            return False
        self.cancel.set()
        return True

    def request_stop(self, session, tool, action, notify):
        """Called under the base lock after signalling cancellation."""
        key = (tool, action, session)
        if self.draining or key in self.waiters:
            return {"state": "error", "stopped": False, "error": "driver shutting down or stop already pending"}
        request = ServoStop()
        self.waiters[key] = request
        try:
            threading.Thread(target=self._report_stop, args=(key, request, notify), daemon=True).start()
        except (RuntimeError, OSError):
            del self.waiters[key]
            return {"state": "error", "stopped": False, "error": "could not start stop waiter"}
        return {"state": "stopping", "stopped": False, "action_id": request.action_id}

    def response_sent(self, action_id):
        with self.lock:
            for request in self.waiters.values():
                if request.action_id == action_id:
                    request.sent.set()
                    return True
        return False

    def settle(self, session, result):
        # Under the base lock. An old session can never settle a newer request.
        if self.draining:  # Shutdown has already ended the wait for physical evidence.
            return
        for (_, _, token), request in self.waiters.items():
            if token is session and request.result is None:
                request.result = result
        self.lock.notify_all()

    def _report_stop(self, key, request, notify):
        try:
            with self.lock:
                self.lock.wait_for(lambda: request.result is not None or self.draining, SERVO_STOP_WAIT_S)
                result = request.result
            if result is None:
                result = {"state": "error", "stopped": False, "error": "stop unconfirmed at timeout or shutdown"}
            elif key[1] == "stop_move" and result["stopped"]:
                result = {"state": "idle", "stopped": True, "stop_confirmed": True}
            if not request.sent.wait(RESPONSE_WAIT_S):
                print(f"[helios-move] {request.action_id} response_sent not seen before completion", flush=True)
            status = "error" if result["state"] == "error" else "completed"
            notify(request.action_id, status, result)
        except Exception as exc:  # noqa: BLE001 - report transport failures with the matching ACP id
            print(f"[helios-move] ACP callback failed for {request.action_id}: {type(exc).__name__}", flush=True)
        finally:
            with self.lock:
                del self.waiters[key]
                self.lock.notify_all()

    def drain_stops(self, timeout):
        # Wake every outstanding request together. Callbacks run outside the lock.
        with self.lock:
            self.draining = True
            self.lock.notify_all()
            return self.lock.wait_for(lambda: not self.waiters, timeout)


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
        self._outcomes = {}  # active worker -> (done event, mutable outcome)
        self._stop_fault = None
        self._stopping = False
        self._stops_pending = 0  # accepted asynchronous stop_move calls not yet finished
        # Resting exception notices reported by the last worker, handed to the next one so a move
        # sent while the base still brakes from the previous stop is not refused.
        self._resting = None
        self._stop_lock = threading.Lock()
        # action_id -> event set once the MCP response carrying it has been sent (response_sent).
        self._responses = {}
        self.base = BaseControl(self)

    @staticmethod
    def share_base(first, *others):
        first.base.cards = (first, *others)
        for card in others:
            card.base = first.base

    def _moving_or_stopping(self):
        # Under this card's lock. A servo reservation is checked separately.
        return self._stopping or self._stops_pending or self._proc is not None

    def motion_state(self):
        with self.base.lock, self._lock:
            if self.base.owner is not None:
                return "reserved"
            return "moving" if self._moving_or_stopping() else "ready"

    def busy(self):
        return self.motion_state() != "ready"

    def reserve_servo(self, cancel, *, interlocked=False):
        """Use the same admission lock as both move cards. No SDK calls under the lock."""
        with self.base.lock, self._lock:
            if (self.base.owner is not None or self._moving_or_stopping()
                    or self._stop_fault is not None or self._base_taken()):
                raise ValueError("base busy or stop unconfirmed")
            # A restored interlock has no live owner that can produce a stop receipt.
            self.base.servo_running = not interlocked
            self.base.owner, self.base.cancel = self, cancel
            resting, self.base.resting = self.base.resting, None
            return resting

    def finish_servo(self, cancel, resting=None, *, confirmed=None, state="idle", fault=None):
        """Publish this session's outcome once. A failed stop keeps the reservation."""
        with self.base.lock:
            if self.base.owner is not self or self.base.cancel is not cancel:
                return
            self.base.servo_running = False
            if confirmed is not False:
                self.base.resting = resting
                self.base.owner = self.base.cancel = None
            if confirmed is True:
                result = {"state": state, "stopped": True, "stop_confirmed": True, "error": fault}
            else:
                result = {"state": "error", "stopped": False, "stop_confirmed": confirmed,
                          "error": fault or "no confirmed stop; check base_servo.info"}
            self.base.settle(cancel, result)

    def motion_conflict(self):
        """Report this move worker's admission veto without exposing its lock or stop state."""
        with self._lock:
            if self._moving_or_stopping():
                return {"error": "another card is moving or stopping the base; stop it first"}
            if self._stop_fault is not None:
                return {"state": "error", "error": f"the last stop of {self.PREFIX} is unconfirmed; send its "
                        "stop_move to retry zero speed and release before moving", "result": self._stop_fault}
        return None

    def _base_taken(self):
        # Lock order: base, own card, then peer. No peer ever takes the base lock in reverse.
        for card in self.base.cards:
            if card is not self:
                conflict = card.motion_conflict()
                if conflict:
                    return conflict
        return None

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
            "x-action-params": {
                "move": {"params": ["x_m", "y_m", "yaw_deg"],
                         "description": "Provide a non-zero displacement or turn: x_m metres forward and "
                                        "y_m metres left in the starting body frame, then turn yaw_deg degrees "
                                        "(counterclockwise positive). Position first, then heading; completes "
                                        "once the settled pose is within 3 cm and 1.5° of the target."},
                "stop_move": {"params": [],
                              "description": "Stop the current relative move: zero the speed and release "
                                             "speed control. Completes once the stop is confirmed; also retries "
                                             "a previous stop that could not be confirmed. During Navi, "
                                             "interrupt the servo and await its verified stop via ACP."},
            },
            "x-resource": "base",
            "x-completion": {"actions": ["move", "stop_move"], "timeout": COMPLETION_TIMEOUT_S},
            "x-hooks": {"on_interrupt_motion": {"action": "stop_move"},
                        "on_interrupt_all": {"action": "stop_move"}},
        }
        return [tool("loco_relative_move", "actuator",
                     "Move the base by x_m forward and y_m left, then turn yaw_deg; completes once "
                     "the settled pose is within 3 cm and 1.5° of the target.", schema)]

    def start(self):
        pass

    def response_sent(self, action_id):
        """MCP response hook: the caller now knows action_id, so its completion may be posted."""
        if self.base.response_sent(action_id):
            return
        with self._lock:
            event = self._responses.get(action_id)
        if event is not None:
            event.set()

    def _complete(self, action_id, status, result):
        """Post an ACP completion only after the response with its action_id went out.

        Agent Core drops completions for action ids it has not registered yet, so a fast failure
        posted first would leave Core waiting for the full x-completion timeout. If the hook never
        fires (a host without it), deliver after RESPONSE_WAIT_S rather than never."""
        with self._lock:
            event = self._responses.get(action_id)
        if event is not None and not event.wait(RESPONSE_WAIT_S):
            print(f"[helios-move] {action_id} response_sent not seen after {RESPONSE_WAIT_S:g} s; "
                  "posting completion anyway", flush=True)
        with self._lock:
            self._responses.pop(action_id, None)
        self._notify(action_id, status, result)

    def stop(self):
        self._stop_move()

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return self._stop_move()
        if action == "stop_move":
            return self._stop_move_async()
        if action != "move":
            return None  # driver contract: unknown actions take the bundle's unsupported-action path
        x, y, yaw = (_arg(args, key) for key in ("x_m", "y_m", "yaw_deg"))
        if not (x or y or yaw):
            raise ValueError("move needs a non-zero x_m, y_m or yaw_deg")
        if max(abs(x), abs(y)) > MAX_DISTANCE_M or abs(yaw) > MAX_YAW_DEG:
            raise ValueError(f"x_m/y_m are limited to ±{MAX_DISTANCE_M:g} m and yaw_deg to ±{MAX_YAW_DEG:g}°")
        timeout = OVERHEAD_S + 2 * (math.hypot(x, y) / self._max_linear + abs(yaw) / self._max_angular)
        if timeout > COMPLETION_TIMEOUT_S - 2 * STOP_GRACE_S:
            raise ValueError("move would exceed the completion timeout at the configured speeds")
        return self._start(lambda action_id: self._launch(x, y, yaw, timeout, action_id))

    def _start(self, launch, reply=None):
        action_id = f"helios_move_{uuid4().hex[:12]}"
        with self.base.lock, self._lock:
            if self._moving_or_stopping():
                return {"error": "the base is already moving or stopping; send stop_move first"}
            if self._stop_fault is not None:
                return {"state": "error", "error": "previous stop is unconfirmed; send stop_move to retry "
                        "zero speed and release before moving", "result": self._stop_fault}
            taken = self._base_taken()
            if taken:
                return taken
            if self.base.interrupt_servo():
                return {"state": "error", "error": "servo interrupted; check base_servo.info before a new move"}
            self._responses[action_id] = threading.Event()
            try:
                launch(action_id)
            except BaseException:
                self._responses.pop(action_id, None)
                raise
        return {"state": "running", "action_id": ActionId(action_id), **(reply or {})}

    def _launch(self, x, y, yaw, timeout, action_id=None):
        """Called under _lock. No action id means a stop-only recovery worker."""
        return self._spawn(Path(__file__).with_name("relative_move_worker.py"),
                           [str(x), str(y), str(yaw), str(self._max_linear), str(self._max_angular)],
                           timeout, action_id)

    def _spawn(self, script, args, timeout, action_id):
        """Start one worker: script host port *args timeout result_fd [stop_only]."""
        result_r, result_w = os.pipe()
        argv = ["/opt/sdk-python/bin/python3.12", "-P", str(script),
                self._host, str(self._port), *args, str(timeout), str(result_w)]
        if action_id is None:
            argv.append("stop_only")
        try:
            proc = self._popen(
                argv, env={**os.environ,
                           "PYTHONPATH": os.pathsep.join(("/opt/vmr-sdk/lib", str(DRIVER_ROOT))),
                           "LD_LIBRARY_PATH": "/opt/vmr-sdk/lib",
                           "HELIOS_RESTING_CODES": json.dumps(self._resting)}, pass_fds=(result_w,))
        except BaseException:
            os.close(result_r)
            raise
        finally:
            os.close(result_w)
        self._proc = proc
        done, outcome = threading.Event(), [None, None]
        self._outcomes[proc] = done, outcome
        threading.Thread(target=self._wait, args=(proc, os.fdopen(result_r, "r"), action_id, timeout),
                         daemon=True).start()
        return proc, done, outcome

    def _wait(self, proc, results, action_id, timeout):
        timed_out = False
        status, result = "error", {"stop_reason": "worker_exit", "stop_confirmed": False}
        resting = None
        try:
            try:
                proc.wait(timeout=timeout + 10)
            except subprocess.TimeoutExpired:
                timed_out = True
                self._terminate(proc)
                proc.wait()  # reap after SIGKILL before allowing a recovery worker
            try:
                reply = json.loads(results.read().strip().splitlines()[-1])
                status, result = reply["status"], reply["result"]
                resting = reply.get("resting_codes")
                if not isinstance(result, dict) or status not in ("completed", "cancelled", "error"):
                    raise ValueError("invalid worker result")
            except (IndexError, ValueError, KeyError, TypeError):
                status, result = "error", {"stop_reason": f"worker exited with code {proc.returncode}",
                                           "stop_confirmed": False}
            if timed_out:
                status, result = "error", {**result, "stop_reason": "worker_timeout"}
            if result.get("stop_confirmed") is not True:
                status, result = "error", {**result, "stop_confirmed": False}
        finally:
            results.close()
        with self.base.lock, self._lock:
            if resting is not None:
                self._resting = resting
            # Publish the confirmation BEFORE clearing _proc. A simultaneous stop sees either
            # the pending event or this retained result; process exit alone is never sufficient.
            self._stop_fault = None if result.get("stop_confirmed") is True else result
            # Still holding the worker reservation. An empty or failed report
            # supersedes the older handoff just as a new level-zero sample does.
            self.base.resting = resting if self._stop_fault is None and status != "error" else None
            done, outcome = self._outcomes.pop(proc)
            outcome[:] = [status, result]
            if self._proc is proc:
                self._proc = None
            done.set()
        print(f"[helios-move] {action_id or 'stop_recovery'} {status} {json.dumps(result)}", flush=True)
        if action_id is not None:
            self._complete(action_id, status, result)

    def _stop_move_async(self):
        """The active worker owns braking. Wait for that exact session outside the locks."""
        with self.base.lock, self._lock:
            if self.base.interrupt_servo():
                if not self.base.servo_running:
                    return {"state": "error", "stopped": False, "error": "stop unconfirmed; check base_servo.info"}
                return self.base.request_stop(self.base.cancel, self.PREFIX, "stop_move", self._notify)
            if self._proc is None and self._stop_fault is None and not self._stops_pending:
                return {"state": "idle", "stopped": False}
            stop_id = f"helios_stop_{uuid4().hex[:12]}"
            self._stops_pending += 1
            self._responses[stop_id] = threading.Event()

        def run():
            try:
                reply = self._stop_move()
            except Exception as exc:  # noqa: BLE001 - accepted stops must post a terminal ACP result
                reply = {"state": "error", "stopped": False, "error": f"stop failed: {exc}"}
            finally:
                with self._lock:
                    self._stops_pending -= 1
            status = "completed" if reply.get("state") == "idle" else "error"
            print(f"[helios-move] {stop_id} {status} {json.dumps(reply)}", flush=True)
            self._complete(stop_id, status, reply)

        try:
            threading.Thread(target=run, daemon=True).start()
        except (RuntimeError, OSError):
            with self._lock:
                self._stops_pending -= 1
                self._responses.pop(stop_id, None)
            return {"state": "error", "stopped": False, "error": "could not start stop waiter"}
        return {"state": "stopping", "action_id": ActionId(stop_id)}

    def _stop_move(self):
        """Serialize stops; only a positive worker result clears an unconfirmed-stop fault."""
        with self._stop_lock:
            with self._lock:
                self._stopping = True
            try:
                return self._stop_locked()
            finally:
                with self._lock:
                    self._stopping = False

    def _stop_locked(self):
        with self._lock:
            proc = self._proc
            recovery = proc is None and self._stop_fault is not None
            if recovery:
                # A stop-only worker never acquires control or commands motion, even when
                # localization or chassis exception feedback is unavailable.
                proc, done, outcome = self._launch(0, 0, 0, 15)
            elif proc is not None:
                done, outcome = self._outcomes[proc]
            else:
                return {"state": "idle", "stopped": False}
        if not recovery and proc.poll() is None:
            if not self._terminate(proc):
                return {"state": "error", "stopped": False,
                        "error": "the move worker did not exit after SIGTERM and was killed; zero speed "
                                 "and speed-control release are unconfirmed, send stop_move to retry"}
        # Even an exited process may have a pipe result that _wait has not yet consumed.
        if done.wait(15 if recovery else STOP_GRACE_S) and (outcome[1] or {}).get("stop_confirmed") is True:
            return {"state": "idle", "stopped": True}
        return {"state": "error", "stopped": False,
                "error": "zero speed and speed-control release are unconfirmed; send stop_move to retry",
                "result": outcome[1]}

    @staticmethod
    def _terminate(proc):
        """SIGTERM lets the worker zero the speed and release control; kill if it hangs.

        Returns True for exit without SIGKILL; the pipe must still confirm the stop."""
        try:
            proc.terminate()
            proc.wait(STOP_GRACE_S)
            return True
        except ProcessLookupError:
            return True
        except subprocess.TimeoutExpired:
            proc.kill()
            return False

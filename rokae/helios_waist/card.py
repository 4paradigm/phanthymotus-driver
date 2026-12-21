"""MCP actuator card for the four-axis Helios waist."""

from __future__ import annotations

import concurrent.futures
import json
import math
import os
import ssl
import threading
import time
import urllib.parse
from urllib.request import Request, urlopen
from uuid import uuid4

from common.vendor_runtime import action_schema, tool

from .controller import CANCEL_SETTLE_TIMEOUT_S, InexWaistController, WaistMotionCancelled

ACP_ATTEMPTS = 3
ACP_TIMEOUT = 5
ACP_BACKOFF = 0.3
RESPONSE_WAIT = 10


ANGLES = ("j1", "j2", "j3", "j4")
ACTIONS = (
    "info",
    "status",
    "move_waist_absolute",
    "move_waist_relative",
    "set_leg_height",
    "rotate_waist_absolute",
    "rotate_waist_relative",
    "home_waist_yaw",
    "home_leg_lift",
    "request_stop",
    "power_on",
    "power_off",
    "start",
    "stop",
)
MOVES = ("move_waist_absolute", "move_waist_relative")
LEG_ACTIONS = ("set_leg_height", "home_waist_yaw", "home_leg_lift")
ROTATION_ACTIONS = ("rotate_waist_absolute", "rotate_waist_relative")
POWER_ACTIONS = ("power_on", "power_off")
LONG_ACTIONS = (*MOVES, *LEG_ACTIONS, *ROTATION_ACTIONS, *POWER_ACTIONS)


class _MarkedActionId(str):
    """String action id that asks vendor_runtime for the response-sent hook."""

    response_mark = True


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class WaistCard:
    PREFIX = "waist"
    # Reference limits used only to label the joint parameters. Real motion
    # validation always reads limits from the controller at call time.
    DEFAULT_LIMITS = ((-70, 5), (-90, 140), (-90, 90), (-180, 90))

    def __init__(self, config, notify=None, control=None):
        self.config = config
        self.control = control if control is not None else InexWaistController(config)
        self.notify = notify
        self.default_speed = int(config.get("default_speed_percent", 5))
        self.max_speed = int(config.get("max_speed_percent", 10))
        self.preset_max_speed = int(config.get("preset_max_speed_percent", 100))
        self.min_speed = 5
        self.max_delta = float(config.get("max_delta_deg", 20))
        self.preset_max_delta = float(config.get("preset_max_delta_deg", 180))
        self.auto_power_on = bool(config.get("auto_power_on", False))
        self.async_actions = bool(config.get("async_actions", True))
        self.motion_timeout = float(config.get("motion_timeout_s", 60))
        # Acquire, feedback, optional power, limits, move, close, drain and join.
        # A timeout can also settle cancellation in the operation, close and drain.
        operation = 20 + 4 + (16 if self.auto_power_on else 0) + 8 + self.motion_timeout + 20
        cleanup = 20 + 3 + 3 + 3 * CANCEL_SETTLE_TIMEOUT_S
        delivery = RESPONSE_WAIT + ACP_ATTEMPTS * ACP_TIMEOUT + (ACP_ATTEMPTS - 1) * ACP_BACKOFF
        self.completion_timeout = max(
            float(config.get("completion_timeout_s", 230)),
            math.ceil(operation + cleanup + delivery),
        )
        self._lock = threading.Lock()
        self._accepting = True
        self._active = False
        self._cancel = threading.Event()
        self._pool = None
        self._job = None
        self._display_limits = [tuple(pair) for pair in
                                config.get("joint_limits_deg", self.DEFAULT_LIMITS)]
        self._display_angles = None
        self._display_tried = False
        self.leg_zero_deg = tuple(float(v) for v in config.get(
            "leg_height_zero_deg", (-65.0, 130.0, -65.0)))
        self.leg_max_deg = tuple(float(v) for v in config.get(
            "leg_height_max_deg", (0.0, 0.0, 0.0)))
        if len(self.leg_zero_deg) != 3 or len(self.leg_max_deg) != 3:
            raise ValueError("leg_height_zero_deg and leg_height_max_deg must have 3 values")
        # The four-axis body group has a fixed wiring: j1..j3 are the leg-lift
        # motors and j4 is the waist yaw. These are hardware facts, not config.
        self.waist_yaw_index = 3

    def _refresh_display(self):
        """Fill schema annotations from a read-only status probe, once.

        Limits and current angles come from the controller, not from constants.
        Only try once so tools/list never repeatedly blocks on the robot; a
        later status() call refreshes the cached values.
        """
        if self._display_tried:
            return
        self._display_tried = True
        try:
            sample = self.control.status()
            limits = sample.get("limits_deg")
            angles = sample.get("angles_deg")
            if limits and len(limits) == len(ANGLES):
                self._display_limits = [tuple(pair) for pair in limits]
            if angles and len(angles) == len(ANGLES):
                self._display_angles = list(angles)
        except Exception as exc:
            print(f"[{self.PREFIX}] display probe failed ({type(exc).__name__}); "
                  f"using configured limits", flush=True)

    def _limit_note(self, index):
        low, high = self._display_limits[index]
        return (f"Soft limits {low:g}..{high:g} deg "
                f"(controller values, not constants)")

    def _current_note(self):
        if self._display_angles is None:
            return ("Current angles: unavailable (call status on the robot to "
                    "refresh)")
        pairs = ", ".join(
            f"{field}={value:.1f}" for field, value in zip(ANGLES, self._display_angles)
        )
        return f"Current angles: {pairs} deg"

    def _leg_note(self):
        return (
            "height 0-100 maps "
            f"j1={self.leg_zero_deg[0]:g}..{self.leg_max_deg[0]:g}, "
            f"j2={self.leg_zero_deg[1]:g}..{self.leg_max_deg[1]:g}, "
            f"j3={self.leg_zero_deg[2]:g}..{self.leg_max_deg[2]:g}; "
            f"j{self.waist_yaw_index + 1} holds current angle"
        )

    def get_tool(self):
        properties = {
            field: {
                "type": "number",
                "description": (
                    f"body_joint_{index} target angle in degrees. "
                    f"{self._limit_note(index - 1)}. "
                    "move_waist_absolute uses absolute angles; move_waist_relative uses relative offsets"
                ),
            }
            for index, field in enumerate(ANGLES, 1)
        }
        properties.update(
            {
                "speed": {
                    "type": "integer",
                    "minimum": self.min_speed,
                    "maximum": self.max_speed,
                    "default": self.default_speed,
                    "description": "Speed percent for absolute and relative joint moves",
                },
                "preset_speed": {
                    "type": "integer",
                    "minimum": self.min_speed,
                    "maximum": self.preset_max_speed,
                    "default": self.default_speed,
                    "description": "Speed percent for leg lift, homing and yaw rotation",
                },
                "angle": {
                    "type": "number",
                    "description": "Waist yaw target angle in degrees; rotate_waist_absolute absolute, rotate_waist_relative offset",
                },
                "height": {
                    "type": "number",
                    "minimum": 0,
                    "maximum": 100,
                    "description": f"Leg lift height 0-100; {self._leg_note()}",
                },
                "confirm_move": {
                    "type": "boolean",
                    "description": (
                        "Must be explicitly true to confirm this motion or "
                        "power action"
                    ),
                },
            }
        )
        schema = action_schema(
            {
                "info": ([], "Show waist card capabilities, parameters, limits and safety notes"),
                "status": ([], "Read-only waist angles, velocity, power, mode, e-stop and control owner"),
                "move_waist_absolute": (
                    [*ANGLES, "speed", "confirm_move"],
                    "Absolute target angles in degrees; fill at least one axis, "
                    f"omitted axes hold their current angle. {self._current_note()}",
                ),
                "move_waist_relative": (
                    [*ANGLES, "speed", "confirm_move"],
                    "Relative target angles in degrees; fill at least one axis, "
                    "omitted axes hold their current angle; final target must be "
                    "within the soft limits",
                ),
                "set_leg_height": (
                    ["height", "preset_speed", "confirm_move"],
                    f"Three-motor leg lift: {self._leg_note()}",
                ),
                "rotate_waist_absolute": (
                    ["angle", "preset_speed", "confirm_move"],
                    "Absolute waist yaw angle in degrees",
                ),
                "rotate_waist_relative": (
                    ["angle", "preset_speed", "confirm_move"],
                    "Relative waist yaw offset in degrees",
                ),
                "home_waist_yaw": (["preset_speed", "confirm_move"], "Move the waist yaw axis to 0 degrees"),
                "home_leg_lift": (["preset_speed", "confirm_move"], "Move the leg lift to height 0"),
                "request_stop": (
                    [],
                    "Request cancellation of the current waist motion; the original "
                    "action's completion reports the final result",
                ),
                "power_on": (["confirm_move"], "Power on the body group without changing robot mode"),
                "power_off": (["confirm_move"], "Power off the body group"),
                "start": ([], "Start the waist card without sending any motion"),
                "stop": ([], "Stop the waist card"),
            },
            properties,
        )
        # The arm and body share a single iNex HMI control lease.
        schema["x-resource"] = "arm"
        schema["x-is-dangerous"] = True
        schema["x-completion"] = {
            "actions": list(LONG_ACTIONS),
            "timeout": self.completion_timeout,
        }
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "request_stop", "params": {}}
        }
        schema["x-action-params"] = {
            "info": {"params": [], "description": "Show capabilities, parameters, limits and safety notes"},
            "status": {"params": [], "description": "Read-only status"},
            "move_waist_absolute": {
                "params": [*ANGLES, "speed", "confirm_move"],
                "description": (
                    f"Absolute angle motion; speed {self.min_speed}-{self.max_speed}% only. "
                    f"{self._current_note()}"
                ),
            },
            "move_waist_relative": {
                "params": [*ANGLES, "speed", "confirm_move"],
                "description": (
                    f"Relative angle motion within soft limits; speed "
                    f"{self.min_speed}-{self.max_speed}% only"
                ),
            },
            "set_leg_height": {
                "params": ["height", "preset_speed", "confirm_move"],
                "description": (
                    f"Three-motor leg lift, height 0-100; speed "
                    f"{self.min_speed}-{self.preset_max_speed}%"
                ),
            },
            "rotate_waist_absolute": {
                "params": ["angle", "preset_speed", "confirm_move"],
                "description": (
                    f"Absolute yaw rotation; speed {self.min_speed}-{self.preset_max_speed}%"
                ),
            },
            "rotate_waist_relative": {
                "params": ["angle", "preset_speed", "confirm_move"],
                "description": (
                    f"Relative yaw rotation; speed {self.min_speed}-{self.preset_max_speed}%"
                ),
            },
            "home_waist_yaw": {
                "params": ["preset_speed", "confirm_move"],
                "description": "Move waist yaw axis to zero",
            },
            "home_leg_lift": {
                "params": ["preset_speed", "confirm_move"],
                "description": "Move leg lift to height zero",
            },
            "request_stop": {
                "params": [],
                "description": "Request stop; final result comes from the original action completion",
            },
            "power_on": {"params": ["confirm_move"], "description": "Power on the body group"},
            "power_off": {"params": ["confirm_move"], "description": "Power off the body group"},
            "start": {"params": [], "description": "Start the waist card without sending motion"},
            "stop": {"params": [], "description": "Stop the waist card"},
        }
        return tool(
            self.PREFIX,
            "actuator",
            "ROKAE Helios four-axis waist: absolute/relative joint motion, leg "
            "lift presets, yaw rotation, zeroing, stop, power control and read-only status; "
            "all targets must satisfy live iNex soft limits. Per request: "
            f"move_waist_* up to {self.max_delta:g} deg at {self.max_speed}% max; "
            f"leg lift, homing and yaw rotation up to {self.preset_max_delta:g} deg "
            f"at {self.preset_max_speed}% max. Default speed {self.default_speed}%.",
            schema,
        )

    def start(self):
        with self._lock:
            self._accepting = True
            if self.async_actions and self._pool is None:
                self._pool = concurrent.futures.ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix="helios-waist")
        if not self._display_tried:
            threading.Thread(
                target=self._refresh_display, name="helios-waist-display", daemon=True
            ).start()
        return {"state": "ready"}

    def stop(self):
        with self._lock:
            self._accepting = False
            job = self._job
            if job is not None:
                # A queued power command must not start after shutdown. Power
                # already in progress still runs to completion.
                job["cancel"].set()
            elif self._active and job is None:
                self._cancel.set()
            pool, self._pool = self._pool, None
        if pool is not None:
            # Do not block the MCP reply on the in-flight action's teardown
            # (safe_stop + lease release + ACP delivery can exceed the HTTP
            # timeout). The cancel was signalled above; the job's own completion
            # reports the teardown.
            # Never cancel_futures=True: _start_job sets _active=True and submits
            # under the lock, and only _run_job's finally clears _active. With
            # max_workers=1 there is at most one job, so cancelling a not-yet-
            # started future would leave _active/_job stuck forever ("another
            # waist action is active" until restart) with no completion ever.
            pool.shutdown(wait=False)
        with self._lock:
            active = self._active
        if not active:
            self.control.release()
        return {"state": "idle"}

    def dispatch(self, action, args):
        if action == "info":
            return self.get_tool()
        if action == "status":
            return self._status()
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "request_stop":
            return self._request_stop()
        if action in POWER_ACTIONS:
            # Clients may include defaults from the shared motion schema.
            self._validate_power_args(args)
            if self.async_actions:
                return self._start_job(action, args)
            return self._power(action == "power_on", args)
        # Older canvases send speed for presets. Normalize before validation.
        if "preset_speed" in args:
            if action not in (*LEG_ACTIONS, *ROTATION_ACTIONS) or "speed" in args:
                raise ValueError("preset_speed is only valid for presets without speed")
            args = dict(args)
            args["speed"] = args.pop("preset_speed")
        if action in (*MOVES, "set_leg_height"):
            self._validate_move_args(action, args)
            if self.async_actions:
                return self._start_job(action, args)
            return self._move(action, args)
        if action in ("home_waist_yaw", "home_leg_lift"):
            self._validate_zero_args(args)
            if self.async_actions:
                return self._start_job(action, args)
            return self._move(action, args)
        if action in ROTATION_ACTIONS:
            self._validate_rotation_args(action, args)
            if self.async_actions:
                return self._start_job(action, args)
            return self._move(action, args)
        # Unknown actions follow the driver plugin contract: returning None lets
        # the runtime report an unsupported action (-32601). Invalid arguments
        # to a known action still raise ValueError above (-32602).
        return None

    def _status(self):
        result = dict(self.control.status())
        limits = result.get("limits_deg")
        angles = result.get("angles_deg")
        if limits and len(limits) == len(ANGLES):
            self._display_limits = [tuple(pair) for pair in limits]
        if angles and len(angles) == len(ANGLES):
            self._display_angles = list(angles)
        self._display_tried = True
        with self._lock:
            accepting = self._accepting
            active = self._active
        result["accepting"] = accepting
        result["active_job"] = active
        if result.get("cleanup_error"):
            if getattr(self.control, "cleanup_benign", False):
                # All resources were released; the server merely skipped the
                # session/release ack. Report it as a warning, not a fault.
                result["warnings"] = [result["cleanup_error"]]
            else:
                result["state"] = "error"
                result["not_ready"] = result["cleanup_error"]
        if not accepting:
            result["state"] = "stopped"
        return result

    def _validate_move_args(self, action, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for each motion request")
        speed = args.get("speed", self.default_speed)
        max_speed = self.preset_max_speed if action == "set_leg_height" else self.max_speed
        if type(speed) is not int or not self.min_speed <= speed <= max_speed:
            raise ValueError(
                f"speed must be an integer between {self.min_speed} and {max_speed}")
        if action == "set_leg_height":
            height = args.get("height")
            if not _finite(height) or not 0.0 <= float(height) <= 100.0:
                raise ValueError("height must be a finite number between 0 and 100")
            return
        requested = [field for field in ANGLES if args.get(field) is not None]
        if not requested:
            raise ValueError("at least one of j1..j4 is required")
        for field in requested:
            if not _finite(args[field]):
                raise ValueError(f"{field} must be a finite number of degrees")

    def _validate_zero_args(self, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for zeroing requests")
        speed = args.get("speed", self.default_speed)
        if type(speed) is not int or not self.min_speed <= speed <= self.preset_max_speed:
            raise ValueError(
                f"speed must be an integer between {self.min_speed} and {self.preset_max_speed}")

    def _validate_rotation_args(self, action, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for each rotation request")
        speed = args.get("speed", self.default_speed)
        if type(speed) is not int or not self.min_speed <= speed <= self.preset_max_speed:
            raise ValueError(
                f"speed must be an integer between {self.min_speed} and {self.preset_max_speed}")
        angle = args.get("angle")
        if not _finite(angle):
            raise ValueError("angle must be a finite number of degrees")

    def _validate_power_args(self, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for power changes")

    def _start_job(self, action, args):
        with self._lock:
            if not self._accepting:
                raise RuntimeError("waist card is stopped")
            if self._active:
                raise RuntimeError("another waist action is active")
            self._active = True
            self._cancel = threading.Event()
            job = {
                "action": action,
                "args": dict(args),
                "cancel": self._cancel,
                "action_id": f"rokae_waist_{action}_{uuid4().hex}",
                "response_sent": threading.Event(),
            }
            self._job = job
            if self._pool is None:
                self._pool = concurrent.futures.ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix="helios-waist")
            self._pool.submit(self._run_job, job)
        return {"state": "running", "action_id": _MarkedActionId(job["action_id"])}

    def response_sent(self, action_id):
        with self._lock:
            job = self._job
        if job is not None and job["action_id"] == action_id:
            job["response_sent"].set()

    def _run_job(self, job):
        action, args, cancel = job["action"], job["args"], job["cancel"]
        status, result = "error", {}
        try:
            if cancel.is_set():
                raise WaistMotionCancelled("action cancelled before start")
            if action in MOVES or action in LEG_ACTIONS or action in ROTATION_ACTIONS:
                result = self._execute_move(action, args, cancel)
            else:
                result = self._execute_power(action == "power_on")
            status = "completed"
        except Exception as exc:
            status = "cancelled" if isinstance(exc, WaistMotionCancelled) else "error"
            result = {"error": str(exc) or type(exc).__name__}
        # Do not report an ACP completion before the MCP response carrying the
        # action id has been sent. Tests inject notify and bypass this wait.
        if self.notify is None:
            job["response_sent"].wait(RESPONSE_WAIT)
        # Keep the card busy until the completion is delivered. Clearing _active
        # before _deliver leaves a window where a client that polls status sees
        # the card idle and starts the next action while this one's iNex session
        # is still tearing down -> overlapping sessions and cleanup failures.
        try:
            self._deliver(job["action_id"], status, result)
        except Exception as exc:
            # The executor's Future is not awaited. Do not log URLs or payloads.
            reason = str(exc) if isinstance(exc, CompletionConfigError) else type(exc).__name__
            print(f"[waist ACP] {job['action_id']}: delivery failed ({reason})", flush=True)
        finally:
            # Always release the busy flag even if completion reporting fails
            # (e.g. missing CA), so a misconfiguration cannot wedge the card.
            with self._lock:
                if self._job is job:
                    self._job = None
                self._active = False

    def _request_stop(self):
        with self._lock:
            job = self._job
            if job is None and not self._active:
                return {"state": "idle", "reason": "no_active_motion"}
            if job is not None:
                if job["action"] in POWER_ACTIONS:
                    return {"state": "running", "reason": "power action is not cancellable"}
                job["cancel"].set()
            else:
                self._cancel.set()
            return {"state": "stopping"}

    def _power(self, on, args):
        with self._lock:
            if not self._accepting:
                raise RuntimeError("waist card is stopped")
            if self._active:
                raise RuntimeError("a waist motion is active")
            self._active = True
        try:
            return self._execute_power(on)
        finally:
            with self._lock:
                self._active = False

    def _release_after(self, result):
        """Release the lease, without letting a benign cleanup timeout fail a
        successful action.

        On the real robot the vendor iNex server sometimes does not acknowledge
        session/release. All local resources are still closed and the lease is
        dropped by the connection close, so the action (whose motion already
        succeeded) must not be turned into an error. Such a benign timeout is
        attached to the result as a warning; a genuine cleanup failure still
        propagates.
        """
        try:
            self.control.release()
        except Exception as exc:
            if getattr(self.control, "cleanup_benign", False):
                warnings = list(result.get("warnings", []))
                warnings.append(str(exc) or type(exc).__name__)
                result["warnings"] = warnings
            else:
                raise

    def _execute_power(self, on):
        result = {"state": "completed"}
        try:
            self.control.acquire()
            sample = self.control.power(on)
            result.update({
                "powered": sample.powered,
                "angles_deg": [round(v, 4) for v in sample.angles_deg],
            })
        finally:
            self._release_after(result)
        return result

    def _move(self, action, args):
        with self._lock:
            if not self._accepting:
                raise RuntimeError("waist card is stopped")
            if self._active:
                raise RuntimeError("another waist action is active")
            self._active = True
            self._cancel = threading.Event()
            cancel = self._cancel
        try:
            return self._execute_move(action, args, cancel)
        finally:
            with self._lock:
                self._active = False

    def _execute_move(self, action, args, cancel):
        speed = args.get("speed", self.default_speed)
        result = {}
        try:
            self.control.acquire()
            sample = self.control.feedback()
            if not sample.powered:
                if not self.auto_power_on:
                    raise RuntimeError("body is not powered; run power_on first")
                sample = self.control.power(True)
            limits = self.control.soft_limits()
            if action == "set_leg_height":
                t = float(args["height"]) / 100.0
                target = [self.leg_zero_deg[i] + t * (self.leg_max_deg[i] - self.leg_zero_deg[i])
                          for i in range(3)]
                target.append(sample.angles_deg[3])
            elif action == "home_leg_lift":
                target = [*self.leg_zero_deg, sample.angles_deg[3]]
            elif action in ROTATION_ACTIONS:
                index = self.waist_yaw_index
                current = float(sample.angles_deg[index])
                if action == "rotate_waist_absolute":
                    target_yaw = float(args["angle"])
                else:
                    target_yaw = current + float(args["angle"])
                target = list(sample.angles_deg)
                target[index] = target_yaw
            elif action == "home_waist_yaw":
                target = list(sample.angles_deg)
                target[self.waist_yaw_index] = 0.0
            else:
                target = []
                for index, field in enumerate(ANGLES):
                    value = args.get(field)
                    goal = sample.angles_deg[index] if value is None else float(value)
                    if action == "move_waist_relative" and value is not None:
                        goal = sample.angles_deg[index] + float(value)
                    target.append(goal)
            for index, field in enumerate(ANGLES):
                goal = target[index]
                low, high = limits[index]
                if not low <= goal <= high:
                    raise ValueError(
                        f"{field} target {goal:.3f} deg is outside soft limits "
                        f"[{low:.3f}, {high:.3f}]")
            delta = max(abs(goal - current) for goal, current in zip(target, sample.angles_deg))
            move_limit = self.max_delta if action in MOVES else self.preset_max_delta
            if delta > move_limit + 1e-6:
                raise ValueError(
                    f"requested move {delta:.2f} deg exceeds the {move_limit:.0f} deg "
                    "single-request limit")
            if delta <= float(self.config.get("target_tolerance_deg", 1.0)):
                result = {
                    "state": "completed",
                    "reason": "already_at_target",
                    "angles_deg": [round(v, 4) for v in sample.angles_deg],
                }
            else:
                result = self.control.move(target, speed, cancel)
                result.update({
                    "target_deg": [round(v, 4) for v in target],
                    "speed_percent": speed,
                })
        finally:
            self._release_after(result)
        return result

    def _deliver(self, action_id, status, result):
        if self.notify is not None:
            self.notify(action_id, status, result)
            return
        ca = os.environ.get("AGENT_CORE_CA_CERT")
        if not ca:
            # Fail loudly instead of silently dropping the completion: otherwise
            # the agent waits out the whole x-completion timeout with no error.
            raise CompletionConfigError("AGENT_CORE_CA_CERT is required to report completion")
        url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
        if urllib.parse.urlsplit(url).scheme != "https":
            raise CompletionConfigError("AGENT_CORE_URL must use https to report completion")
        context = ssl.create_default_context(cafile=ca)
        context.check_hostname = False
        payload = {"action_id": action_id, "status": status, "result": result,
                   "tool": self.PREFIX, "ts": time.time()}
        request = Request(url + "/api/acp/complete", data=json.dumps(payload).encode(),
                          headers={"Content-Type": "application/json"}, method="POST")
        for attempt in range(ACP_ATTEMPTS):
            try:
                with urlopen(request, timeout=ACP_TIMEOUT, context=context) as response:
                    acknowledgement = json.load(response)
                if (acknowledgement.get("ok") is not True
                        or acknowledgement.get("action_id") != action_id):
                    raise RuntimeError("Agent Core did not acknowledge this action_id")
                return
            except Exception:
                if attempt + 1 == ACP_ATTEMPTS:
                    raise
                time.sleep(ACP_BACKOFF)


class CompletionConfigError(RuntimeError):
    """A locally generated diagnostic safe to include in the ACP log."""

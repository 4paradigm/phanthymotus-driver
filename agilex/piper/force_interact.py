"""Force/effort telemetry and contact handover card for AgileX PiPER.

Uses the shared PiPER CAN runtime (never opens a second CAN handle and never
releases motor torque):
  - ``read_effort``: passive, read-only snapshot of 6-axis motor effort,
    current, speed, temperature, voltage, hardware collision/stall flags, and
    gripper signed torque.
  - ``handover_give`` / ``handover_receive``: monitors sustained effort delta
    on a pre-positioned arm across consecutive fresh CAN samples and opens or
    closes the gripper through the existing ``PiperDriver.move_gripper`` path.

PiPER does not carry an independent 6-axis wrist F/T sensor; all force/contact
thresholds are expressed in measured joint/gripper torque (N·m) from
``GetArmHighSpdInfoMsgs()`` and ``GetArmGripperMsgs()``. Handover requires
per-direction deployment calibration. No trigger threshold is shipped.
"""

from __future__ import annotations

from dataclasses import asdict
import threading
import time
from contextlib import ExitStack

from common.vendor_runtime import action_schema, tool
from agilex.piper.arm import GRIPPER_SETTLE_S, GRIPPER_TRAVEL_S
from agilex.piper.control import ready_to_move
from agilex.piper.runtime import confirm, number
from agilex.piper.intent_control import public_error
from agilex.piper.completion import run_async

PREFIX = "force_interact"
MOTION_ACTIONS = ("handover_give", "handover_receive")
POLL_INTERVAL_S = 0.02
BASELINE_SAMPLES = 5
# Estimated timing defaults for supervised testing only.
DEFAULT_TIMEOUT_S = 15.0


def effort_delta_nm(sample: dict, baseline_joints: list[float], baseline_gripper: float) -> tuple[float, str]:
    """Return (max_abs_delta_nm, dominant_source) relative to a baseline snapshot."""
    max_delta = 0.0
    source = "none"
    for idx, (cur, base) in enumerate(zip(sample["joint_effort_nm"], baseline_joints), start=1):
        delta = abs(cur - base)
        if delta > max_delta:
            max_delta = delta
            source = f"J{idx}"
    g_delta = abs(sample["gripper_effort_nm"] - baseline_gripper)
    if g_delta > max_delta:
        max_delta = g_delta
        source = "gripper"
    return max_delta, source


class PiperForceInteractPlugin:
    """Force/effort telemetry and contact handover card on the shared PiPER runtime."""

    PREFIX = PREFIX

    def __init__(self, runtime, config=None, *, clock=None, sleeper=None):
        self.runtime = runtime
        self.config = config if config is not None else getattr(runtime, "config", {})
        self._clock = clock or time.monotonic
        self._sleep = sleeper or time.sleep
        self._lock = threading.RLock()
        self._started = False

    def get_tools(self):
        properties = {
            "workspace_clear": {"type": "boolean", "description": "Operator confirmed the gripper area is clear for this handover."},
            "threshold_nm": {
                "type": "number",
                "title": "Contact torque threshold (N·m)",
                "minimum": 0.05,
                "maximum": 5.0,
                "description": "Optional trigger threshold (N·m). Cannot lower the direction-specific calibrated minimum.",
            },
            "timeout_s": {
                "type": "number",
                "title": "Wait timeout (s)",
                "minimum": 1.0,
                "maximum": 90.0,
                "default": DEFAULT_TIMEOUT_S,
                "description": "Maximum seconds to wait for contact before returning without moving the gripper.",
            },
            "confirm_samples": {
                "type": "integer",
                "title": "Consecutive confirm samples",
                "minimum": 2,
                "maximum": 20,
                "description": "Optional consecutive samples. Cannot lower the calibrated minimum.",
            },
            "open_width_mm": {
                "type": "number",
                "title": "Release opening (mm)",
                "minimum": 0.0,
                "maximum": 70.0,
                "description": "Optional opening (mm), at most the calibrated release width.",
            },
            "close_width_mm": {
                "type": "number",
                "title": "Grasp opening (mm)",
                "minimum": 0.0,
                "maximum": 70.0,
                "description": "Optional opening (mm), at least the calibrated object width.",
            },
            "torque_nm": {
                "type": "number",
                "title": "Gripper torque limit (N·m)",
                "minimum": 0.05,
                "maximum": 1.0,
                "description": "Gripper torque limit (N·m) passed to move_gripper.",
            },
        }
        schema = action_schema(
            {
                "start": ([], "Prepare the card for handover without moving the gripper."),
                "stop": ([], "Cancel handover, stop the card and revoke manual motion permission."),
                "read_effort": ([], "Read fresh 6-axis motor effort, gripper torque, temperatures, and collision/stall flags (read-only)."),
                "handover_give": (
                    ["workspace_clear", "threshold_nm", "timeout_s", "confirm_samples", "open_width_mm", "torque_nm"],
                    "Monitor a pre-positioned arm for a sustained human tug and open the gripper to hand over the object.",
                ),
                "handover_receive": (
                    ["workspace_clear", "threshold_nm", "timeout_s", "confirm_samples", "close_width_mm", "torque_nm"],
                    "Monitor a pre-positioned arm for sustained object contact and close the gripper to receive it.",
                ),
                "stopmotion": ([], "Interrupt this handover without closing the card or revoking manual permission."),
                "info": ([], "Read card state, latest handover result, and passive effort snapshot."),
            },
            properties,
        )
        schema["additionalProperties"] = False
        schema["x-completion"] = {"actions": list(MOTION_ACTIONS), "timeout": 120}
        schema["x-resource"] = "arm"
        schema["x-manual-execution"] = True
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {
            key: {"action": "stopmotion"}
            for key in ("on_interrupt_motion", "on_interrupt_all")
        }
        definition = tool(
            self.PREFIX,
            "actuator",
            "PiPER joint/gripper effort telemetry and contact-triggered handover (give/receive) on the shared CAN runtime.",
            schema,
        )
        definition["title"] = "Force interact"
        definition["multiInstance"] = False
        return [definition]

    def _info(self) -> dict:
        snapshot = self.runtime.read_effort_snapshot()
        reason = next(iter(snapshot["reasons"].values()), None)
        with self._lock, self.runtime.lifecycle:
            running = self.runtime.active_card == PREFIX
            state = "ready" if self._started else "idle"
            if running:
                state = "stopping" if self.runtime.cancel.is_set() else "running"
            return {
                "state": state,
                "active_action": self.runtime.active_action if running else None,
                "last_result": self.runtime.last_actions.get(PREFIX),
                "effort": snapshot["effort"],
                "effort_error": public_error(reason) if reason else None,
                "motion_enabled": self.runtime.motion_enabled,
                "motor_torque_released": False,
            }

    def _cancel_active(self, *, stop_card: bool) -> dict:
        with self._lock:
            if stop_card:
                self._started = False
            result = self.runtime.request_stop(PREFIX, interrupt_only=not stop_card)
            return {**self._info(), "cancel_requested": result["operation_stopping"]}

    def start(self):
        """Lifecycle hook for DriverBundle.start_all(); card arms only on dispatch('start')."""
        return None

    def stop(self):
        return self._cancel_active(stop_card=True)

    def _validate_handover_args(self, action: str, args: dict) -> dict:
        profile = (self.config.get("force_interact") or {}).get(action)
        if not isinstance(profile, dict):
            raise ValueError(f"Missing deployment calibration for {action}")
        floor = number(profile, "threshold_nm", None, 0.05, 5.0)
        samples = number(profile, "confirm_samples", None, 2, 20, integer=True)
        limit = number(profile, "torque_nm", None, 0.05, 1.0)
        threshold_nm = number(args, "threshold_nm", floor, floor, 5.0)
        timeout_s = number(args, "timeout_s", DEFAULT_TIMEOUT_S, 1.0, 90.0)
        confirm_samples = number(
            args, "confirm_samples", samples, samples, 20, integer=True
        )
        torque_nm = number(args, "torque_nm", limit, 0.05, limit)
        giving = action == "handover_give"
        key = "open_width_mm" if giving else "close_width_mm"
        width = number(profile, key, None, 0., 70.)
        # Requests may reduce travel, never exceed the calibrated opening
        # or close further than the verified object-specific target.
        target_width_mm = number(args, key, width, 0. if giving else width, width if giving else 70.)
        duration = number(profile, "confirm_duration_s", None, POLL_INTERVAL_S, 90.)
        if duration >= timeout_s:
            raise ValueError("confirm_duration_s must be shorter than timeout_s")
        # Installed firmware and payload determine the longest normal pause.
        stall_timeout = None
        if not giving:
            stall_timeout = number(profile, "stall_timeout_s", None, .05,
                                   GRIPPER_TRAVEL_S - GRIPPER_SETTLE_S)
        return {
            "confirm_duration_s": duration,
            "stall_timeout_s": stall_timeout,
            "threshold_nm": threshold_nm,
            "timeout_s": timeout_s,
            "confirm_samples": confirm_samples,
            "target_width_mm": target_width_mm,
            "torque_nm": torque_nm,
        }

    def _check_motion(self):
        if self.runtime.cancel.is_set():
            raise RuntimeError("Handover cancelled")
        self.runtime.require_motion_permission()

    def _run_handover(self, action, params):
        # The caller has reserved the shared operation gate for this handover.
        self._check_motion()
        driver = self.runtime.connected()
        target = params["target_width_mm"]
        low, high = driver.gripper_range()
        if not low <= target <= high:
            raise ValueError("Target outside deployed gripper limits")

        def check_direction():
            ready_to_move(driver.get_state())
            current = driver.get_gripper()
            if not current.enabled or current.error_code:
                raise RuntimeError("Gripper disabled or faulted")
            if (target <= current.width_mm if action == "handover_give" else target >= current.width_mm):
                raise ValueError("Target width conflicts with the handover direction")
            return current

        check_direction()

        def sample():
            self._check_motion()
            # Stale feedback aborts the entire handover.
            snap = driver.get_effort()
            if snap["error_code"] or snap["motor_faults"]:
                raise RuntimeError(f"Arm fault: {snap['error_code']} {snap['motor_faults']}")
            if not snap["gripper_enabled"] or snap["gripper_error_code"]:
                raise RuntimeError("Gripper disabled or faulted")
            return snap

        baseline = []
        deadline = self._clock() + params["timeout_s"]
        last_stamps = None
        consecutive = 0
        candidate = None
        since = None
        while self._clock() < deadline:
            snap = sample()
            stamps = snap["effort_timestamps"]
            if stamps is None:
                raise RuntimeError("Handover requires per-motor CAN timestamps")
            # A partial update can invalidate a tug, but never confirm it.
            if len(baseline) == BASELINE_SAMPLES:
                delta, source = effort_delta_nm(snap, joints, grip)
                if delta < params["threshold_nm"] or candidate != source:
                    candidate = None
            # The oldest timestamp can advance while the triggering axis
            # stays frozen. Only count a complete new set of effort samples.
            if last_stamps is not None and any(t <= prev for t, prev in zip(stamps, last_stamps)):
                self._sleep(POLL_INTERVAL_S)
                continue
            last_stamps = stamps
            if len(baseline) < BASELINE_SAMPLES:
                baseline.append(snap)
                if len(baseline) == BASELINE_SAMPLES:
                    joints = [sum(axis) / BASELINE_SAMPLES for axis in
                              zip(*(item["joint_effort_nm"] for item in baseline))]
                    grip = sum(item["gripper_effort_nm"] for item in baseline) / BASELINE_SAMPLES
            elif delta >= params["threshold_nm"]:
                now = self._clock()
                if candidate is None:
                    candidate, since, consecutive = source, now, 0
                consecutive += 1
                if (now < deadline and consecutive >= params["confirm_samples"]
                        and now - since >= params["confirm_duration_s"]):
                    break
            self._sleep(POLL_INTERVAL_S)
        else:
            raise TimeoutError("Timed out waiting for sustained contact")

        self._check_motion()
        current = check_direction()
        self._check_motion()
        if self._clock() >= deadline:
            raise TimeoutError("Handover deadline expired before gripper motion")
        actual = driver.move_gripper(
            target, params["torque_nm"], require_permission=self.runtime.require_motion_permission,
            stall_timeout_s=params["stall_timeout_s"],
        )
        self._check_motion()
        return {"state": "completed", "action": action, "triggered": True,
                "gripper_moved": abs(actual.width_mm - current.width_mm) > .5,
                "completion_reason": "target_width", "retention_verified": False,
                "trigger_delta_nm": delta, "trigger_source": source,
                "target_width_mm": target, "gripper": asdict(actual),
                "effort_at_trigger": snap, "motor_torque_released": False}

    def dispatch(self, action, args):
        try:
            return self._dispatch(action, args)
        except (RuntimeError, ValueError, TimeoutError) as exc:
            message = public_error(exc)
            if message == str(exc):
                raise
            raise RuntimeError(message) from exc

    def _dispatch(self, action, args):
        if args.get("_tool_name", PREFIX) != PREFIX:
            return None
        if action == "start":
            with self._lock:
                # Core also sends start immediately before a manual stopmotion.
                if not self._started:
                    self.runtime.start(PREFIX)
                    self._started = True
            return self._info()
        if action in ("stop", "stopmotion"):
            return self._cancel_active(stop_card=action == "stop")
        if action in ("info", "read_effort"):
            info = self._info()
            if action == "read_effort" and info["effort_error"]:
                raise RuntimeError(info["effort_error"])
            return info
        if action not in MOTION_ACTIONS:
            raise ValueError(f"Unsupported force_interact action: {action!r}")

        confirm(args, "workspace_clear")
        params = self._validate_handover_args(action, args)
        with ExitStack() as reservation:
            with self._lock:
                if not self._started:
                    raise RuntimeError("Start force_interact before handover")
                self.runtime.require_motion_permission()
                if self.config.get("async_actions", True):
                    return run_async(self.runtime, PREFIX, action, params, execute=self._run_handover,
                                     error_text=public_error)
                reservation.enter_context(self.runtime.operation(PREFIX, action))
            try:
                result = self._run_handover(action, params)
            except Exception as exc:
                status = "cancelled" if self.runtime.cancel.is_set() else "error"
                self.runtime.last_actions[PREFIX] = {"status": status, "result": {"error": public_error(exc)}}
                raise
            self.runtime.last_actions[PREFIX] = {"status": "completed", "result": result}
            return result

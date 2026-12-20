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
``GetArmHighSpdInfoMsgs()`` and ``GetArmGripperMsgs()``. Default thresholds
are initial conservative estimates pending on-robot baseline calibration.
"""

from __future__ import annotations

from dataclasses import asdict
import math
import threading
import time
import uuid

from common.vendor_runtime import action_schema, tool
from agilex.piper.control import healthy, ready_to_move

PREFIX = "force_interact"
MOTION_ACTIONS = ("handover_give", "handover_receive")
FEEDBACK_MAX_AGE_S = 0.5
POLL_INTERVAL_S = 0.02
BASELINE_SAMPLES = 5
# Initial conservative estimates (N·m) pending physical PiPER CAN baseline check.
DEFAULT_THRESHOLD_NM = 0.4
DEFAULT_TIMEOUT_S = 15.0
DEFAULT_CONFIRM_SAMPLES = 3
DEFAULT_GIVE_OPEN_WIDTH_MM = 65.0
DEFAULT_RECEIVE_CLOSE_WIDTH_MM = 5.0
DEFAULT_GRIPPER_TORQUE_NM = 0.5
HIGH_SPD_CAN_IDS = tuple(range(0x251, 0x257))
LOW_SPD_CAN_IDS = tuple(range(0x261, 0x267))
MOTOR_FAULT_FLAGS = (
    "voltage_too_low",
    "motor_overheating",
    "driver_overcurrent",
    "driver_overheating",
    "collision_status",
    "driver_error_status",
    "stall_status",
)


def _finite_number(args: dict, key: str, default: float, lo: float, hi: float, *, integer: bool = False):
    raw = args.get(key, default)
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError(f"{key} must be a {'integer' if integer else 'number'}")
    if integer and not isinstance(raw, int):
        raise ValueError(f"{key} must be an integer")
    value = int(raw) if integer else float(raw)
    if not math.isfinite(value) or not (lo <= value <= hi):
        raise ValueError(f"{key} must be between {lo} and {hi}")
    return value


def read_effort_snapshot(driver, *, now: float | None = None) -> dict:
    """Read one fresh joint/gripper effort and motor-health snapshot from driver.

    Pure passive read of SDK caches — never connects, clears faults, or sends
    CAN control frames. Raises RuntimeError if required feedback is missing,
    stale (> FEEDBACK_MAX_AGE_S), or non-finite.
    """
    if driver is None or getattr(driver, "arm", None) is None:
        raise RuntimeError("PiPER CAN receiver is not connected")
    arm = driver.arm
    ts_now = time.time() if now is None else float(now)

    # Reuse driver's existing joint/status/low-speed freshness validation first.
    arm_state = driver.get_state()
    high_spd = arm.GetArmHighSpdInfoMsgs()
    low_spd = arm.GetArmLowSpdInfoMsgs()

    if hasattr(arm, "frame_times") and hasattr(arm, "frame_lock"):
        with arm.frame_lock:
            high_times = [arm.frame_times.get(cid, 0.0) for cid in HIGH_SPD_CAN_IDS]
        if any(not math.isfinite(t) or abs(ts_now - t) > FEEDBACK_MAX_AGE_S for t in high_times):
            raise RuntimeError("High-speed motor effort CAN frames are stale (> 0.5 s)")
        high_stamp = min(high_times)
    else:
        high_stamp = float(getattr(high_spd, "time_stamp", 0.0))
        if not math.isfinite(high_stamp) or abs(ts_now - high_stamp) > FEEDBACK_MAX_AGE_S:
            raise RuntimeError("High-speed motor effort feedback is stale (> 0.5 s)")

    joint_effort_nm = []
    motor_current_a = []
    motor_speed_rad_s = []
    motor_temp_c = []
    foc_temp_c = []
    bus_voltage_v = []
    collision_joints = []
    stall_joints = []

    for i in range(1, 7):
        hi_m = getattr(high_spd, f"motor_{i}")
        lo_m = getattr(low_spd, f"motor_{i}")
        if getattr(hi_m, "can_id", 1) == 0 or getattr(lo_m, "can_id", 1) == 0:
            raise RuntimeError(f"Motor {i} telemetry has not been received yet")
        effort = float(hi_m.effort) / 1000.0
        current = float(hi_m.current) / 1000.0
        speed = float(hi_m.motor_speed) / 1000.0
        m_temp = float(getattr(lo_m, "motor_temp", 0.0))
        f_temp = float(getattr(lo_m, "foc_temp", 0.0))
        vol = float(getattr(lo_m, "vol", 0.0)) / 10.0
        if not all(math.isfinite(v) for v in (effort, current, speed, m_temp, f_temp, vol)):
            raise RuntimeError(f"Non-finite motor {i} effort/status telemetry")
        joint_effort_nm.append(round(effort, 4))
        motor_current_a.append(round(current, 4))
        motor_speed_rad_s.append(round(speed, 4))
        motor_temp_c.append(round(m_temp, 2))
        foc_temp_c.append(round(f_temp, 2))
        bus_voltage_v.append(round(vol, 2))
        foc = lo_m.foc_status
        if getattr(foc, "collision_status", False):
            collision_joints.append(i)
        if getattr(foc, "stall_status", False):
            stall_joints.append(i)

    grip = driver.get_gripper()
    if not all(math.isfinite(v) for v in (grip.width_mm, grip.effort_nm, grip.feedback_time)):
        raise RuntimeError("Non-finite gripper feedback")

    feedback_time = min(float(arm_state.feedback_time), high_stamp, float(grip.feedback_time))
    data_age_ms = max(0, int(round((ts_now - feedback_time) * 1000)))
    return {
        "joint_effort_nm": joint_effort_nm,
        "motor_current_a": motor_current_a,
        "motor_speed_rad_s": motor_speed_rad_s,
        "motor_temp_c": motor_temp_c,
        "foc_temp_c": foc_temp_c,
        "bus_voltage_v": bus_voltage_v,
        "gripper_width_mm": round(float(grip.width_mm), 3),
        "gripper_effort_nm": round(float(grip.effort_nm), 4),
        "gripper_enabled": bool(grip.enabled),
        "gripper_error_code": int(grip.error_code),
        "collision_joints": collision_joints,
        "stall_joints": stall_joints,
        "motor_faults": list(arm_state.motor_faults),
        "arm_status": arm_state.arm_status,
        "control_mode": arm_state.control_mode,
        "error_code": int(arm_state.error_code),
        "enabled": list(arm_state.enabled),
        "feedback_time": feedback_time,
        "data_age_ms": data_age_ms,
        "timestamp_ms": int(round(feedback_time * 1000)),
        "effort_unit": "N·m",
    }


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
        self._running = False
        self._stopping = False
        self._cancel = threading.Event()
        self._worker: threading.Thread | None = None
        self._active_action: dict | None = None
        self._last_result: dict | None = None

    def get_tools(self):
        properties = {
            "threshold_nm": {
                "type": "number",
                "title": "Contact torque threshold (N·m)",
                "minimum": 0.05,
                "maximum": 5.0,
                "default": DEFAULT_THRESHOLD_NM,
                "description": "Minimum sustained joint or gripper torque change (N·m) above baseline to trigger handover.",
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
                "minimum": 1,
                "maximum": 20,
                "default": DEFAULT_CONFIRM_SAMPLES,
                "description": "Consecutive fresh samples above threshold_nm required to reject transient noise.",
            },
            "open_width_mm": {
                "type": "number",
                "title": "Release opening (mm)",
                "minimum": 0.0,
                "maximum": 70.0,
                "default": DEFAULT_GIVE_OPEN_WIDTH_MM,
                "description": "Target gripper opening (mm) for handover_give once a human pull is confirmed.",
            },
            "close_width_mm": {
                "type": "number",
                "title": "Grasp opening (mm)",
                "minimum": 0.0,
                "maximum": 70.0,
                "default": DEFAULT_RECEIVE_CLOSE_WIDTH_MM,
                "description": "Target gripper opening (mm) for handover_receive once contact is confirmed.",
            },
            "torque_nm": {
                "type": "number",
                "title": "Gripper torque limit (N·m)",
                "minimum": 0.05,
                "maximum": 1.0,
                "default": DEFAULT_GRIPPER_TORQUE_NM,
                "description": "Gripper torque limit (N·m) passed to move_gripper.",
            },
        }
        schema = action_schema(
            {
                "read_effort": ([], "Read fresh 6-axis motor effort, gripper torque, temperatures, and collision/stall flags (read-only)."),
                "handover_give": (
                    ["threshold_nm", "timeout_s", "confirm_samples", "open_width_mm", "torque_nm"],
                    "Monitor a pre-positioned arm for a sustained human tug and open the gripper to hand over the object.",
                ),
                "handover_receive": (
                    ["threshold_nm", "timeout_s", "confirm_samples", "close_width_mm", "torque_nm"],
                    "Monitor a pre-positioned arm for sustained object contact and close the gripper to receive it.",
                ),
                "stopmotion": ([], "Cancel any active handover wait immediately; never release motor torque."),
                "info": ([], "Read card state, latest handover result, and passive effort snapshot."),
            },
            properties,
        )
        schema["additionalProperties"] = False
        schema["x-completion"] = {"actions": list(MOTION_ACTIONS), "timeout": 120}
        schema["x-resource"] = "arm"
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

    def _passive_read(self) -> tuple[dict | None, str | None]:
        """Best-effort passive snapshot without opening CAN or blocking control."""
        if not self.runtime.connection_lock.acquire(blocking=False):
            return None, "CAN connection is changing; retry shortly"
        try:
            if self.runtime.closed or self.runtime.driver is None:
                return None, "PiPER CAN receiver is not connected"
            return read_effort_snapshot(self.runtime.driver), None
        except Exception as exc:
            return None, str(exc)
        finally:
            self.runtime.connection_lock.release()

    def _info(self) -> dict:
        effort, effort_error = self._passive_read()
        with self._lock:
            if self._stopping:
                state = "stopping"
            elif self._running:
                state = "running"
            elif self._started:
                state = "ready"
            else:
                state = "idle"
            return {
                "state": state,
                "active_action": dict(self._active_action) if self._active_action else None,
                "last_result": dict(self._last_result) if self._last_result else None,
                "effort": effort,
                "effort_error": effort_error,
                "motion_enabled": bool(getattr(self.runtime, "motion_enabled", False)),
                "motor_torque_released": False,
                "topic_in": [],
                "topic_out": [],
            }

    def _cancel_active(self, *, stop_card: bool) -> dict:
        with self._lock:
            worker = self._worker
            was_running = self._running
            if was_running:
                self._stopping = True
                self._cancel.set()
            if stop_card:
                self._started = False
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=2.0)
        with self._lock:
            if self._worker is worker and (worker is None or not worker.is_alive()):
                self._stopping = False
        return {
            **self._info(),
            "cancelled": was_running,
            "motor_torque_released": False,
        }

    def stop(self):
        return self._cancel_active(stop_card=True)

    def _validate_handover_args(self, action: str, args: dict) -> dict:
        threshold_nm = _finite_number(args, "threshold_nm", DEFAULT_THRESHOLD_NM, 0.05, 5.0)
        timeout_s = _finite_number(args, "timeout_s", DEFAULT_TIMEOUT_S, 1.0, 90.0)
        confirm_samples = _finite_number(
            args, "confirm_samples", DEFAULT_CONFIRM_SAMPLES, 1, 20, integer=True
        )
        torque_nm = _finite_number(args, "torque_nm", DEFAULT_GRIPPER_TORQUE_NM, 0.05, 1.0)
        if action == "handover_give":
            target_width_mm = _finite_number(
                args, "open_width_mm", DEFAULT_GIVE_OPEN_WIDTH_MM, 0.0, 70.0
            )
        else:
            target_width_mm = _finite_number(
                args, "close_width_mm", DEFAULT_RECEIVE_CLOSE_WIDTH_MM, 0.0, 70.0
            )
        return {
            "threshold_nm": threshold_nm,
            "timeout_s": timeout_s,
            "confirm_samples": confirm_samples,
            "target_width_mm": target_width_mm,
            "torque_nm": torque_nm,
        }

    def _run_handover(self, action: str, params: dict, action_id: str | None = None) -> dict:
        """Execute baseline sampling, sustained contact monitoring, and gripper action."""
        status = "error"
        result: dict = {
            "action": action,
            "triggered": False,
            "gripper_moved": False,
            "motor_torque_released": False,
        }
        try:
            self.runtime.require_motion_permission()
            with self.runtime.operation(self.PREFIX, action):
                driver = self.runtime.connected()
                state = self.runtime.read_state()
                healthy(state)
                ready_to_move(state)
                grip = driver.get_gripper()
                if not grip.enabled:
                    raise RuntimeError("Gripper is not enabled; enable the gripper before handover")
                if grip.error_code:
                    raise RuntimeError(f"Gripper reports fault code {grip.error_code}")
                lo_mm, hi_mm = driver.gripper_range()
                target_width = params["target_width_mm"]
                if not (lo_mm <= target_width <= hi_mm):
                    raise ValueError(
                        f"Target gripper width {target_width:.1f} mm outside allowed range [{lo_mm:.1f}, {hi_mm:.1f}] mm"
                    )

                # Sample fresh idle effort baseline.
                joint_sums = [0.0] * 6
                grip_sum = 0.0
                for idx in range(BASELINE_SAMPLES):
                    if self._cancel.is_set() or self.runtime.cancel.is_set():
                        status = "cancelled"
                        result["message"] = "Handover cancelled during baseline sampling; motor torque preserved."
                        return result
                    snap = read_effort_snapshot(driver)
                    for i, val in enumerate(snap["joint_effort_nm"]):
                        joint_sums[i] += val
                    grip_sum += snap["gripper_effort_nm"]
                    if idx + 1 < BASELINE_SAMPLES:
                        self._sleep(POLL_INTERVAL_S)

                baseline_joints = [v / BASELINE_SAMPLES for v in joint_sums]
                baseline_grip = grip_sum / BASELINE_SAMPLES
                result["baseline_joint_effort_nm"] = [round(v, 4) for v in baseline_joints]
                result["baseline_gripper_effort_nm"] = round(baseline_grip, 4)

                # Monitor for sustained contact above threshold_nm.
                deadline = self._clock() + params["timeout_s"]
                consecutive = 0
                peak_delta = 0.0
                peak_source = "none"
                last_snap = None
                while self._clock() < deadline:
                    if self._cancel.is_set() or self.runtime.cancel.is_set():
                        status = "cancelled"
                        result["peak_delta_nm"] = round(peak_delta, 4)
                        result["peak_source"] = peak_source
                        result["message"] = "Handover cancelled while waiting for contact; motor torque preserved."
                        return result
                    snap = read_effort_snapshot(driver)
                    last_snap = snap
                    # Abort immediately on real hardware faults (excluding collision_status).
                    non_collision_faults = [
                        f for f in snap["motor_faults"] if not f.endswith(":collision_status")
                    ]
                    if snap["error_code"] or non_collision_faults:
                        raise RuntimeError(
                            f"Aborting handover due to robot fault (code={snap['error_code']}, faults={non_collision_faults})"
                        )
                    delta, source = effort_delta_nm(snap, baseline_joints, baseline_grip)
                    if delta > peak_delta:
                        peak_delta = delta
                        peak_source = source
                    if delta >= params["threshold_nm"]:
                        consecutive += 1
                        if consecutive >= params["confirm_samples"]:
                            break
                    else:
                        consecutive = 0
                    self._sleep(POLL_INTERVAL_S)
                else:
                    status = "error"
                    result["timed_out"] = True
                    result["peak_delta_nm"] = round(peak_delta, 4)
                    result["peak_source"] = peak_source
                    result["message"] = (
                        f"Timed out after {params['timeout_s']:.1f} s without sustained contact "
                        f"(peak {peak_delta:.3f} N·m < {params['threshold_nm']:.3f} N·m); gripper not moved."
                    )
                    return result

                # Re-check cancellation right before actuating the gripper.
                if self._cancel.is_set() or self.runtime.cancel.is_set():
                    status = "cancelled"
                    result["message"] = "Handover cancelled before gripper actuation; motor torque preserved."
                    return result

                grip_after = driver.move_gripper(target_width, params["torque_nm"])
                status = "completed"
                result.update(
                    triggered=True,
                    gripper_moved=True,
                    trigger_delta_nm=round(peak_delta, 4),
                    trigger_source=peak_source,
                    target_width_mm=target_width,
                    torque_nm=params["torque_nm"],
                    gripper=asdict(grip_after),
                    effort_at_trigger=last_snap,
                    message=(
                        f"{action} triggered at {peak_delta:.3f} N·m ({peak_source}); "
                        f"gripper commanded to {target_width:.1f} mm."
                    ),
                )
                return result
        except Exception as exc:
            status = "error"
            result["error"] = str(exc)
            return result
        finally:
            record = {"action_id": action_id, "status": status, "result": dict(result)}
            with self._lock:
                self._last_result = record
                self._running = False
                self._stopping = False
                self._active_action = None
                self._worker = None
            if action_id is not None and hasattr(self.runtime, "acp_complete"):
                self.runtime.acp_complete(action_id, status, result, self.PREFIX)

    def dispatch(self, action, args):
        if args.get("_tool_name", action) != self.PREFIX:
            return None
        if action == "start":
            with self._lock:
                self._started = True
                self._cancel.clear()
            return self._info()
        if action == "stop":
            return self._cancel_active(stop_card=True)
        if action == "stopmotion":
            return self._cancel_active(stop_card=False)
        if action == "info":
            return self._info()
        if action == "read_effort":
            effort, error = self._passive_read()
            if error is not None:
                raise RuntimeError(error)
            return {"state": self._info()["state"], "effort": effort, "motor_torque_released": False}
        if action not in MOTION_ACTIONS:
            raise ValueError(f"Unsupported force_interact action: {action!r}")

        with self._lock:
            if not self._started:
                raise RuntimeError("Start force_interact card before requesting handover")
            if self._running or self._stopping:
                raise RuntimeError("A force_interact handover is already active; stop it first")
            params = self._validate_handover_args(action, args)
            self._cancel.clear()
            self._running = True
            action_id = uuid.uuid4().hex
            self._active_action = {"action_id": action_id, "action": action, **params}

        if self.config.get("async_actions", True):
            worker = threading.Thread(
                target=self._run_handover,
                args=(action, params, action_id),
                name=f"piper-force-{action}",
                daemon=True,
            )
            with self._lock:
                self._worker = worker
            worker.start()
            return {
                "state": "running",
                "action_id": action_id,
                "action": action,
                **params,
                "motor_torque_released": False,
            }

        res = self._run_handover(action, params, action_id=None)
        return {"state": "ready", "action_id": action_id, **res}

"""MCP tools and ROS topic adapters for AgileX Bunker Mini v2."""

from __future__ import annotations

import json
import math
import os
import ssl
import threading
import time
import urllib.request
from uuid import uuid4

from can_runtime import BunkerCAN, find_gs_usb_interface
from bunker_servo import BunkerServo
from common.odom import build_interface, build_sample
from common.vendor_runtime import tool
from dds_bridge import BunkerDDSBridge
import protocol
from relative_math import (BunkerPoseTracker, BunkerRelativeController,
                           ControllerError, ControllerStalled, FeedbackInvalid,
                           FeedbackMissing, MotionSafety, OdomReset,
                           PositionResidual, SafetyViolation, wrap)

MOVE_MIN_DURATION_S = 0.05
MOVE_MAX_DURATION_S = 10.0
MOVE_COMPLETION_TIMEOUT_S = 20

RELATIVE_TOOL = "loco_relative_move"


class RelativeActionId(str):
    """An action_id that asks the MCP runtime to call response_sent() later.

    ``common/vendor_runtime.py`` only forwards strings whose *type* carries
    ``response_mark``; a plain str would never release the ACP gate. The mark
    is a class attribute so the value still serializes as the plain id.
    """

    __slots__ = ()
    response_mark = "relative_move_admitted"
RELATIVE_COMPLETION_TIMEOUT_S = 300
RELATIVE_BASELINE_TIMEOUT_S = 1.0
RELATIVE_JOIN_TIMEOUT_S = 4.0
# Fallback for a client that never receives the MCP reply: the terminal ACP
# event is still delivered instead of being lost with a stranded worker.
RELATIVE_RESPONSE_BARRIER_S = 5.0
# Stop confirmation from raw track counters over a window, independent of the
# calibrated wheel track: <=10 mm per track and <=14 mm differential in 0.5 s
# (~0.02 m/s and ~0.05 rad/s at the nominal Mini track width).
STOP_WINDOW_S = 0.5
STOP_WHEEL_TOL_MM = 10
STOP_DIFF_TOL_MM = 14
STOP_LINEAR_TOL_M_S = 0.02
FEEDBACK_FRESH_MS = 500
# Per-sample travel larger than this is a reboot/reset, not motion.
ODOM_SUMMARY_JUMP_M = 0.5

RELATIVE_DEFAULTS = {
    "distance_scale": 1.0,
    "speed_m_s": 0.3,
    "min_speed_m_s": 0.08,
    "yaw_speed_deg_s": 25.0,
    "min_yaw_speed_deg_s": 10.0,
    "reverse_correction_speed_m_s": 0.08,
    "reverse_speed_m_s": 0.15,
    "position_tolerance_m": 0.02,
    "angle_tolerance_deg": 5.0,
    "settle_s": 0.5,
    "max_corrections": 2,
    "loop_hz": 20.0,
    "lease_s": 0.3,
    "max_motion_s": 120.0,
    "stall_s": 10.0,
    "stop_confirm_timeout_s": 2.0,
    "stop_lead_s": 0.0,
}

# BunkerCAN.target_status()["cancel_reason"] -> result safety_reason.
CAN_CANCEL_REASONS = {
    "chassis feedback became stale": "feedback_stale",
    "critical chassis fault appeared": "chassis_fault",
    "chassis entered abnormal or e-stop state": "estop",
    "chassis left CAN control mode": "control_mode_lost",
    "motion lease expired": "lease_expired",
    "CAN command transmission failed": "can_tx_error",
    "motion stopped": "stopped_externally",
}

# Precision/progress failures are reported but not latched; retry is allowed.
NON_LATCHING_REASONS = {"position_residual", "stalled", "timeout"}


class MotionSafetyCancellation(RuntimeError):
    pass


class RelativeAbort(RuntimeError):
    def __init__(self, reason: str, message: str = ""):
        super().__init__(message or reason)
        self.reason = reason


def _classify_can_error(exc: Exception) -> str:
    """Map set_target/validate_target failures to a stable safety_reason."""
    if isinstance(exc, ValueError):
        return "command_rejected"
    message = str(exc)
    if "stale" in message or "missing" in message:
        return "feedback_stale"
    if "故障位" in message:
        return "chassis_fault"
    if "急停" in message:
        return "estop"
    if "CAN 控制模式" in message:
        return "control_mode_lost"
    if "CAN bus" in message:
        return "can_tx_error"
    return "can_error"


def _as_float(value) -> float | None:
    """Finite float from a config/env value, else None (bools rejected)."""
    if value is None or isinstance(value, bool):
        return None
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def _positive(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{RELATIVE_TOOL}.{name} must be a finite number > 0")
    return float(value)


def _relative_settings(config: dict) -> dict:
    """Validate the loco_relative_move config block. Fails closed on wheel_track_m."""
    block = config.get(RELATIVE_TOOL) or {}
    if not isinstance(block, dict):
        raise ValueError(f"{RELATIVE_TOOL} config must be a mapping")
    unknown = set(block) - set(RELATIVE_DEFAULTS) - {
        "wheel_track_m", "calibrated", "geometry_source", "safety"}
    if unknown:
        raise ValueError(f"{RELATIVE_TOOL}: unknown config keys {sorted(unknown)}")
    settings = {**RELATIVE_DEFAULTS, **{k: v for k, v in block.items()
                                         if k in RELATIVE_DEFAULTS}}
    track = _as_float(os.environ.get("BUNKER_WHEEL_TRACK_M") or block.get("wheel_track_m"))
    scale = _as_float(os.environ.get("BUNKER_DISTANCE_SCALE") or settings["distance_scale"])
    if track is None or track <= 0:
        raise RuntimeError(
            f"{RELATIVE_TOOL}.wheel_track_m is not configured (> 0 required); "
            "provide the chassis track-center spacing before moving")
    if scale is None or not 0.5 <= scale <= 1.5:
        raise ValueError(f"{RELATIVE_TOOL}.distance_scale must be in [0.5, 1.5]")

    out = {"wheel_track_m": track, "distance_scale": scale}
    for key in RELATIVE_DEFAULTS:
        if key in ("distance_scale", "max_corrections", "stop_lead_s"):
            continue
        out[key] = _positive(settings[key], key)
    lead = _as_float(settings["stop_lead_s"])
    if isinstance(settings["stop_lead_s"], str) or lead is None or not 0 <= lead <= 2.0:
        raise ValueError(f"{RELATIVE_TOOL}.stop_lead_s must be a number in [0, 2]")
    out["stop_lead_s"] = lead
    corrections = settings["max_corrections"]
    if isinstance(corrections, bool) or not isinstance(corrections, int) or corrections < 0:
        raise ValueError(f"{RELATIVE_TOOL}.max_corrections must be an integer >= 0")
    out["max_corrections"] = corrections
    if out["lease_s"] <= 1.0 / out["loop_hz"]:
        raise ValueError(f"{RELATIVE_TOOL}.lease_s must exceed one control period")

    max_linear = float(config.get("max_linear_m_s", 1.0))
    max_yaw = float(config.get("max_angular_deg_s", 60.0))
    if not out["min_speed_m_s"] <= out["speed_m_s"] <= max_linear:
        raise ValueError(f"{RELATIVE_TOOL}: need min_speed_m_s <= speed_m_s <= max_linear_m_s")
    if out["reverse_correction_speed_m_s"] > out["speed_m_s"]:
        raise ValueError(f"{RELATIVE_TOOL}: reverse_correction_speed_m_s must be <= speed_m_s")
    if out["reverse_speed_m_s"] > max_linear:
        raise ValueError(f"{RELATIVE_TOOL}: reverse_speed_m_s must be <= max_linear_m_s")
    if not out["min_yaw_speed_deg_s"] <= out["yaw_speed_deg_s"] <= max_yaw:
        raise ValueError(
            f"{RELATIVE_TOOL}: need min_yaw_speed_deg_s <= yaw_speed_deg_s <= max_angular_deg_s")

    safety = block.get("safety") or {}
    if not isinstance(safety, dict):
        raise ValueError(f"{RELATIVE_TOOL}.safety must be a mapping")
    out["safety"] = dict(safety)
    # Validate safety settings now, before any CAN traffic.
    MotionSafety(out["speed_m_s"], math.radians(out["yaw_speed_deg_s"]), out["safety"])
    out["calibrated"] = block.get("calibrated") is True
    source = block.get("geometry_source")
    if source not in (None, "manual_nominal"):
        raise ValueError(f"{RELATIVE_TOOL}.geometry_source must be 'manual_nominal' when set")
    out["geometry_source"] = source
    return out


def _plan_relative(args: dict) -> dict:
    """Validate signed move(x, y, angle) without touching hardware."""
    def number(value, name):
        if isinstance(value, bool):
            raise ValueError(f"{name} must be a number")
        try:
            result = float(value)
        except (TypeError, ValueError):
            raise ValueError(f"{name} must be a number") from None
        if not math.isfinite(result):
            raise ValueError(f"{name} must be finite")
        return result

    x = number(args.get("x", 0), "x")
    y = number(args.get("y", 0), "y")
    angle = number(args.get("angle", 0), "angle")
    if "direction" in args:  # Compatibility with existing canvas instances.
        if args["direction"] not in ("left", "right") or angle < 0:
            raise ValueError("legacy direction requires left/right and a non-negative angle")
        if args["direction"] == "right":
            angle = -angle
    distance = math.hypot(x, y)
    return {"x": x, "y": y, "distance": distance, "angle_deg": angle,
            "angle_rad": math.radians(angle), "noop": distance == 0 and angle == 0}


def _validate_move_duration(value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value) \
            or not MOVE_MIN_DURATION_S <= value <= MOVE_MAX_DURATION_S:
        raise ValueError(
            f"duration_s must be a finite number between "
            f"{MOVE_MIN_DURATION_S:g} and {MOVE_MAX_DURATION_S:g} seconds"
        )
    return float(value)


def _acp_notify(action_id: str, status: str, result: dict,
                tool: str = "base_drive") -> None:
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    context = ssl.create_default_context()
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE
    body = json.dumps({
        "action_id": action_id,
        "status": status,
        "result": result,
        "tool": tool,
        "ts": time.time(),
    }).encode()
    request = urllib.request.Request(
        f"{url}/api/acp/complete", data=body,
        headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(request, timeout=5, context=context):
            pass
    except Exception as exc:
        print(f"[ACP] completion callback failed ({type(exc).__name__})", flush=True)


class BunkerMiniDevice:
    def __init__(self, config: dict, namespace: str, ros2):
        self.config = config
        self._ros2 = ros2
        self.bridge = BunkerDDSBridge(ros2, namespace)
        self.can = BunkerCAN(config, config.get("can_interface", ""), self._on_odom)
        self._state_thread = None
        self._stop = threading.Event()
        self._enabled_sensors = set()
        self._last_battery_publish = 0.0
        # Canvas monitor: one flat, low-rate summary of the latest odometry,
        # instead of the 10 Hz state/odom stream (which keeps scrolling in the
        # log view). The stream still feeds navigation consumers.
        self._last_odom_summary_publish = 0.0
        self._last_odom_summary = None
        self._odom_summary_state = {
            "seq": None, "left_m": None, "right_m": None, "at": 0.0,
            "distance_m": 0.0, "yaw_rad": 0.0, "rebases": 0,
            "rate_m_s": None, "yaw_rate_rad_s": None,
        }
        self._motion_enabled = os.environ.get("BUNKER_MOTION_ENABLED", "1") == "1"
        self._direct_until = 0.0
        self._motion_lock = threading.Lock()
        self._active_move_id = None
        self._active_move_stop = None
        self._relative_worker = None
        self._relative_faulted = False
        self._relative_last_result = None
        # An async worker must not post its ACP terminal before the MCP
        # response that carries its action_id. Keyed barriers are released by
        # response_sent(), which the MCP server calls once that response is
        # written; a bounded fallback keeps a disconnected client from
        # stranding the thread and hiding the result forever.
        self._response_lock = threading.Lock()
        self._response_events: dict[str, threading.Event] = {}
        # Older common/vendor_runtime.py has no action_response_sent hook, so
        # gating there would only add the fallback delay to every action.
        try:
            from common.vendor_runtime import DriverBundle
            self._response_hook_supported = hasattr(DriverBundle, "action_response_sent")
        except Exception:
            self._response_hook_supported = False
        self.servo = BunkerServo(self)

    def start(self):
        interface = (os.environ.get("BUNKER_CAN_INTERFACE")
                     or self.config.get("can_interface") or find_gs_usb_interface())
        self.can.interface = interface
        self.can.start()
        self._stop.clear()
        self._state_thread = threading.Thread(target=self._publish_loop, daemon=True,
                                              name="bunker-state-publish")
        self._state_thread.start()

    def stop(self):
        self._stop.set()
        # Cancel and join the closed-loop worker before tearing down CAN so no
        # thread is left calling set_target on a closing bus.
        try:
            self._stop_relative(lifecycle=True, confirm=False)
        except Exception as exc:
            print(f"[{RELATIVE_TOOL}] shutdown stop failed ({type(exc).__name__})", flush=True)
        if self._state_thread:
            self._state_thread.join(timeout=2)
        self.servo.dispatch("stop", {})
        self.can.stop()
        self.bridge.close()

    def _publish_loop(self):
        while not self._stop.wait(0.1):
            if getattr(self, "servo", None) is not None:
                self.servo.tick()
            snapshot = self.can.snapshot()
            if "motor_state" in self._enabled_sensors:
                self.bridge.publish_state(self._motor_state(snapshot))
            if "battery" in self._enabled_sensors and \
                    time.monotonic() - self._last_battery_publish >= 1.0:
                battery = self._battery_state(snapshot)
                if battery is not None:
                    self.bridge.publish_battery(battery)
                    self._last_battery_publish = time.monotonic()
            if "remote_controller" in self._enabled_sensors:
                remote = self._remote_controller_state(snapshot)
                if remote is not None:
                    self.bridge.publish_remote_controller(remote)
            rows, _ = self.can.odometry_window()
            if rows and "odom" in self._enabled_sensors:
                now = time.monotonic()
                stamp_ms, twist = rows[-1]
                interface = build_interface(provides=["vx"], rate_hz=10,
                                            pose_drift="none")
                wheel = snapshot.get("wheel_odometry_raw") or {}
                motion_state = snapshot.get("motion_state") or {}
                sample = build_sample(stamp_ms=stamp_ms,
                    twist=twist, frame="body", pose=None,
                    vendor={"steering_angle_deg": motion_state.get("steering_angle_deg"),
                            **wheel})
                self.bridge.publish_odom({"odom_interface": interface, **sample})
                if now - self._last_odom_summary_publish >= 1.0:
                    summary = self._odom_summary(snapshot, now)
                    self._last_odom_summary = summary
                    self.bridge.publish_odom_summary(summary)
                    self._last_odom_summary_publish = now

    def _odom_track_m(self) -> float | None:
        block = self.config.get(RELATIVE_TOOL) or {}
        value = _as_float(block.get("wheel_track_m"))
        return value if value is not None and value > 0 else None

    def _odom_summary(self, snapshot: dict, now: float) -> dict:
        """Flat, human-readable latest odometry for the canvas KV panel.

        Values are integrated from the same bilateral pulse travel that feeds
        the relative-move controller, so speed, distance and heading describe
        what the card actually trusts. A counter reset or an implausible jump
        restarts distance and heading from zero.
        """
        state = self._odom_summary_state
        raw = snapshot.get("wheel_odometry_raw")
        age = snapshot.get("wheel_odometry_age_ms")
        seq = snapshot.get("wheel_odometry_seq")
        rebases = snapshot.get("wheel_pulse_rebases")
        motion = snapshot.get("motion_state") or {}
        motion_age = snapshot.get("motion_state_age_ms")
        fresh = bool(raw) and age is not None and age <= FEEDBACK_FRESH_MS \
            and seq is not None
        track = self._odom_track_m()
        left_m = right_m = None

        if fresh:
            left_m = float(raw["left_wheel_mm"]) / 1000.0
            right_m = float(raw["right_wheel_mm"]) / 1000.0
            if state["seq"] is None:
                pass  # First sample: only establishes the baseline.
            elif (rebases is not None and rebases != state["rebases"]) \
                    or abs(left_m - state["left_m"]) > ODOM_SUMMARY_JUMP_M \
                    or abs(right_m - state["right_m"]) > ODOM_SUMMARY_JUMP_M:
                state.update(distance_m=0.0, yaw_rad=0.0,
                             rate_m_s=None, yaw_rate_rad_s=None)
            else:
                dt = max(1e-3, now - state["at"])
                dl = left_m - state["left_m"]
                dr = right_m - state["right_m"]
                ds = (dl + dr) / 2.0
                state["distance_m"] += ds
                state["rate_m_s"] = ds / dt
                if track:
                    state["yaw_rad"] += (dr - dl) / track
                    state["yaw_rate_rad_s"] = (dr - dl) / track / dt
            state["left_m"], state["right_m"] = left_m, right_m
            state["seq"], state["at"] = seq, now
            if rebases is not None:
                state["rebases"] = rebases

        speed = None
        if motion_age is not None and motion_age <= FEEDBACK_FRESH_MS \
                and motion.get("linear_velocity_m_s") is not None:
            speed = round(float(motion["linear_velocity_m_s"]), 3)
        steering = None
        if motion_age is not None and motion_age <= FEEDBACK_FRESH_MS \
                and motion.get("steering_angle_deg") is not None:
            steering = round(float(motion["steering_angle_deg"]), 1)
        yaw_rate = state["yaw_rate_rad_s"]
        return {
            "source": snapshot.get("odometry_source"),
            "fresh": fresh,
            "speed_m_s": speed,
            "yaw_rate_deg_s": round(math.degrees(yaw_rate), 1)
            if yaw_rate is not None else None,
            "distance_m": round(state["distance_m"], 3),
            "heading_deg": round(math.degrees(wrap(state["yaw_rad"])), 1)
            if track else None,
            "steering_deg": steering,
            "left_m": round(left_m, 3) if left_m is not None else None,
            "right_m": round(right_m, 3) if right_m is not None else None,
            "resets": state["rebases"],
            "odom_age_ms": age,
        }

    @staticmethod
    def _motor_state(snapshot: dict) -> dict:
        system = snapshot.get("system_state") or {}
        motion = snapshot.get("motion_state") or {}
        system_fresh = snapshot.get("system_state_age_ms") is not None and \
            snapshot["system_state_age_ms"] <= 500
        motion_fresh = snapshot.get("motion_state_age_ms") is not None and \
            snapshot["motion_state_age_ms"] <= 500
        vehicle_states = {0: "normal", 1: "estop", 2: "exception"}
        control_modes = {0: "standby", 1: "can", 3: "rc"}
        error_flags = system.get("error_flags") if system_fresh else None
        out = {
            "connected": snapshot.get("connected", False),
            "vehicle_state": vehicle_states.get(system.get("vehicle_state"), "unknown") if system_fresh else "unknown",
            "control_mode": control_modes.get(system.get("control_mode"), "unknown") if system_fresh else "unknown",
            "error_flags": system.get("error_flags") if system_fresh else None,
            "system_counter": system.get("counter") if system_fresh else None,
            "active_faults": None if error_flags is None else [
                name for name, mask in (("battery_undervoltage_fault", 0x01),
                    ("battery_undervoltage_warning", 0x02), ("remote_lost", 0x04),
                    ("motor_2_communication_fault", 0x10),
                    ("motor_3_communication_fault", 0x20), ("emergency_stop", 0x80))
                if error_flags & mask],
            "linear_velocity_m_s": motion.get("linear_velocity_m_s") if motion_fresh else None,
            "steering_angle_deg": motion.get("steering_angle_deg") if motion_fresh else None,
            "system_state_age_ms": snapshot.get("system_state_age_ms"),
            "motion_state_age_ms": snapshot.get("motion_state_age_ms"),
        }
        for motor_id in (2, 3):
            motor = snapshot.get("motor_state", {}).get(motor_id, {})
            fresh = snapshot.get("motor_state_age_ms", {}).get(motor_id) is not None and \
                snapshot["motor_state_age_ms"][motor_id] <= 500
            fields = ("speed_rpm", "current_a", "position_pulses", "driver_voltage_v",
                      "driver_temperature_c", "motor_temperature_c", "status_flags")
            for field in fields:
                value = motor.get(field)
                out[f"motor_{motor_id}_{field}"] = value if fresh else None
            flags = motor.get("status_flags", 0) if fresh else 0
            faults = []
            for name, mask in (("voltage_low", 0x01), ("motor_overtemperature", 0x02),
                               ("overcurrent", 0x04), ("driver_overtemperature", 0x08),
                               ("sensor_fault", 0x10), ("driver_error", 0x20),
                               ("motor_disabled", 0x40)):
                if flags & mask:
                    faults.append(name)
            out[f"motor_{motor_id}_active_faults"] = faults if fresh else None
            out[f"motor_{motor_id}_state_age_ms"] = snapshot.get("motor_state_age_ms", {}).get(motor_id)
        return out

    @staticmethod
    def _battery_state(snapshot: dict) -> dict | None:
        battery = snapshot.get("battery_state")
        age = snapshot.get("battery_state_age_ms")
        if battery is None or age is None or age > 1500:
            system = snapshot.get("system_state") or {}
            system_age = snapshot.get("system_state_age_ms")
            if system_age is None or system_age > 500:
                return None
            return {"voltage_v": system.get("battery_voltage_v"),
                    "source": "chassis_voltage", "feedback_age_ms": system_age}

        alarms = snapshot.get("battery_alarm") or {}
        alarm_fresh = snapshot.get("battery_alarm_age_ms") is not None and \
            snapshot["battery_alarm_age_ms"] <= 1500
        alarm1 = alarms.get("alarm_status_1", 0)
        alarm2 = alarms.get("alarm_status_2", 0)
        warning1 = alarms.get("warning_status_1", 0)
        warning2 = alarms.get("warning_status_2", 0)
        out = {**battery, "source": "bms", "feedback_age_ms": age,
               "alarm_feedback_age_ms": snapshot.get("battery_alarm_age_ms")}
        for prefix, status1, status2 in (("alarm", alarm1, alarm2),
                                          ("warning", warning1, warning2)):
            out[f"{prefix}_overvoltage"] = bool(status1 & 0x02) if alarm_fresh else None
            out[f"{prefix}_undervoltage"] = bool(status1 & 0x04) if alarm_fresh else None
            out[f"{prefix}_overtemperature"] = bool(status1 & 0x08) if alarm_fresh else None
            out[f"{prefix}_undertemperature"] = bool(status1 & 0x10) if alarm_fresh else None
            out[f"{prefix}_discharge_overcurrent"] = bool(status1 & 0x80) if alarm_fresh else None
            out[f"{prefix}_charge_overcurrent"] = bool(status2 & 0x01) if alarm_fresh else None
        return {key: value for key, value in out.items() if value is not None}

    @staticmethod
    def _remote_controller_state(snapshot: dict) -> dict | None:
        remote = snapshot.get("remote_controller")
        age = snapshot.get("remote_controller_age_ms")
        if remote is None or age is None or age > 500:
            return None
        return {**remote, "feedback_age_ms": age}

    def _on_odom(self, _value):
        return

    def _run_move(self, action_id: str, stop_event: threading.Event,
                  linear: float, angular: float, duration: float) -> None:
        status = "error"
        result = {}
        target_started = False
        try:
            # Serialize target acquisition with stop so a cancellation that
            # arrives before this worker starts cannot be followed by motion.
            with self._motion_lock:
                if stop_event.is_set():
                    status = "cancelled"
                else:
                    self.can.set_target(linear, angular, lease_s=duration)
                    target_started = True
            if status != "cancelled":
                deadline = time.monotonic() + duration
                while not stop_event.is_set():
                    remaining = deadline - time.monotonic()
                    target_state = self.can.target_status()
                    if target_state.get("last_tx_error"):
                        raise RuntimeError("CAN command transmission failed")
                    reason = target_state.get("cancel_reason")
                    if reason and reason != "motion lease expired":
                        raise MotionSafetyCancellation(reason)
                    if remaining <= 0:
                        break
                    if not target_state.get("active") and not reason:
                        raise MotionSafetyCancellation("safety watchdog cancelled motion")
                    stop_event.wait(min(0.02, remaining))
                status = "cancelled" if stop_event.is_set() else "completed"
            if target_started:
                result = self.can.stop_motion()
        except Exception as exc:
            status = "cancelled" if stop_event.is_set() else "error"
            result = {"error": type(exc).__name__}
            if isinstance(exc, MotionSafetyCancellation):
                result["message"] = str(exc)
            if target_started:
                try:
                    self.can.stop_motion()
                except Exception:
                    pass
        finally:
            with self._motion_lock:
                if self._active_move_id == action_id:
                    self._active_move_id = None
                    self._active_move_stop = None
                    self._direct_until = 0.0
        _acp_notify(action_id, status, result)

    # ------------------------------------------------------------------
    # loco_relative_move: closed-loop forward distance + heading change
    # ------------------------------------------------------------------

    def _relative_tool(self):
        schema = {
            "type": "object",
            "required": ["action"],
            "properties": {
                "action": {"type": "string", "enum": ["move", "stop_move"]},
                "x": {"type": "number", "title": "Relative forward coordinate (m)", "default": 0,
                      "description": "Positive forward, negative behind the initial pose."},
                "y": {"type": "number", "title": "Relative left coordinate (m)", "default": 0,
                      "description": "Positive left, negative right, relative to the initial heading."},
                "angle": {"type": "number", "title": "Signed turn (deg)", "default": 0,
                           "description": "Cumulative turn after translation: positive left, negative right."},
            },
            "x-action-params": {
                "move": {"params": ["x", "y", "angle"],
                         "description": "Aim at relative point (x,y), translate along the diagonal, then turn to angle relative to the initial heading."},
                "stop_move": {"params": [],
                              "description": "Cancel the goal and stop immediately; also "
                                             "clears a latched fault once the stop is confirmed."},
            },
            "x-resource": "base",
            "x-completion": {"actions": ["move"],
                             "timeout": RELATIVE_COMPLETION_TIMEOUT_S},
            "x-hooks": {"on_interrupt_motion": {"action": "stop_move"},
                        "on_interrupt_all": {"action": "stop_move"}},
        }
        description = (
            "Closed-loop relative translation and turn for the Bunker "
            "Mini 2.0 tracked base, using left/right track "
            "odometry only. No map, no absolute coordinates, no obstacle avoidance. "
            "Rotates in place to face relative point (x,y), translates straight to it "
            "(rear toward the point and reverse when x is negative), then rotates to "
            "the signed angle relative to the initial heading; re-checks the "
            "position after turning and corrects up to two times. Completes only when "
            "within 2 cm and 5 degrees and the stop is confirmed by fresh feedback. "
            "Stops and latches on stale feedback, odometry jumps, overspeed, CAN "
            "watchdog cancellation, control-mode loss or e-stop. Requires a configured "
            "wheel_track_m. bunker_servo stays paused afterwards.")
        return tool(RELATIVE_TOOL, "actuator", description, schema)

    def _relative_active(self) -> bool:
        worker = self._relative_worker
        return worker is not None and worker.is_alive()

    def _dispatch_relative(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return self._stop_relative(lifecycle=True)
        if action == "stop_move":
            return self._stop_relative()
        if action == "info":
            config = self.config.get(RELATIVE_TOOL) or {}
            return {"state": "moving" if self._relative_active()
                    else "faulted" if self._relative_faulted else "idle",
                    "faulted": self._relative_faulted,
                    "calibrated": config.get("calibrated") is True,
                    "geometry_source": config.get("geometry_source"),
                    "last_result": self._relative_last_result}
        if action != "move":
            raise ValueError(f"unknown {RELATIVE_TOOL} action: {action}")

        # Everything below until the lock runs without producing a CAN target.
        plan = _plan_relative(args)
        if plan["noop"]:
            return {"state": "idle", "noop": True}
        if not self._motion_enabled:
            raise RuntimeError("movement is disabled by BUNKER_MOTION_ENABLED=0")
        if self._relative_faulted:
            return {"error": f"{RELATIVE_TOOL} is faulted; call stop_move to confirm "
                             "the stop and clear the fault before moving again"}
        settings = _relative_settings(self.config)  # fails closed without wheel_track_m
        if not settings["calibrated"] and settings["geometry_source"] is None:
            return {"error": f"{RELATIVE_TOOL} is not calibrated and has no declared geometry source"}
        speed = settings["reverse_speed_m_s"] if plan["x"] < 0 else settings["speed_m_s"]
        yaw_speed = math.radians(settings["yaw_speed_deg_s"])
        minimum_time = plan["distance"] / speed + abs(plan["angle_rad"]) / yaw_speed
        if minimum_time >= settings["max_motion_s"]:
            raise ValueError(f"goal exceeds the {settings['max_motion_s']:g} s motion budget at configured speeds")

        action_id = f"bunker_relative_{uuid4().hex[:12]}"
        stop_event, busy = self._reserve_move(
            action_id, "base is busy: a timed move or relative move is already running",
            refuse_if_faulted=True)
        if stop_event is None:
            return {"error": busy}
        try:
            # Mode negotiation can take up to 2 s. The move is already
            # registered, so a stop arriving now cancels it.
            self.can.request_control_mode(protocol.CONTROL_CAN)
            self.can.validate_target(0.0, 0.0)
            if not self._commit_move(action_id, stop_event):
                return {"state": "cancelled", "reason": "stopped before motion started"}
            response_event = threading.Event()
            with self._response_lock:
                self._response_events[action_id] = response_event
            worker = threading.Thread(target=self._run_relative,
                                      args=(action_id, stop_event, plan, settings,
                                            response_event),
                                      daemon=True, name="bunker-relative-move")
            self._relative_worker = worker
            worker.start()
        except Exception:
            with self._response_lock:
                self._response_events.pop(action_id, None)
            self._release_move(action_id)
            with self._motion_lock:
                if self._relative_worker is not None and not self._relative_worker.is_alive():
                    self._relative_worker = None
            raise
        return {"state": "moving", "action_id": RelativeActionId(action_id),
                "control": "closed_loop",
                 "target": {"x": plan["x"], "y": plan["y"],
                            "angle_deg": plan["angle_deg"]}}

    def _reserve_move(self, action_id: str, busy_message: str,
                      refuse_if_faulted: bool = False):
        """Register a move before any slow negotiation so stop can cancel it.

        Returns (stop_event, None) or (None, error message). While reserved,
        base_drive / loco_relative_move report busy and bunker_servo ignores
        commands; no velocity target is set yet.
        """
        with self._motion_lock:
            if self._active_move_id is not None:
                return None, busy_message
            if refuse_if_faulted and self._relative_faulted:
                return None, f"{RELATIVE_TOOL} is faulted; call stop_move first"
            stop_event = threading.Event()
            self._active_move_id = action_id
            self._active_move_stop = stop_event
            return stop_event, None

    def _commit_move(self, action_id: str, stop_event: threading.Event,
                     duration: float | None = None) -> bool:
        """Take over the base after negotiation; False if stopped meanwhile."""
        with self._motion_lock:
            if stop_event.is_set() or self._active_move_id != action_id:
                if self._active_move_id == action_id:
                    self._active_move_id = None
                    self._active_move_stop = None
                return False
            self.servo.pause_locked()
            self.can.stop_motion()
            if duration is not None:
                self._direct_until = time.monotonic() + duration
            return True

    def _release_move(self, action_id: str) -> None:
        with self._motion_lock:
            if self._active_move_id == action_id:
                self._active_move_id = None
                self._active_move_stop = None
                self._direct_until = 0.0

    def _stop_relative(self, lifecycle: bool = False, confirm: bool = True) -> dict:
        """Stop the base. Any active move (relative or timed) is cancelled."""
        with self._motion_lock:
            self.servo.pause_locked()
            active_id = self._active_move_id
            if self._active_move_stop is not None:
                # The worker re-checks this under the same lock before every
                # set_target, so no velocity can follow this point.
                self._active_move_stop.set()
            self._direct_until = 0.0
            zero = self.can.stop_motion()
            worker = self._relative_worker
        result = {"zero_command_sent": bool(zero.get("zero_command_sent", False))}

        if worker is not None and worker.is_alive() \
                and worker is not threading.current_thread():
            if not lifecycle:
                # Final outcome (cancelled + stop confirmation) arrives via ACP.
                return {**result, "state": "stopping", "action_id": active_id}
            # Join outside _motion_lock: the worker takes it to clear its id.
            worker.join(timeout=RELATIVE_JOIN_TIMEOUT_S)
            if worker.is_alive():
                return {**result, "state": "idle", "warning": "relative worker still exiting"}

        if self._relative_faulted and confirm:
            confirmed = self._confirm_stopped()
            if confirmed:
                self._relative_faulted = False
            result.update(stop_confirmed_by_feedback=confirmed,
                          faulted=self._relative_faulted)
        return {**result, "state": "idle"}

    def _confirm_stopped(self, timeout_s: float = 2.0, *, pulse_rebases=None,
                         wait_for_feedback: bool = False) -> bool:
        """True once fresh track counters stay still for STOP_WINDOW_S.

        Uses raw counters (not the calibrated pose), so it also works after an
        odometry fault. A frozen sequence number never confirms. Cleanup can
        wait for feedback to recover, but must still reject a changed epoch.
        """
        deadline = time.monotonic() + timeout_s
        reference = None  # (t, seq, left, right, pulse_rebases)
        device_stop = getattr(self, "_stop", None)
        while time.monotonic() < deadline:
            if device_stop is not None and device_stop.is_set():
                return False
            snapshot = self.can.snapshot()
            rebases = snapshot.get("wheel_pulse_rebases", 0)
            if pulse_rebases is not None and rebases != pulse_rebases:
                raise OdomReset(rebases, "motor position counter reset during stop confirmation")
            now = time.monotonic()
            raw = snapshot.get("wheel_odometry_raw")
            age = snapshot.get("wheel_odometry_age_ms")
            seq = snapshot.get("wheel_odometry_seq")
            motion = snapshot.get("motion_state") or {}
            motion_age = snapshot.get("motion_state_age_ms")
            moving = motion_age is not None and motion_age <= FEEDBACK_FRESH_MS and \
                abs(motion.get("linear_velocity_m_s") or 0.0) > STOP_LINEAR_TOL_M_S
            fresh = raw and age is not None and age <= FEEDBACK_FRESH_MS and seq is not None
            if not fresh or moving:
                if pulse_rebases is not None and not fresh and not wait_for_feedback:
                    return False
                reference = None
            else:
                left, right = raw["left_wheel_mm"], raw["right_wheel_mm"]
                if reference is None or reference[4] != rebases:
                    reference = (now, seq, left, right, rebases)
                else:
                    d_left, d_right = left - reference[2], right - reference[3]
                    if abs(d_left) > STOP_WHEEL_TOL_MM or abs(d_right) > STOP_WHEEL_TOL_MM \
                            or abs(d_right - d_left) > STOP_DIFF_TOL_MM:
                        reference = (now, seq, left, right, rebases)
                    elif seq != reference[1] and now - reference[0] >= STOP_WINDOW_S \
                            and now - age / 1000.0 > reference[0]:
                        return True
            time.sleep(0.02)
        return False

    def _relative_baseline(self, tracker, stop_event) -> dict:
        deadline = time.monotonic() + RELATIVE_BASELINE_TIMEOUT_S
        while not stop_event.is_set():
            snapshot = self.can.snapshot()
            age = snapshot.get("wheel_odometry_age_ms")
            if snapshot.get("wheel_odometry_raw") and age is not None \
                    and age <= FEEDBACK_FRESH_MS:
                return tracker.update(snapshot, time.monotonic())
            if time.monotonic() >= deadline:
                raise RelativeAbort("feedback_missing",
                                    "no fresh bilateral wheel-odometry feedback")
            stop_event.wait(0.02)
        return None

    def _run_relative(self, action_id: str, stop_event: threading.Event,
                      plan: dict, settings: dict,
                      response_event: threading.Event) -> None:
        status, reason, message = "error", None, ""
        controller = None
        target_started = False
        commanded = False  # any velocity target ever issued by this action
        stop_confirmed = False
        started_at = time.monotonic()
        period = 1.0 / settings["loop_hz"]
        try:
            tracker = BunkerPoseTracker(settings["wheel_track_m"], settings["distance_scale"])
            pose = self._relative_baseline(tracker, stop_event)
            if pose is None:
                raise RelativeAbort("cancelled")
            now = time.monotonic()
            yaw_speed = math.radians(settings["yaw_speed_deg_s"])
            speed = (max(settings["reverse_speed_m_s"], settings["reverse_correction_speed_m_s"])
                     if plan["x"] < 0 else settings["speed_m_s"])
            safety = MotionSafety(speed, yaw_speed, settings["safety"])
            controller = BunkerRelativeController(
                pose, plan["x"], plan["angle_rad"],
                settings["speed_m_s"], settings["min_speed_m_s"],
                yaw_speed, math.radians(settings["min_yaw_speed_deg_s"]), now,
                y=plan["y"],
                reverse_speed=settings["reverse_correction_speed_m_s"],
                reverse_travel_speed=settings["reverse_speed_m_s"],
                position_tolerance=settings["position_tolerance_m"],
                angle_tolerance=math.radians(settings["angle_tolerance_deg"]),
                settle_s=settings["settle_s"], stall_s=settings["stall_s"],
                stop_lead_s=settings["stop_lead_s"],
                max_corrections=settings["max_corrections"],
                deadline=now + settings["max_motion_s"])
            safety.check(pose, now)

            while True:
                # --- closed loop until the controller reports done ---------
                while True:
                    tick = time.monotonic()
                    if stop_event.is_set():
                        raise RelativeAbort("cancelled")
                    if target_started:
                        # Read the watchdog reason BEFORE renewing: set_target
                        # clears _target_cancel_reason.
                        target_state = self.can.target_status()
                        cancel = target_state.get("cancel_reason")
                        if stop_event.is_set():
                            raise RelativeAbort("cancelled")
                        if target_state.get("last_tx_error"):
                            raise RelativeAbort("can_tx_error", "CAN command transmission failed")
                        if cancel:
                            raise RelativeAbort(CAN_CANCEL_REASONS.get(cancel, "can_cancelled"),
                                                cancel)
                        if not target_state.get("active"):
                            raise RelativeAbort("lease_expired", "motion lease expired")
                    now = time.monotonic()
                    pose = tracker.update(self.can.snapshot(), now)
                    safety.check(pose, now)
                    vx, vyaw, done = controller.step(pose, now)
                    if done:
                        break
                    with self._motion_lock:
                        if stop_event.is_set():
                            raise RelativeAbort("cancelled")
                        self.can.set_target(vx, vyaw, lease_s=settings["lease_s"])
                        target_started = True
                        commanded = True
                    stop_event.wait(max(0.0, period - (time.monotonic() - tick)))

                # --- goal reached: stop, confirm, re-measure ---------------
                with self._motion_lock:
                    self.can.stop_motion()
                    target_started = False
                stop_confirmed = self._confirm_stopped(
                    settings["stop_confirm_timeout_s"], pulse_rebases=tracker.pulse_rebases)
                if stop_event.is_set():
                    raise RelativeAbort("cancelled")
                if not stop_confirmed:
                    raise RelativeAbort("stop_unconfirmed",
                                        "could not confirm standstill from fresh feedback")
                now = time.monotonic()
                pose = tracker.update(self.can.snapshot(), now)
                safety.check(pose, now)
                if not controller.reopen(pose, now):
                    status = "completed"
                    break
                stop_confirmed = False
        except RelativeAbort as exc:
            reason, message = exc.reason, str(exc)
        except SafetyViolation as exc:
            reason, message = exc.reason, str(exc)
        except OdomReset as exc:
            reason, message = "odom_reset", str(exc)
            stop_confirmed = False
        except FeedbackMissing as exc:
            reason, message = "feedback_missing", str(exc)
        except FeedbackInvalid as exc:
            reason, message = "feedback_invalid", str(exc)
        except (PositionResidual, ControllerStalled, ControllerError) as exc:
            reason, message = exc.reason, str(exc)
        except (ValueError, RuntimeError) as exc:
            # set_target / validate_target refusals (live chassis state, limits).
            reason, message = _classify_can_error(exc), str(exc)
        except Exception as exc:  # never let the worker die silently
            reason, message = "internal_error", type(exc).__name__

        if status != "completed":
            status = "cancelled" if stop_event.is_set() and reason != "odom_reset" else "error"
            if status == "cancelled":
                reason = None if reason == "cancelled" else reason
            try:
                with self._motion_lock:
                    self.can.stop_motion()
            except Exception:
                pass
            if commanded and not stop_confirmed:
                try:
                    stop_confirmed = self._confirm_stopped(
                        settings["stop_confirm_timeout_s"], pulse_rebases=tracker.pulse_rebases,
                        wait_for_feedback=True)
                except OdomReset as exc:
                    status, reason, message = "error", "odom_reset", str(exc)
                    stop_confirmed = False
                except Exception:
                    stop_confirmed = False

        # Latch only if this action actually drove the base and either hit a
        # safety condition or could not prove it stopped.
        latch = commanded and (
            (status == "error" and reason not in NON_LATCHING_REASONS) or not stop_confirmed)
        result = self._relative_summary(status, reason, message, controller, plan,
                                        settings, stop_confirmed, started_at)
        result["commanded"] = commanded
        with self._motion_lock:
            if latch:
                self._relative_faulted = True
            self._relative_last_result = result
            if self._active_move_id == action_id:
                self._active_move_id = None
                self._active_move_stop = None
        if status != "completed":
            # One line per finished action; no per-tick logging.
            print(f"[{RELATIVE_TOOL}] {action_id} {status} "
                  f"reason={reason or '-'} latched={latch}", flush=True)
        self._await_response_sent(action_id, response_event)
        _acp_notify(action_id, status, result, tool=RELATIVE_TOOL)

    def response_sent(self, action_id: str) -> None:
        """Release the ACP terminal of an action whose MCP reply is now sent."""
        with self._response_lock:
            event = self._response_events.pop(action_id, None)
        if event is not None:
            event.set()

    def _await_response_sent(self, action_id: str,
                             response_event: threading.Event) -> None:
        """Do not let ACP completion overtake the response carrying action_id."""
        if self._response_hook_supported:
            response_event.wait(RELATIVE_RESPONSE_BARRIER_S)
        with self._response_lock:
            self._response_events.pop(action_id, None)

    @staticmethod
    def _relative_summary(status, reason, message, controller, plan, settings,
                          stop_confirmed, started_at) -> dict:
        """Compact ACP result (Agent Core truncates large payloads)."""
        result = {
            "state": status,
            "phase": None,
            "position_error_m": None,
            "angle_error_deg": None,
            "iterations": 0,
            "target": {"x": plan["x"], "y": plan["y"],
                       "yaw_deg": math.degrees(plan["angle_rad"])},
            "stop_confirmed_by_feedback": bool(stop_confirmed),
            "odom_source": "wheel_odometry",
            "calibrated": settings["calibrated"],
            "wheel_track_m": settings["wheel_track_m"],
            "distance_scale": settings["distance_scale"],
            "elapsed_s": round(time.monotonic() - started_at, 2),
        }
        if settings["geometry_source"] is not None:
            result["geometry_source"] = settings["geometry_source"]
        if controller is not None:
            error = controller.error
            result["phase"] = error.get("phase")
            result["position_error_m"] = round(error["position_error_m"], 3)
            result["angle_error_deg"] = round(abs(error["angle_error_deg"]), 2)
            result["iterations"] = controller.corrections
        if reason:
            result["safety_reason"] = reason
        if message and status == "error":
            result["message"] = message[:120]
        return result

    def get_tools(self):
        max_linear = float(self.config.get("max_linear_m_s", 1.0))
        max_yaw_deg_s = float(self.config.get("max_angular_deg_s", 60.0))
        schema = {
            "type": "object",
            "properties": {
                "action": {"type": "string", "enum": ["move"]},
                "vx": {"type": "number", "minimum": -max_linear, "maximum": max_linear,
                       "default": 0,
                       "description": "Forward velocity in m/s"},
                "vyaw": {"type": "number", "minimum": -max_yaw_deg_s,
                         "maximum": max_yaw_deg_s,
                         "default": 0,
                         "description": "Yaw velocity in degrees/s"},
                "duration_s": {"type": "number", "minimum": MOVE_MIN_DURATION_S,
                               "maximum": MOVE_MAX_DURATION_S,
                               "description": "Move duration in seconds"},
            },
            "required": ["action"],
            "x-action-params": {
                "move": {"params": ["vx", "vyaw", "duration_s"], "description": "Move for a bounded duration; vx is m/s and vyaw is degrees/s"},
            },
            "x-completion": {
                "actions": ["move"],
                "timeout": MOVE_COMPLETION_TIMEOUT_S,
            },
            "x-resource": "base",
        }
        odom_topics = [
            {"topic": self.bridge._odom_topic, "format": "state/odom",
             "desc": "motus.odom/1 stream for navigation consumers"},
            {"topic": self.bridge._odom_summary_topic, "format": "data/json",
             "desc": "Latest speed, heading, distance and feedback age for the monitor panel"},
        ]
        return [
            tool("motor_state", "sensor", "Bunker Mini chassis feedback, motor telemetry and faults",
                 topic_out=[{"topic": self.bridge._state_topic, "format": "data/json"}]),
            tool("battery", "sensor", "Bunker Mini BMS state, voltage, current, temperature and alarms",
                 topic_out=[{"topic": self.bridge._battery_topic, "format": "data/json"}]),
            tool("remote_controller", "sensor", "Bunker Mini remote switches and stick positions",
                 topic_out=[{"topic": self.bridge._remote_controller_topic, "format": "data/json"}]),
            tool("odom", "sensor", "Measured Bunker Mini odometry",
                 topic_out=odom_topics),
            tool("base_drive", "actuator", "Guarded Bunker Mini base movement", schema),
            self._relative_tool(),
            self.servo.get_tool(),
        ]

    def dispatch(self, action, args):
        tool_name = args.get("_tool_name", "base_drive")
        if tool_name == RELATIVE_TOOL:
            return self._dispatch_relative(action, args)
        if tool_name == "bunker_servo":
            return self.servo.dispatch(action, args)
        if tool_name in ("motor_state", "battery", "remote_controller", "odom"):
            if action == "start":
                self._enabled_sensors.add(tool_name)
                return {"state": "running"}
            if action == "stop":
                self._enabled_sensors.discard(tool_name)
                return {"state": "idle"}
            if action == "info":
                result = {"state": "running" if tool_name in self._enabled_sensors else "idle"}
                if tool_name == "motor_state":
                    result["data"] = self._motor_state(self.can.snapshot())
                elif tool_name == "battery":
                    result["data"] = self._battery_state(self.can.snapshot())
                elif tool_name == "remote_controller":
                    result["data"] = self._remote_controller_state(self.can.snapshot())
                else:
                    result["odom_interface"] = build_interface(
                        provides=["vx"], rate_hz=10, pose_drift="none")
                    result["summary"] = self._last_odom_summary
                return result
        if tool_name == "base_drive" and action == "start":
            return {"state": "ready"}
        if tool_name == "base_drive" and action == "stop":
            with self._motion_lock:
                self.servo.pause_locked()
                if self._active_move_stop is not None:
                    self._active_move_stop.set()
                self._direct_until = 0.0
                result = self.can.stop_motion()
                return {**result, "state": "idle"}
        if action == "info" and tool_name == "base_drive":
            return {"state": self.can.snapshot(),
                    "odom_interface": build_interface(provides=["vx"],
                        rate_hz=10, pose_drift="none")}
        if tool_name == "base_drive" and action == "move":
            if not self._motion_enabled:
                raise RuntimeError("movement is disabled by BUNKER_MOTION_ENABLED=0")
            duration = _validate_move_duration(args.get("duration_s"))
            max_linear = float(self.config.get("max_linear_m_s", 1.0))
            linear = BunkerCAN._limit(args.get("vx", 0.0), max_linear, "linear")
            vyaw = args.get("vyaw", 0.0)
            if isinstance(vyaw, bool) or not isinstance(vyaw, (int, float)) or not math.isfinite(vyaw):
                raise ValueError("vyaw must be a finite number in degrees/s")
            max_yaw_rad_s = math.radians(
                float(self.config.get("max_angular_deg_s", 60.0)))
            angular = BunkerCAN._limit(
                math.radians(float(vyaw)), max_yaw_rad_s, "angular")
            action_id = f"bunker_move_{uuid4().hex[:12]}"
            stop_event, busy = self._reserve_move(action_id, "a timed base move is already running")
            if stop_event is None:
                return {"error": busy}
            try:
                # Registered before the (up to 2 s) mode negotiation so a stop
                # arriving meanwhile cancels this move.
                self.can.request_control_mode(protocol.CONTROL_CAN)
                # Recheck live chassis state and configured bounds immediately
                # before the target is registered, after mode negotiation.
                linear, angular = self.can.validate_target(linear, angular)
                if not self._commit_move(action_id, stop_event, duration):
                    return {"state": "cancelled", "reason": "stopped before motion started"}
                worker = threading.Thread(
                    target=self._run_move,
                    args=(action_id, stop_event, linear, angular, duration),
                    daemon=True, name="bunker-timed-move")
                worker.start()
            except Exception:
                self._release_move(action_id)
                raise
            return {"state": "running", "action_id": action_id,
                    "duration_s": duration, "vyaw_deg_s": float(vyaw)}
        raise ValueError(f"unknown base_drive action: {action}")

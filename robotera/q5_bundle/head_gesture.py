"""RobotEra Q5 semantic head gesture card (nod, shake, reset).

Builds smooth quintic-interpolated neck trajectories on top of the shared
BodyCommandRouter (/wr1_controller/commands), with full-trajectory URDF limit
pre-checks, lightweight READY->ACTIVE activation (following leg_control so
head gestures work standalone without moving the arms), runtime safety
monitoring, amplitude-scaled feedback settling, and ACP notifications.
"""

from __future__ import annotations

import math
import threading
import time
import uuid

from body_command import get_router as _get_body_router
from control_contract import q5_active_status, q5_is_control_ready
from joint_limits import JOINT_LIMITS, limits_for
from q5_acp import notify as _acp_notify

try:
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    _HAS_ROS2 = True
except Exception:
    Node = None
    Trigger = None
    _HAS_ROS2 = False

CARD = "head_gesture"
TYPE = "actuator"
HEAD_JOINTS = ("neck_yaw_joint", "neck_pitch_joint")
DESC = (
    "Q5 semantic head gestures: nod, shake, reset, and cancel; "
    "smoothly interpolated within 2-DOF neck limits with joint feedback verification."
)

SPEED_RADPS = {
    "slow": 0.25,
    "normal": 0.45,
    "fast": 0.75,
}
# Hardware-verified limits on RobotEra Q5 (10.100.128.225) with config.yaml
# defaults (max_step_rad=0.075 @ 20 Hz, settle_tolerance_rad=0.04, settle_timeout_s=1.0):
# - nod(cycles=2, 25 deg, fast) and shake(cycles=2, 15 deg, fast) settle cleanly.
# - shake at 20 deg exceeded settle_tolerance_rad=0.04 and tripped SETTLE_TIMEOUT;
#   raising _SHAKE_MAX_DEG requires re-measuring and raising settle_timeout_s/tolerance.
_NOD_MAX_DEG = 25.0
_SHAKE_MAX_DEG = 15.0
_MIN_AMP_DEG = 3.0
_QUINTIC_PEAK_SLOPE = 1.875
_MIN_SCALED_TOL_RAD = 0.015
_SCALED_TOL_RATIO = 0.30


def _failure(code: str, message: str, **details) -> dict:
    return {"ok": False, "code": code, "message": message, "details": details}


def _finite_number(value, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field} must be a number")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{field} must be finite")
    return out


def _quintic(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def _effective_settle_tol(base_tol_rad: float, segment_delta_rad: float) -> float:
    """Scale settle tolerance for small amplitudes so 3 deg moves must actually travel."""
    if segment_delta_rad > 1e-6:
        return min(base_tol_rad, max(_MIN_SCALED_TOL_RAD, _SCALED_TOL_RATIO * segment_delta_rad))
    return base_tol_rad


def _segment_timing(max_delta_rad: float, speed_radps: float,
                    max_step_rad: float, rate_hz: float) -> tuple[int, float]:
    """Compute (steps, dt_s) obeying both publish_rate_hz and max_step_rad ceilings."""
    if max_delta_rad > 1e-6:
        min_duration = (_QUINTIC_PEAK_SLOPE * max_delta_rad) / (max_step_rad * rate_hz)
        raw_duration = max(0.15, max_delta_rad / speed_radps, min_duration)
    else:
        raw_duration = 0.10
    steps = max(int(math.ceil(raw_duration * rate_hz)), 1)
    dt = max(raw_duration / steps, 1.0 / rate_hz)
    return steps, dt


def _validate_pose(pose: dict[str, float], margin_rad: float = 0.0) -> list[str]:
    violations = []
    for joint, target in pose.items():
        lim = JOINT_LIMITS.get(joint)
        if lim is None:
            violations.append(f"{joint}: missing URDF limit")
            continue
        lo, hi = lim[0] + margin_rad, lim[1] - margin_rad
        if target < lo - 1e-6 or target > hi + 1e-6:
            violations.append(
                f"{joint}: {math.degrees(target):.1f}deg outside "
                f"[{math.degrees(lo):.1f}, {math.degrees(hi):.1f}]deg"
            )
    return violations


def _build_frames(action: str, current: dict[str, float], cycles: int,
                  amplitude_deg: float) -> list[tuple[dict[str, float], bool]]:
    """Return [(target_pose_rad, verify_feedback), ...] anchored at current pose.

    To keep multi-cycle gestures smooth while still proving physical motion,
    only the first cycle's peak frame(s) and the final return-to-origin frame
    request settle verification (nod: 2 verified points, shake: 3, reset: 1).
    """
    yaw0 = float(current["neck_yaw_joint"])
    pitch0 = float(current["neck_pitch_joint"])
    amp_rad = math.radians(amplitude_deg)

    if action == "reset":
        return [({"neck_yaw_joint": 0.0, "neck_pitch_joint": 0.0}, True)]

    frames: list[tuple[dict[str, float], bool]] = []
    if action == "nod":
        # Verified on Q5 hardware: neck_pitch_joint positive pitches DOWN (+40.1 deg),
        # negative pitches UP (-14.9 deg).
        down = {"neck_yaw_joint": yaw0, "neck_pitch_joint": pitch0 + amp_rad}
        origin = {"neck_yaw_joint": yaw0, "neck_pitch_joint": pitch0}
        for i in range(cycles):
            frames.append((down, i == 0))
            frames.append((origin, i == cycles - 1))
        return frames

    if action == "shake":
        left = {"neck_yaw_joint": yaw0 + amp_rad, "neck_pitch_joint": pitch0}
        right = {"neck_yaw_joint": yaw0 - amp_rad, "neck_pitch_joint": pitch0}
        origin = {"neck_yaw_joint": yaw0, "neck_pitch_joint": pitch0}
        for i in range(cycles):
            frames.append((left, i == 0))
            frames.append((right, i == 0))
        frames.append((origin, True))
        return frames

    raise ValueError(f"unsupported gesture: {action}")


class Plugin:
    """Guarded semantic head-gesture actuator sharing Q5's BodyCommandRouter."""

    def __init__(self, plugin_config: dict, namespace: str, executor, client):
        del namespace
        self._client = client
        self._router = _get_body_router(client, executor)
        self._node = None
        self._activate_client = None
        if _HAS_ROS2 and executor is not None:
            try:
                self._node = Node(f"q5_{CARD}")
                executor.add_node(self._node)
            except Exception:
                self._node = None

        self._max_step = float(plugin_config.get("max_step_rad", 0.075))
        self._rate = float(plugin_config.get("publish_rate_hz", 20.0))
        self._hold_repetitions = int(plugin_config.get("hold_repetitions", 3))
        self._limit_margin = float(plugin_config.get("limit_margin_rad", 0.01))
        self._settle_tol = float(plugin_config.get("settle_tolerance_rad", 0.04))
        self._settle_timeout = float(plugin_config.get("settle_timeout_s", 1.0))
        if min(self._max_step, self._rate, self._settle_tol, self._settle_timeout) <= 0:
            raise ValueError("head_gesture limits, rate, and settle parameters must be positive")
        if self._hold_repetitions < 1 or self._limit_margin < 0:
            raise ValueError("head_gesture hold_repetitions >= 1 and limit_margin_rad >= 0 required")

        self._lock = threading.Lock()
        self._activating = False
        self._stop_event: threading.Event | None = None
        self._motion_thread: threading.Thread | None = None
        self._status: dict = {"state": "idle", "gesture": None, "updated_at_ms": int(time.time() * 1000)}

    def get_tool(self) -> dict:
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": DESC,
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "nod", "shake", "reset", "cancel", "info"],
                        "oneOf": [
                            {"const": "start", "title": "Check connection"},
                            {"const": "nod", "title": "Nod"},
                            {"const": "shake", "title": "Shake head"},
                            {"const": "reset", "title": "Reset"},
                            {"const": "cancel", "title": "Cancel and hold"},
                            {"const": "info", "title": "View status"},
                        ],
                    },
                    "cycles": {
                        "type": "integer",
                        "title": "Cycles",
                        "minimum": 1,
                        "maximum": 5,
                        "default": 2,
                        "description": "Number of nod or shake cycles, from 1 to 5; defaults to 2.",
                    },
                    "nod_amplitude_deg": {
                        "type": "number",
                        "title": "Nod amplitude (deg)",
                        "minimum": _MIN_AMP_DEG,
                        "maximum": _NOD_MAX_DEG,
                        "multipleOf": 0.5,
                        "default": 10.0,
                        "description": "Downward nod amplitude in degrees, from 3 to 25; defaults to 10.",
                    },
                    "shake_amplitude_deg": {
                        "type": "number",
                        "title": "Shake amplitude (deg)",
                        "minimum": _MIN_AMP_DEG,
                        "maximum": _SHAKE_MAX_DEG,
                        "multipleOf": 0.5,
                        "default": 10.0,
                        "description": "Symmetric left/right shake amplitude in degrees, from 3 to 15; defaults to 10.",
                    },
                    "speed": {
                        "type": "string",
                        "title": "Speed",
                        "enum": list(SPEED_RADPS),
                        "oneOf": [
                            {"const": "slow", "title": "Slow"},
                            {"const": "normal", "title": "Normal"},
                            {"const": "fast", "title": "Fast"},
                        ],
                        "default": "normal",
                        "description": "Gesture speed preset: slow, normal, or fast; defaults to normal.",
                    },
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "Check ROS connectivity and safety conditions."},
                    "nod": {"params": ["cycles", "nod_amplitude_deg", "speed"],
                            "description": "Nod downward from the current pose and return to the initial pose (3-25 deg)."},
                    "shake": {"params": ["cycles", "shake_amplitude_deg", "speed"],
                              "description": "Shake left and right symmetrically around the current yaw and return (3-15 deg)."},
                    "reset": {"params": ["speed"], "description": "Smoothly return both neck yaw and pitch to 0 rad."},
                    "cancel": {"params": [], "description": "Cancel the active head gesture and hold the current position."},
                    "info": {"params": [], "description": "View the current motion status, safety conditions, and joint limits."},
                },
                "x-completion": {
                    "actions": ["nod", "shake", "reset"],
                    "timeout": 40,
                },
                "x-resource": "head",
            },
        }

    def _safety(self) -> dict:
        q5_fsm = q5_active_status(self._client)
        status = self._router.status()
        status.update({
            "control_mode": "semantic_head_gesture",
            "command_message": "xbot_common_interfaces/msg/HybridJointCommand",
            "lifecycle_state": self._client.get_lifecycle_state(),
            "joint_state_fresh": bool(self._client.snapshot().get("fresh", False)),
            "q5_fsm": q5_fsm,
            "control_active": bool(q5_fsm.get("fresh") and q5_fsm.get("state") == 4),
            "joints": list(HEAD_JOINTS),
            "limits": limits_for(HEAD_JOINTS),
        })
        return status

    @staticmethod
    def _wait_future(future, timeout_s: float):
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        return future.result() if future.done() else None

    def _ensure_active(self) -> dict | None:
        """Bring Q5 from READY(3) to ACTIVE(4) via /activate_service without moving arms."""
        fsm = q5_active_status(self._client)
        if fsm.get("fresh") and fsm.get("state") == 4:
            return None
        if self._activate_client is None and self._node is not None and Trigger is not None:
            self._activate_client = self._node.create_client(Trigger, "/activate_service")
        if self._activate_client is None or not self._activate_client.wait_for_service(timeout_sec=5.0):
            return _failure(
                "Q5_FSM_NOT_ACTIVE",
                "Q5 must be ACTIVE (or /activate_service available from READY) before head gesture",
                q5_fsm=fsm,
            )
        req = Trigger.Request() if Trigger is not None else None
        response = self._wait_future(self._activate_client.call_async(req), 15.0)
        if response is None or not getattr(response, "success", False):
            return _failure(
                "ACTIVATE_FAILED",
                "Q5 /activate_service did not confirm activation",
                activation_message=getattr(response, "message", "timeout") if response else "timeout",
                q5_fsm=fsm,
            )
        for _ in range(20):
            fsm = q5_active_status(self._client)
            if fsm.get("fresh") and fsm.get("state") == 4 and self._client.snapshot().get("fresh", False):
                return None
            time.sleep(0.25)
        return _failure("ACTIVATE_TIMEOUT", "Q5 did not reach ACTIVE with fresh /joint_states", q5_fsm=fsm)

    def _read_neck_pose(self, require_active: bool) -> tuple[dict[str, float] | None, dict | None]:
        lifecycle_state = self._client.get_lifecycle_state()
        if lifecycle_state != "active":
            return None, _failure("LIFECYCLE_NOT_ACTIVE", "Q5 motion_manager must be active",
                                  lifecycle_state=lifecycle_state)
        snap = self._client.snapshot()
        if not snap.get("fresh"):
            code = "JOINT_STATE_STALE" if require_active else "JOINT_STATE_UNAVAILABLE"
            return None, _failure(code, "Q5 /joint_states is not fresh")
        if require_active:
            q5_fsm = q5_active_status(self._client)
            if not (q5_fsm.get("fresh") and q5_fsm.get("state") == 4):
                return None, _failure("Q5_FSM_NOT_READY", "Q5 /xbot_state left ACTIVE during head gesture",
                                      q5_fsm=q5_fsm)
        else:
            ready, q5_fsm = q5_is_control_ready(self._client)
            if not ready:
                return None, _failure("Q5_FSM_NOT_READY", "Q5 /xbot_state must be fresh and READY or ACTIVE",
                                      q5_fsm=q5_fsm)
        joints = snap.get("joints", {})
        missing = [j for j in HEAD_JOINTS if j not in joints]
        if missing:
            return None, _failure("HEAD_MODEL_MISMATCH", "Neck joints missing from /joint_states", missing=missing)
        return {j: float(joints[j]) for j in HEAD_JOINTS}, None

    def _preflight_pose(self) -> tuple[dict[str, float] | None, dict | None]:
        """Pure read-only preflight check; never invokes services or moves hardware."""
        status = self._safety()
        if not status["ros_publisher_available"]:
            return None, _failure("ROS_UNAVAILABLE", "Q5 body command publisher is unavailable", status=status)
        current, err = self._read_neck_pose(require_active=False)
        if err is not None:
            return None, {**err, "details": {**err.get("details", {}), "status": status}}
        return current, None

    def _hold_pose(self, pose: dict[str, float], stop_event: threading.Event | None = None) -> bool:
        ok = False
        for idx in range(self._hold_repetitions):
            if stop_event is not None and stop_event.is_set():
                break
            ok = bool(self._router.publish(pose)) or ok
            if idx + 1 < self._hold_repetitions:
                if stop_event is not None:
                    if stop_event.wait(1.0 / self._rate):
                        break
                else:
                    time.sleep(1.0 / self._rate)
        return ok

    def _hold_if_safe(self, pose: dict[str, float] | None) -> bool:
        current, err = self._read_neck_pose(require_active=True)
        if err is not None or current is None:
            return False
        return self._hold_pose(pose if pose is not None else current)

    def _wait_settled(self, target: dict[str, float], stop_event: threading.Event,
                      segment_delta_rad: float) -> dict | None:
        tol = _effective_settle_tol(self._settle_tol, segment_delta_rad)
        deadline = time.monotonic() + self._settle_timeout
        period = 1.0 / self._rate
        while True:
            if stop_event.is_set():
                return None
            current, err = self._read_neck_pose(require_active=True)
            if err is not None:
                return err
            max_err = max(abs(current[j] - target[j]) for j in HEAD_JOINTS)
            if max_err <= tol:
                return None
            if time.monotonic() >= deadline:
                return _failure(
                    "SETTLE_TIMEOUT",
                    "Neck joints did not reach target within tolerance",
                    max_error_rad=round(max_err, 4),
                    tolerance_rad=round(tol, 4),
                )
            if not self._router.publish(target):
                return _failure("PUBLISH_FAILED", "Failed to publish neck hold command")
            stop_event.wait(period)

    def _run_move(self, stop_event: threading.Event, start_pose: dict[str, float],
                  frames: list[tuple[dict[str, float], bool]], speed_radps: float,
                  gesture: str, action_id: str) -> None:
        error: dict | None = None
        verified_points = 0
        previous = dict(start_pose)
        last_cmd: dict[str, float] | None = None
        try:
            for target, verify in frames:
                if stop_event.is_set():
                    break
                max_delta = max(abs(target[j] - previous[j]) for j in HEAD_JOINTS)
                steps, dt = _segment_timing(max_delta, speed_radps, self._max_step, self._rate)
                for step in range(1, steps + 1):
                    if stop_event.is_set():
                        break
                    _, err = self._read_neck_pose(require_active=True)
                    if err is not None:
                        error = err
                        break
                    blend = _quintic(step / steps)
                    cmd = {j: previous[j] + (target[j] - previous[j]) * blend for j in HEAD_JOINTS}
                    if not self._router.publish(cmd):
                        error = _failure("PUBLISH_FAILED", "Failed to publish head gesture command")
                        break
                    last_cmd = cmd
                    stop_event.wait(dt)
                if error is not None or stop_event.is_set():
                    break
                if not self._hold_pose(target, stop_event):
                    if stop_event.is_set():
                        break
                    error = _failure("PUBLISH_FAILED", "Failed to hold head gesture target")
                    break
                last_cmd = dict(target)
                if verify:
                    settle_err = self._wait_settled(target, stop_event, max_delta)
                    if settle_err is not None:
                        error = settle_err
                        break
                    if not stop_event.is_set():
                        verified_points += 1
                previous = dict(target)
        except Exception as exc:
            error = _failure("UNEXPECTED_ERROR", f"{type(exc).__name__}: {exc}")
        finally:
            if stop_event.is_set():
                # Hold the last commanded pose (not lagging feedback) to avoid a small
                # reverse twitch on cancel, and only when the robot is still controllable.
                self._hold_if_safe(last_cmd)
            self._router.release(CARD)

            if error is not None:
                final_state, acp_status = "error", "error"
                payload = {"gesture": gesture, "error": error}
            elif stop_event.is_set():
                final_state, acp_status = "cancelled", "cancelled"
                payload = {"gesture": gesture, "verified_points": verified_points}
            else:
                final_state, acp_status = "idle", "completed"
                payload = {"gesture": gesture, "feedback_verified": True, "verified_points": verified_points}

            with self._lock:
                self._status = {
                    "state": final_state,
                    "gesture": gesture,
                    "error": error,
                    "updated_at_ms": int(time.time() * 1000),
                }
                if self._stop_event is stop_event:
                    self._stop_event = None
                    self._motion_thread = None

            _acp_notify(action_id, acp_status, payload, CARD)

    def _signal_stop(self) -> None:
        """Signal any active motion worker to stop without blocking the caller."""
        with self._lock:
            event = self._stop_event
        if event is not None:
            event.set()

    def start(self) -> dict:
        return {"state": "ready" if self._router.status()["ros_publisher_available"] else "unavailable"}

    def stop(self) -> dict:
        self._signal_stop()
        return {"state": "idle"}

    def _parse_params(self, action: str, args: dict):
        speed_name = args.get("speed", "normal")
        if not isinstance(speed_name, str) or speed_name not in SPEED_RADPS:
            return _failure("INVALID_ARGUMENT", f"speed must be one of {list(SPEED_RADPS)}")
        if action == "reset":
            return 1, 0.0, speed_name, SPEED_RADPS[speed_name]

        raw_cycles = args.get("cycles", 2)
        if isinstance(raw_cycles, bool) or not isinstance(raw_cycles, int) or not 1 <= raw_cycles <= 5:
            return _failure("INVALID_ARGUMENT", "cycles must be an integer in [1, 5]")

        amp_field = "nod_amplitude_deg" if action == "nod" else "shake_amplitude_deg"
        try:
            amp = _finite_number(args.get(amp_field, 10.0), amp_field)
        except ValueError as exc:
            return _failure("INVALID_ARGUMENT", str(exc))
        max_amp = _NOD_MAX_DEG if action == "nod" else _SHAKE_MAX_DEG
        if not _MIN_AMP_DEG <= amp <= max_amp:
            return _failure(
                "INVALID_ARGUMENT",
                f"{amp_field} must be in [{_MIN_AMP_DEG}, {max_amp}]",
                min_deg=_MIN_AMP_DEG,
                max_deg=max_amp,
            )
        return raw_cycles, amp, speed_name, SPEED_RADPS[speed_name]

    def _validate_frames(self, action: str, current: dict[str, float],
                         cycles: int, amp_deg: float):
        frames = _build_frames(action, current, cycles, amp_deg)
        for target, _ in frames:
            violations = _validate_pose(target, self._limit_margin)
            if violations:
                return None, _failure(
                    "LIMIT_EXCEEDED",
                    "Trajectory exceeds Q5 neck URDF safety limits from current pose",
                    gesture=action,
                    violations=violations,
                )
        return frames, None

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {**self.start(), "safety": self._safety()}
        if action == "info":
            with self._lock:
                status = dict(self._status)
            return {"ok": True, "state": status["state"], "status": status, "safety": self._safety()}
        if action == "stop":
            return self.stop()
        if action == "cancel":
            self._signal_stop()
            return {"ok": True, "state": "idle"}
        if action not in ("nod", "shake", "reset"):
            return None

        # 1. Pure parameter and read-only trajectory limit checks BEFORE any service or lease side-effect.
        parsed = self._parse_params(action, args)
        if isinstance(parsed, dict):
            return parsed
        cycles, amp_deg, speed_name, speed_radps = parsed

        current, err = self._preflight_pose()
        if err is not None:
            return err

        frames, limit_err = self._validate_frames(action, current, cycles, amp_deg)
        if limit_err is not None:
            return limit_err

        # 2. Check motion concurrency and acquire shared body command lease.
        with self._lock:
            if self._activating or (self._motion_thread is not None and self._motion_thread.is_alive()):
                return _failure(
                    "MOTION_IN_PROGRESS",
                    "A head gesture is already active; call cancel before starting another",
                )
            if not self._router.acquire(CARD):
                return _failure(
                    "COMMAND_IN_PROGRESS",
                    "Another Q5 body card currently owns the command publisher",
                    status=self._router.status(),
                )
            self._activating = True

        # 3. Lightweight READY->ACTIVE transition outside self._lock (no arm motion).
        try:
            activate_err = self._ensure_active()
            if activate_err is not None:
                self._router.release(CARD)
                return activate_err
            # Re-read fresh ACTIVE joint pose and re-verify limits in case activation shifted joints slightly.
            current, err = self._read_neck_pose(require_active=True)
            if err is not None:
                self._router.release(CARD)
                return err
            frames, limit_err = self._validate_frames(action, current, cycles, amp_deg)
            if limit_err is not None:
                self._router.release(CARD)
                return limit_err

            action_id = f"{CARD}_{action}_{uuid.uuid4().hex[:12]}"
            stop_event = threading.Event()
            with self._lock:
                self._activating = False
                self._stop_event = stop_event
                self._status = {
                    "state": "running",
                    "gesture": action,
                    "cycles": cycles,
                    "amplitude_deg": amp_deg,
                    "speed": speed_name,
                    "action_id": action_id,
                    "updated_at_ms": int(time.time() * 1000),
                }
                self._motion_thread = threading.Thread(
                    target=self._run_move,
                    args=(stop_event, current, frames, speed_radps, action, action_id),
                    daemon=True,
                    name=f"q5_{CARD}",
                )
                self._motion_thread.start()
        except Exception:
            self._router.release(CARD)
            raise
        finally:
            with self._lock:
                if self._activating:
                    self._activating = False

        return {
            "ok": True,
            "state": "running",
            "gesture": action,
            "cycles": cycles,
            "amplitude_deg": amp_deg,
            "speed": speed_name,
            "action_id": action_id,
        }


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)

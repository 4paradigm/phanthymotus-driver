"""Right-arm Panther pick task: IK planning, timed streaming, grasp state, history.

The task layer owns user intent and task-level evaluation.  It reuses:

* ``RightArmModel`` for URDF FK/IK and the OmniPicker TCP in ``base_link``;
* ``ArmServoPlugin.start_local/submit_local`` for controller ownership, joint
  limits, watchdog, 50 Hz limiting and the REAL forward-position publisher;
* ``PantherEefGraspPlugin`` for calibrated width planning, gripper commands and
  finger-position holding checks.

No simulator is involved.  ``dry_run=true`` computes and returns plans but never
starts the live arm stream, never publishes a gripper command and never claims
a completed physical grasp.  Real execution is enabled by the explicit
``mode`` action with ``dry_run=false`` and ``confirm="LIVE"``.
"""

from __future__ import annotations

import math
import threading
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from right_arm_model import BASE_LINK, RightArmModel
from teleop_kinematics import DEFAULT_URDF_PATH, _rot_error_vec, quat_xyzw_to_rot

MOTION_ACTIONS = (
    "preview",
    "pregrasp",
    "open",
    "approach",
    "grasp",
    "hold",
    "check_grasp",
    "lift",
    "place",
    "release",
    "undo",
    "home",
    "recover",
    "pick",
)

INFO_ACTIONS = ("status", "info", "help")

CLASSIFICATIONS = ("COMPLETED", "PARTIAL", "STALLED", "FAULT", "STOPPED")


class TaskError(RuntimeError):
    """A task-level error with a stable code and optional diagnostic fields."""

    def __init__(self, code: str, message: str, **extra):
        super().__init__(message)
        self.code = str(code)
        self.extra = extra


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TaskError("invalid_argument", f"{name} must be a number, got {value!r}")
    number = float(value)
    if not math.isfinite(number):
        raise TaskError("invalid_argument", f"{name} must be finite")
    return number


def _finite_vector(value: Any, name: str, length: int) -> list[float]:
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise TaskError("invalid_argument", f"{name} must contain exactly {length} numbers")
    return [_finite(item, f"{name}[{index}]") for index, item in enumerate(value)]


def _unit_quat(value: Any, name: str = "orientation_xyzw") -> list[float]:
    q = _finite_vector(value, name, 4)
    norm = math.sqrt(sum(v * v for v in q))
    if norm < 1e-9:
        raise TaskError("invalid_argument", f"{name} must be a non-zero quaternion")
    return [v / norm for v in q]


def _quat_from_config(raw: Any, name: str) -> list[float]:
    return _unit_quat(raw, name)


def quat_slerp(q0: list[float] | np.ndarray, q1: list[float] | np.ndarray, fraction: float) -> list[float]:
    """Shortest-arc normalized quaternion interpolation (xyzw)."""
    a = np.asarray(q0, dtype=np.float64)
    b = np.asarray(q1, dtype=np.float64)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    dot = float(np.dot(a, b))
    if dot < 0.0:
        b = -b
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    fraction = min(1.0, max(0.0, float(fraction)))
    if dot > 0.9995:
        out = a + fraction * (b - a)
    else:
        theta = math.acos(dot)
        sin_theta = math.sin(theta)
        out = (
            math.sin((1.0 - fraction) * theta) / sin_theta * a
            + math.sin(fraction * theta) / sin_theta * b
        )
    out = out / np.linalg.norm(out)
    return [float(v) for v in out]


def interpolate_pose(pose_a: list[float], pose_b: list[float], fraction: float) -> list[float]:
    if len(pose_a) != 7 or len(pose_b) != 7:
        raise ValueError("poses must be [x, y, z, qx, qy, qz, qw]")
    f = min(1.0, max(0.0, float(fraction)))
    return [
        float(pose_a[0] + (pose_b[0] - pose_a[0]) * f),
        float(pose_a[1] + (pose_b[1] - pose_a[1]) * f),
        float(pose_a[2] + (pose_b[2] - pose_a[2]) * f),
        *quat_slerp(pose_a[3:7], pose_b[3:7], f),
    ]


def smoothstep(fraction: float) -> float:
    """C2 quintic time profile; derivative is zero at both ends."""
    u = min(1.0, max(0.0, float(fraction)))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def _interpolate_polyline(points: list[np.ndarray], distances: list[float], target: float) -> list[float]:
    if target <= 0.0:
        return [float(v) for v in points[0]]
    if target >= distances[-1]:
        return [float(v) for v in points[-1]]
    lo, hi = 0, len(points) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if distances[mid] <= target:
            lo = mid
        else:
            hi = mid
    span = distances[hi] - distances[lo]
    u = 0.0 if span <= 0.0 else (target - distances[lo]) / span
    return [float(points[lo][i] + (points[hi][i] - points[lo][i]) * u) for i in range(len(points[0]))]


@dataclass
class TrajectoryPlan:
    """Time-parameterized right-arm joint trajectory (8 values per sample)."""

    waypoints: list[list[float]]
    times: list[float]
    duration: float
    path_length: float
    start_q: list[float]
    final_q: list[float]
    max_velocity_rad_s: float
    max_acceleration_rad_s2: float

    def summary(self, *, include_samples: bool = False) -> dict:
        result = {
            "samples": len(self.waypoints),
            "duration_s": round(self.duration, 4),
            "joint_path_length_rad": round(self.path_length, 5),
            "max_joint_speed_rad_s": round(self.max_velocity_rad_s, 5),
            "max_joint_accel_rad_s2": round(self.max_acceleration_rad_s2, 5),
            "start_q_deg": [round(math.degrees(v), 3) for v in self.start_q],
            "final_q_deg": [round(math.degrees(v), 3) for v in self.final_q],
        }
        if include_samples:
            result["times_s"] = [round(v, 5) for v in self.times]
            result["waypoints_rad"] = [[round(x, 6) for x in q] for q in self.waypoints]
        return result


def time_parameterize_joint_path(
    path: list[list[float]] | list[np.ndarray],
    *,
    control_hz: float,
    max_speed_rad_s: float,
    max_accel_rad_s2: float,
    max_duration_s: float,
) -> TrajectoryPlan:
    """Smoothly time-scale a dense joint-space polyline under velocity/accel caps.

    The path geometry is preserved.  A quintic global time warp starts and ends
    at zero joint velocity; the total duration is increased until the sampled
    first/second differences are within the configured caps.
    """
    if not path:
        raise ValueError("joint path must not be empty")
    raw = [np.asarray(point, dtype=np.float64) for point in path]
    if any(point.shape != (8,) for point in raw):
        raise ValueError("right-arm joint path points must contain 8 values")
    if not all(np.all(np.isfinite(point)) for point in raw):
        raise ValueError("joint path must be finite")
    if control_hz <= 0 or max_speed_rad_s <= 0 or max_accel_rad_s2 <= 0:
        raise ValueError("control_hz, max_speed_rad_s and max_accel_rad_s2 must be positive")
    points = [raw[0]]
    for point in raw[1:]:
        if float(np.max(np.abs(point - points[-1]))) > 1e-9:
            points.append(point)
    distances = [0.0]
    for before, after in zip(points, points[1:]):
        distances.append(distances[-1] + float(np.max(np.abs(after - before))))
    total = distances[-1]
    start_q = [float(v) for v in points[0]]
    final_q = [float(v) for v in points[-1]]
    if total <= 1e-12:
        return TrajectoryPlan(
            waypoints=[start_q],
            times=[0.0],
            duration=0.0,
            path_length=0.0,
            start_q=start_q,
            final_q=final_q,
            max_velocity_rad_s=0.0,
            max_acceleration_rad_s2=0.0,
        )

    duration = max(0.4, 1.875 * total / max_speed_rad_s)
    samples: list[list[float]] = []
    times: list[float] = []
    max_v = max_a = 0.0
    for _attempt in range(16):
        steps = max(1, int(math.ceil(duration * control_hz)))
        dt = duration / steps
        samples = [
            _interpolate_polyline(points, distances, smoothstep(index / steps) * total)
            for index in range(steps + 1)
        ]
        times = [index * dt for index in range(steps + 1)]
        max_v = 0.0
        max_a = 0.0
        for before, after in zip(samples, samples[1:]):
            max_v = max(max_v, max(abs(a - b) for a, b in zip(after, before)) / dt)
        for a, b, c in zip(samples, samples[1:], samples[2:]):
            for j in range(8):
                max_a = max(max_a, abs(c[j] - 2.0 * b[j] + a[j]) / (dt * dt))
        if max_v <= max_speed_rad_s + 1e-9 and max_a <= max_accel_rad_s2 + 1e-9:
            break
        scale = max(max_v / max_speed_rad_s, math.sqrt(max_a / max_accel_rad_s2), 1.0) * 1.03
        duration *= max(1.03, scale)
        if duration > max_duration_s:
            raise TaskError(
                "trajectory_too_long",
                f"planned trajectory needs {duration:.2f}s, above max_trajectory_s={max_duration_s:g}; "
                "choose a closer pose or raise the configured limit after review",
            )
    else:
        raise TaskError(
            "trajectory_limit",
            f"could not time-scale trajectory below limits (v={max_v:.3f}, a={max_a:.3f})",
        )
    if duration > max_duration_s:
        raise TaskError(
            "trajectory_too_long",
            f"planned trajectory needs {duration:.2f}s, above max_trajectory_s={max_duration_s:g}",
        )
    return TrajectoryPlan(
        waypoints=samples,
        times=times,
        duration=duration,
        path_length=total,
        start_q=start_q,
        final_q=final_q,
        max_velocity_rad_s=max_v,
        max_acceleration_rad_s2=max_a,
    )


def _cartesian_joint_path(
    model: RightArmModel,
    start_q: list[float] | np.ndarray,
    start_pose: list[float],
    target_pose: list[float],
    *,
    step_m: float,
    orientation_step_rad: float,
    ik_max_iters: int,
    ik_pos_tol_m: float,
    ik_rot_tol_rad: float,
    max_ik_step_rad: float,
) -> list[list[float]]:
    """Warm-started IK along a straight TCP line and shortest orientation arc."""
    q_prev = np.asarray(start_q, dtype=np.float64)
    start_position = np.asarray(start_pose[:3], dtype=np.float64)
    target_position = np.asarray(target_pose[:3], dtype=np.float64)
    distance = float(np.linalg.norm(target_position - start_position))
    start_rot = quat_xyzw_to_rot(start_pose[3:7])
    target_rot = quat_xyzw_to_rot(target_pose[3:7])
    angle = float(np.linalg.norm(_rot_error_vec(target_rot, start_rot)))
    steps = max(
        1,
        int(math.ceil(distance / max(step_m, 1e-4))),
        int(math.ceil(angle / max(orientation_step_rad, 1e-3))),
    )
    waypoints = [[float(v) for v in q_prev]]
    for index in range(1, steps + 1):
        fraction = index / steps
        pose = interpolate_pose(start_pose, target_pose, fraction)
        q, pos_error, rot_error, diagnostics = model.solve_ik_tcp(
            pose,
            q_prev,
            q_nominal=q_prev,
            max_iters=ik_max_iters,
            # Iterate towards a tight internal target, then accept against the
            # configured practical tolerance.  Stopping at the acceptance edge
            # on every 3 mm step lets residual drift accumulate along the path.
            pos_tol_m=min(ik_pos_tol_m, 0.0005),
            rot_tol_rad=min(ik_rot_tol_rad, 0.002),
        )
        if pos_error > ik_pos_tol_m or rot_error > ik_rot_tol_rad:
            raise TaskError(
                "ik_unreachable",
                (
                    f"IK did not converge at waypoint {index}/{steps} "
                    f"(position error {pos_error * 1000:.1f} mm, rotation error {rot_error:.3f} rad)"
                ),
                waypoint=index,
                total_waypoints=steps,
                target_pose_xyzw_m=pose,
                **diagnostics,
            )
        step = float(np.max(np.abs(q - q_prev)))
        if step > max_ik_step_rad:
            raise TaskError(
                "ik_branch_jump",
                (
                    f"IK branch jump {step:.3f} rad exceeds max_ik_step_rad={max_ik_step_rad:g} "
                    f"at waypoint {index}/{steps}"
                ),
                waypoint=index,
                total_waypoints=steps,
                joint_step_rad=step,
                threshold_rad=max_ik_step_rad,
            )
        q_prev = q
        waypoints.append([float(v) for v in q])
    return waypoints


class PantherGraspTaskPlugin:
    """Interactive/local task card for right-arm Panther Pro picking."""

    PREFIX = "grasp"

    def __init__(
        self,
        device,
        config: dict | None = None,
        *,
        namespace: str = "",
        arm_servo=None,
        eef_grasp=None,
    ):
        self.device = device
        self._cfg = dict(config or {})
        self._ns = str(namespace or "").strip("/")
        self._arm_servo = arm_servo if arm_servo is not None else getattr(device, "_arm_servo", None)
        self._eef_grasp = eef_grasp if eef_grasp is not None else getattr(device, "_eef_grasp", None)
        if self._arm_servo is None or self._eef_grasp is None:
            raise RuntimeError("grasp task requires arm_servo and eef_grasp plugins")
        dry_run = self._cfg.get("dry_run", True)
        if type(dry_run) is not bool:
            raise ValueError("grasp.dry_run must be boolean")
        self._dry_run = dry_run
        task_path = Path(self._cfg.get("task_config") or "grasp_config.yaml")
        if not task_path.is_absolute():
            task_path = Path(__file__).resolve().parent / task_path
        if not task_path.is_file():
            raise RuntimeError(f"grasp task config not found: {task_path}")
        with task_path.open("r", encoding="utf-8") as handle:
            loaded = yaml.safe_load(handle) or {}
        if not isinstance(loaded, dict):
            raise ValueError("grasp_config.yaml must be a mapping")
        self._task_cfg = loaded
        self._task_path = str(task_path)

        motion = self._task_cfg.get("motion") or {}
        self._motion_cfg = dict(motion)
        self._approach_cfg = dict(self._task_cfg.get("approach") or {})
        self._grasp_cfg = dict(self._task_cfg.get("grasp") or {})
        self._workspace_cfg = dict(self._task_cfg.get("workspace") or {})
        self._stage_cfg = dict(self._task_cfg.get("stage_tolerances") or {})
        self._partial_handoff_cfg = dict(self._task_cfg.get("partial_handoff") or {})
        self._cli_cfg = dict(self._task_cfg.get("cli") or {})
        seed = self._task_cfg.get("dry_run_seed") or {}
        right_deg = _finite_vector(seed.get("right_joint_deg", [0.0] * 8), "dry_run_seed.right_joint_deg", 8)
        left_deg = _finite_vector(seed.get("left_joint_deg", [0.0] * 8), "dry_run_seed.left_joint_deg", 8)
        self._dry_run_q16 = [math.radians(v) for v in left_deg] + [math.radians(v) for v in right_deg]
        self._dry_run_quat = _quat_from_config(
            seed.get("tcp_quaternion_xyzw", [1.0, 0.0, 0.0, 0.0]),
            "dry_run_seed.tcp_quaternion_xyzw",
        )
        self._force_level = str((self._task_cfg.get("grasp") or {}).get("force_level") or "medium")
        self._action_lock = threading.Lock()
        self._state_lock = threading.RLock()
        self._stop_event = threading.Event()
        self._moving = False
        self._request_active = False
        self._current_action = None
        self._target_pos_m: list[float] | None = None
        self._target_quat: list[float] | None = None
        self._width_mm: float | None = None
        self._last_preview: dict | None = None
        self._plan_id: str | None = None
        self._plan_signature: tuple | None = None
        self._plan_result: dict | None = None
        self._records: list[dict] = []
        self._initial_q16: list[float] | None = None
        self._history_evicted = False
        self._last_result: dict | None = None
        self._last_error: str | None = None
        self._last_error_code: str | None = None

    # ── lifecycle / tool declaration ─────────────────────────────────────────

    def start(self):
        return None

    def stop(self):
        """Bundle shutdown hook: request interruption; never open the gripper."""
        self._stop_event.set()
        return {"state": "stopping" if self.is_moving() else "idle"}

    def is_moving(self) -> bool:
        return bool(self._moving)

    def is_active(self) -> bool:
        """True while any grasp action owns the task, including planning/gripper waits."""
        return bool(self._moving or self._request_active)

    def get_tool(self) -> dict:
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Panther Pro right-arm local pick task. dry_run by default; explicit "
                "mode {dry_run:false, confirm:'LIVE'} enables real arm/gripper commands. "
                "One pick command runs pregrasp, width-based pre-open, IK approach, "
                "position-feedback grasp check, lift and post-lift hold check."
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "additionalProperties": False,
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": [
                            "mode", "status", "info", "help", "set_target", "set_width",
                            "set_force", "preview", "pregrasp", "open", "approach", "grasp",
                            "hold", "check_grasp", "lift", "place", "release", "undo",
                            "home", "recover", "pick", "stop",
                        ],
                        "default": "status",
                    },
                    "dry_run": {"type": "boolean", "default": True},
                    "confirm": {"type": "string", "description": "Must be LIVE when enabling real motion"},
                    "x": {"type": "number", "description": "Target TCP X in base_link (mm by default)"},
                    "y": {"type": "number", "description": "Target TCP Y in base_link (mm by default)"},
                    "z": {"type": "number", "description": "Target TCP Z in base_link (mm by default)"},
                    "unit": {"type": "string", "enum": ["mm", "m"], "default": "mm"},
                    "orientation_xyzw": {
                        "type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4,
                    },
                    "width_mm": {"type": "number", "exclusiveMinimum": 0},
                    "force_level": {"type": "string", "enum": ["gentle", "medium", "firm"]},
                    "distance_mm": {"type": "number", "minimum": 1, "maximum": 250},
                },
                "x-is-dangerous": True,
                "x-resource": ["arm_r", "hand_r"],
                "x-action-params": {
                    "status": {"params": [], "readOnly": True},
                    "preview": {"params": [], "readOnly": True},
                    "pick": {"params": ["x", "y", "z", "width_mm", "force_level"]},
                    "stop": {"params": []},
                },
            },
        }

    # ── dispatch ─────────────────────────────────────────────────────────────

    def dispatch(self, action: str, args: dict | None = None) -> dict:
        args = dict(args or {})
        action = str(action or "status")
        if action == "stop":
            return self._stop_action()
        if action in ("status", "info"):
            return self._status()
        if action == "help":
            return self._help()
        if not self._action_lock.acquire(blocking=False):
            return {
                "state": "error",
                "code": "busy",
                "error": "a grasp task action is already running; use stop to interrupt it or status to inspect",
            }
        try:
            self._stop_event.clear()
            self._request_active = True
            if action == "mode":
                return self._set_mode_locked(args)
            if action == "set_target":
                return self._set_target_action(args)
            if action == "set_width":
                return self._set_width_action(args)
            if action == "set_force":
                return self._set_force_action(args)
            if action == "preview":
                return self._preview_locked()
            if action == "pregrasp":
                return self._pregrasp_locked()
            if action == "open":
                return self._open_locked()
            if action == "approach":
                return self._approach_locked()
            if action in ("grasp", "hold"):
                return self._grasp_locked(action)
            if action == "check_grasp":
                return self._check_grasp_locked()
            if action == "lift":
                return self._lift_locked(args)
            if action == "place":
                return self._place_locked()
            if action == "release":
                return self._release_locked()
            if action == "undo":
                return self._undo_locked()
            if action == "home":
                return self._home_locked()
            if action == "recover":
                return self._recover_locked()
            if action == "pick":
                return self._pick_locked(args)
            return {"state": "error", "code": "unknown_action", "error": f"unknown action: {action}"}
        except TaskError as exc:
            self._last_error = str(exc)
            self._last_error_code = exc.code
            result = {"state": "error", "code": exc.code, "error": str(exc), "dry_run": self._dry_run}
            result.update(exc.extra)
            return result
        except Exception as exc:
            self._last_error = f"{type(exc).__name__}: {exc}"
            self._last_error_code = "internal_error"
            return {
                "state": "error",
                "code": "internal_error",
                "error": f"{type(exc).__name__}: {exc}",
                "diagnostic": self._diagnostic_locked(
                    reason=f"{type(exc).__name__}: {exc}",
                    suggestion="read driver logs; check controller/manual ownership; call recover",
                ),
            }
        finally:
            self._request_active = False
            self._action_lock.release()

    def _stop_action(self) -> dict:
        was_moving = self.is_moving() or self._request_active
        self._stop_event.set()
        return {
            "state": "STOPPED" if was_moving else "idle",
            "stop_requested": True,
            "moving_at_request": was_moving,
            "note": (
                "stop requested; the streaming loop checks it every control tick. "
                "It does not replace the hardware emergency stop."
            ),
        }

    def _help(self) -> dict:
        return {
            "state": "ok",
            "commands": {
                "status": "controller, joint, TCP, gripper and holding state",
                "target X Y Z": "set grasp TCP target in millimetres in base_link",
                "target X Y Z QX QY QZ QW": "set target and explicit TCP quaternion (xyzw)",
                "width W": "set object width in millimetres",
                "force gentle|medium|firm": "set squeeze-depth level",
                "preview": "IK/trajectory/gripper plan only (no motor command)",
                "pregrasp": "move to the pre-grasp pose",
                "open": "pre-open to the width-based preshape and commit the grasp plan",
                "approach": "move along TCP +Z from pre-grasp to the target",
                "grasp": "close, wait for settled feedback and confirm holding",
                "lift [MM]": "lift along base_link +Z after confirming hold (default 100)",
                "place": "lower along the recorded lift path; does not open the gripper",
                "release": "explicitly open and clear the grasp/holding state",
                "undo": "reverse the latest recorded arm motion",
                "home": "reverse recorded arm motions back to the initial pose",
                "stop": "request immediate interruption of a running action",
                "recover": "re-read feedback/readiness without clearing a holding latch",
                "pick X Y Z W": "one-command pregrasp, pre-open, approach, grasp, lift, recheck",
                "help": "this text",
                "exit": "leave the CLI without moving or automatically opening the gripper",
            },
        }

    # ── config / model / feedback helpers ────────────────────────────────────

    @staticmethod
    def _as_int(value, name):
        number = _finite(value, name)
        if abs(number - round(number)) > 1e-9:
            raise TaskError("invalid_argument", f"{name} must be an integer")
        return int(round(number))

    def _pocket_depth_m(self) -> float:
        value = getattr(self._eef_grasp, "_pocket_depth_m", None)
        if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
            return float(value)
        return 0.03

    def _load_model(self, *, strict_live: bool | None = None):
        live = not self._dry_run
        strict = live if strict_live is None else bool(strict_live)
        urdf_text = str(getattr(self.device, "_urdf", "") or "")
        if strict and not urdf_text:
            raise TaskError(
                "live_urdf_unavailable",
                "live mode requires the latched /robot_description; no live URDF has been received",
            )
        source = urdf_text if urdf_text else DEFAULT_URDF_PATH
        live_limits = dict(getattr(self.device, "_joint_limits", {}) or {})
        if strict and not live_limits:
            raise TaskError(
                "live_limits_unavailable",
                "live mode requires /robot_description joint limits",
            )
        lifting = None
        lift_source = "configured fallback"
        try:
            state = self.device.lifting_state()
        except Exception:
            state = None
        if isinstance(state, dict) and state.get("fresh"):
            names = list(state.get("name") or [])
            positions = list(state.get("position") or [])
            joint_name = str(state.get("joint_name") or "")
            value = None
            if joint_name and joint_name in names:
                value = positions[names.index(joint_name)]
            elif "body_joint" in names:
                value = positions[names.index("body_joint")]
            elif positions:
                value = positions[0]
            if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
                lifting = float(value)
                lift_source = "live /lifting_controller/joint_states"
        fallback_lift = self._grasp_cfg.get("fallback_body_lift_m", 0.60)
        model_lift = lifting if lifting is not None else float(fallback_lift)
        model = RightArmModel(
            source,
            live_limits=live_limits or None,
            require_live_limits=strict and bool(live_limits),
            body_lift_m=model_lift,
            pocket_depth_m=self._pocket_depth_m(),
        )
        prismatic = any(j.get("type") == "prismatic" for j in model.body_mount.get("joints", []))
        require_fresh = bool(self._grasp_cfg.get("require_fresh_body_height_live", True))
        if strict and prismatic and require_fresh and lifting is None:
            raise TaskError(
                "body_height_unavailable",
                "live mode needs fresh /lifting_controller/joint_states for the prismatic base->body transform",
            )
        meta = {
            "frame": BASE_LINK,
            "urdf_source": "live /robot_description" if urdf_text else "bundled resource/panther.urdf",
            "live_limits": bool(live_limits),
            "body_lift_m": lifting if lifting is not None else float(fallback_lift),
            "body_lift_source": lift_source,
            "body_joint_prismatic": prismatic,
            "tcp_offset_in_link_rf": [float(v) for v in model.tcp_offset_in_tip],
            "tcp_quaternion_xyzw_in_link_rf": [float(v) for v in getattr(model, "tcp_quaternion_xyzw", [])] or None,
            "pocket_depth_m": float(self._pocket_depth_m()),
        }
        return model, meta

    def _read_q16(self):
        max_age = float(self._motion_cfg.get("feedback_max_age_s", 0.35))
        values = self.device.arm_joint_positions(max_age_s=max_age)
        if values is not None and len(values) == 16 and all(
            isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values
        ):
            return [float(v) for v in values], "live /joint_states"
        if not self._dry_run:
            raise TaskError(
                "feedback_unavailable",
                "fresh /joint_states for all 16 arm joints is required",
                diagnostic=self._diagnostic_locked(
                    reason="fresh /joint_states unavailable",
                    threshold=f"age <= {max_age:g}s",
                    suggestion="check ROS domain, /joint_states publisher and controller; then recover",
                ),
            )
        return list(self._dry_run_q16), "dry_run nominal seed"

    def _current_pose_and_orientation(self, model, q_right, q_source):
        pose = model.pose7(q_right)
        if self._target_quat is not None:
            return pose, list(self._target_quat), "explicit"
        if q_source.startswith("live"):
            return pose, list(pose[3:7]), "current measured TCP"
        return pose, list(self._dry_run_quat), "dry_run nominal seed"

    def _stage_tolerance(self, stage: str) -> tuple[float, float]:
        cfg = self._stage_cfg.get(stage) or {}
        stage_defaults = {"home": (0.025, 0.15), "undo": (0.025, 0.15)}
        default_pos, default_rot = stage_defaults.get(stage, (0.02, 0.12))
        return (
            float(cfg.get("pos_m", default_pos)),
            float(cfg.get("rot_rad", default_rot)),
        )

    def _handoff_acceptable(self, stage: str, result: dict) -> bool:
        """Accept COMPLETED, or a PARTIAL within a configured hand-off bound."""
        state = result.get("state")
        if state == "COMPLETED":
            return True
        if state != "PARTIAL":
            return False
        defaults = {"pregrasp": (0.050, 0.20), "approach": (0.030, 0.15)}
        default_pos, default_rot = defaults.get(stage, (0.0, 0.0))
        cfg = self._partial_handoff_cfg.get(stage) or {}
        max_pos = float(cfg.get("pos_m", default_pos))
        max_rot = float(cfg.get("rot_rad", default_rot))
        pos_error = result.get("pos_error_m")
        rot_error = result.get("rot_error_rad")
        if not isinstance(pos_error, (int, float)) or not isinstance(rot_error, (int, float)):
            return False
        return pos_error <= max_pos and rot_error <= max_rot

    def _validate_joint_limits(self, model: RightArmModel, q_right, *, index=None, label=""):
        values = np.asarray(q_right, dtype=np.float64)
        if values.shape != (8,) or not np.all(np.isfinite(values)):
            raise TaskError("joint_limit", f"{label} waypoint {index}: invalid right-arm joint vector")
        if np.any(values < model.lower - 1e-9) or np.any(values > model.upper + 1e-9):
            raise TaskError(
                "joint_limit",
                f"{label} waypoint {index}: outside URDF joint limits",
                waypoint=index,
                q_deg=[round(math.degrees(v), 3) for v in values],
            )

    def _validate_workspace(self, model: RightArmModel, q_right, *, index=None, label=""):
        self._validate_joint_limits(model, q_right, index=index, label=label)
        ws = self._workspace_cfg
        position, _ = model.fk_tcp(q_right)
        bounds = (
            float(ws.get("x_min_m", 0.10)), float(ws.get("x_max_m", 1.05)),
            float(ws.get("y_min_m", -0.90)), float(ws.get("y_max_m", 0.20)),
            float(ws.get("z_min_m", 0.05)), float(ws.get("z_max_m", 1.65)),
        )
        if not (bounds[0] <= position[0] <= bounds[1]
                and bounds[2] <= position[1] <= bounds[3]
                and bounds[4] <= position[2] <= bounds[5]):
            raise TaskError(
                "workspace_violation",
                (
                    f"{label} waypoint {index}: TCP {np.round(position, 4).tolist()} m is outside the "
                    "configured right-arm workspace"
                ),
                waypoint=index,
                tcp_position_m=[float(v) for v in position],
                workspace=bounds,
            )
        table_z = float(ws.get("table_z_m", 0.0))
        table_margin = float(ws.get("table_clearance_m", 0.01))
        if position[2] < table_z + table_margin:
            raise TaskError(
                "table_clearance",
                (
                    f"{label} waypoint {index}: TCP Z {position[2]:.4f} m is below "
                    f"table_z_m + clearance ({table_z + table_margin:.4f} m)"
                ),
                waypoint=index,
                measured_m=float(position[2]),
                threshold_m=table_z + table_margin,
            )
        center_x = float(ws.get("torso_center_x_m", 0.163))
        center_y = float(ws.get("torso_center_y_m", 0.0))
        radius = float(ws.get("torso_radius_m", 0.10))
        z_min = float(ws.get("torso_z_min_m", 0.35))
        z_max = float(ws.get("torso_z_max_m", 1.25))
        indices = ws.get("torso_check_joint_indices") or [3, 4, 5, 6, 7]
        origins = model.joint_origins_base(q_right)
        for joint_index in indices:
            if not isinstance(joint_index, int) or not 0 <= joint_index < len(origins):
                continue
            origin = origins[joint_index]
            radial = math.hypot(float(origin[0]) - center_x, float(origin[1]) - center_y)
            if z_min <= float(origin[2]) <= z_max and radial < radius:
                raise TaskError(
                    "torso_clearance",
                    (
                        f"{label} waypoint {index}: joint_ra{joint_index} origin is {radial:.3f} m "
                        f"from the torso axis (keep-out radius {radius:.3f} m)"
                    ),
                    waypoint=index,
                    joint_index=int(joint_index),
                    measured_radial_m=float(radial),
                    threshold_radius_m=float(radius),
                )

    def _validate_path(self, model: RightArmModel, path: list[list[float]], label: str):
        for index, q in enumerate(path):
            self._validate_workspace(model, q, index=index, label=label)

    def _diagnostic_locked(
        self,
        *,
        reason: str,
        measured=None,
        threshold=None,
        duration_s=None,
        suggestion: str | None = None,
    ) -> dict:
        arm_state: dict = {}
        arm_joints = None
        try:
            arm_joints = self.device.arm_joint_positions(max_age_s=1.0)
        except Exception:
            arm_joints = None
        try:
            info = self._arm_servo._info()
            arm_state = {
                "servo_state": info.get("state"),
                "servo_dry_run": info.get("dry_run"),
                "servo_error": info.get("error"),
                "holding_pose": info.get("held_pose") is not None,
            }
        except Exception as exc:
            arm_state = {"servo_state": "unavailable", "error": str(exc)}
        try:
            sample = self.device.gripper_sample("right", max_age_s=1.0)
        except Exception as exc:
            sample = {"error": str(exc)}
        try:
            held_sides = list(self._eef_grasp.held_sides())
        except Exception:
            held_sides = []
        owner = "grasp_task" if self.is_moving() else "idle/grasp_task"
        try:
            if getattr(self.device, "_arm_active", None) is not None:
                owner = "arm_control"
            elif getattr(self.device, "_teleop_active", False):
                owner = "teleop_control"
            elif getattr(getattr(self.device, "_arm_servo", None), "_running", False):
                owner = "arm_servo"
        except Exception:
            pass
        return {
            "reason": reason,
            "measured": measured,
            "threshold": threshold,
            "duration_s": duration_s,
            "control_owner": owner,
            "arm_state": arm_state,
            "joint_state_available": arm_joints is not None,
            "gripper_state": sample,
            "held": bool(held_sides),
            "held_sides": held_sides,
            "suggested_command": suggestion or (
                "call stop, inspect the reported state, then recover; re-plan the remaining action"
            ),
            "timestamp_ms": int(time.time() * 1000),
        }

    def _gripper_snapshot(self) -> dict:
        try:
            sample = self.device.gripper_sample("right", max_age_s=1.0)
        except Exception as exc:
            sample = {"error": str(exc)}
        try:
            held_sides = self._eef_grasp.held_sides()
        except Exception:
            held_sides = []
        return {
            "right": sample,
            "held_sides": list(held_sides),
            "right_latched": "right" in held_sides,
        }

    def _check_stop_locked(self) -> None:
        if self._stop_event.is_set():
            raise TaskError(
                "stopped_by_user",
                "action stopped before the next stage; no further arm/gripper command was sent",
                control_owner="grasp_task",
            )

    # ── status ───────────────────────────────────────────────────────────────

    def _status(self) -> dict:
        result = {
            "state": "ok",
            "dry_run": self._dry_run,
            "frame": BASE_LINK,
            "moving": self.is_moving(),
            "current_action": self._current_action,
            "target": self._target_snapshot(),
            "width_mm": self._width_mm,
            "force_level": self._force_level,
            "workspace_verified": bool(self._workspace_cfg.get("verified", False)),
            "history_records": len(self._records),
            "undoable": bool(self._records),
            "last_error": self._last_error,
            "last_error_code": self._last_error_code,
            "last_result": self._last_result,
        }
        try:
            states = self.device.controller_states(max_cache_age_s=1.0)
            result["controllers"] = {
                k: v for k, v in states.items()
                if any(token in k for token in ("arm", "gripper", "lifting"))
            }
        except Exception as exc:
            result["controllers"] = {"error": f"{type(exc).__name__}: {exc}"}
        try:
            info = self._arm_servo._info()
            result["arm_servo"] = {
                "state": info.get("state"),
                "dry_run": info.get("dry_run"),
                "local_mode": info.get("local_mode"),
                "error": info.get("error"),
            }
        except Exception as exc:
            result["arm_servo"] = {"state": "unavailable", "error": str(exc)}
        try:
            eef_info = self._eef_grasp._info()
            result["eef_grasp"] = {
                "dry_run": eef_info.get("dry_run"),
                "held_sides": eef_info.get("held_sides"),
                "committed_grasps": eef_info.get("committed_grasps"),
                "force_levels": eef_info.get("force_levels"),
            }
        except Exception as exc:
            result["eef_grasp"] = {"error": str(exc)}
        result["gripper"] = self._gripper_snapshot()
        try:
            q16, q_source = self._read_q16()
            result["joint_state_source"] = q_source
            result["joints_right_deg"] = [round(math.degrees(v), 3) for v in q16[8:16]]
            result["joints_left_deg"] = [round(math.degrees(v), 3) for v in q16[:8]]
            try:
                model, meta = self._load_model(strict_live=False)
                pose = model.pose7(q16[8:16])
                result["tcp_pose_xyzw_m"] = [round(v, 6) for v in pose]
                result["model"] = meta
            except Exception as exc:
                result["model"] = {"error": f"{type(exc).__name__}: {exc}"}
        except Exception as exc:
            result["joint_state_source"] = "unavailable"
            result["joint_state_error"] = str(exc)
        return result

    # ── target / width / mode ────────────────────────────────────────────────

    def _target_snapshot(self) -> dict | None:
        if self._target_pos_m is None:
            return None
        return {
            "x_mm": round(self._target_pos_m[0] * 1000.0, 3),
            "y_mm": round(self._target_pos_m[1] * 1000.0, 3),
            "z_mm": round(self._target_pos_m[2] * 1000.0, 3),
            "orientation_xyzw": list(self._target_quat) if self._target_quat is not None else "auto/current_tcp",
            "frame": BASE_LINK,
        }

    def _apply_target_locked(self, args: dict) -> dict:
        frame = str(args.get("frame") or BASE_LINK)
        if frame != BASE_LINK:
            raise TaskError("unsupported_frame", f"only {BASE_LINK} targets are supported, got {frame!r}")
        unit = str(args.get("unit") or "mm").strip().lower()
        if unit not in ("mm", "m"):
            raise TaskError("invalid_argument", "unit must be mm or m")
        x = _finite(args.get("x"), "x")
        y = _finite(args.get("y"), "y")
        z = _finite(args.get("z"), "z")
        factor = 0.001 if unit == "mm" else 1.0
        position = [x * factor, y * factor, z * factor]
        raw_orientation = args.get("orientation_xyzw")
        orientation = None
        if raw_orientation is not None:
            if isinstance(raw_orientation, str) and raw_orientation.strip().lower() in ("", "auto", "current"):
                orientation = None
            else:
                orientation = _unit_quat(raw_orientation, "orientation_xyzw")
        self._target_pos_m = position
        self._target_quat = orientation
        self._plan_signature = None
        return {
            "state": "ok",
            "target": self._target_snapshot(),
            "frame": BASE_LINK,
            "note": "target is the calibrated grasp TCP centre; optional orientation is xyzw",
        }

    def _set_target_action(self, args: dict) -> dict:
        result = self._apply_target_locked(args)
        if self._width_mm is None:
            result["next"] = "set width W in millimetres"
        return result

    def _set_width_action(self, args: dict) -> dict:
        width = _finite(args.get("width_mm"), "width_mm")
        if width <= 0.0:
            raise TaskError("invalid_argument", "width_mm must be positive")
        self._width_mm = width
        self._plan_signature = None
        return {
            "state": "ok",
            "width_mm": width,
            "note": "object width; force levels subtract a squeeze depth (see preview)",
        }

    def _set_force_action(self, args: dict) -> dict:
        force = str(args.get("force_level") or "").strip().lower()
        if force not in ("gentle", "medium", "firm"):
            raise TaskError("invalid_argument", "force_level must be gentle, medium or firm")
        self._force_level = force
        self._plan_signature = None
        return {
            "state": "ok",
            "force_level": force,
            "note": "force level is a squeeze-depth setting on OmniPicker, not measured force",
        }

    def _set_mode_locked(self, args: dict) -> dict:
        if "dry_run" not in args or type(args.get("dry_run")) is not bool:
            raise TaskError("invalid_argument", "mode requires a boolean dry_run")
        dry_run = bool(args["dry_run"])
        if not dry_run and str(args.get("confirm") or "").strip().upper() != "LIVE":
            raise TaskError(
                "confirmation_required",
                "enabling real motion requires confirm='LIVE'; no hardware was changed",
            )
        if self.is_moving():
            raise TaskError("busy", "cannot change mode while the arm task is moving")
        arm_state = self._arm_servo._info()
        old_eef_dry = bool(getattr(self._eef_grasp, "_dry_run", True))
        if (dry_run == self._dry_run
                and bool(arm_state.get("dry_run")) == dry_run
                and old_eef_dry == dry_run):
            # Reconnecting a CLI (e.g. to explicitly release after a prior
            # supervised session exited while holding) must not be blocked by
            # its own already-live state.  No hardware configuration changes.
            self._stop_event.clear()
            self._last_error = None
            self._last_error_code = None
            return {
                "state": "ok",
                "dry_run": self._dry_run,
                "unchanged": True,
                "message": (
                    "task is already in DRY RUN; state preserved"
                    if self._dry_run
                    else "task is already in LIVE MODE; holding/plan state preserved"
                ),
                "status": self._status(),
            }
        if not dry_run:
            arm_speed = arm_state.get("arm_speed")
            task_speed = float(self._motion_cfg.get("max_joint_speed_rad_s", 0.17))
            if isinstance(arm_speed, (int, float)) and not isinstance(arm_speed, bool):
                if task_speed > float(arm_speed) * 0.95:
                    raise TaskError(
                        "speed_config_conflict",
                        (
                            f"task max_joint_speed_rad_s={task_speed:g} must stay at least 5% below "
                            f"arm_servo.arm_speed={arm_speed:g}"
                        ),
                        task_speed_rad_s=task_speed,
                        arm_speed_rad_s=float(arm_speed),
                    )
            arm_accel = arm_state.get("max_accel_rad_s2")
            task_accel = float(self._motion_cfg.get("max_joint_accel_rad_s2", 0.45))
            if isinstance(arm_accel, (int, float)) and not isinstance(arm_accel, bool):
                if task_accel > float(arm_accel) * 0.95:
                    raise TaskError(
                        "speed_config_conflict",
                        (
                            f"task max_joint_accel_rad_s2={task_accel:g} must stay at least 5% below "
                            f"arm_servo.max_accel_rad_s2={arm_accel:g}"
                        ),
                        task_accel_rad_s2=task_accel,
                        arm_accel_rad_s2=float(arm_accel),
                    )
        try:
            committed = self._eef_grasp.committed_grasps()
        except Exception:
            committed = {}
        if committed:
            raise TaskError(
                "grasp_plan_committed",
                "cannot change mode while an eef_grasp plan is committed; call release first",
                committed_grasps=committed,
            )
        if self._eef_grasp.is_holding("right"):
            raise TaskError(
                "grasp_holding",
                "cannot change mode while the right gripper is holding or uncertain; call release explicitly first",
            )
        if arm_state.get("state") not in ("idle",):
            raise TaskError(
                "arm_servo_busy",
                "cannot change grasp mode while arm_servo is running/paused; stop that stream first",
                arm_servo_state=arm_state.get("state"),
            )
        old_arm_dry = bool(arm_state.get("dry_run"))
        old_task_dry = self._dry_run
        try:
            self._eef_grasp.set_dry_run(dry_run)
            arm_result = self._arm_servo.dispatch("config", {"dry_run": dry_run})
            if arm_result.get("state") == "error":
                raise TaskError("arm_servo_config", str(arm_result.get("error") or "arm_servo config failed"))
            self._dry_run = dry_run
        except Exception:
            try:
                self._eef_grasp.set_dry_run(old_eef_dry)
            except Exception:
                pass
            try:
                self._arm_servo.dispatch("config", {"dry_run": old_arm_dry})
            except Exception:
                pass
            self._dry_run = old_task_dry
            raise
        self._stop_event.clear()
        self._last_error = None
        self._last_error_code = None
        return {
            "state": "ok",
            "dry_run": self._dry_run,
            "message": (
                "DRY RUN: planning only; no real arm or gripper command will be sent"
                if self._dry_run
                else "LIVE MODE: real arm/gripper controllers are now enabled for this task"
            ),
            "status": self._status(),
        }

    # ── preview / planning ───────────────────────────────────────────────────

    def _handoff(self) -> dict | None:
        if self._target_pos_m is None or self._width_mm is None:
            return None
        return {
            "target": "manual_grasp_target",
            "frame": BASE_LINK,
            "target_position_base": [round(v, 4) for v in self._target_pos_m],
            "target_extent_m": [round(self._width_mm / 1000.0, 5), round(self._width_mm / 1000.0, 5)],
            "arm": "arm_r",
            "profile": "panther_omnipicker",
        }

    def _plan_admissibility_checks(self):
        if self._target_pos_m is None:
            raise TaskError("target_not_set", "set target X Y Z first")
        if self._width_mm is None:
            raise TaskError("width_not_set", "set width W in millimetres first")
        if self._width_mm <= 0.0:
            raise TaskError("invalid_argument", "width_mm must be positive")

    def _plan_grasp_readonly(self) -> dict:
        result = self._eef_grasp.dispatch(
            "plan_grasp",
            {
                "side": "right",
                "object_width_m": self._width_mm / 1000.0,
                "force_level": self._force_level,
            },
        )
        if result.get("state") == "error":
            raise TaskError(result.get("code") or "gripper_plan_error", str(result.get("error") or "grasp plan failed"),
                            gripper_plan=result)
        option = result.get("selected_option")
        if option is None:
            options = result.get("options") or []
            option = next((item for item in options if item.get("force_level") == self._force_level), None)
        if option is None:
            raise TaskError("gripper_plan_error", "eef_grasp returned no plan for the requested force level")
        return {"plan": result, "selected": option}

    def _ik_settings(self) -> dict:
        motion = self._motion_cfg
        return {
            "step_m": float(motion.get("cartesian_step_m", 0.003)),
            "orientation_step_rad": float(motion.get("orientation_step_rad", 0.05)),
            "ik_max_iters": int(motion.get("ik_max_iters", 220)),
            "ik_pos_tol_m": float(motion.get("ik_pos_tol_m", 0.001)),
            "ik_rot_tol_rad": float(motion.get("ik_rot_tol_rad", 0.01)),
            "max_ik_step_rad": float(motion.get("max_ik_step_rad", 0.25)),
        }

    def _generate_cartesian_path(self, model, start_q, start_pose, target_pose):
        return _cartesian_joint_path(
            model, start_q, start_pose, target_pose, **self._ik_settings()
        )

    def _generate_timed(self, path):
        motion = self._motion_cfg
        return time_parameterize_joint_path(
            path,
            control_hz=float(motion.get("control_hz", 50.0)),
            max_speed_rad_s=float(motion.get("max_joint_speed_rad_s", 0.17)),
            max_accel_rad_s2=float(motion.get("max_joint_accel_rad_s2", 0.45)),
            max_duration_s=float(motion.get("max_trajectory_s", 40.0)),
        )

    def _plan_pose_motion(self, model, start_q, start_pose, target_pose, *, label):
        path = self._generate_cartesian_path(model, start_q, start_pose, target_pose)
        self._validate_path(model, path, label)
        return self._generate_timed(path), path

    def _resolve_target_and_pregrasp(self, model, q_right, q_source) -> dict:
        self._plan_admissibility_checks()
        current_pose, target_quat, orientation_source = self._current_pose_and_orientation(
            model, q_right, q_source
        )
        target_pose = [*self._target_pos_m, *target_quat]
        target_rot = quat_xyzw_to_rot(target_quat)
        axis = str(self._approach_cfg.get("approach_axis") or "tcp_z_plus")
        if axis != "tcp_z_plus":
            raise TaskError("invalid_config", f"unsupported approach_axis: {axis!r}")
        approach_dir = np.asarray(target_rot[:, 2], dtype=np.float64)
        norm = float(np.linalg.norm(approach_dir))
        if not math.isfinite(norm) or norm < 1e-8:
            raise TaskError("invalid_target", "resolved approach direction is not finite")
        approach_dir = approach_dir / norm
        standoff = float(self._approach_cfg.get("standoff_m", 0.10))
        if standoff < 0.0:
            raise TaskError("invalid_config", "approach.standoff_m must be non-negative")
        pre_position = np.asarray(self._target_pos_m) - approach_dir * standoff
        pregrasp_pose = [float(pre_position[0]), float(pre_position[1]), float(pre_position[2]), *target_quat]
        return {
            "current_pose": current_pose,
            "target_pose": target_pose,
            "target_quat": target_quat,
            "orientation_source": orientation_source,
            "approach_dir": [float(v) for v in approach_dir],
            "standoff_m": standoff,
            "pregrasp_pose": pregrasp_pose,
        }

    def _build_full_preview(self, model, q_right, q_source) -> dict:
        resolved = self._resolve_target_and_pregrasp(model, q_right, q_source)
        current_pose = resolved["current_pose"]
        pregrasp_pose = resolved["pregrasp_pose"]
        target_pose = resolved["target_pose"]
        pregrasp_path = self._generate_cartesian_path(
            model, q_right, current_pose, pregrasp_pose
        )
        self._validate_path(model, pregrasp_path, "pregrasp")
        pregrasp_plan = self._generate_timed(pregrasp_path)
        approach_path = self._generate_cartesian_path(
            model, pregrasp_plan.final_q, pregrasp_pose, target_pose
        )
        self._validate_path(model, approach_path, "approach")
        approach_plan = self._generate_timed(approach_path)
        lift_m = float(self._approach_cfg.get("lift_default_m", 0.10))
        lift_pose = [target_pose[0], target_pose[1], target_pose[2] + lift_m, *target_pose[3:7]]
        lift_path = self._generate_cartesian_path(
            model, approach_plan.final_q, target_pose, lift_pose
        )
        self._validate_path(model, lift_path, "lift-preview")
        lift_plan = self._generate_timed(lift_path)
        plan = self._plan_grasp_readonly()
        selected = plan["selected"]
        return {
            "resolved": resolved,
            "pregrasp_plan": pregrasp_plan,
            "approach_plan": approach_plan,
            "lift_plan": lift_plan,
            "lift_m": lift_m,
            "lift_pose": lift_pose,
            "gripper_plan": plan["plan"],
            "selected_option": selected,
        }

    def _warnings(self) -> list[str]:
        warnings = []
        if not bool(self._workspace_cfg.get("verified", False)):
            warnings.append(
                "workspace/torso/table bounds are configured defaults and have NOT been verified on this robot"
            )
        if self._target_quat is None:
            warnings.append("orientation was not supplied; preview/grasp uses the current TCP orientation (live) or nominal dry-run seed (offline)")
        if self._eef_grasp.is_holding("right"):
            warnings.append("right gripper is holding or uncertain; explicit release is required before opening/re-preparing")
        try:
            sample = self.device.gripper_sample("right", max_age_s=1.0)
            if not sample.get("fresh"):
                warnings.append("right gripper feedback is not fresh in status; live prepare/grasp will refuse stale feedback")
        except Exception:
            pass
        return warnings

    def _preview_locked(self) -> dict:
        self._plan_admissibility_checks()
        q16, q_source = self._read_q16()
        if not self._dry_run and q_source.startswith("dry_run"):
            raise TaskError("feedback_unavailable", "live preview requires fresh measured joints")
        model, meta = self._load_model()
        q_right = list(q16[8:16])
        full = self._build_full_preview(model, q_right, q_source)
        selected = full["selected_option"]
        resolved = full["resolved"]
        result = {
            "state": "ok",
            "dry_run": self._dry_run,
            "frame": BASE_LINK,
            "target_mm": [round(v * 1000.0, 3) for v in self._target_pos_m],
            "target_pose_xyzw_m": [round(v, 6) for v in resolved["target_pose"]],
            "orientation_source": resolved["orientation_source"],
            "approach_dir_base": [round(v, 6) for v in resolved["approach_dir"]],
            "standoff_m": resolved["standoff_m"],
            "pregrasp_pose_xyzw_m": [round(v, 6) for v in resolved["pregrasp_pose"]],
            "width_mm": self._width_mm,
            "force_level": self._force_level,
            "selected_plan": {
                "force_level": selected.get("force_level"),
                "squeeze_mm": selected.get("squeeze_mm"),
                "preshape_width_mm": selected.get("preshape_width_mm"),
                "grasp_width_mm": selected.get("grasp_width_mm"),
                "preshape_position": selected.get("preshape_position"),
                "grasp_position": selected.get("grasp_position"),
                "warnings": list(selected.get("warnings") or []),
            },
            "gripper_plan": {
                "grasp_type": full["gripper_plan"].get("grasp_type"),
                "side": full["gripper_plan"].get("side"),
                "object_width_mm": full["gripper_plan"].get("object_width_mm"),
                "force_levels": full["gripper_plan"].get("force_levels"),
                "hardware_command_sent": False,
            },
            "trajectories": {
                "pregrasp": full["pregrasp_plan"].summary(),
                "approach": full["approach_plan"].summary(),
                "lift_preview": full["lift_plan"].summary(),
            },
            "lift_m": full["lift_m"],
            "joint_state_source": q_source,
            "model": meta,
            "warnings": self._warnings(),
            "hardware_command_sent": False,
            "requires_live_mode_for_motion": True,
        }
        self._last_preview = result
        return result

    # ── eef_grasp helpers ────────────────────────────────────────────────────

    def _eef_call(self, action: str, args: dict | None = None) -> dict:
        call_args = dict(args or {})
        # Internal only: lets a blocking finger-feedback wait return promptly
        # when the separate stop HTTP thread sets the task stop event.
        call_args["_cancel_event"] = self._stop_event
        # Internal owner token: external eef_grasp calls must not move the
        # gripper while this task owns the pick sequence.
        call_args["_grasp_task_owner"] = self
        result = self._eef_grasp.dispatch(action, call_args)
        if isinstance(result, dict) and result.get("state") == "error":
            if self._stop_event.is_set():
                raise TaskError(
                    "stopped_by_user",
                    "action interrupted by stop",
                    gripper_result=result,
                )
            raise TaskError(
                result.get("code") or "eef_grasp_error",
                str(result.get("error") or f"eef_grasp.{action} failed"),
                gripper_result=result,
            )
        if self._stop_event.is_set():
            raise TaskError("stopped_by_user", "action interrupted by stop", gripper_result=result)
        return result

    def _prepare_grasp_locked(self, *, rationale: str = "panther manual grasp task") -> dict:
        self._check_stop_locked()
        self._plan_admissibility_checks()
        if self._eef_grasp.is_holding("right"):
            raise TaskError(
                "grasp_holding",
                "right gripper is holding or uncertain; call release explicitly before pre-opening",
            )
        signature = (
            round(self._target_pos_m[0], 6),
            round(self._target_pos_m[1], 6),
            round(self._target_pos_m[2], 6),
            round(self._width_mm, 4),
            self._force_level,
        )
        result = self._eef_call(
            "prepare_grasp",
            {
                "side": "right",
                "object_width_m": self._width_mm / 1000.0,
                "force_level": self._force_level,
                "handoff": self._handoff(),
                "rationale": rationale,
            },
        )
        self._plan_id = result.get("plan_id")
        self._plan_signature = signature
        self._plan_result = result
        return result

    def _ensure_grasp_plan_locked(self) -> dict:
        self._plan_admissibility_checks()
        signature = (
            round(self._target_pos_m[0], 6),
            round(self._target_pos_m[1], 6),
            round(self._target_pos_m[2], 6),
            round(self._width_mm, 4),
            self._force_level,
        )
        committed = self._eef_grasp.committed_grasps().get("right")
        if (
            self._plan_id is not None
            and self._plan_result is not None
            and self._plan_signature == signature
            and isinstance(committed, dict)
            and committed.get("plan_id") == self._plan_id
        ):
            return self._plan_result
        return self._prepare_grasp_locked()

    def _check_grasp_result_locked(self) -> dict:
        result = self._eef_call("check_grasp", {"side": "right"})
        return result

    def _open_locked(self) -> dict:
        self._check_stop_locked()
        if self._eef_grasp.is_holding("right"):
            raise TaskError(
                "grasp_holding",
                "right gripper is holding or uncertain; use release to open it explicitly",
            )
        prepared = self._prepare_grasp_locked(rationale="task open/pre-preshape")
        state = "dry_run" if prepared.get("state") == "dry_run" or self._dry_run else "COMPLETED"
        return {
            "state": state,
            "dry_run": self._dry_run,
            "prepared": bool(prepared.get("prepared")),
            "plan_id": prepared.get("plan_id"),
            "preshape_width_mm": prepared.get("preshape_width_mm"),
            "preshape_position": prepared.get("preshape_position"),
            "gripper_result": prepared,
            "hardware_command_sent": not self._dry_run,
        }

    # ── recording / streaming ────────────────────────────────────────────────

    def _record_summary(self, record: dict, *, include_path: bool = False) -> dict:
        result = {
            "id": record.get("id"),
            "kind": record.get("kind"),
            "classification": record.get("classification"),
            "start_q_deg": record.get("start_q_deg"),
            "end_q_deg": record.get("end_q_deg"),
            "start_pose_xyzw_m": record.get("start_pose"),
            "end_pose_xyzw_m": record.get("end_pose"),
            "target_pose_xyzw_m": record.get("target_pose"),
            "pos_error_m": record.get("pos_error_m"),
            "rot_error_rad": record.get("rot_error_rad"),
            "duration_s": record.get("duration_s"),
            "executed_setpoints": len(record.get("commands") or []),
            "held_after": record.get("held_after"),
            "gripper": record.get("gripper"),
            "lift_m": record.get("lift_m"),
        }
        if include_path:
            result["commands_rad"] = record.get("commands") or []
        return result

    def _execute_trajectory_locked(
        self,
        model: RightArmModel,
        plan: TrajectoryPlan,
        *,
        kind: str,
        target_pose: list[float],
        stage: str,
        record: bool = True,
        lift_m: float | None = None,
    ) -> dict:
        if self._dry_run:
            return self._dry_run_motion_result(plan, kind=kind, target_pose=target_pose)
        info = self._arm_servo._info()
        if info.get("state") not in ("idle",):
            raise TaskError(
                "controller_owner_conflict",
                "arm_servo is already running/paused outside this motion; stop that owner before moving",
                control_owner="arm_servo",
                arm_servo_state=info.get("state"),
            )
        if getattr(self.device, "_arm_active", None) is not None or getattr(self.device, "_teleop_active", False):
            raise TaskError(
                "controller_owner_conflict",
                "arm_control or teleop_control currently owns the arms; stop it before starting a grasp motion",
                control_owner=(
                    "arm_control" if getattr(self.device, "_arm_active", None) is not None else "teleop_control"
                ),
            )
        self._check_stop_locked()
        q16_start, q_source = self._read_q16()
        if not q_source.startswith("live"):
            raise TaskError("feedback_unavailable", "live execution requires fresh measured joints")
        start_right = [float(v) for v in q16_start[8:16]]
        start_pose = model.pose7(start_right)
        if float(np.max(np.abs(np.asarray(plan.start_q) - np.asarray(start_right)))) > 0.05:
            raise TaskError(
                "plan_stale",
                "measured joints changed after trajectory planning; re-run preview/action",
                measured_q_deg=[round(math.degrees(v), 3) for v in start_right],
                planned_q_deg=[round(math.degrees(v), 3) for v in plan.start_q],
            )
        motion = self._motion_cfg
        hz = float(motion.get("control_hz", 50.0))
        dt = 1.0 / hz
        ttl_ms = float(motion.get("arm_servo_ttl_ms", 150.0))
        settle_hold_s = float(motion.get("settle_hold_s", 0.40))
        feedback_max_age = float(motion.get("feedback_max_age_s", 0.35))
        loss_grace = float(motion.get("feedback_loss_grace_s", 0.50))
        track_limit = float(motion.get("tracking_error_rad", 0.35))
        track_persist = float(motion.get("tracking_error_persist_s", 0.80))
        stall_min = float(motion.get("stall_min_remaining_rad", 0.08))
        stall_progress = float(motion.get("stall_progress_rad", 0.01))
        stall_time = float(motion.get("stall_time_s", 2.0))
        stall_grace = float(motion.get("stall_grace_s", 0.80))
        min_progress_rad = float(motion.get("min_progress_rad", 0.02))
        min_progress_m = float(motion.get("min_progress_m", 0.003))
        tol_pos, tol_rot = self._stage_tolerance(stage)

        if plan.path_length <= 1e-12:
            pos_error, rot_error, actual_pose = model.pose_error(target_pose, start_right)
            state = "COMPLETED" if (pos_error <= tol_pos and rot_error <= tol_rot) else "STALLED"
            result = {
                "state": state,
                "classification": state,
                "kind": kind,
                "dry_run": False,
                "duration_s": 0.0,
                "pos_error_m": round(pos_error, 6),
                "rot_error_rad": round(rot_error, 6),
                "actual_pose_xyzw_m": [round(v, 6) for v in actual_pose],
                "target_pose_xyzw_m": [round(v, 6) for v in target_pose],
                "executed_setpoints": 0,
                "hardware_command_sent": False,
            }
            self._last_result = result
            return result

        left_hold = [float(v) for v in q16_start[:8]]
        executed: list[list[float]] = []
        q_actual16 = list(q16_start)
        q_actual_right = np.asarray(start_right, dtype=np.float64)
        start_position = np.asarray(start_pose[:3], dtype=np.float64)
        final_target = np.asarray(plan.final_q, dtype=np.float64)
        best_remaining = float(np.max(np.abs(final_target - q_actual_right)))
        best_remaining_time = time.monotonic()
        over_since: float | None = None
        feedback_lost_since: float | None = None
        last_index = -1
        stopped = False
        stall = False
        stall_armed = False
        plan_start_q = np.asarray(plan.start_q, dtype=np.float64)
        fault: dict | None = None
        arm_started = False
        stop_error: str | None = None
        arm = self._arm_servo

        def read_feedback(now: float):
            nonlocal q_actual16, q_actual_right, feedback_lost_since, fault
            q_read = self._device_safe_joints(feedback_max_age)
            if q_read is None:
                if feedback_lost_since is None:
                    feedback_lost_since = now
                if now - feedback_lost_since > loss_grace:
                    fault = {
                        "reason": "joint feedback stale or unavailable",
                        "measured": "no fresh /joint_states",
                        "threshold": f"feedback age <= {feedback_max_age:g}s for <= {loss_grace:g}s",
                        "duration_s": round(now - feedback_lost_since, 3),
                    }
                return False
            feedback_lost_since = None
            q_actual16 = list(q_read)
            q_actual_right = np.asarray(q_read[8:16], dtype=np.float64)
            return True

        def check_tracking(now: float, setpoint: np.ndarray, elapsed_s: float):
            nonlocal over_since, fault, best_remaining, best_remaining_time, stall, stall_armed
            error = float(np.max(np.abs(q_actual_right - setpoint)))
            if error > track_limit:
                if over_since is None:
                    over_since = now
                elif now - over_since >= track_persist:
                    fault = {
                        "reason": "persistent joint tracking error",
                        "measured": f"{error:.4f} rad ({math.degrees(error):.2f} deg)",
                        "threshold": f"{track_limit:.4f} rad ({math.degrees(track_limit):.2f} deg) for {track_persist:g}s",
                        "duration_s": round(now - over_since, 3),
                    }
                    return
            else:
                over_since = None
            remaining = float(np.max(np.abs(final_target - q_actual_right)))
            if remaining <= stall_min:
                best_remaining = remaining
                best_remaining_time = now
                return
            # A stall means there is still a meaningful motion demand but the
            # measured joints stop following it.  Once the commanded setpoint
            # has reached the final target, a persistent measured offset is
            # steady-state tracking error, not a stalled trajectory; judging it
            # here would make ordinary few-degree servo error abort the task.
            command_remaining = float(np.max(np.abs(final_target - setpoint)))
            if command_remaining <= stall_min:
                if remaining < best_remaining - stall_progress:
                    best_remaining = remaining
                    best_remaining_time = now
                return
            # Do not arm stall detection during the slow quintic start-up ramp.
            # Arm it only after the planned setpoint itself has moved beyond
            # stall_progress from the trajectory start; then time the lack of
            # actual progress.
            if not stall_armed:
                setpoint_travel = float(np.max(np.abs(setpoint - plan_start_q)))
                if setpoint_travel <= stall_progress:
                    best_remaining = remaining
                    best_remaining_time = now
                    return
                stall_armed = True
                best_remaining = remaining
                best_remaining_time = now
                return
            if remaining < best_remaining - stall_progress:
                best_remaining = remaining
                best_remaining_time = now
            elif elapsed_s >= stall_grace and now - best_remaining_time >= stall_time:
                stall = True

        def send_target(setpoint: np.ndarray, now: float):
            nonlocal fault
            try:
                outcome = arm.submit_local(left_hold + [float(v) for v in setpoint], ttl_ms=ttl_ms)
            except Exception as exc:
                fault = {
                    "reason": "arm_servo rejected local stream submission",
                    "measured": f"{type(exc).__name__}: {exc}",
                    "threshold": "accepted by ControlSink and active forward controller",
                    "duration_s": 0.0,
                }
                return False
            if not outcome.get("applied"):
                fault = {
                    "reason": "arm_servo rejected or dropped local command",
                    "measured": f"{outcome.get('verdict')}: {outcome.get('reason')}",
                    "threshold": "applied by ControlSink",
                    "duration_s": 0.0,
                }
                return False
            executed.append([float(v) for v in setpoint])
            return True

        try:
            arm.start_local(dry_run=False)
            arm_started = True
            self._moving = True
            self._current_action = kind
            started = time.monotonic()
            index = 0
            while index < len(plan.times):
                if self._stop_event.is_set():
                    stopped = True
                    break
                target_time = plan.times[index]
                delay = started + target_time - time.monotonic()
                if delay > 0.0 and self._stop_event.wait(delay):
                    stopped = True
                    break
                now = time.monotonic()
                # If this thread was delayed, never burst-send every missed
                # sample back-to-back (which would look like an overspeed
                # command to ControlSink).  Jump to the newest due setpoint.
                due_index = index
                while (due_index + 1 < len(plan.times)
                       and started + plan.times[due_index + 1] <= now):
                    due_index += 1
                read_feedback(now)
                if fault is not None:
                    break
                setpoint = np.asarray(plan.waypoints[due_index], dtype=np.float64)
                if not send_target(setpoint, now):
                    break
                last_index = due_index
                check_tracking(now, setpoint, plan.times[due_index])
                if fault is not None or stall:
                    break
                index = due_index + 1
            if not stopped and fault is None and not stall:
                hold_target = np.asarray(plan.waypoints[-1], dtype=np.float64)
                hold_steps = max(1, int(round(settle_hold_s * hz)))
                for hold_index in range(hold_steps):
                    if self._stop_event.is_set():
                        stopped = True
                        break
                    deadline = started + plan.duration + (hold_index + 1) * dt
                    delay = deadline - time.monotonic()
                    if delay > 0.0 and self._stop_event.wait(delay):
                        stopped = True
                        break
                    now = time.monotonic()
                    read_feedback(now)
                    if fault is not None:
                        break
                    if not send_target(hold_target, now):
                        break
                    last_index = len(plan.times) - 1
                    check_tracking(now, hold_target, plan.duration + (hold_index + 1) * dt)
                    if fault is not None or stall:
                        break
        except Exception as exc:
            fault = {
                "reason": "arm stream start/runtime failed",
                "measured": f"{type(exc).__name__}: {exc}",
                "threshold": "live arm_servo start and active controller",
                "duration_s": 0.0,
            }
        finally:
            local_stream = arm_started
            if not local_stream:
                try:
                    local_stream = bool(arm._info().get("local_mode"))
                except Exception:
                    local_stream = False
            if local_stream:
                try:
                    arm.stop_local()
                except Exception as exc:
                    stop_error = f"{type(exc).__name__}: {exc}"
            self._moving = False
            self._current_action = None

        final16 = self._device_safe_joints(0.8)
        if final16 is not None:
            q_actual16 = list(final16)
            q_actual_right = np.asarray(final16[8:16], dtype=np.float64)
        actual_pose = model.pose7(q_actual_right)
        pos_error, rot_error, _ = model.pose_error(target_pose, q_actual_right)
        actual_position = np.asarray(actual_pose[:3], dtype=np.float64)
        spatial_progress = float(np.linalg.norm(actual_position - start_position))
        joint_progress = float(np.max(np.abs(q_actual_right - np.asarray(start_right))))
        if stop_error is not None and fault is None:
            fault = {
                "reason": "controller restore failed after stopping local stream",
                "measured": stop_error,
                "threshold": "controllers restored to their pre-grasp state",
                "duration_s": 0.0,
            }
        if fault is not None:
            state = "FAULT"
        elif stopped:
            state = "STOPPED"
        elif stall:
            state = "STALLED"
        elif pos_error <= tol_pos and rot_error <= tol_rot:
            state = "COMPLETED"
        elif spatial_progress >= min_progress_m or joint_progress >= min_progress_rad:
            state = "PARTIAL"
        else:
            state = "STALLED"

        duration_s = 0.0
        if len(plan.times) > 1:
            duration_s = plan.times[max(0, min(last_index, len(plan.times) - 1))]
        diagnostic = None
        if state == "FAULT":
            fault = fault or {"reason": "unknown arm fault", "measured": None, "threshold": None, "duration_s": 0.0}
            diagnostic = self._diagnostic_locked(
                reason=fault.get("reason", "arm fault"),
                measured=fault.get("measured"),
                threshold=fault.get("threshold"),
                duration_s=fault.get("duration_s"),
            )
        result = {
            "state": state,
            "classification": state,
            "kind": kind,
            "dry_run": False,
            "start_pose_xyzw_m": [round(v, 6) for v in start_pose],
            "target_pose_xyzw_m": [round(v, 6) for v in target_pose],
            "actual_pose_xyzw_m": [round(v, 6) for v in actual_pose],
            "pos_error_m": round(pos_error, 6),
            "rot_error_rad": round(rot_error, 6),
            "pos_tolerance_m": tol_pos,
            "rot_tolerance_rad": tol_rot,
            "spatial_progress_m": round(spatial_progress, 6),
            "joint_progress_rad": round(joint_progress, 6),
            "planned_duration_s": round(plan.duration, 4),
            "executed_time_s": round(duration_s, 4),
            "executed_setpoints": len(executed),
            "hardware_command_sent": bool(executed),
            "stopped": stopped,
            "stall": stall,
            "diagnostic": diagnostic,
            "target_frame": BASE_LINK,
        }
        if fault is not None:
            result["fault"] = fault
        # Fraction of the path the stream actually traversed, used only when a
        # history reversal is interrupted so the remaining history can be kept.
        progress_fraction = 0.0
        if plan.duration > 0.0 and last_index >= 0:
            if last_index >= len(plan.times) - 1:
                progress_fraction = 1.0
            else:
                progress_fraction = float(smoothstep(plan.times[last_index] / plan.duration))
        result["path_fraction"] = round(progress_fraction, 6)

        if record and executed:
            entry = {
                "id": f"grasp_{uuid.uuid4().hex[:12]}",
                "kind": kind,
                "started_at_ms": int(time.time() * 1000),
                "start_q16": list(q16_start),
                "start_q_deg": [round(math.degrees(v), 3) for v in q16_start[8:16]],
                "commands": [list(item) for item in executed],
                "end_q16": list(q_actual16),
                "end_q_deg": [round(math.degrees(v), 3) for v in q_actual16[8:16]],
                "setpoint_end_q": [float(v) for v in plan.final_q],
                "start_pose": [round(v, 6) for v in start_pose],
                "end_pose": [round(v, 6) for v in actual_pose],
                "target_pose": [round(v, 6) for v in target_pose],
                "pos_error_m": round(pos_error, 6),
                "rot_error_rad": round(rot_error, 6),
                "duration_s": round(plan.duration, 4),
                "classification": state,
                "held_after": bool(self._eef_grasp.is_holding("right")),
                "gripper": self._gripper_snapshot(),
                "lift_m": lift_m,
            }
            max_records = int(self._motion_cfg.get("max_history_records", 30))
            if self._initial_q16 is None:
                self._initial_q16 = list(q16_start)
            self._records.append(entry)
            if len(self._records) > max_records:
                del self._records[:-max_records]
                self._history_evicted = True
            result["record_id"] = entry["id"]
            result["history_records"] = len(self._records)
        self._last_result = result
        return result

    def _device_safe_joints(self, max_age_s: float):
        try:
            values = self.device.arm_joint_positions(max_age_s=max_age_s)
        except Exception:
            return None
        if values is None or len(values) != 16:
            return None
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values):
            return None
        return [float(v) for v in values]

    def _dry_run_motion_result(self, plan: TrajectoryPlan, *, kind: str, target_pose: list[float]) -> dict:
        return {
            "state": "dry_run",
            "classification": "DRY_RUN",
            "kind": kind,
            "dry_run": True,
            "planned_trajectory": plan.summary(),
            "target_pose_xyzw_m": [round(v, 6) for v in target_pose],
            "hardware_command_sent": False,
            "hardware_motion": False,
            "completed": False,
            "note": "dry-run only; no real arm motion was commanded",
        }

    # ── task actions (motion) ────────────────────────────────────────────────

    def _pregrasp_plan_locked(self, model, q_right, q_source):
        resolved = self._resolve_target_and_pregrasp(model, q_right, q_source)
        current_pose = resolved["current_pose"]
        pregrasp_pose = resolved["pregrasp_pose"]
        path = self._generate_cartesian_path(model, q_right, current_pose, pregrasp_pose)
        self._validate_path(model, path, "pregrasp")
        plan = self._generate_timed(path)
        return resolved, pregrasp_pose, plan

    def _pregrasp_locked(self) -> dict:
        self._check_stop_locked()
        if self._eef_grasp.is_holding("right"):
            raise TaskError(
                "grasp_holding",
                "right gripper is holding or uncertain; release or place/release before planning a new pregrasp",
            )
        q16, q_source = self._read_q16()
        model, meta = self._load_model()
        q_right = list(q16[8:16])
        resolved, pregrasp_pose, plan = self._pregrasp_plan_locked(model, q_right, q_source)
        if self._dry_run:
            result = self._dry_run_motion_result(plan, kind="pregrasp", target_pose=pregrasp_pose)
            result.update({
                "frame": BASE_LINK,
                "target_mm": [round(v * 1000.0, 3) for v in self._target_pos_m],
                "pregrasp_pose_xyzw_m": [round(v, 6) for v in pregrasp_pose],
                "orientation_source": resolved["orientation_source"],
                "model": meta,
                "warnings": self._warnings(),
            })
            return result
        result = self._execute_trajectory_locked(
            model, plan, kind="pregrasp", target_pose=pregrasp_pose, stage="pregrasp"
        )
        result.update({
            "frame": BASE_LINK,
            "target_mm": [round(v * 1000.0, 3) for v in self._target_pos_m],
            "pregrasp_pose_xyzw_m": [round(v, 6) for v in pregrasp_pose],
            "orientation_source": resolved["orientation_source"],
        })
        return result

    def _approach_plan_locked(self, model, q_right, q_source):
        if self._eef_grasp.is_holding("right"):
            raise TaskError("grasp_holding", "right gripper is holding or uncertain; approach refused")
        resolved = self._resolve_target_and_pregrasp(model, q_right, q_source)
        target_pose = resolved["target_pose"]
        current_pose = resolved["current_pose"]
        path = self._generate_cartesian_path(model, q_right, current_pose, target_pose)
        self._validate_path(model, path, "approach")
        plan = self._generate_timed(path)
        return resolved, target_pose, plan

    def _approach_locked(self) -> dict:
        self._check_stop_locked()
        self._ensure_grasp_plan_locked()
        self._check_stop_locked()
        q16, q_source = self._read_q16()
        model, _meta = self._load_model()
        resolved, target_pose, plan = self._approach_plan_locked(model, list(q16[8:16]), q_source)
        if self._dry_run:
            result = self._dry_run_motion_result(plan, kind="approach", target_pose=target_pose)
            result.update({
                "frame": BASE_LINK,
                "target_mm": [round(v * 1000.0, 3) for v in self._target_pos_m],
                "orientation_source": resolved["orientation_source"],
            })
            return result
        result = self._execute_trajectory_locked(
            model, plan, kind="approach", target_pose=target_pose, stage="approach"
        )
        result.update({
            "frame": BASE_LINK,
            "target_mm": [round(v * 1000.0, 3) for v in self._target_pos_m],
            "planned_plan_id": self._plan_id,
        })
        return result

    def _grasp_locked(self, action: str) -> dict:
        self._check_stop_locked()
        self._ensure_grasp_plan_locked()
        self._check_stop_locked()
        result = self._eef_call(
            "grasp" if action == "grasp" else "hold",
            {"side": "right", "object_width_m": self._width_mm / 1000.0, "force_level": self._force_level},
        )
        if result.get("state") == "dry_run" or self._dry_run:
            return {
                "state": "dry_run",
                "dry_run": True,
                "confirmed_held": False,
                "held": None,
                "outcome": "dry_run",
                "gripper_result": result,
                "hardware_command_sent": False,
            }
        confirmed = result.get("confirmed_held") is True
        outcome = result.get("outcome") or ("held" if confirmed else "uncertain")
        task_state = "COMPLETED" if confirmed else "error"
        response = {
            "state": task_state,
            "dry_run": False,
            "confirmed_held": confirmed,
            "held": result.get("held"),
            "outcome": outcome,
            "grasp_status": result.get("grasp_status"),
            "confidence": (result.get("feedback") or {}).get("confidence"),
            "method": (result.get("feedback") or {}).get("method"),
            "feedback": result.get("feedback"),
            "gripper_result": result,
            "hardware_command_sent": True,
            "held_sides": result.get("held_sides"),
        }
        if not confirmed:
            response["code"] = "grasp_not_confirmed"
            response["error"] = (
                f"grasp not confirmed (outcome={outcome}); lift is blocked; do not treat this as a successful pick"
            )
            self._last_error = response["error"]
            self._last_error_code = "grasp_not_confirmed"
        return response

    def _check_grasp_locked(self) -> dict:
        self._check_stop_locked()
        result = self._check_grasp_result_locked()
        if result.get("state") == "dry_run" or self._dry_run:
            return {"state": "dry_run", "dry_run": True, "confirmed_held": False, "gripper_result": result}
        return {
            "state": "ok",
            "dry_run": False,
            "confirmed_held": result.get("confirmed_held") is True,
            "held": result.get("held"),
            "outcome": result.get("outcome"),
            "grasp_status": result.get("grasp_status"),
            "feedback": result.get("feedback"),
            "confidence": (result.get("feedback") or {}).get("confidence"),
            "method": (result.get("feedback") or {}).get("method"),
            "gripper_result": result,
        }

    def _lift_locked(self, args: dict | None = None) -> dict:
        self._check_stop_locked()
        args = dict(args or {})
        if self._dry_run:
            raise TaskError(
                "dry_run_no_hold",
                "dry-run does not fabricate a confirmed grasp; preview/pick plan includes a lift preview, "
                "but no real lift will be claimed",
            )
        distance_mm = _finite(args.get("distance_mm", float(self._approach_cfg.get("lift_default_m", 0.10)) * 1000.0),
                              "distance_mm")
        max_lift_mm = float(self._approach_cfg.get("lift_max_m", 0.25)) * 1000.0
        if distance_mm <= 0.0 or distance_mm > max_lift_mm:
            raise TaskError(
                "invalid_argument",
                f"distance_mm must be in (0, {max_lift_mm:g}]",
            )
        initial_check = self._check_grasp_result_locked()
        if initial_check.get("confirmed_held") is not True:
            raise TaskError(
                "grasp_not_confirmed",
                "lift refused: fresh finger feedback does not confirm a held object",
                check=initial_check,
                diagnostic=self._diagnostic_locked(
                    reason="grasp confirmation missing before lift",
                    measured=initial_check.get("feedback"),
                    threshold="confirmed_held == true from settled finger position",
                    suggestion="stop; keep the gripper closed; verify object presence and call recover/check_grasp",
                ),
            )
        q16, q_source = self._read_q16()
        if not q_source.startswith("live"):
            raise TaskError("feedback_unavailable", "lift requires fresh measured joints")
        model, _meta = self._load_model()
        q_right = list(q16[8:16])
        current_pose = model.pose7(q_right)
        lift_m = distance_mm / 1000.0
        target_pose = [current_pose[0], current_pose[1], current_pose[2] + lift_m, *current_pose[3:7]]
        path = self._generate_cartesian_path(model, q_right, current_pose, target_pose)
        self._validate_path(model, path, "lift")
        plan = self._generate_timed(path)
        motion_result = self._execute_trajectory_locked(
            model, plan, kind="lift", target_pose=target_pose, stage="lift", lift_m=lift_m
        )
        post_check = self._check_grasp_result_locked()
        motion_state = motion_result.get("state")
        start_pose = motion_result.get("start_pose_xyzw_m") or []
        actual_pose = motion_result.get("actual_pose_xyzw_m") or []
        if len(start_pose) >= 3 and len(actual_pose) >= 3:
            measured_lift_m = float(actual_pose[2]) - float(start_pose[2])
        else:
            measured_lift_m = float(motion_result.get("spatial_progress_m") or 0.0)
        ratio = float(self._approach_cfg.get("lift_partial_min_progress_ratio", 0.75))
        ratio = min(1.0, max(0.0, ratio))
        partial_lift_accepted = (
            motion_state == "PARTIAL" and measured_lift_m >= lift_m * ratio
        )
        response = {
            "state": motion_state,
            "dry_run": False,
            "lift_m": lift_m,
            "measured_lift_m": round(measured_lift_m, 6),
            "lift_motion_state": motion_state,
            "lift_partial_accepted": partial_lift_accepted,
            "frame": BASE_LINK,
            "lift_axis": "+Z base_link",
            "motion": motion_result,
            "pre_lift_check": initial_check,
            "post_lift_check": post_check,
            "confirmed_held": post_check.get("confirmed_held") is True,
            "held": post_check.get("held"),
            "outcome": post_check.get("outcome"),
            "confidence": (post_check.get("feedback") or {}).get("confidence"),
            "method": (post_check.get("feedback") or {}).get("method"),
            "hardware_command_sent": motion_result.get("hardware_command_sent", False),
        }
        if motion_state != "COMPLETED" and not partial_lift_accepted:
            response.update({
                "state": "error",
                "code": "lift_incomplete",
                "error": (
                    f"lift motion ended {motion_state}: position error "
                    f"{motion_result.get('pos_error_m')} m; not claiming a successful lift"
                ),
                "motion": motion_result,
            })
            self._last_error = response["error"]
            self._last_error_code = "lift_incomplete"
        elif post_check.get("confirmed_held") is not True:
            response.update({
                "state": "error",
                "code": "grasp_lost",
                "error": "post-lift finger feedback does not confirm holding; object may have slipped",
                "diagnostic": self._diagnostic_locked(
                    reason="holding lost after lift",
                    measured=post_check.get("feedback"),
                    threshold="confirmed_held == true from settled finger position after lift",
                    suggestion="stop; do not open automatically; inspect the object and call recover/release explicitly",
                ),
            })
            self._last_error = response["error"]
            self._last_error_code = "grasp_lost"
        else:
            response["state"] = "COMPLETED"
            if motion_state != "COMPLETED":
                response["note"] = (
                    "lift motion ended PARTIAL within accepted steady-state progress; "
                    "post-lift gripper feedback still confirms holding"
                )
        return response

    def _release_locked(self) -> dict:
        self._check_stop_locked()
        result = self._eef_call("release", {"side": "right"})
        if result.get("state") == "dry_run" or self._dry_run:
            return {
                "state": "dry_run",
                "dry_run": True,
                "released": False,
                "hardware_command_sent": False,
                "gripper_result": result,
                "note": "dry-run never sends an opening command",
            }
        self._plan_id = None
        self._plan_signature = None
        self._plan_result = None
        return {
            "state": "COMPLETED" if result.get("released") is True else "PARTIAL",
            "dry_run": False,
            "released": bool(result.get("released")),
            "held": False,
            "confirmed_held": False,
            "held_sides": result.get("held_sides"),
            "hardware_command_sent": True,
            "gripper_result": result,
        }

    # ── history: undo / home / place ─────────────────────────────────────────

    def _reverse_record_locked(self, record: dict, *, kind: str) -> dict:
        if record.get("needs_resync"):
            raise TaskError(
                "history_resync_required",
                "the previous reverse was interrupted without fresh joint feedback; "
                "call recover to re-sync the recorded endpoint, then retry",
            )
        q16, q_source = self._read_q16()
        if not q_source.startswith("live"):
            raise TaskError("feedback_unavailable", f"{kind} requires fresh measured joints")
        if self._eef_grasp.is_holding("right") and not bool(self._grasp_cfg.get("allow_history_with_hold", True)):
            raise TaskError(
                "grasp_holding",
                "history reversal refused while holding; place/release first (the gripper is not opened automatically)",
            )
        model, meta = self._load_model()
        q_right = np.asarray(q16[8:16], dtype=np.float64)
        end_q16 = record.get("end_q16") or []
        if len(end_q16) != 16:
            raise TaskError("history_invalid", "history record has no measured end pose")
        bind_tol = float(self._motion_cfg.get("history_rebind_tol_rad", 0.20))
        mismatch = float(np.max(np.abs(q_right - np.asarray(end_q16[8:16]))))
        if mismatch > bind_tol:
            raise TaskError(
                "history_mismatch",
                (
                    f"current right-arm pose differs from the recorded end by {mismatch:.3f} rad "
                    f"(limit {bind_tol:g}); the recorded path is not safe to replay from here"
                ),
                measured_rad=mismatch,
                threshold_rad=bind_tol,
                diagnostic=self._diagnostic_locked(
                    reason="history endpoint mismatch",
                    measured=f"{mismatch:.3f} rad",
                    threshold=f"{bind_tol:g} rad",
                    suggestion="do not force home; re-read status, use recover; if another module moved the arm, re-plan explicitly",
                ),
            )
        commands = [list(q) for q in (record.get("commands") or [])]
        if not commands:
            return {"state": "COMPLETED", "moved": False, "detail": "record had no executed motion"}
        rev = list(reversed(commands))
        start_actual = list(record.get("start_q16") or [])[8:16]
        if len(start_actual) == 8:
            rev.append(list(start_actual))
        path = [[float(v) for v in q_right]]
        for q in rev:
            if float(np.max(np.abs(np.asarray(q) - np.asarray(path[-1])))) > 1e-9:
                path.append([float(v) for v in q])
        if len(path) < 2:
            return {"state": "COMPLETED", "moved": False, "detail": "already at recorded start"}
        first_step = float(np.max(np.abs(np.asarray(path[1]) - np.asarray(path[0]))))
        if first_step > bind_tol:
            raise TaskError(
                "history_step_too_large",
                f"first reverse step {first_step:.3f} rad exceeds history_rebind_tol_rad={bind_tol:g}",
                measured_rad=first_step,
                threshold_rad=bind_tol,
            )
        self._validate_path(model, path, kind)
        plan = self._generate_timed(path)
        target_pose = model.pose7(path[-1])
        result = self._execute_trajectory_locked(
            model, plan, kind=kind, target_pose=target_pose, stage=kind, record=False
        )
        return result

    def _trim_record_to_measured(self, record: dict, q16_now) -> None:
        """Trim commands to the measured current point (never ahead of it)."""
        commands = [list(q) for q in (record.get("commands") or [])]
        current_right = [float(v) for v in q16_now[8:16]]
        if commands:
            current = np.asarray(current_right, dtype=np.float64)
            nearest = min(
                range(len(commands)),
                key=lambda index: float(np.max(np.abs(np.asarray(commands[index]) - current))),
            )
            # Keep only commands before the nearest point and terminate at the
            # measured pose.  This works for any quintic time sampling and
            # avoids appending a current pose behind setpoints that are ahead
            # of it (which would make the history non-monotonic).
            remaining = commands[:nearest] + [current_right]
        else:
            remaining = []
        record["commands"] = remaining
        record["end_q16"] = list(q16_now)
        record["end_q_deg"] = [round(math.degrees(v), 3) for v in q16_now[8:16]]
        record["end_pose"] = None
        record["after_partial_reverse"] = True
        record["needs_resync"] = False

    def _trim_record_after_partial_reverse(self, record: dict, reverse_result: dict, q16_now) -> None:
        """Preserve the executed forward history up to the measured pose.

        If feedback was unavailable at the interruption, flag the record for a
        later re-sync from fresh measured joints (recover) instead of leaving a
        stale endpoint that makes undo/home fail with history_mismatch forever.
        """
        del reverse_result
        if q16_now is None:
            record["needs_resync"] = True
            record["after_partial_reverse"] = True
            return
        self._trim_record_to_measured(record, q16_now)

    def _validate_reverse_chain_locked(self, records: list[dict], q_right_now: np.ndarray, model: RightArmModel):
        bind_tol = float(self._motion_cfg.get("history_rebind_tol_rad", 0.20))
        current = np.asarray(q_right_now, dtype=np.float64)
        for record in reversed(records):
            if record.get("needs_resync"):
                raise TaskError(
                    "history_resync_required",
                    f"record {record.get('id')} was interrupted without fresh joint feedback; "
                    "call recover before undo/home",
                )
            end_q16 = record.get("end_q16") or []
            if len(end_q16) != 16:
                raise TaskError("history_invalid", "history record lacks measured end joints")
            mismatch = float(np.max(np.abs(current - np.asarray(end_q16[8:16]))))
            if mismatch > bind_tol:
                raise TaskError(
                    "history_mismatch",
                    f"record {record.get('id')} endpoint differs by {mismatch:.3f} rad",
                    measured_rad=mismatch,
                    threshold_rad=bind_tol,
                )
            commands = [list(q) for q in (record.get("commands") or [])]
            if commands:
                start_actual = list(record.get("start_q16") or [])[8:16]
                path = [current.tolist(), *list(reversed(commands))]
                if len(start_actual) == 8:
                    path.append(list(start_actual))
                path = [list(v) for v in path]
                first_step = float(np.max(np.abs(np.asarray(path[1]) - np.asarray(path[0]))))
                if first_step > bind_tol:
                    raise TaskError(
                        "history_step_too_large",
                        f"reverse first step of record {record.get('id')} is {first_step:.3f} rad",
                        measured_rad=first_step,
                        threshold_rad=bind_tol,
                    )
                self._validate_path(model, path, "home")
                current = np.asarray(start_actual if len(start_actual) == 8 else path[-1], dtype=np.float64)

    def _undo_locked(self) -> dict:
        self._check_stop_locked()
        if not self._records:
            raise TaskError("history_empty", "there is no recorded arm motion to undo")
        record = self._records[-1]
        result = self._reverse_record_locked(record, kind="undo")
        if result.get("state") == "COMPLETED":
            self._records.pop()
            result["record_id"] = record.get("id")
            result["history_records"] = len(self._records)
            result["holding_preserved"] = True
            result["note"] = "the gripper was not commanded; holding state is preserved"
        else:
            q16 = self._device_safe_joints(0.8)
            if q16 is not None:
                self._trim_record_after_partial_reverse(record, result, q16)
            result["history_records"] = len(self._records)
            result["note"] = "history was truncated to the executed portion; the gripper was not commanded"
        return result

    def _home_locked(self) -> dict:
        self._check_stop_locked()
        if not self._records:
            q16, q_source = self._read_q16()
            if self._initial_q16 is None:
                return {
                    "state": "NO_HISTORY",
                    "classification": "NO_HISTORY",
                    "moved": False,
                    "completed": False,
                    "history_records": 0,
                    "message": (
                        "no recorded arm motions in this task session; "
                        "home cannot verify or return to an initial pose"
                    ),
                    "joints_right_deg": [round(math.degrees(v), 3) for v in q16[8:16]],
                    "holding_preserved": True,
                }
            initial_right = list(self._initial_q16[8:16])
            tol_pos, tol_rot = self._stage_tolerance("home")
            if q_source.startswith("live"):
                model, _meta = self._load_model()
                pos_error, rot_error, _actual = model.pose_error(model.pose7(initial_right), q16[8:16])
            else:
                pos_error = float(np.max(np.abs(np.asarray(q16[8:16]) - np.asarray(initial_right))))
                rot_error = 0.0
            if pos_error <= tol_pos and rot_error <= tol_rot:
                return {
                    "state": "COMPLETED",
                    "classification": "COMPLETED",
                    "moved": False,
                    "completed": True,
                    "history_records": 0,
                    "message": "already at the recorded initial pose; no records remain to replay",
                    "joints_right_deg": [round(math.degrees(v), 3) for v in q16[8:16]],
                    "holding_preserved": True,
                }
            return {
                "state": "error",
                "code": "home_history_unavailable",
                "error": (
                    "recorded arm motions are empty and the measured pose is not at the recorded "
                    "initial pose; the full return path is not available"
                ),
                "classification": "NO_HISTORY",
                "moved": False,
                "completed": False,
                "history_records": 0,
                "measured_pose_error_m": round(pos_error, 6),
                "measured_rotation_error_rad": round(rot_error, 6),
                "joints_right_deg": [round(math.degrees(v), 3) for v in q16[8:16]],
                "holding_preserved": True,
            }
        if self._history_evicted:
            raise TaskError(
                "home_history_unavailable",
                "oldest motion records were evicted by max_history_records; "
                "the full path back to the initial pose is no longer available; "
                "re-plan or use explicit arm control",
                history_records=len(self._records),
            )
        q16, q_source = self._read_q16()
        if not q_source.startswith("live"):
            raise TaskError("feedback_unavailable", "home requires fresh measured joints")
        model, _meta = self._load_model()
        self._validate_reverse_chain_locked(self._records, np.asarray(q16[8:16]), model)
        undone: list[str] = []
        last_result: dict | None = None
        while self._records:
            if self._stop_event.is_set():
                return {
                    "state": "STOPPED",
                    "undone_record_ids": undone,
                    "remaining_records": len(self._records),
                    "holding_preserved": True,
                    "message": "home interrupted; remaining history was preserved",
                    "last_motion": last_result,
                }
            record = self._records[-1]
            result = self._reverse_record_locked(record, kind="home")
            last_result = result
            if result.get("state") == "COMPLETED":
                self._records.pop()
                undone.append(record.get("id"))
                if self._stop_event.is_set():
                    continue
                continue
            q_now = self._device_safe_joints(0.8)
            if q_now is not None:
                self._trim_record_after_partial_reverse(record, result, q_now)
            return {
                "state": result.get("state"),
                "classification": result.get("state"),
                "undone_record_ids": undone,
                "remaining_records": len(self._records),
                "holding_preserved": True,
                "last_motion": result,
                "message": "home did not complete; only the executed portion was removed from history",
            }
        final_q16, _ = self._read_q16()
        initial_q16 = self._initial_q16 or (self._records[0].get("start_q16") if self._records else None)
        final_pos_error = 0.0
        final_rot_error = 0.0
        if initial_q16 is not None:
            final_pos_error, final_rot_error, _final_pose = model.pose_error(
                model.pose7(initial_q16[8:16]), final_q16[8:16]
            )
        tol_pos, tol_rot = self._stage_tolerance("home")
        if final_pos_error > tol_pos or final_rot_error > tol_rot:
            return {
                "state": "PARTIAL",
                "classification": "PARTIAL",
                "code": "home_position_mismatch",
                "undone_record_ids": undone,
                "remaining_records": 0,
                "holding_preserved": True,
                "joints_right_deg": [round(math.degrees(v), 3) for v in final_q16[8:16]],
                "measured_pose_error_m": round(final_pos_error, 6),
                "measured_rotation_error_rad": round(final_rot_error, 6),
                "last_motion": last_result,
                "message": (
                    "all recorded paths were replayed, but the measured pose is still outside "
                    "the home tolerance of the recorded initial pose"
                ),
            }
        return {
            "state": "COMPLETED",
            "classification": "COMPLETED",
            "undone_record_ids": undone,
            "remaining_records": 0,
            "holding_preserved": True,
            "joints_right_deg": [round(math.degrees(v), 3) for v in final_q16[8:16]],
            "measured_pose_error_m": round(final_pos_error, 6),
            "measured_rotation_error_rad": round(final_rot_error, 6),
            "last_motion": last_result,
            "message": "returned along the recorded arm paths; no gripper command was sent",
        }

    def _place_locked(self) -> dict:
        self._check_stop_locked()
        if not self._records:
            raise TaskError("history_empty", "there is no recorded lift to reverse for place")
        record = self._records[-1]
        if record.get("kind") != "lift":
            raise TaskError(
                "no_lift_to_place",
                f"the latest recorded motion is {record.get('kind')!r}, not a lift; nothing safe to lower",
            )
        if self._dry_run:
            raise TaskError("dry_run_no_hold", "dry-run never fabricates a held object or a physical place")
        before = self._check_grasp_result_locked()
        if before.get("confirmed_held") is not True:
            raise TaskError(
                "grasp_not_confirmed",
                "place refused: holding is not confirmed before lowering",
                check=before,
            )
        result = self._reverse_record_locked(record, kind="place")
        if result.get("state") == "COMPLETED":
            self._records.pop()
            post_check = self._check_grasp_result_locked()
            result["placed"] = post_check.get("confirmed_held") is True
            result["released"] = False
            result["record_id"] = record.get("id")
            result["pre_place_check"] = before
            result["post_place_check"] = post_check
            result["history_records"] = len(self._records)
            if post_check.get("confirmed_held") is not True:
                result.update({
                    "state": "error",
                    "classification": "error",
                    "code": "grasp_lost",
                    "error": (
                        "lowering completed, but post-place gripper feedback no longer confirms "
                        "holding the object; not claiming a placed object"
                    ),
                    "suggestion": "do not open automatically; inspect the object and call recover/release explicitly",
                })
                self._last_error = result["error"]
                self._last_error_code = "grasp_lost"
            else:
                result["note"] = (
                    "lowered along the recorded lift path; gripper remains closed; call release explicitly"
                )
        else:
            q_now = self._device_safe_joints(0.8)
            if q_now is not None:
                self._trim_record_after_partial_reverse(record, result, q_now)
            result["placed"] = False
            result["history_records"] = len(self._records)
        return result

    # ── recover / pick ───────────────────────────────────────────────────────

    def _recover_locked(self) -> dict:
        if self.is_moving():
            raise TaskError("busy", "cannot recover while the task is moving; call stop first")
        arm_state = self._arm_servo._info()
        if arm_state.get("local_mode"):
            # A failed start_local can leave a local stream/controller claim
            # behind even when its final state is ready/paused/running.
            self._arm_servo.stop_local()
        elif arm_state.get("state") not in ("idle", "paused"):
            raise TaskError(
                "arm_servo_busy",
                "arm_servo still owns/runs the arms outside this task; stop or pause it before recover",
                arm_servo_state=arm_state.get("state"),
            )
        try:
            ready = self.device.robot_state()
        except Exception as exc:
            raise TaskError("controller_readiness", f"robot_state failed: {exc}")
        if not ready.get("ready_for_motion"):
            raise TaskError(
                "not_ready",
                "controller/hardware/joint state is not ready for motion",
                not_ready_reasons=ready.get("not_ready_reasons"),
                diagnostic=self._diagnostic_locked(
                    reason="recover readiness check failed",
                    measured=ready.get("not_ready_reasons"),
                    threshold="robot_state.ready_for_motion == true",
                    suggestion="verify hardware power/e-stop, ROS domain, controller_manager and /joint_states; retry recover",
                ),
            )
        q16, q_source = self._read_q16()
        if not q_source.startswith("live"):
            raise TaskError("feedback_unavailable", "recover requires fresh measured joints")
        resynced = 0
        for record in self._records:
            if record.get("needs_resync"):
                self._trim_record_to_measured(record, q16)
                resynced += 1
        model, meta = self._load_model(strict_live=False)
        self._stop_event.clear()
        self._last_error = None
        self._last_error_code = None
        return {
            "state": "ok",
            "recovered": True,
            "dry_run": self._dry_run,
            "joint_state_source": q_source,
            "joints_right_deg": [round(math.degrees(v), 3) for v in q16[8:16]],
            "tcp_pose_xyzw_m": [round(v, 6) for v in model.pose7(q16[8:16])],
            "model": meta,
            "gripper": self._gripper_snapshot(),
            "history_records": len(self._records),
            "history_resynced_records": resynced,
            "holding_preserved": True,
            "note": "readiness rechecked; holding latch and recorded history were preserved",
        }

    def _pick_locked(self, args: dict) -> dict:
        self._check_stop_locked()
        if self._eef_grasp.is_holding("right"):
            raise TaskError(
                "grasp_holding",
                "right gripper is holding or uncertain; release before starting a new pick",
                history_records=len(self._records),
                recovery="place/release explicitly or home with the gripper preserved; do not start a new open",
            )
        target_args = {
            "x": args.get("x"), "y": args.get("y"), "z": args.get("z"),
            "unit": args.get("unit", "mm"),
        }
        if args.get("orientation_xyzw") is not None:
            target_args["orientation_xyzw"] = args.get("orientation_xyzw")
        self._apply_target_locked(target_args)
        if args.get("width_mm") is None:
            raise TaskError("width_not_set", "pick requires width_mm")
        self._set_width_action({"width_mm": args.get("width_mm")})
        if args.get("force_level") is not None:
            self._set_force_action({"force_level": args.get("force_level")})
        self._check_stop_locked()
        if self._dry_run:
            preview = self._preview_locked()
            return {
                "state": "dry_run",
                "dry_run": True,
                "planned": True,
                "completed": False,
                "confirmed_held": False,
                "held": None,
                "hardware_command_sent": False,
                "hardware_motion": False,
                "frame": BASE_LINK,
                "target_mm": preview.get("target_mm"),
                "width_mm": self._width_mm,
                "force_level": self._force_level,
                "steps": {
                    "pregrasp": preview.get("trajectories", {}).get("pregrasp"),
                    "approach": preview.get("trajectories", {}).get("approach"),
                    "grasp": preview.get("selected_plan"),
                    "lift_preview": preview.get("trajectories", {}).get("lift_preview"),
                },
                "preview": preview,
                "note": "dry-run planned all stages and sent NO hardware command; it does not claim a successful pick",
            }
        # Live pick uses one resolved target orientation for pregrasp + approach.
        q16, q_source = self._read_q16()
        model, _meta = self._load_model()
        resolved = self._resolve_target_and_pregrasp(model, list(q16[8:16]), q_source)
        target_pose = resolved["target_pose"]
        pregrasp_pose = resolved["pregrasp_pose"]
        steps: list[dict] = []
        try:
            pregrasp_plan = self._generate_cartesian_path(
                model, list(q16[8:16]), resolved["current_pose"], pregrasp_pose
            )
            self._validate_path(model, pregrasp_plan, "pregrasp")
            pregrasp_plan = self._generate_timed(pregrasp_plan)
            pregrasp_result = self._execute_trajectory_locked(
                model, pregrasp_plan, kind="pregrasp", target_pose=pregrasp_pose, stage="pregrasp"
            )
            steps.append({"stage": "pregrasp", "result": pregrasp_result})
            # A position-controlled arm can finish with a small steady-state
            # offset that is classified PARTIAL.  The approach below is
            # re-planned from the measured joints and the grasp result is
            # gated by fresh gripper feedback, so PARTIAL is a usable handoff
            # here; FAULT/STALLED/STOPPED still stop the pick.
            if not self._handoff_acceptable("pregrasp", pregrasp_result):
                raise TaskError(
                    "pregrasp_incomplete",
                    f"pick stopped at pregrasp: {pregrasp_result.get('state')}",
                    motion=pregrasp_result,
                )

            prepared = self._prepare_grasp_locked(rationale="automatic pick: width-based pre-open")
            steps.append({"stage": "open", "result": {
                "plan_id": prepared.get("plan_id"),
                "preshape_width_mm": prepared.get("preshape_width_mm"),
                "preshape_position": prepared.get("preshape_position"),
                "hardware_command_sent": True,
            }})

            q_after, q_source_after = self._read_q16()
            approach_start_pose = model.pose7(q_after[8:16])
            approach_path = self._generate_cartesian_path(
                model, list(q_after[8:16]), approach_start_pose, target_pose
            )
            self._validate_path(model, approach_path, "approach")
            approach_plan = self._generate_timed(approach_path)
            approach_result = self._execute_trajectory_locked(
                model, approach_plan, kind="approach", target_pose=target_pose, stage="approach"
            )
            steps.append({"stage": "approach", "result": approach_result})
            # As with pregrasp, a normal few-degree servo offset can leave the
            # measured TCP slightly outside the completion tolerance.  Closing
            # the gripper is still safe to attempt: success is never inferred
            # from motion, only from the real finger-position feedback below.
            if not self._handoff_acceptable("approach", approach_result):
                raise TaskError(
                    "approach_incomplete",
                    f"pick stopped at approach: {approach_result.get('state')}",
                    motion=approach_result,
                )

            grasp_result = self._grasp_locked("grasp")
            steps.append({"stage": "grasp", "result": grasp_result})
            if grasp_result.get("state") != "COMPLETED":
                raise TaskError(
                    "grasp_not_confirmed",
                    grasp_result.get("error") or "grasp was not confirmed; lift blocked",
                    grasp=grasp_result,
                )

            lift_result = self._lift_locked({
                "distance_mm": args.get("distance_mm", float(self._approach_cfg.get("lift_default_m", 0.10)) * 1000.0)
            })
            steps.append({"stage": "lift", "result": lift_result})
            if lift_result.get("state") != "COMPLETED":
                raise TaskError(
                    lift_result.get("code") or "lift_failed",
                    lift_result.get("error") or "lift failed",
                    lift=lift_result,
                )
            self._last_error = None
            self._last_error_code = None
            return {
                "state": "COMPLETED",
                "classification": "COMPLETED",
                "dry_run": False,
                "completed": True,
                "confirmed_held": True,
                "held": True,
                "hardware_command_sent": True,
                "frame": BASE_LINK,
                "target_mm": [round(v * 1000.0, 3) for v in self._target_pos_m],
                "width_mm": self._width_mm,
                "force_level": self._force_level,
                "orientation_source": resolved["orientation_source"],
                "lift_m": lift_result.get("lift_m"),
                "steps": steps,
                "post_lift_check": lift_result.get("post_lift_check"),
                "history_records": len(self._records),
                "next_commands": ["place", "release", "home"],
            }
        except TaskError as exc:
            self._last_error = str(exc)
            self._last_error_code = exc.code
            result = {
                "state": "error",
                "code": exc.code,
                "error": str(exc),
                "dry_run": False,
                "completed": False,
                "confirmed_held": bool(self._eef_grasp.is_holding("right")),
                "held": self._eef_grasp.is_holding("right"),
                "steps": steps,
                "history_records": len(self._records),
                "recovery": "keep the gripper state; call status then recover/release explicitly. Do not treat this pick as lifted success.",
            }
            result.update(exc.extra)
            return result

"""High-level TRON2 robot controller API shared by Web routes and RUA modules."""

from __future__ import annotations

import asyncio
from collections import deque
from datetime import datetime
import logging
import math
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple
import uuid

from ...core import active_trace
from . import rotation
from .cameras import CameraHub
from .constants import (
    ARM_JOINT_LABELS_ZH,
    ARM_JOINT_NAMES,
    ARM_LOWER_DEG,
    ARM_UPPER_DEG,
    BASE_FRAME,
    CAMERA_ORDER,
    DEFAULT_GRIPPER_FORCE,
    DEFAULT_GRIPPER_OPENING_MM,
    DEFAULT_GRIPPER_SPEED,
    DEFAULT_HEAD_PITCH_DEG,
    DEFAULT_HEAD_YAW_DEG,
    DEFAULT_LEFT_ARM_DEG,
    DEFAULT_RIGHT_ARM_DEG,
    GRIPPER_MAX_OPENING_MM,
    HEAD_COORDINATE_CONVENTION,
    HEAD_PITCH_DEG_LIMITS,
    HEAD_YAW_DEG_LIMITS,
    MOVE_P_BOUNDS_M,
    TCP_FRAMES,
    gripper_mm_to_raw,
    head_user_deg_to_vendor_rad,
    head_vendor_rad_to_user_deg,
)
from .transport import (
    MotionCancelledBeforeSend,
    RobotControlError,
    Tron2Transport,
    check_motion_cancelled,
    format_pose_dict,
    motion_cancel_scope,
    validate_movep_pose,
)

LOG = logging.getLogger("rua.robot.controller")

# Segmented MoveP closed-loop parameters (matched to TRON2 repeatability, IK cadence & settle dynamics).
SEGMENT_TIME_S = 0.20
SEGMENT_WAIT_S = 0.24        # 40ms scheduling margin so firmware finishes prior segment before next arrives
FAIL_REMOTE_RETRY_WAIT_S = 0.25
LINEAR_STEP_M = 0.020        # 0.10 m/s
ANGULAR_STEP_RAD = 0.10      # 0.50 rad/s
POSE_POLL_S = 0.08
POSE_TOL_POS_M = 0.015       # 15 mm (accounts for TRON2 static gravity compliance at extended reach)
POSE_TOL_ANG_RAD = math.radians(3.5)
REFINE_TOL_POS_M = 0.004
REFINE_TOL_ANG_RAD = 0.025
MAX_FINAL_REFINEMENTS = 2
MAX_SEGMENT_LOOP_S = 24.0
MAX_STALLED_SEGMENTS = 2
PEER_POS_DRIFT_M = 0.025
PEER_ANG_DRIFT_RAD = math.radians(10.0)
SETTLE_WINDOW_S = 0.55
SETTLE_TIMEOUT_S = 4.0
SETTLE_POS_EXCURSION_M = 0.0018
SETTLE_ANG_EXCURSION_RAD = 0.021     # ~1.2 deg
SETTLE_DRIFT_POS_M = 0.0008          # early-third vs late-third drift guard against slow creep
SETTLE_DRIFT_ANG_RAD = 0.009         # ~0.5 deg
SETTLE_JOINT_VEL_TOL = 0.045         # rad/s: confirm active arm 7 joints physically stopped
POST_MOTION_STABILIZE_S = 0.25       # post-settle damping + TRON2 camera pipeline flush

JOINT_ARRIVAL_TOL_DEG = 2.0
JOINT_STATIC_TOL_DEG = 2.5
JOINT_VELOCITY_TOL = 0.05
JOINT_SETTLE_S = 0.40
JOINT_STATIC_SETTLE_S = 0.60
JOINT_ARRIVAL_GRACE_S = 8.0

GRIPPER_POLL_S = 0.10
GRIPPER_TOL_MM = 1.8
GRIPPER_SETTLE_EXCURSION_MM = 0.8
GRIPPER_SETTLE_S = 0.50
GRIPPER_START_GRACE_S = 1.10
GRIPPER_TIMEOUT_S = 6.0
GRIPPER_POST_STABILIZE_S = 0.20


def _clip_translation(
    start: Sequence[float],
    delta: Sequence[float],
    bounds: Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]],
) -> Tuple[List[float], bool]:
    """Clip translation ray to Cartesian workspace box while preserving direction."""
    raw = [a + d for a, d in zip(start, delta)]
    if all(lo <= v <= hi for v, (lo, hi) in zip(raw, bounds)):
        return raw, False
    # Allow up to 10mm static-sag grace outside box bounds so inward recovery moves aren't deadlocked.
    sag_grace = 0.010
    if not all(lo - sag_grace <= a <= hi + sag_grace for a, (lo, hi) in zip(start, bounds)):
        raise RobotControlError(
            "当前末端位置已超出 MoveP 工作空间，请先通过关节控制回到安全范围或使用绝对位姿",
            code="start_out_of_bounds",
        )
    clamped_start = [min(hi, max(lo, a)) for a, (lo, hi) in zip(start, bounds)]
    frac = 1.0
    for a, d, v, (lo, hi) in zip(clamped_start, delta, raw, bounds):
        if v < lo and d < 0:
            frac = min(frac, (lo - a) / d)
        elif v > hi and d > 0:
            frac = min(frac, (hi - a) / d)
    frac = max(0.0, min(1.0, frac))
    clipped = [min(hi, max(lo, a + d * frac)) for a, d, (lo, hi) in zip(clamped_start, delta, bounds)]
    return clipped, True


def _pose_near(a: Sequence[float], b: Sequence[float], pos_tol: float, ang_tol: float) -> bool:
    return math.dist(a[:3], b[:3]) <= pos_tol and rotation.angle_between(a[3:], b[3:]) <= ang_tol


def _mean_pose(poses: Sequence[Sequence[float]]) -> List[float]:
    """Average nearby xyz + xyzw poses with aligned quaternion hemisphere."""
    n = len(poses)
    mean_xyz = [sum(p[i] for p in poses) / n for i in range(3)]
    q0 = poses[0][3:]
    aligned = [
        p[3:] if sum(a * b for a, b in zip(q0, p[3:])) >= 0.0 else [-v for v in p[3:]]
        for p in poses
    ]
    raw_q = [sum(q[i] for q in aligned) / n for i in range(4)]
    q_norm = rotation.normalize(raw_q)
    return [*mean_xyz, *q_norm]


def _pose_window_settled(
    window: Deque[Tuple[float, List[float]]],
    min_window_s: float = SETTLE_WINDOW_S,
) -> bool:
    """True only when both total excursion and early-vs-late drift stay below strict thresholds."""
    min_samples = 3 if min_window_s < 0.30 else 4
    if len(window) < min_samples:
        return False
    first_t, first_pose = window[0]
    span = window[-1][0] - first_t
    if span < min_window_s:
        return False
    if any(not _pose_near(p, first_pose, SETTLE_POS_EXCURSION_M, SETTLE_ANG_EXCURSION_RAD) for _, p in window):
        return False
    third = span / 3.0
    early = [p for t, p in window if t <= first_t + third]
    late = [p for t, p in window if t >= window[-1][0] - third]
    if not early or not late:
        return False
    return _pose_near(_mean_pose(early), _mean_pose(late), SETTLE_DRIFT_POS_M, SETTLE_DRIFT_ANG_RAD)


def _plan_movep_segment(
    start: Sequence[float],
    goal: Sequence[float],
    *,
    step_scale: float = 1.0,
) -> Tuple[List[float], bool]:
    max_lin = LINEAR_STEP_M * step_scale
    max_ang = ANGULAR_STEP_RAD * step_scale
    dist = math.dist(start[:3], goal[:3])
    ang = rotation.angle_between(start[3:], goal[3:])
    if dist <= max_lin + 1e-9 and ang <= max_ang + 1e-9:
        return list(goal), True
    ratio = min(
        1.0,
        max_lin / dist if dist > 0 else 1.0,
        max_ang / ang if ang > 0 else 1.0,
    )
    if ratio >= 1.0:
        return list(goal), True
    xyz = [a + ratio * (b - a) for a, b in zip(start[:3], goal[:3])]
    q, _ = rotation.slerp_limit(start[3:], goal[3:], ang * ratio)
    return [*xyz, *q], False


def _payload_sag_m(x_m: float, payload_sag_mm: float) -> float:
    """TRON2 bottle measurements (reach, sag) in mm: (400, 8), (500, 11), (665, 17)."""
    dx_mm = x_m * 1000.0 - 500.0
    curve_mm = 11.0 + dx_mm * (3.0 / 100.0 if dx_mm < 0.0 else 6.0 / 165.0)
    return min(0.018, max(0.0, curve_mm * (payload_sag_mm / 11.0) / 1000.0))


def _loaded_movep_segment(
    arm: str, start: Sequence[float], goal: Sequence[float], payload_sag_mm: float, *, half: bool
) -> Tuple[List[float], bool]:
    """Bias each physical waypoint, keeping the *command* within one step of the measured TCP."""
    nominal, final = _plan_movep_segment(start, goal)
    z_min, z_max = MOVE_P_BOUNDS_M[arm][2]

    def command_xyz(fraction: float) -> List[float]:
        x, y, z = [a + fraction * (b - a) for a, b in zip(start[:3], nominal[:3])]
        return [x, y, min(z_max, max(z_min, z + _payload_sag_m(x, payload_sag_mm)))]

    # A near-vertical lift at full reach has only a few mm of net rise
    # available. Applying the rise fraction to lateral servo error as well
    # would accumulate sideways drift on every segment.
    lateral = math.dist(start[:2], goal[:2])
    if 0 < lateral <= 0.009 and goal[2] > start[2] and not half:
        x, y = goal[:2]
        z = min(z_max, goal[2] + _payload_sag_m(x, payload_sag_mm))
        limit = start[2] + math.sqrt(LINEAR_STEP_M**2 - lateral**2) - 1e-9
        q, limited = rotation.slerp_limit(start[3:], goal[3:], ANGULAR_STEP_RAD)
        return [x, y, min(limit, z), *q], z <= limit and not limited

    # Shorten the physical step, never the static offset. Scaling both would
    # accumulate a downward error at every intermediate horizontal waypoint.
    fraction = 1.0
    if math.dist(start[:3], command_xyz(fraction)) > LINEAR_STEP_M:
        lo, hi = 0.0, 1.0
        for _ in range(20):
            mid = (lo + hi) / 2.0
            if math.dist(start[:3], command_xyz(mid)) <= LINEAR_STEP_M:
                lo = mid
            else:
                hi = mid
        fraction = lo
    if half:
        fraction *= 0.5
    # Under load the orientation drifts on each step too. Keep the independent
    # angular limit, and still halve it for the firmware fallback.
    angle = ANGULAR_STEP_RAD * (0.5 if half else 1.0)
    q, limited = rotation.slerp_limit(start[3:], goal[3:], angle)
    return [*command_xyz(fraction), *q], final and fraction == 1.0 and not limited


async def _wait_interruptible(event: asyncio.Event, delay_s: float) -> None:
    if delay_s <= 0:
        return
    try:
        await asyncio.wait_for(event.wait(), timeout=delay_s)
    except asyncio.TimeoutError:
        pass


class RobotController:
    """Thread-safe / asyncio-safe high-level interface to TRON2 hardware and cameras."""

    def __init__(self, transport: Tron2Transport, cameras: CameraHub) -> None:
        self.transport = transport
        self.cameras = cameras
        self._motion_lock = asyncio.Lock()
        self.operator_task: Optional[asyncio.Task] = None
        self.operator_stop: Optional[asyncio.Event] = None
        self._active_motion: Optional[Dict[str, Any]] = None
        self._cancel_event: Optional[asyncio.Event] = None
        self._done_event: Optional[asyncio.Event] = None
        self._history: Deque[Dict[str, Any]] = deque(maxlen=100)

        # Lock-free telemetry state for VLA recorder (15 Hz action_states tagging & authoritative targets).
        self._motion_phase: str = "idle"  # "idle" | "moving" | "settling"
        self._motion_source: str = "tron2_rua_hold"
        self._commanded_eef_poses: Dict[str, Optional[List[float]]] = {"left": None, "right": None}
        self._commanded_gripper_norm: Dict[str, Optional[float]] = {"left": None, "right": None}
        self._commanded_joints_rad: Optional[List[float]] = None
        self._last_command_at: Optional[float] = None

    def _set_motion_phase(self, phase: str, source: Optional[str] = None) -> None:
        self._motion_phase = phase
        if source is not None:
            self._motion_source = source
        if self._active_motion is not None:
            self._active_motion["phase"] = phase
            self._active_motion["motion_active"] = phase == "moving"

    def get_action_state_snapshot(self) -> Dict[str, Any]:
        """Thread-safe snapshot of current motion phase and authoritative commanded targets."""
        phase = self._motion_phase
        active = self._active_motion
        cmd_left = self._commanded_eef_poses.get("left")
        cmd_right = self._commanded_eef_poses.get("right")
        cmd_joints = self._commanded_joints_rad
        return {
            "phase": phase,
            "motion_active": phase == "moving",
            "action_source": self._motion_source,
            "active_action": active.get("action") if isinstance(active, dict) else None,
            "commanded_eef_poses": {
                "left": list(cmd_left) if cmd_left is not None else None,
                "right": list(cmd_right) if cmd_right is not None else None,
            },
            "commanded_gripper_norm": {
                "left": self._commanded_gripper_norm.get("left"),
                "right": self._commanded_gripper_norm.get("right"),
            },
            "commanded_joints_rad": list(cmd_joints) if cmd_joints is not None else None,
            "commanded_at": self._last_command_at,
        }

    def get_defaults(self) -> Dict[str, Any]:
        return {
            "head": {
                "pitch_deg": DEFAULT_HEAD_PITCH_DEG,
                "yaw_deg": DEFAULT_HEAD_YAW_DEG,
                "pitch_limits_deg": list(HEAD_PITCH_DEG_LIMITS),
                "yaw_limits_deg": list(HEAD_YAW_DEG_LIMITS),
                "convention": HEAD_COORDINATE_CONVENTION,
            },
            "joints": {
                "left_deg": list(DEFAULT_LEFT_ARM_DEG),
                "right_deg": list(DEFAULT_RIGHT_ARM_DEG),
                "names": list(ARM_JOINT_NAMES),
                "labels_zh": list(ARM_JOINT_LABELS_ZH),
                "lower_deg": list(ARM_LOWER_DEG),
                "upper_deg": list(ARM_UPPER_DEG),
            },
            "gripper": {
                "opening_mm": DEFAULT_GRIPPER_OPENING_MM,
                "max_opening_mm": GRIPPER_MAX_OPENING_MM,
                "default_speed": DEFAULT_GRIPPER_SPEED,
                "default_force": DEFAULT_GRIPPER_FORCE,
            },
            "eef": {
                "frame": BASE_FRAME,
                "tcp_frames": dict(TCP_FRAMES),
                "workspace_m": {
                    side: [[lo, hi] for lo, hi in bounds]
                    for side, bounds in MOVE_P_BOUNDS_M.items()
                },
            },
            "cameras": list(CAMERA_ORDER),
        }

    def get_action_history(self, limit: int = 50) -> List[Dict[str, Any]]:
        items = list(self._history)
        return items[-max(1, min(limit, 100)) :][::-1]

    async def get_state(self, *, fresh: bool = False) -> Dict[str, Any]:
        if fresh and self.transport.connected:
            await self.transport.get_joint_state()
            await self.transport.get_move_pose()
            await self.transport.get_gripper_state()
        snap = self.transport.snapshot()
        snap["motion"] = {
            "busy": self._active_motion is not None,
            "motion_active": self._motion_phase == "moving",
            "phase": self._motion_phase,
            "active": dict(self._active_motion) if self._active_motion else None,
        }
        snap["cameras"] = self.cameras.list_info() if self.cameras is not None else []
        snap["defaults"] = self.get_defaults()
        return snap

    async def capture_cameras(
        self,
        cameras: Optional[Sequence[str]] = None,
        *,
        bbox: Optional[Sequence[float]] = None,
        scale: str = "full",
        as_base64: bool = False,
    ) -> Dict[str, Any]:
        return await self.cameras.capture_many(cameras, bbox=bbox, scale=scale, as_base64=as_base64)

    def claim(self, stop: asyncio.Event) -> None:
        if self.operator_task or self._active_motion:
            raise RuntimeError("机器人正忙")
        self.operator_task = asyncio.current_task()
        self.operator_stop = stop

    def release(self) -> None:
        if self.operator_task is asyncio.current_task():
            self.operator_task = self.operator_stop = None

    async def cancel_motion(self) -> Dict[str, Any]:
        if self.operator_stop:
            self.operator_stop.set()
        if self._cancel_event is None or self._active_motion is None:
            return {"cancelled": False, "message": "当前没有正在执行的运动"}
        self._cancel_event.set()
        done_event = self._done_event
        if done_event is not None:
            try:
                await asyncio.wait_for(done_event.wait(), timeout=1.5)
            except asyncio.TimeoutError:
                pass
        return {
            "cancelled": True,
            "busy": self._active_motion is not None,
            "message": "已发送取消信号",
        }

    def _record_action(self, action_id: str, action: str, params: Dict[str, Any], result: Dict[str, Any]) -> None:
        self._history.append(
            {
                "action_id": action_id,
                "timestamp": datetime.now().astimezone().isoformat(timespec="seconds"),
                "action": action,
                "status": result.get("status", "unknown"),
                "elapsed_s": result.get("elapsed_s"),
                "params": params,
                "summary": result.get("message") or result.get("reason") or "",
            }
        )

    async def _run_exclusive(
        self,
        action: str,
        params: Dict[str, Any],
        coro_factory,
    ) -> Dict[str, Any]:
        if self.operator_task and (
            self.operator_task is not asyncio.current_task()
            or (self.operator_stop is not None and self.operator_stop.is_set())
        ):
            raise RobotControlError("RUA 占用控制权或已停止", code="motion_busy", motion_sent=False, http_status=409)
        if self._motion_lock.locked():
            raise RobotControlError(
                f"当前正在执行其他动作（{(self._active_motion or {}).get('action', 'unknown')}），请等待完成或先取消",
                code="motion_busy",
                motion_sent=False,
                http_status=409,
            )
        async with self._motion_lock:
            action_id = f"act_{uuid.uuid4().hex[:10]}"
            started = time.monotonic()
            cancel_event = asyncio.Event()
            done_event = asyncio.Event()
            self._cancel_event = cancel_event
            self._done_event = done_event
            self._active_motion = {
                "action_id": action_id,
                "action": action,
                "started_at": time.time(),
            }
            try:
                LOG.info("Action start %s (%s) params=%s", action_id, action, params)
                with self.transport.fast_poll_lease(), motion_cancel_scope(cancel_event, self.operator_stop):
                    try:
                        result = await coro_factory(cancel_event)
                    except MotionCancelledBeforeSend:
                        # A combined reset may have completed earlier stages.
                        result = {
                            "status": "cancelled",
                            "motion_sent": None if action == "reset_all_defaults" else False,
                            "settled": False,
                            "message": "动作已取消，当前指令未下发",
                        }
                result.setdefault("action_id", action_id)
                result.setdefault("action", action)
                result["elapsed_s"] = round(time.monotonic() - started, 3)
                self._record_action(action_id, action, params, result)
                LOG.info(
                    "Action done %s (%s) status=%s elapsed=%.3fs msg=%s",
                    action_id,
                    action,
                    result.get("status"),
                    result["elapsed_s"],
                    result.get("message") or "",
                )
                return result
            except RobotControlError as exc:
                elapsed_s = round(time.monotonic() - started, 3)
                LOG.warning("Action error %s (%s) code=%s elapsed=%.3fs: %s", action_id, action, exc.code, elapsed_s, exc)
                self._record_action(
                    action_id,
                    action,
                    params,
                    {
                        "status": "error",
                        "elapsed_s": elapsed_s,
                        "reason": str(exc),
                    },
                )
                raise
            finally:
                self._set_motion_phase("idle", "tron2_rua_hold")
                self._active_motion = None
                self._cancel_event = None
                done_event.set()

    # ── Joint Control ──────────────────────────────────────────────────────────

    async def _execute_move_joints_inner(
        self,
        left_deg: Optional[Sequence[float]],
        right_deg: Optional[Sequence[float]],
        duration_s: Optional[float],
        wait: bool,
        cancel_event: asyncio.Event,
    ) -> Dict[str, Any]:
        if left_deg is None and right_deg is None:
            raise RobotControlError("至少需要提供左臂或右臂的目标关节角度", code="invalid_joints")
        if left_deg is not None and len(left_deg) != 7:
            raise RobotControlError("左臂目标必须包含 7 个关节角度", code="invalid_joints")
        if right_deg is not None and len(right_deg) != 7:
            raise RobotControlError("右臂目标必须包含 7 个关节角度", code="invalid_joints")

        self.transport.ensure_motion_ready()
        current = await self.transport.get_joint_state()
        check_motion_cancelled()
        cur_rad = list(current["q"][:14])
        target_rad = list(cur_rad)
        if left_deg is not None:
            target_rad[:7] = [math.radians(float(v)) for v in left_deg]
        if right_deg is not None:
            target_rad[7:14] = [math.radians(float(v)) for v in right_deg]

        max_delta_deg = max(abs(math.degrees(a - b)) for a, b in zip(target_rad, cur_rad))
        if max_delta_deg < 0.05:
            return {
                "status": "completed",
                "motion_sent": False,
                "no_op": True,
                "settled": True,
                "max_delta_deg": round(max_delta_deg, 3),
                "target_deg": {
                    "left": [round(math.degrees(v), 2) for v in target_rad[:7]],
                    "right": [round(math.degrees(v), 2) for v in target_rad[7:14]],
                },
                "actual_deg": {
                    "left": [round(math.degrees(v), 2) for v in cur_rad[:7]],
                    "right": [round(math.degrees(v), 2) for v in cur_rad[7:14]],
                },
                "message": "关节已在目标位置附近，无需运动",
            }

        dur = (
            float(duration_s)
            if duration_s is not None
            else round(max(1.5, min(15.0, max_delta_deg / 25.0 + 0.5)), 2)
        )
        self._commanded_eef_poses = {"left": None, "right": None}
        self._commanded_joints_rad = list(target_rad) + list(current["q"][14:16])
        self._last_command_at = time.time()
        self._set_motion_phase("moving", "tron2_rua_movej")
        await self.transport.send_movej(target_rad, dur)
        if not wait:
            return {
                "status": "accepted",
                "motion_sent": True,
                "duration_s": dur,
                "message": f"MoveJ 已下发（预计 {dur:.1f}s）",
            }

        return await self._wait_joints_arrival(target_rad, dur, cancel_event)

    async def _wait_joints_arrival(
        self,
        target_rad_14: List[float],
        duration_s: float,
        cancel_event: asyncio.Event,
    ) -> Dict[str, Any]:
        started = time.monotonic()
        not_before = started + duration_s
        deadline = not_before + JOINT_ARRIVAL_GRACE_S
        stable_since: Optional[float] = None
        static_since: Optional[float] = None
        static_anchor: Optional[List[float]] = None
        last_q = target_rad_14
        max_err = 999.0
        settled = False

        while time.monotonic() < deadline:
            if cancel_event.is_set():
                state = await self.transport.get_joint_state()
                cur_q = state["q"][:14]
                return {
                    "status": "cancelled",
                    "motion_sent": True,
                    "settled": False,
                    "duration_s": duration_s,
                    "actual_deg": {
                        "left": [round(math.degrees(v), 2) for v in cur_q[:7]],
                        "right": [round(math.degrees(v), 2) for v in cur_q[7:14]],
                    },
                    "message": "已取消等待（MoveJ 轨迹由底层平滑结束）",
                }
            state = await self.transport.get_joint_state()
            last_q = state["q"][:14]
            dq = state["dq"][:14]
            now = time.monotonic()
            if now >= not_before and self._motion_phase == "moving":
                self._set_motion_phase("settling", "tron2_rua_movej")
            max_err = max(abs(math.degrees(a - b)) for a, b in zip(last_q, target_rad_14))
            slow = all(abs(v) <= JOINT_VELOCITY_TOL for v in dq)

            if now >= not_before and max_err <= JOINT_ARRIVAL_TOL_DEG and slow:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= JOINT_SETTLE_S:
                    settled = True
                    break
            else:
                stable_since = None

            # Secondary static-rest detector: avoid hanging 8s if joints stopped with minor static offset.
            if now >= not_before + 1.0 and slow:
                if static_anchor is None or max(abs(math.degrees(a - b)) for a, b in zip(last_q, static_anchor)) > 0.25:
                    static_anchor = list(last_q)
                    static_since = now
                elif static_since is not None and now - static_since >= JOINT_STATIC_SETTLE_S:
                    settled = True
                    break
            else:
                static_anchor = None
                static_since = None

            await _wait_interruptible(cancel_event, 0.08)

        if settled and not cancel_event.is_set():
            self._set_motion_phase("settling", "tron2_rua_movej")
            await _wait_interruptible(cancel_event, POST_MOTION_STABILIZE_S)
            try:
                state = await self.transport.get_joint_state()
                last_q = state["q"][:14]
                max_err = max(abs(math.degrees(a - b)) for a, b in zip(last_q, target_rad_14))
            except Exception:
                pass

        try:
            await self.transport.get_move_pose()
        except Exception:
            pass

        reached = max_err <= (JOINT_STATIC_TOL_DEG if settled else JOINT_ARRIVAL_TOL_DEG)
        if settled and reached:
            return {
                "status": "completed",
                "motion_sent": True,
                "target_reached": True,
                "settled": True,
                "duration_s": duration_s,
                "max_error_deg": round(max_err, 3),
                "target_deg": {
                    "left": [round(math.degrees(v), 2) for v in target_rad_14[:7]],
                    "right": [round(math.degrees(v), 2) for v in target_rad_14[7:14]],
                },
                "actual_deg": {
                    "left": [round(math.degrees(v), 2) for v in last_q[:7]],
                    "right": [round(math.degrees(v), 2) for v in last_q[7:14]],
                },
                "message": f"关节已到位（最大偏差 {max_err:.2f}°）",
            }
        return {
            "status": "completed_with_warning",
            "motion_sent": True,
            "target_reached": reached,
            "settled": settled,
            "duration_s": duration_s,
            "max_error_deg": round(max_err, 3),
            "actual_deg": {
                "left": [round(math.degrees(v), 2) for v in last_q[:7]],
                "right": [round(math.degrees(v), 2) for v in last_q[7:14]],
            },
            "message": (
                f"关节已停稳但存在残余偏差（最大偏差 {max_err:.2f}°）"
                if settled
                else f"关节运动等待超时（残余最大偏差 {max_err:.2f}°）"
            ),
        }

    async def move_joints(
        self,
        *,
        left_deg: Optional[Sequence[float]] = None,
        right_deg: Optional[Sequence[float]] = None,
        duration_s: Optional[float] = None,
        wait: bool = True,
    ) -> Dict[str, Any]:
        params = {
            "left_deg": list(left_deg) if left_deg is not None else None,
            "right_deg": list(right_deg) if right_deg is not None else None,
            "duration_s": duration_s,
        }
        return await self._run_exclusive(
            "move_joints",
            params,
            lambda cancel_event: self._execute_move_joints_inner(left_deg, right_deg, duration_s, wait, cancel_event),
        )

    async def nudge_joint(
        self,
        arm: str,
        joint_index: int,
        delta_deg: float,
        *,
        duration_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        if arm not in ("left", "right"):
            raise RobotControlError("arm 必须为 left 或 right", code="invalid_arm")
        if not 1 <= int(joint_index) <= 7:
            raise RobotControlError("joint_index 必须在 1 ~ 7 之间", code="invalid_joint_index")

        async def _inner(cancel_event: asyncio.Event) -> Dict[str, Any]:
            current = await self.transport.get_joint_state()
            check_motion_cancelled()
            offset = 0 if arm == "left" else 7
            arm_deg = [math.degrees(v) for v in current["q"][offset : offset + 7]]
            arm_deg[int(joint_index) - 1] += float(delta_deg)
            return await self._execute_move_joints_inner(
                left_deg=arm_deg if arm == "left" else None,
                right_deg=arm_deg if arm == "right" else None,
                duration_s=duration_s,
                wait=True,
                cancel_event=cancel_event,
            )

        return await self._run_exclusive(
            "nudge_joint",
            {"arm": arm, "joint": joint_index, "delta_deg": delta_deg},
            _inner,
        )

    async def reset_joints_default(
        self,
        arm: str = "both",
        *,
        duration_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        if arm not in ("both", "left", "right"):
            raise RobotControlError("arm 必须为 both、left 或 right", code="invalid_arm")
        left = DEFAULT_LEFT_ARM_DEG if arm in ("both", "left") else None
        right = DEFAULT_RIGHT_ARM_DEG if arm in ("both", "right") else None
        return await self._run_exclusive(
            f"reset_joints_default({arm})",
            {"arm": arm, "duration_s": duration_s},
            lambda cancel_event: self._execute_move_joints_inner(left, right, duration_s, True, cancel_event),
        )

    # ── Head Control ───────────────────────────────────────────────────────────

    async def _execute_move_head_inner(
        self,
        pitch_deg: float,
        yaw_deg: float,
        duration_s: Optional[float],
        wait: bool,
        cancel_event: asyncio.Event,
    ) -> Dict[str, Any]:
        self.transport.ensure_motion_ready()
        current = await self.transport.get_joint_state()
        check_motion_cancelled()
        cur_pitch, cur_yaw = head_vendor_rad_to_user_deg(current["q"][14], current["q"][15])
        max_delta = max(abs(pitch_deg - cur_pitch), abs(yaw_deg - cur_yaw))
        if max_delta < 0.2:
            return {
                "status": "completed",
                "motion_sent": False,
                "no_op": True,
                "settled": True,
                "target": {"pitch_deg": round(pitch_deg, 2), "yaw_deg": round(yaw_deg, 2)},
                "actual": {"pitch_deg": round(cur_pitch, 2), "yaw_deg": round(cur_yaw, 2)},
                "message": "头部已在目标角度附近，无需转动",
            }

        dur = (
            float(duration_s)
            if duration_s is not None
            else round(max(1.2, min(8.0, max_delta / 30.0 + 0.5)), 2)
        )
        v_pitch, v_yaw = head_user_deg_to_vendor_rad(pitch_deg, yaw_deg)
        self._commanded_joints_rad = list(current["q"][:14]) + [v_pitch, v_yaw]
        self._last_command_at = time.time()
        self._set_motion_phase("moving", "tron2_rua_moveh")
        await self.transport.send_moveh(pitch_deg, yaw_deg, dur)
        if not wait:
            return {
                "status": "accepted",
                "motion_sent": True,
                "duration_s": dur,
                "message": f"头部 MoveH 已下发（预计 {dur:.1f}s）",
            }

        started = time.monotonic()
        not_before = started + dur
        deadline = not_before + JOINT_ARRIVAL_GRACE_S
        stable_since: Optional[float] = None
        actual_pitch, actual_yaw = cur_pitch, cur_yaw
        max_err = max_delta
        settled = False

        while time.monotonic() < deadline:
            if cancel_event.is_set():
                return {
                    "status": "cancelled",
                    "motion_sent": True,
                    "settled": False,
                    "actual": {"pitch_deg": round(actual_pitch, 2), "yaw_deg": round(actual_yaw, 2)},
                    "message": "已取消等待头部到位",
                }
            state = await self.transport.get_joint_state()
            actual_pitch, actual_yaw = head_vendor_rad_to_user_deg(state["q"][14], state["q"][15])
            dq = state["dq"][14:16]
            now = time.monotonic()
            if now >= not_before and self._motion_phase == "moving":
                self._set_motion_phase("settling", "tron2_rua_moveh")
            max_err = max(abs(actual_pitch - pitch_deg), abs(actual_yaw - yaw_deg))
            slow = all(abs(v) <= JOINT_VELOCITY_TOL for v in dq)
            if now >= not_before and max_err <= JOINT_ARRIVAL_TOL_DEG and slow:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= JOINT_SETTLE_S:
                    settled = True
                    break
            else:
                stable_since = None
            await _wait_interruptible(cancel_event, 0.08)

        if settled and not cancel_event.is_set():
            self._set_motion_phase("settling", "tron2_rua_moveh")
            await _wait_interruptible(cancel_event, GRIPPER_POST_STABILIZE_S)
            try:
                state = await self.transport.get_joint_state()
                actual_pitch, actual_yaw = head_vendor_rad_to_user_deg(state["q"][14], state["q"][15])
                max_err = max(abs(actual_pitch - pitch_deg), abs(actual_yaw - yaw_deg))
            except Exception:
                pass

        if settled and max_err <= JOINT_STATIC_TOL_DEG:
            return {
                "status": "completed",
                "motion_sent": True,
                "target_reached": True,
                "settled": True,
                "duration_s": dur,
                "max_error_deg": round(max_err, 3),
                "target": {"pitch_deg": round(pitch_deg, 2), "yaw_deg": round(yaw_deg, 2)},
                "actual": {"pitch_deg": round(actual_pitch, 2), "yaw_deg": round(actual_yaw, 2)},
                "message": f"头部已到位：俯仰 {actual_pitch:.1f}°，偏航 {actual_yaw:.1f}°",
            }
        return {
            "status": "completed_with_warning",
            "motion_sent": True,
            "target_reached": max_err <= JOINT_ARRIVAL_TOL_DEG,
            "settled": settled,
            "duration_s": dur,
            "max_error_deg": round(max_err, 3),
            "target": {"pitch_deg": round(pitch_deg, 2), "yaw_deg": round(yaw_deg, 2)},
            "actual": {"pitch_deg": round(actual_pitch, 2), "yaw_deg": round(actual_yaw, 2)},
            "message": f"头部转动等待超时：当前俯仰 {actual_pitch:.1f}°，偏航 {actual_yaw:.1f}°",
        }

    async def move_head(
        self,
        *,
        pitch_deg: float,
        yaw_deg: float,
        duration_s: Optional[float] = None,
        wait: bool = True,
    ) -> Dict[str, Any]:
        return await self._run_exclusive(
            "move_head",
            {"pitch_deg": pitch_deg, "yaw_deg": yaw_deg, "duration_s": duration_s},
            lambda cancel_event: self._execute_move_head_inner(pitch_deg, yaw_deg, duration_s, wait, cancel_event),
        )

    async def reset_head_default(self, *, duration_s: Optional[float] = None) -> Dict[str, Any]:
        return await self._run_exclusive(
            "reset_head_default",
            {"pitch_deg": DEFAULT_HEAD_PITCH_DEG, "yaw_deg": DEFAULT_HEAD_YAW_DEG},
            lambda cancel_event: self._execute_move_head_inner(
                DEFAULT_HEAD_PITCH_DEG,
                DEFAULT_HEAD_YAW_DEG,
                duration_s,
                True,
                cancel_event,
            ),
        )

    # ── Gripper Control ────────────────────────────────────────────────────────

    async def _execute_gripper_inner(
        self,
        side: str,
        opening_mm: float,
        speed: int,
        force: int,
        wait: bool,
        cancel_event: asyncio.Event,
    ) -> Dict[str, Any]:
        if side not in ("left", "right", "both"):
            raise RobotControlError("side 必须为 left、right 或 both", code="invalid_gripper")
        sides = ("left", "right") if side == "both" else (side,)
        self.transport.ensure_motion_ready()
        before = await self.transport.get_gripper_state()
        check_motion_cancelled()

        to_send: Dict[str, Tuple[float, int, int]] = {}
        for s in sides:
            cur_mm = before[s]["opening_mm"]
            if abs(cur_mm - opening_mm) > 0.8:
                to_send[s] = (float(opening_mm), int(speed), int(force))

        target_norm = max(0.0, min(1.0, gripper_mm_to_raw(float(opening_mm)) / 100.0))
        if not to_send:
            for s in sides:
                if self._commanded_gripper_norm.get(s) is None:
                    self._commanded_gripper_norm[s] = target_norm
            return {
                "status": "completed",
                "motion_sent": False,
                "no_op": True,
                "settled": True,
                "side": side,
                "target_opening_mm": round(float(opening_mm), 2),
                "grippers": {s: before[s] for s in sides},
                "message": "夹爪已在目标开口附近，无需动作",
            }

        for s in to_send:
            self._commanded_gripper_norm[s] = target_norm
        self._last_command_at = time.time()
        self._set_motion_phase("moving", "tron2_rua_gripper")
        await self.transport.send_gripper(left=to_send.get("left"), right=to_send.get("right"))
        if not wait:
            return {
                "status": "accepted",
                "motion_sent": True,
                "side": side,
                "target_opening_mm": round(float(opening_mm), 2),
                "message": "夹爪指令已下发",
            }

        started = time.monotonic()
        deadline = started + GRIPPER_TIMEOUT_S
        windows: Dict[str, Deque[Tuple[float, float]]] = {s: deque() for s in sides}
        latest = before
        settled = False

        while time.monotonic() < deadline:
            if cancel_event.is_set():
                return {
                    "status": "cancelled",
                    "motion_sent": True,
                    "settled": False,
                    "side": side,
                    "grippers": {s: latest[s] for s in sides},
                    "message": "已取消等待夹爪稳定",
                }
            latest = await self.transport.get_gripper_state()
            now = time.monotonic()
            all_settled = True
            for s in sides:
                mm = latest[s]["opening_mm"]
                w = windows[s]
                w.append((now, mm))
                while len(w) > 1 and w[1][0] <= now - GRIPPER_SETTLE_S:
                    w.popleft()
                moved = abs(mm - before[s]["opening_mm"]) > 1.2
                reached = abs(mm - opening_mm) <= GRIPPER_TOL_MM
                window_ready = (
                    len(w) >= 4
                    and (w[-1][0] - w[0][0]) >= GRIPPER_SETTLE_S
                    and all(abs(val - w[0][1]) <= GRIPPER_SETTLE_EXCURSION_MM for _, val in w)
                )
                if not ((moved or reached or now - started >= GRIPPER_START_GRACE_S) and window_ready):
                    all_settled = False
            if all_settled:
                settled = True
                break
            await _wait_interruptible(cancel_event, GRIPPER_POLL_S)

        if settled and not cancel_event.is_set():
            self._set_motion_phase("settling", "tron2_rua_gripper")
            await _wait_interruptible(cancel_event, GRIPPER_POST_STABILIZE_S)
            try:
                latest = await self.transport.get_gripper_state()
            except Exception:
                pass

        contact_likely: Dict[str, bool] = {}
        all_reached = True
        for s in sides:
            mm = latest[s]["opening_mm"]
            err = abs(mm - opening_mm)
            if err > GRIPPER_TOL_MM:
                all_reached = False
            closing = opening_mm < before[s]["opening_mm"] - 1.0
            contact_likely[s] = bool(closing and (mm - opening_mm) > 3.0)

        parts = [f"{'左' if s == 'left' else '右'}爪 {latest[s]['opening_mm']:.1f}mm" for s in sides]
        extra = "（可能接触物体）" if any(contact_likely.values()) else ""
        if not settled:
            return {
                "status": "completed_with_warning",
                "motion_sent": True,
                "settled": False,
                "side": side,
                "target_opening_mm": round(float(opening_mm), 2),
                "target_reached": all_reached,
                "contact_likely": contact_likely,
                "grippers": {s: latest[s] for s in sides},
                "message": f"夹爪稳定等待超时：{', '.join(parts)}{extra}",
            }
        return {
            "status": "completed",
            "motion_sent": True,
            "settled": True,
            "side": side,
            "target_opening_mm": round(float(opening_mm), 2),
            "target_reached": all_reached,
            "contact_likely": contact_likely,
            "grippers": {s: latest[s] for s in sides},
            "message": f"夹爪动作完成：{', '.join(parts)}{extra}",
        }

    async def set_gripper(
        self,
        *,
        side: str,
        opening_mm: float,
        speed: int = DEFAULT_GRIPPER_SPEED,
        force: int = DEFAULT_GRIPPER_FORCE,
        wait: bool = True,
    ) -> Dict[str, Any]:
        return await self._run_exclusive(
            "set_gripper",
            {"side": side, "opening_mm": opening_mm, "speed": speed, "force": force},
            lambda cancel_event: self._execute_gripper_inner(side, opening_mm, speed, force, wait, cancel_event),
        )

    async def reset_grippers_default(
        self,
        side: str = "both",
        *,
        speed: int = DEFAULT_GRIPPER_SPEED,
        force: int = DEFAULT_GRIPPER_FORCE,
    ) -> Dict[str, Any]:
        return await self._run_exclusive(
            f"reset_grippers_default({side})",
            {"side": side, "opening_mm": DEFAULT_GRIPPER_OPENING_MM},
            lambda cancel_event: self._execute_gripper_inner(
                side,
                DEFAULT_GRIPPER_OPENING_MM,
                speed,
                force,
                True,
                cancel_event,
            ),
        )

    # ── End-Effector (MoveP) Control ───────────────────────────────────────────

    async def _send_movep_segment_with_recovery(
        self,
        arm: str,
        poses: Dict[str, List[float]],
        goal_pose: List[float],
        held_peer: List[float],
        cancel_event: asyncio.Event,
        *,
        payload_sag_mm: float = 0.0,
    ) -> bool:
        """Try one full step, retry after firmware busy, then try a half step."""
        peer = "right" if arm == "left" else "left"
        self._set_motion_phase("moving", "tron2_rua_movep_ik")
        step_pose: List[float] = []
        for attempt, delay in enumerate((0.0, FAIL_REMOTE_RETRY_WAIT_S, 0.12)):
            if attempt:
                await _wait_interruptible(cancel_event, delay)
                if cancel_event.is_set():
                    raise asyncio.CancelledError()
                if attempt == 1 or payload_sag_mm:
                    poses = await self.transport.get_move_pose()
            check_motion_cancelled()
            cur_arm = poses[arm]
            if payload_sag_mm:
                step_pose, is_final = _loaded_movep_segment(
                    arm, cur_arm, goal_pose, payload_sag_mm, half=(attempt == 2)
                )
                if not (
                    _pose_near(cur_arm, step_pose, LINEAR_STEP_M, ANGULAR_STEP_RAD + 1e-9)
                    and _pose_near(poses[peer], held_peer, LINEAR_STEP_M, ANGULAR_STEP_RAD + 1e-9)
                ):
                    raise RobotControlError("补偿后指令超过单段运动上限", code="movep_step_limit")
            elif attempt < 2:
                step_pose, is_final = _plan_movep_segment(cur_arm, goal_pose)
            else:
                half_pose, is_final = _plan_movep_segment(cur_arm, goal_pose, step_scale=0.5)
                if _pose_near(half_pose, step_pose, 0.001, 0.005):
                    # A short final target still needs a smaller fallback.
                    half_xyz = [0.5 * (a + b) for a, b in zip(cur_arm[:3], goal_pose[:3])]
                    angle = rotation.angle_between(cur_arm[3:], goal_pose[3:])
                    half_q, _ = rotation.slerp_limit(cur_arm[3:], goal_pose[3:], angle * 0.5)
                    half_pose, is_final = [*half_xyz, *half_q], False
                step_pose = half_pose

            left_cmd, right_cmd = (step_pose, held_peer) if arm == "left" else (held_peer, step_pose)
            self._commanded_eef_poses = {"left": list(left_cmd), "right": list(right_cmd)}
            self._commanded_joints_rad = None
            self._last_command_at = time.time()
            try:
                await self.transport.send_movep(left_cmd, right_cmd, SEGMENT_TIME_S)
                return is_final
            except RobotControlError as exc:
                if exc.code != "movep_remote_rejected" or exc.motion_sent is not False or attempt == 2:
                    raise
                if attempt == 1 and _pose_near(cur_arm, goal_pose, 0.004, 0.02):
                    raise
        raise AssertionError("MoveP retry loop exhausted")

    async def _wait_eef_settled(
        self,
        arm: str,
        peer: str,
        start_arm: List[float],
        goal_pose: List[float],
        held_peer: List[float],
        cancel_event: asyncio.Event,
        *,
        check_peer_drift: bool = True,
        stabilize_after: bool = True,
        settle_window_s: Optional[float] = None,
    ) -> Tuple[List[float], bool, bool, Optional[str]]:
        """Wait until BOTH Cartesian TCP window (excursion + drift) AND 7-axis joint velocity `dq` are at rest."""
        window: Deque[Tuple[float, List[float]]] = deque()
        target_window_s = SETTLE_WINDOW_S if settle_window_s is None else max(0.12, float(settle_window_s))
        started = time.monotonic()
        deadline = started + SETTLE_TIMEOUT_S
        latest_arm = start_arm
        peer_drift_count = 0
        arm_slice = slice(0, 7) if arm == "left" else slice(7, 14)
        settled = False

        while True:
            poses = await self.transport.get_move_pose()
            joints = await self.transport.get_joint_state()
            now = time.monotonic()
            latest_arm, latest_peer = poses[arm], poses[peer]

            if check_peer_drift:
                if not _pose_near(latest_peer, held_peer, PEER_POS_DRIFT_M, PEER_ANG_DRIFT_RAD):
                    peer_drift_count += 1
                    if peer_drift_count >= 2:
                        return latest_arm, False, False, f"非控制侧 ({peer}) 末端偏移超过安全门限"
                else:
                    peer_drift_count = 0

            window.append((now, latest_arm))
            while len(window) > 1 and window[1][0] <= now - target_window_s:
                window.popleft()

            arm_dq = (joints.get("dq") or [0.0] * 14)[arm_slice]
            joints_still = all(abs(v) <= SETTLE_JOINT_VEL_TOL for v in arm_dq)
            if joints_still and _pose_window_settled(window, target_window_s):
                trace = active_trace.get()
                if trace is not None:
                    trace.settled(window[0][0])
                settled = True
                break
            if now >= deadline or cancel_event.is_set():
                break
            await _wait_interruptible(cancel_event, POSE_POLL_S)

        # Short post-settle damping + camera pipeline flush so subsequent vision capture sees exact resting state.
        if settled and stabilize_after and not cancel_event.is_set():
            await _wait_interruptible(cancel_event, POST_MOTION_STABILIZE_S)
            try:
                poses = await self.transport.get_move_pose()
                latest_arm = poses[arm]
            except Exception:
                pass

        reached = _pose_near(latest_arm, goal_pose, POSE_TOL_POS_M, POSE_TOL_ANG_RAD)
        return latest_arm, reached, settled, None

    async def _execute_movep_to_goal(
        self,
        arm: str,
        goal_pose: List[float],
        start_poses: Dict[str, List[float]],
        clipped: bool,
        cancel_event: asyncio.Event,
        *,
        stabilize_after: bool = True,
        payload_sag_mm: float = 0.0,
        settle_window_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        peer = "right" if arm == "left" else "left"
        start_arm = start_poses[arm]
        held_peer = start_poses[peer]

        validate_movep_pose(arm, goal_pose)
        validate_movep_pose(peer, held_peer)

        initial_dist = math.dist(start_arm[:3], goal_pose[:3])
        initial_ang = rotation.angle_between(start_arm[3:], goal_pose[3:])
        if initial_dist <= 1e-4 and initial_ang <= 1e-3:
            return {
                "status": "completed",
                "arm": arm,
                "motion_sent": False,
                "no_op": True,
                "clipped": clipped,
                "target_reached": True,
                "settled": True,
                "segments_sent": 0,
                "position_error_mm": 0.0,
                "angle_error_deg": 0.0,
                "measured_translation_mm": [0.0, 0.0, 0.0],
                "failure_reason": None,
                "recovery_hint": None,
                "target": format_pose_dict(arm, goal_pose),
                "actual": format_pose_dict(arm, start_arm),
                "message": "末端已在目标位姿附近，无需移动",
            }

        linear_step = LINEAR_STEP_M
        time_cap = MAX_SEGMENT_LOOP_S
        if payload_sag_mm and initial_dist:
            # A 17 mm static offset leaves only 3 mm for a vertical rise or
            # 10.5 mm for horizontal travel inside the 20 mm command sphere.
            sag = _payload_sag_m(max(start_arm[0], goal_pose[0]), payload_sag_mm)
            rise = max(0.0, (goal_pose[2] - start_arm[2]) / initial_dist)
            linear_step = math.sqrt(LINEAR_STEP_M**2 - sag**2 * (1.0 - rise**2)) - sag * rise
            time_cap = max(time_cap, 2.5 + 1.5 * SEGMENT_WAIT_S * initial_dist / linear_step)
        expected_segs = max(1, math.ceil(max(initial_dist / linear_step, initial_ang / ANGULAR_STEP_RAD)))
        max_segs = max(expected_segs * 3 + 4, 8)
        seg_deadline = time.monotonic() + min(time_cap, max(5.0, expected_segs * SEGMENT_WAIT_S * 3.0 + 2.5))

        cur_poses = start_poses
        final_pose = start_arm
        segments_sent = 0
        best_dist = initial_dist
        best_ang = initial_ang
        stalled_segs = 0
        stalled_out = False
        peer_drift_count = 0
        final_refinements = 0
        cancelled = False
        peer_error: Optional[str] = None
        segment_error: Optional[str] = None
        segment_error_code: Optional[str] = None

        while segments_sent < max_segs and time.monotonic() < seg_deadline:
            if cancel_event.is_set():
                cancelled = True
                break
            if segments_sent > 0 and (final_refinements == 0 or payload_sag_mm):
                cur_poses = await self.transport.get_move_pose()
            cur_arm, cur_peer = cur_poses[arm], cur_poses[peer]
            final_pose = cur_arm

            if not _pose_near(cur_peer, held_peer, PEER_POS_DRIFT_M, PEER_ANG_DRIFT_RAD):
                peer_drift_count += 1
                if peer_drift_count >= 2:
                    peer_error = f"非控制侧 ({peer}) 末端偏移超过安全门限，已停止后续分段"
                    break
            else:
                peer_drift_count = 0

            rem_dist = math.dist(cur_arm[:3], goal_pose[:3])
            rem_ang = rotation.angle_between(cur_arm[3:], goal_pose[3:])
            if segments_sent > 0:
                if rem_dist >= best_dist - 0.001 and rem_ang >= best_ang - 0.01:
                    stalled_segs += 1
                    if stalled_segs >= MAX_STALLED_SEGMENTS:
                        stalled_out = True
                        break
                else:
                    best_dist = min(best_dist, rem_dist)
                    best_ang = min(best_ang, rem_ang)
                    stalled_segs = 0

            try:
                is_final = await self._send_movep_segment_with_recovery(
                    arm, cur_poses, goal_pose, held_peer, cancel_event, payload_sag_mm=payload_sag_mm
                )
            except (asyncio.CancelledError, MotionCancelledBeforeSend):
                cancelled = True
                break
            except RobotControlError as exc:
                if exc.motion_sent is not False:
                    # A missing ACK may hide an executed segment. Keep the lease
                    # during observation and never replay or certify this move.
                    self._set_motion_phase("settling", "tron2_rua_movep_ik")
                    await _wait_interruptible(cancel_event, SEGMENT_WAIT_S)
                    try:
                        latest, *_ = await self._wait_eef_settled(
                            arm, peer, start_arm, goal_pose, held_peer, cancel_event
                        )
                    except RobotControlError:
                        latest = None
                    return {
                        "status": "error",
                        "arm": arm,
                        "motion_sent": True if segments_sent else exc.motion_sent,
                        "segments_sent": segments_sent,
                        "target_reached": False,
                        "settled": False,
                        "clipped": clipped,
                        "target": format_pose_dict(arm, goal_pose),
                        "actual": format_pose_dict(arm, latest) if latest is not None else {},
                        "failure_reason": exc.code,
                        "recovery_hint": "请重新读取双臂位姿和关节速度，确认停稳及周围环境后再规划，勿直接重发。",
                        "message": f"第 {segments_sent + 1} 段 MoveP 未获执行确认，可能已移动。{exc}",
                    }
                segment_error = str(exc)
                segment_error_code = exc.code
                break

            segments_sent += 1
            await _wait_interruptible(cancel_event, SEGMENT_WAIT_S)
            if cancel_event.is_set():
                cancelled = True
                break

            if is_final:
                if final_refinements >= MAX_FINAL_REFINEMENTS:
                    break
                post_poses = await self.transport.get_move_pose()
                post_arm = post_poses[arm]
                final_pose = post_arm
                if _pose_near(post_arm, goal_pose, REFINE_TOL_POS_M, REFINE_TOL_ANG_RAD):
                    break
                final_refinements += 1
                cur_poses = post_poses

        # CRITICAL GUARANTEE: Whenever ANY motion segment was sent (even if a later segment failed with
        # fail_remote or peer drift), ALWAYS wait for the arm to physically come to complete rest before returning!
        reached = False
        settled = not cancelled
        if segments_sent > 0:
            if cancelled:
                try:
                    await asyncio.sleep(min(0.35, SEGMENT_WAIT_S))
                    latest = await self.transport.get_move_pose()
                    final_pose = latest[arm]
                except Exception:
                    pass
                settled = False
                reached = _pose_near(final_pose, goal_pose, POSE_TOL_POS_M, POSE_TOL_ANG_RAD)
            else:
                self._set_motion_phase("settling", "tron2_rua_movep_ik")
                need_stabilize = bool(stabilize_after) or bool(segment_error) or stalled_out or bool(peer_error)
                eff_window = None if (segment_error or stalled_out or peer_error) else settle_window_s
                final_pose, reached, settled, settle_peer_err = await self._wait_eef_settled(
                    arm,
                    peer,
                    start_arm,
                    goal_pose,
                    held_peer,
                    cancel_event,
                    check_peer_drift=(peer_error is None),
                    stabilize_after=need_stabilize,
                    settle_window_s=eff_window,
                )
                if settle_peer_err and peer_error is None:
                    peer_error = settle_peer_err

        try:
            await self.transport.get_joint_state()
        except Exception:
            pass

        pos_err_mm = round(math.dist(final_pose[:3], goal_pose[:3]) * 1000.0, 2)
        ang_err_deg = round(math.degrees(rotation.angle_between(final_pose[3:], goal_pose[3:])), 2)
        measured_delta_mm = [round((b - a) * 1000.0, 2) for a, b in zip(start_arm[:3], final_pose[:3])]

        failure_reason: Optional[str] = None
        recovery_hint: Optional[str] = None

        if peer_error:
            status = "error"
            failure_reason = "peer_drift"
            recovery_hint = "非控制侧手臂出现异常漂移，已中止后续移动；请观察画面并确认双臂安全后再操作。"
            message = peer_error
        elif cancelled:
            status = "cancelled"
            failure_reason = "cancelled"
            message = f"已取消末端运动（执行 {segments_sent} 段）"
        elif segment_error and segments_sent == 0:
            status = "rejected"
            failure_reason = "ik_or_workspace_limit" if segment_error_code == "movep_remote_rejected" else "vendor_rejected"
            recovery_hint = (
                "目标在当前姿态下被底层控制器拒绝（fail_remote），机械臂未移动；通常因接近伸展/关节限位或碰撞保护。"
                "请勿沿同一方向重复尝试，建议先回缩、抬高或旋转末端姿态（rx/ry/rz 15~30°）后再靠近。"
            )
            message = f"运动未执行（已被底层拒绝）：{segment_error}"
        elif segment_error:
            status = "completed_with_warning"
            failure_reason = "ik_or_workspace_limit" if segment_error_code == "movep_remote_rejected" else "vendor_rejected"
            recovery_hint = (
                "末端已前进部分距离后触及当前姿态的 IK/工作空间边界并已完全停稳；"
                "请结合最新画面重新规划，先小幅抬高、回缩或调整末端姿态后再继续靠近。"
            )
            message = f"部分移动后停稳（后续分段被拒绝：{segment_error}；残余偏差 {pos_err_mm:.1f}mm / {ang_err_deg:.1f}°）"
        elif not settled:
            status = "completed_with_warning"
            failure_reason = "settle_timeout"
            recovery_hint = "末端停稳等待超时，请观察最新位姿与图像确认是否仍有漂移。"
            message = f"末端停稳等待超时（残余偏差 {pos_err_mm:.1f}mm / {ang_err_deg:.1f}°）"
        elif reached:
            status = "completed"
            clip_note = "（已沿工作空间边界截断）" if clipped else ""
            if clipped:
                recovery_hint = "目标超出外包工作空间边界，已自动截断至边界内到位。"
            message = f"末端已到位{clip_note}（偏差 {pos_err_mm:.1f}mm / {ang_err_deg:.1f}°）"
        else:
            status = "completed_with_warning"
            failure_reason = "stalled_or_contact" if stalled_out else "residual_error"
            if stalled_out and (goal_pose[2] - start_arm[2]) < -0.005:
                recovery_hint = "下探过程中末端停滞未达目标，可能已接触桌面或物体；切勿继续大幅下压，请先上抬 +20~30mm 修正后再轻降。"
            else:
                recovery_hint = "末端已完全停稳但与目标存在残余偏差，请根据最新画面和实际坐标决定微调方向。"
            message = f"末端已停稳，存在残余偏差（{pos_err_mm:.1f}mm / {ang_err_deg:.1f}°）"

        return {
            "status": status,
            "arm": arm,
            "motion_sent": segments_sent > 0,
            "target_reached": reached,
            "settled": settled,
            "clipped": clipped,
            "segments_sent": segments_sent,
            "position_error_mm": pos_err_mm,
            "angle_error_deg": ang_err_deg,
            "measured_translation_mm": measured_delta_mm,
            "failure_reason": failure_reason,
            "recovery_hint": recovery_hint,
            "target": format_pose_dict(arm, goal_pose),
            "actual": format_pose_dict(arm, final_pose),
            "message": message,
        }

    async def move_eef_delta(
        self,
        *,
        arm: str,
        dx_m: float = 0.0,
        dy_m: float = 0.0,
        dz_m: float = 0.0,
        rx_rad: float = 0.0,
        ry_rad: float = 0.0,
        rz_rad: float = 0.0,
        frame: str = "base",
    ) -> Dict[str, Any]:
        if arm not in ("left", "right"):
            raise RobotControlError("arm 必须为 left 或 right", code="invalid_arm")
        if frame not in ("base", "tool"):
            raise RobotControlError("frame 必须为 base 或 tool", code="invalid_frame")

        async def _inner(cancel_event: asyncio.Event) -> Dict[str, Any]:
            self.transport.ensure_motion_ready()
            start_poses = await self.transport.get_move_pose()
            cur = start_poses[arm]
            delta_xyz = (float(dx_m), float(dy_m), float(dz_m))
            rotvec = (float(rx_rad), float(ry_rad), float(rz_rad))

            if frame == "tool":
                base_delta = rotation.rotate_vector(cur[3:], delta_xyz)
                goal_q = rotation.rotate_right(cur[3:], rotvec) if any(rotvec) else tuple(cur[3:])
            else:
                base_delta = delta_xyz
                goal_q = rotation.rotate_left(cur[3:], rotvec) if any(rotvec) else tuple(cur[3:])

            goal_xyz, clipped = _clip_translation(cur[:3], base_delta, MOVE_P_BOUNDS_M[arm])
            goal_pose = [*goal_xyz, *goal_q]
            return await self._execute_movep_to_goal(arm, goal_pose, start_poses, clipped, cancel_event)

        return await self._run_exclusive(
            "move_eef_delta",
            {
                "arm": arm,
                "frame": frame,
                "delta_mm": [round(dx_m * 1000, 1), round(dy_m * 1000, 1), round(dz_m * 1000, 1)],
                "rot_deg": [round(math.degrees(rx_rad), 1), round(math.degrees(ry_rad), 1), round(math.degrees(rz_rad), 1)],
            },
            _inner,
        )

    async def move_eef_pose(
        self,
        *,
        arm: str,
        position_m: Sequence[float],
        quaternion_xyzw: Optional[Sequence[float]] = None,
        euler_deg: Optional[Sequence[float]] = None,
        clip_to_workspace: bool = False,
        stabilize_after: bool = True,
        payload_sag_mm: float = 0.0,
        settle_window_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Move the measured TCP to the goal. Optional in-process sag estimate is in mm at X=500 mm."""
        if arm not in ("left", "right"):
            raise RobotControlError("arm 必须为 left 或 right", code="invalid_arm")
        if (
            isinstance(payload_sag_mm, bool)
            or not isinstance(payload_sag_mm, (int, float))
            or not math.isfinite(payload_sag_mm)
            or payload_sag_mm < 0
        ):
            raise RobotControlError("payload_sag_mm 必须为非负有限数", code="invalid_payload_sag")
        if len(position_m) != 3:
            raise RobotControlError("position_m 必须为 [x, y, z]", code="invalid_pose")
        if quaternion_xyzw is not None and euler_deg is not None:
            raise RobotControlError("请仅提供 quaternion_xyzw 或 euler_deg 之一", code="invalid_pose")

        async def _inner(cancel_event: asyncio.Event) -> Dict[str, Any]:
            self.transport.ensure_motion_ready()
            start_poses = await self.transport.get_move_pose()
            cur = start_poses[arm]
            if quaternion_xyzw is not None:
                q = rotation.canonical(quaternion_xyzw)
            elif euler_deg is not None:
                if len(euler_deg) != 3:
                    raise RobotControlError("euler_deg 必须为 [roll, pitch, yaw]", code="invalid_pose")
                q = rotation.euler_xyz_to_quat(
                    math.radians(float(euler_deg[0])),
                    math.radians(float(euler_deg[1])),
                    math.radians(float(euler_deg[2])),
                )
            else:
                q = tuple(cur[3:])

            if clip_to_workspace:
                delta_xyz = (
                    float(position_m[0]) - cur[0],
                    float(position_m[1]) - cur[1],
                    float(position_m[2]) - cur[2],
                )
                goal_xyz, clipped = _clip_translation(cur[:3], delta_xyz, MOVE_P_BOUNDS_M[arm])
            else:
                goal_xyz = [float(position_m[0]), float(position_m[1]), float(position_m[2])]
                clipped = False

            goal_pose = [*goal_xyz, *q]
            validate_movep_pose(arm, goal_pose)
            return await self._execute_movep_to_goal(
                arm,
                goal_pose,
                start_poses,
                clipped,
                cancel_event,
                stabilize_after=stabilize_after,
                payload_sag_mm=payload_sag_mm,
                settle_window_s=settle_window_s,
            )

        return await self._run_exclusive(
            "move_eef_pose",
            {
                "arm": arm,
                "position_m": [round(float(v), 4) for v in position_m],
                "euler_deg": [round(float(v), 1) for v in euler_deg] if euler_deg is not None else None,
                **({"payload_sag_mm": payload_sag_mm} if payload_sag_mm else {}),
            },
            _inner,
        )

    # ── Combined Reset ─────────────────────────────────────────────────────────

    async def reset_all_defaults(self) -> Dict[str, Any]:
        """Sequentially reset head (-50, 0), both arms (default joints), and both grippers (closed)."""

        async def _inner(cancel_event: asyncio.Event) -> Dict[str, Any]:
            steps: Dict[str, Any] = {}
            steps["head"] = await self._execute_move_head_inner(
                DEFAULT_HEAD_PITCH_DEG, DEFAULT_HEAD_YAW_DEG, None, True, cancel_event
            )
            if cancel_event.is_set():
                return {"status": "cancelled", "steps": steps, "message": "全部回默认在头部阶段后取消"}
            if steps["head"].get("status") != "completed" or not steps["head"].get("settled", True):
                return {
                    "status": "cancelled",
                    "steps": steps,
                    "settled": False,
                    "message": "云台复位未确认完成，已取消后续动作",
                }

            steps["joints"] = await self._execute_move_joints_inner(
                DEFAULT_LEFT_ARM_DEG, DEFAULT_RIGHT_ARM_DEG, None, True, cancel_event
            )
            if cancel_event.is_set():
                return {"status": "cancelled", "steps": steps, "message": "全部回默认在关节阶段后取消"}
            if steps["joints"].get("status") != "completed" or not steps["joints"].get("settled", True):
                return {
                    "status": "cancelled",
                    "steps": steps,
                    "settled": False,
                    "message": "双臂复位未确认完成，已取消后续动作",
                }

            steps["grippers"] = await self._execute_gripper_inner(
                "both", DEFAULT_GRIPPER_OPENING_MM, DEFAULT_GRIPPER_SPEED, DEFAULT_GRIPPER_FORCE, True, cancel_event
            )
            overall = "completed"
            if any(s.get("status") not in ("completed",) for s in steps.values()):
                overall = "completed_with_warning"
            all_settled = all(bool(s.get("settled", True)) for s in steps.values())
            return {
                "status": overall,
                "settled": all_settled,
                "steps": steps,
                "message": "已完成全部回默认（头部 -50°/0°、双臂默认关节、双夹爪闭合）",
            }

        return await self._run_exclusive("reset_all_defaults", {}, _inner)

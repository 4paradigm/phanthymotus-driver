"""RealMan RM75-6F-V drag teaching, trajectory management, and CANFD playback card.

Modeled after `dobot/cra/teaching.py` and adapted to RealMan API2:
- `start_trajectory`: preflight, enter drag (`rm_start_drag_teach(0)`), sample 7 joints
  locally onto a uniform 50 ms grid;
- `stop_trajectory`: exit drag (`rm_stop_drag_teach()`), confirm rest, persist SHA-256
  verified samples;
- `list_trajectories` / `delete_trajectory`: manage named local trajectories;
- `play` / `pause` / `resume` / `stop_motion`: move to start via `rm_movej`, stream
  recorded 7-DOF trajectory via `rm_movej_canfd`, support smooth 0.5 s ramp pause/resume,
  optional `pause_at_start` and `return_to_start`, and report ACP completions.
"""

from __future__ import annotations

from collections import deque
import json
import math
import os
import sys
import threading
import time
from uuid import uuid4

from common.snapshot_archive import acp_notify
from common.vendor_runtime import action_schema, jsonable, tool

try:
    import hardware as _hardware
except ModuleNotFoundError as exc:
    if exc.name != "hardware":
        raise
    from realman.rm75_6f_v import hardware as _hardware
    sys.modules["hardware"] = _hardware

try:
    import trajectory as _trajectory
except ModuleNotFoundError as exc:
    if exc.name != "trajectory":
        raise
    from realman.rm75_6f_v import trajectory as _trajectory
    sys.modules["trajectory"] = _trajectory

JOINT_LIMITS_DEG = _hardware.JOINT_LIMITS_DEG
JOINT_MAX_SPEED_DEG_S = _hardware.JOINT_MAX_SPEED_DEG_S
JOINT_MAX_ACCEL_DEG_S2 = _hardware.JOINT_MAX_ACCEL_DEG_S2
RealManSDKError = _hardware.RealManSDKError

REST_SPEED_DEG_S = _trajectory.REST_SPEED_DEG_S
SAMPLE_MS = _trajectory.SAMPLE_MS
TrajectoryRecorder = _trajectory.TrajectoryRecorder
TrajectoryStore = _trajectory.TrajectoryStore
PlaybackPath = _trajectory.PlaybackPath
check_joints = _trajectory.check_joints
plan_pause = _trajectory.plan_pause
plan_playback = _trajectory.plan_playback

DEFAULT_DATA_DIR = "/opt/phanthy-motus/data/teach/realman"
# Align default low-follow CANFD passthrough rate with RM75 servo.py (30 Hz)
# and slow down locally wherever the requested speed would exceed the joint limits.
DEFAULT_STREAM_HZ = 30.0
MIN_LOW_FOLLOW_HZ = 10.0
MAX_LOW_FOLLOW_HZ = 50.0
# Close to what has been run on a robot (48.6 deg/s, 281 deg/s^2); see config.yaml.
DEFAULT_MAX_PLAYBACK_SPEED_PERCENT = 30.0
DEFAULT_MAX_PLAYBACK_ACCEL_PERCENT = 50.0
DEFAULT_MAX_APPROACH_SPEED_PERCENT = 10
DEFAULT_MAX_AUTO_APPROACH_DEG = 10.0
DEFAULT_MAX_GAP_MS = 400.0
SERVO_RAMP_S = 0.5
# Joint reads stall for up to 294 ms on the robot. No frame is skipped after a stall.
SERVO_STALL_S = 0.4
SERVO_TRACKING_CHECK_S = 0.165
SERVO_HEALTH_CHECK_S = 0.5
KINEMATIC_RETRY_S = 30.0
SERVO_TRACKING_DEG = 5.0
SERVO_TRACKING_WINDOW_S = 0.8
SERVO_SETTLE_S = 10.0

SPEED_TIERS = {"0.25x": 0.25, "0.5x": 0.5, "1x": 1.0}
# Fraction of the effective approach cap (default 10% -> slow=5%, normal=8%, fast=10%).
APPROACH_RATIOS = {"slow": 0.5, "normal": 0.75, "fast": 1.0}


class AcceptedTeachAction(str):
    """Action ID marked so `DriverBundle` notifies `response_sent` after HTTP reply."""

    response_mark = "rm75_teach_admitted"

    def __new__(cls, value: str):
        instance = super().__new__(cls, value)
        instance.dispatched = threading.Event()
        return instance


class ServoPlayback:
    """Position along one recorded 7-DOF trajectory (in ms of the original recording)."""

    def __init__(self, trajectory_name: str, points: list[list[float]], speed: float, plan: dict | None = None):
        self.name = trajectory_name
        self.points = points
        self.speed = float(speed)
        self.plan = plan or {}
        self.path = PlaybackPath(points)
        self.max_speed_deg_s = list(self.plan.get("max_speed_deg_s") or JOINT_MAX_SPEED_DEG_S)
        self.max_accel_deg_s2 = list(self.plan.get("max_accel_deg_s2") or JOINT_MAX_ACCEL_DEG_S2)
        self.duration_ms = float((len(points) - 1) * SAMPLE_MS)
        self.position_ms = 0.0
        self.tracking_samples = 0
        self.tracking_error_sum_deg = 0.0
        self.max_tracking_error_deg = 0.0
        # Planned here so an unplayable trajectory is rejected before the arm moves.
        self.replan_from_here()

    def plan_from_here(self):
        return plan_playback(
            self.path,
            speed=self.speed,
            max_speed_deg_s=self.max_speed_deg_s,
            max_accel_deg_s2=self.max_accel_deg_s2,
            start_s=self.position_ms / 1000.0,
            ramp_s=SERVO_RAMP_S,
        )

    def replan_from_here(self):
        self.profile = self.plan_from_here()
        self.rate_clamped = self.profile.limited
        self.min_scheduled_rate = round(self.profile.min_rate, 4)
        return self.profile

    def plan_pause(self, rate: float):
        return plan_pause(
            self.path,
            start_s=self.position_ms / 1000.0,
            rate=rate,
            speed=self.speed,
            max_accel_deg_s2=self.max_accel_deg_s2,
            ramp_s=SERVO_RAMP_S,
        )

    def at(self, position_ms: float) -> list[float]:
        return self.path.position(position_ms / 1000.0)

    def record_tracking_error(self, err_deg: float) -> None:
        numeric = max(0.0, float(err_deg))
        self.tracking_samples += 1
        self.tracking_error_sum_deg += numeric
        if numeric > self.max_tracking_error_deg:
            self.max_tracking_error_deg = numeric

    def mean_tracking_error_deg(self) -> float:
        if self.tracking_samples <= 0:
            return 0.0
        return self.tracking_error_sum_deg / self.tracking_samples


class _Finished(Exception):
    """Internal signal that an action already determined its `(status, result)`."""


def _positive_float(value, label: str, *, maximum: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)) or float(value) <= 0:
        raise ValueError(f"{label} must be a positive finite number")
    numeric = float(value)
    if maximum is not None and numeric > maximum:
        raise ValueError(f"{label} must not exceed {maximum:g}")
    return numeric


def _post_acp_completion(action_id: str, status: str, result: dict, tool_name: str = "teach") -> tuple[str, str | None]:
    """Report one terminal event through the shared CA-pinned ACP poster."""
    summary = dict(result or {})
    if status == "completed" and "reason" not in summary:
        summary["reason"] = "target_reached"
    elif "reason" in summary:
        summary["reason"] = str(summary["reason"])[:240]
    if acp_notify(
        str(action_id), status, jsonable(summary), tool_name,
        retries=2, verify_ack=True, require_ca_cert=True,
    ):
        return "accepted", None
    return "failed", "Agent Core did not accept the completion; see the driver log"


class TeachPlugin:
    """RM75-6F-V drag teaching and trajectory playback actuator card (`teach`)."""

    PREFIX = "teach"
    ACTIONS = ("start_trajectory", "stop_trajectory", "play", "pause", "resume", "stop_motion")

    def __init__(
        self,
        client,
        config: dict,
        namespace: str = "rm75",
        ros2=None,
        *,
        store=None,
        notify=None,
        on_pose_changed=None,
        enabled: bool = True,
    ):
        self.client = client
        self._ros2 = ros2
        self._namespace = namespace.strip("/") or "rm75"
        self._on_pose_changed = on_pose_changed
        self.enabled = bool(enabled)

        safety = config.get("safety", {}) or {}
        max_speed_percent = min(max(1, int(safety.get("max_speed_percent", 10))), 100)
        self.tolerance = _positive_float(safety.get("target_tolerance_deg", 0.5), "safety.target_tolerance_deg")
        self.poll_interval = _positive_float(safety.get("poll_interval_seconds", 0.05), "safety.poll_interval_seconds")
        self.start_grace_s = _positive_float(safety.get("start_grace_seconds", 2.0), "safety.start_grace_seconds")
        self.stall_timeout_s = _positive_float(safety.get("stall_timeout_seconds", 10.0), "safety.stall_timeout_seconds")
        self.progress_threshold_deg = _positive_float(
            safety.get("progress_threshold_deg", 0.05), "safety.progress_threshold_deg"
        )
        self.motion_timeout_s = _positive_float(safety.get("max_motion_seconds", 300.0), "safety.max_motion_seconds")

        settings = config.get("teach", {}) or {}
        self.max_recording_s = _positive_float(
            settings.get("max_recording_s", 300.0), "teach.max_recording_s", maximum=500.0
        )
        self.drag_start_timeout_s = _positive_float(
            settings.get("drag_start_timeout_s", 5.0), "teach.drag_start_timeout_s", maximum=60.0
        )
        self.drag_exit_timeout_s = _positive_float(
            settings.get("drag_exit_timeout_s", 10.0), "teach.drag_exit_timeout_s", maximum=120.0
        )
        self.max_gap_ms = _positive_float(
            settings.get("max_gap_ms", DEFAULT_MAX_GAP_MS), "teach.max_gap_ms", maximum=500.0
        )
        self.stream_hz = _positive_float(
            settings.get("stream_hz", DEFAULT_STREAM_HZ), "teach.stream_hz", maximum=MAX_LOW_FOLLOW_HZ
        )
        if self.stream_hz < MIN_LOW_FOLLOW_HZ:
            raise ValueError(f"teach.stream_hz must be within [{MIN_LOW_FOLLOW_HZ:g}, {MAX_LOW_FOLLOW_HZ:g}]")
        self.servo_period_s = 1.0 / self.stream_hz
        self.tracking_tolerance_deg = _positive_float(
            settings.get("tracking_tolerance_deg", SERVO_TRACKING_DEG), "teach.tracking_tolerance_deg"
        )
        self.max_playback_speed_percent = _positive_float(
            settings.get("max_playback_speed_percent", DEFAULT_MAX_PLAYBACK_SPEED_PERCENT),
            "teach.max_playback_speed_percent",
            maximum=100.0,
        )
        self.max_playback_accel_percent = _positive_float(
            settings.get("max_playback_accel_percent", DEFAULT_MAX_PLAYBACK_ACCEL_PERCENT),
            "teach.max_playback_accel_percent",
            maximum=100.0,
        )
        self.max_approach_speed_percent = min(
            max(1, int(settings.get("max_approach_speed_percent", DEFAULT_MAX_APPROACH_SPEED_PERCENT))),
            max_speed_percent,
        )
        self.max_auto_approach_deg = _positive_float(
            settings.get("max_auto_approach_deg", DEFAULT_MAX_AUTO_APPROACH_DEG),
            "teach.max_auto_approach_deg",
            maximum=360.0,
        )

        data_dir = settings.get("data_dir") or DEFAULT_DATA_DIR
        self.store = store if store is not None else TrajectoryStore(data_dir)
        self._notify = notify

        self._lock = threading.RLock()
        self._owns_arm = False
        self._drag_state = "none"  # "none" | "uncertain" | "active"
        self._drag_cleanup_failed = False
        self._stop_unconfirmed = False
        self.recorder: TrajectoryRecorder | None = None
        self._active: dict | None = None
        self._jobs: dict[str, dict] = {}
        self._resume_context: dict | None = None
        self._last_completion: dict | None = None
        self._cached_kinematic_meta: dict | None = None
        self._kinematic_retry_at = 0.0
        self._shutting_down = False

        self.contract_timeout = int(math.ceil(self.max_recording_s / 0.25 + self.motion_timeout_s + 60))

    @property
    def _in_drag(self) -> bool:
        return self._drag_state != "none"

    @_in_drag.setter
    def _in_drag(self, value: bool) -> None:
        self._drag_state = "active" if value else "none"

    # ── MCP contract ─────────────────────────────────────────────────────────

    def get_tools(self) -> list[dict]:
        schema = action_schema(
            {
                "info": ([], "查看 RM75 示教卡状态、活动任务与安全配置"),
                "start_trajectory": (
                    ["name", "confirm_motion"],
                    "安全预检后发送 rm_start_drag_teach 进入拖动示教并在本地按 50 ms 采样记录七轴关节轨迹；同名已存在则报错",
                ),
                "stop_trajectory": (
                    ["confirm_motion"],
                    "结束拖动录制：发送 rm_stop_drag_teach 退出拖动，确认机械臂停稳后校验保存轨迹并释放占用；若录制已自动结束（如达到时长上限），返回其结果",
                ),
                "list_trajectories": ([], "列出本地已保存轨迹的名称、录制时间、时长、采样点数和状态"),
                "delete_trajectory": (["name", "confirm_motion"], "按名称删除本地轨迹（录制或回放进行中不可删除）"),
                "play": (
                    [
                        "name",
                        "speed",
                        "approach_speed",
                        "pause_at_start",
                        "return_to_start",
                        "allow_large_approach",
                        "confirm_motion",
                    ],
                    "先校验控制器限位、起点姿态偏差及轨迹速度/加速度约束，再以 rm_movej 运动到轨迹起点并核验到位（已在起点则跳过）；"
                    "若当前姿态与起点偏差超过 max_auto_approach_deg，须显式传 allow_large_approach=true 与 pause_at_start=true 进行两阶段确认；"
                    "随后按选定倍率通过 rm_movej_canfd 平滑加减速流式回放七轴轨迹；return_to_start=true 时回放结束后返回起点",
                ),
                "pause": (
                    ["confirm_motion"],
                    "回放中沿轨迹在 0.5 秒内平滑减速暂停并保持机械臂占用；到起点/回起点途中受控减速停止并记录恢复目标",
                ),
                "resume": (
                    ["confirm_motion"],
                    "从暂停位置继续：核验机械臂静止且未偏离暂停位后沿轨迹 0.5 秒平滑加速继续，或继续完成到起点/回起点运动",
                ),
                "stop_motion": (
                    [],
                    "受控减速停止当前回放、到起点运动或中断正在进行的录制（调用 rm_set_arm_slow_stop / rm_stop_drag_teach 软件停止并核验机械臂静止后才释放占用，非硬件物理急停）",
                ),
            },
            {
                "name": {
                    "type": "string",
                    "maxLength": 80,
                    "description": "轨迹名称（1~80 个可见字符），录制时重名将报错，回放和删除按名称查找",
                },
                "speed": {
                    "type": "string",
                    "enum": list(SPEED_TIERS),
                    "default": "1x",
                    "description": "回放速度档位（相对原录制速度）：0.25x、0.5x、1x（默认）（局部尖峰自动按机械臂速度/加速度上限保形时间缩放；默认上限为关节额定速度的 30%、加速度的 50%，超出部分会放慢）",
                },
                "approach_speed": {
                    "type": "string",
                    "enum": list(APPROACH_RATIOS),
                    "default": "slow",
                    "description": "前往起点/返回起点的 rm_movej 速度档位："
                    + "、".join(f"{tier} {self._approach_speed_percent(tier)}%" for tier in APPROACH_RATIOS)
                    + "；默认 slow",
                },
                "pause_at_start": {
                    "type": "string",
                    "enum": ["true", "false"],
                    "default": "false",
                    "description": "true：到达起点核验后暂停等待 resume；false（默认）：到位后直接回放",
                },
                "return_to_start": {
                    "type": "string",
                    "enum": ["true", "false"],
                    "default": "false",
                    "description": "true：回放结束后自动返回轨迹起点；false（默认）：停在轨迹终点",
                },
                "allow_large_approach": {
                    "type": "string",
                    "enum": ["true", "false"],
                    "default": "false",
                    "description": "当当前姿态与轨迹起点偏差超过 max_auto_approach_deg（默认 10°）时，人工确认工作空间无遮挡后设为 true，且须配合 pause_at_start=true 分两阶段确认",
                },
                "confirm_motion": {
                    "type": "boolean",
                    "description": "安全确认开关：所有运动/录制/删除请求必须显式设为 true（stop_motion 受控停止无需此参数）",
                },
            },
        )
        schema["x-completion"] = {"actions": list(self.ACTIONS), "timeout": self.contract_timeout}
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stop_motion"},
            "on_interrupt_all": {"action": "stop_motion"},
        }
        schema["x-resource"] = "arm"
        schema["x-is-dangerous"] = True
        return [
            tool(
                self.PREFIX,
                "actuator",
                "RM75-6F-V 拖动示教录制、轨迹管理与 CANFD 关节流式回放",
                schema,
            )
        ]

    def start(self) -> None:
        pass

    def stop(self) -> None:
        self.shutdown()

    def response_sent(self, action_id: str) -> None:
        if hasattr(action_id, "dispatched"):
            action_id.dispatched.set()
        with self._lock:
            job = self._jobs.get(str(action_id))
        if job is not None:
            job["dispatched"].set()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            if not self.enabled:
                return {"state": "disabled", "teach_enabled": False}
            return {"state": "ready"}
        if action == "stop":
            self.shutdown()
            return {"state": "idle"}
        if action == "info":
            return self._status_info()
        if action == "list_trajectories":
            if not self.enabled and not self.store.root.exists():
                return {"trajectories": []}
            return {"trajectories": self.store.list_trajectories()}
        if action == "delete_trajectory":
            if not self.enabled:
                raise PermissionError(
                    "drag teaching is disabled by deployment configuration; "
                    "set RM75_TEACH_ENABLED=1 in the deployment environment"
                )
            if args.get("confirm_motion") is not True:
                raise ValueError("confirm_motion=true is required")
            with self._lock:
                recording = self.recorder is not None and not self.recorder.finished.is_set()
                if (
                    recording
                    or self._active is not None
                    or self._resume_context is not None
                    or self._stop_unconfirmed
                    or self._drag_cleanup_failed
                    or self._drag_state != "none"
                ):
                    raise RuntimeError("stop active teaching/recording/paused session before deleting a trajectory")
                deleted = self.store.delete(args.get("name"))
                if self.recorder is not None and self.recorder.record["name"] == deleted["name"]:
                    self.recorder = None
                return deleted
        if action in self.ACTIONS:
            return self._start_action(action, args)
        return None

    # ── Status & helpers ─────────────────────────────────────────────────────

    @staticmethod
    def _flag(args: dict, field: str, default: bool) -> bool:
        value = args.get(field)
        if value is None:
            return default
        if type(value) is bool:
            return value
        if type(value) is str and value.strip().lower() in ("true", "false"):
            return value.strip().lower() == "true"
        raise ValueError(f"{field} must be true or false (received {value!r})")

    def _approach_speed_percent(self, tier: str) -> int:
        ratio = APPROACH_RATIOS[tier]
        return min(self.max_approach_speed_percent, max(1, math.ceil(self.max_approach_speed_percent * ratio)))

    def _endpoint(self) -> str:
        status = self.client.status() if hasattr(self.client, "status") else {}
        return str(status.get("endpoint") or "")

    def _status_info(self) -> dict:
        conn_status = self.client.status() if hasattr(self.client, "status") else {}
        connected = bool(self.client.connected)
        reserved_by_other = bool(
            hasattr(self.client, "reserved_by_other") and self.client.reserved_by_other()
        )
        with self._lock:
            recording = self.recorder is not None and not self.recorder.finished.is_set()
            rec_name = self.recorder.record["name"] if recording and self.recorder is not None else None
            finished_record = self.recorder.record if self.recorder is not None and not recording else None
            active = self._active
            resume = self._resume_context
            owns = self._owns_arm
            drag_state = self._drag_state
            last = dict(self._last_completion) if self._last_completion else None
            cleanup_failed = self._drag_cleanup_failed
            stop_unconfirmed = self._stop_unconfirmed

        if not self.enabled:
            state = "disabled"
            stop_state = "idle"
        elif recording:
            state = "recording"
            stop_state = "running"
        elif active is not None:
            state = str(active.get("stage") or active["action"])
            stop_state = "stopping" if active["action"] == "stop_motion" else "running"
        elif (cleanup_failed or stop_unconfirmed or owns or drag_state != "none") and not connected:
            state = "unknown"
            stop_state = "unknown"
        elif cleanup_failed or drag_state != "none":
            state = "drag_cleanup_required"
            stop_state = "stop_failed"
        elif stop_unconfirmed:
            state = "stop_unconfirmed"
            stop_state = "stop_failed"
        elif resume is not None:
            state = "paused_at_start" if resume.get("at_start") else "paused"
            stop_state = "stopped"
        else:
            state = "ready" if connected else "disconnected"
            stop_state = "stopped" if connected else "disconnected"

        if (
            self.enabled
            and self._cached_kinematic_meta is None
            and connected
            and not reserved_by_other
            and not recording
            and active is None
            and time.monotonic() >= self._kinematic_retry_at
        ):
            try:
                self._effective_kinematic_limits()
            except Exception:
                self._kinematic_retry_at = time.monotonic() + KINEMATIC_RETRY_S

        return {
            "state": state,
            "stop_state": stop_state,
            "teach_enabled": self.enabled,
            "connected": connected,
            "communication_lost": bool(conn_status.get("communication_lost", False)),
            "last_connection_error": conn_status.get("last_connection_error"),
            "motion_enabled": bool(self.client.motion_enabled and self.enabled),
            "arm_reserved": owns,
            "arm_reserved_by_other": reserved_by_other,
            "drag_state": drag_state,
            "drag_cleanup_required": bool(cleanup_failed or (drag_state != "none" and not recording)),
            "stop_unconfirmed": bool(stop_unconfirmed),
            "active_action_id": str(active["action_id"]) if active else None,
            "recording_name": rec_name,
            "paused_trajectory": resume.get("name") if resume else None,
            "data_dir": str(self.store.root),
            "max_recording_s": self.max_recording_s,
            "stream_hz": self.stream_hz,
            "tracking_tolerance_deg": self.tracking_tolerance_deg,
            "max_approach_speed_percent": self.max_approach_speed_percent,
            "max_playback_speed_percent": self.max_playback_speed_percent,
            "max_playback_accel_percent": self.max_playback_accel_percent,
            "max_auto_approach_deg": self.max_auto_approach_deg,
            "target_tolerance_deg": self.tolerance,
            "kinematic_limits": jsonable(self._cached_kinematic_meta),
            "last_completion": jsonable(last),
            # A take that ended by itself has no action of its own to complete; it shows up here.
            "last_recording": self.store.summary(finished_record) if finished_record is not None else None,
        }

    def _acquire_arm(self) -> None:
        """Acquire exclusive RM75 ownership if this plugin does not already hold it."""
        with self._lock:
            if self._owns_arm:
                return
            if not self.client.acquire(blocking=False):
                raise RuntimeError("another arm operation is active")
            self._owns_arm = True

    def _release_arm(self) -> None:
        with self._lock:
            if not self._owns_arm:
                return
            self._owns_arm = False
            self.client.release()

    def _preflight(self, *, require_enabled: bool = True) -> dict:
        state = self.client.call("rm_get_arm_all_state")
        joint_errors = [int(v) for v in state.get("joint_err_code", [])]
        if len(joint_errors) != 7 or any(joint_errors):
            raise RuntimeError(f"joint error preflight failed: {joint_errors}")
        arm_errors = state.get("err", {})
        err_list = arm_errors.get("err", []) if isinstance(arm_errors, dict) else []
        arm_error_codes = [int(v) for v in err_list if int(v) != 0]
        if arm_error_codes:
            raise RuntimeError(f"arm error preflight failed: {arm_error_codes}")
        if require_enabled:
            enabled = [int(v) for v in state.get("joint_en_flag", [])]
            if len(enabled) != 7 or not all(enabled):
                raise RuntimeError(f"all seven joints must be enabled: {enabled}")
        return state

    def _effective_limits(self) -> list[tuple[float, float]]:
        """Fail closed if real controller drive limits cannot be read or conflict with RM75 limits."""
        raw_min = self.client.call("rm_get_joint_drive_min_pos")
        raw_max = self.client.call("rm_get_joint_drive_max_pos")
        if not isinstance(raw_min, (list, tuple)) or not isinstance(raw_max, (list, tuple)):
            raise RuntimeError("controller did not return valid joint drive limit lists")
        if len(raw_min) != len(JOINT_LIMITS_DEG) or len(raw_max) != len(JOINT_LIMITS_DEG):
            raise RuntimeError(
                f"controller did not return seven joint limits (min={len(raw_min)}, max={len(raw_max)})"
            )
        bounds: list[tuple[float, float]] = []
        for index, ((o_low, o_high), raw_d_low, raw_d_high) in enumerate(
            zip(JOINT_LIMITS_DEG, raw_min, raw_max), 1
        ):
            if isinstance(raw_d_low, bool) or isinstance(raw_d_high, bool):
                raise RuntimeError(f"invalid boolean controller limit for joint{index}")
            try:
                d_low = float(raw_d_low)
                d_high = float(raw_d_high)
            except (TypeError, ValueError) as exc:
                raise RuntimeError(f"non-numeric controller limit for joint{index}") from exc
            if not math.isfinite(d_low) or not math.isfinite(d_high) or d_low > d_high:
                raise RuntimeError(
                    f"invalid controller drive limits for joint{index}: [{d_low}, {d_high}]"
                )
            low, high = max(o_low, d_low), min(o_high, d_high)
            if not math.isfinite(low) or not math.isfinite(high) or low > high:
                raise RuntimeError(
                    f"conflicting controller limits for joint{index}: "
                    f"drive [{d_low:g}, {d_high:g}] vs RM75 [{o_low:g}, {o_high:g}]"
                )
            bounds.append((low, high))
        return bounds

    def _query_optional_joint_floats(self, method: str, *, raw_rpm_threshold: float) -> list[float] | None:
        """Query 7 positive joint limits from controller, converting raw 0.001-RPM units if needed."""
        try:
            raw = self.client.call(method)
        except Exception as exc:
            if isinstance(exc, ConnectionError) or (isinstance(exc, RealManSDKError) and exc.transport_error):
                raise
            return None
        if not isinstance(raw, (list, tuple)) or len(raw) != len(JOINT_LIMITS_DEG):
            return None
        parsed: list[float] = []
        for item in raw:
            if isinstance(item, bool) or not isinstance(item, (int, float)):
                return None
            val = float(item)
            if not math.isfinite(val) or val <= 0:
                return None
            if val > raw_rpm_threshold:
                # RealMan raw protocol stores 0.001 RPM (or 0.001 RPM/s); 1 RPM = 6 deg/s.
                print(f"[rm75 teach] {method}: {val:g} read as 0.001 RPM units", flush=True)
                val *= 0.006
            parsed.append(val)
        return parsed

    def _effective_kinematic_limits(self) -> tuple[list[float], list[float], dict]:
        """Resolve per-joint mechanical velocity and acceleration ceilings from the RM75 controller."""
        drive_speed = self._query_optional_joint_floats("rm_get_joint_drive_max_speed", raw_rpm_threshold=2000.0)
        ctrl_speed = self._query_optional_joint_floats("rm_get_joint_max_speed", raw_rpm_threshold=2000.0)
        drive_accel = self._query_optional_joint_floats("rm_get_joint_drive_max_acc", raw_rpm_threshold=10000.0)
        ctrl_accel = self._query_optional_joint_floats("rm_get_joint_max_acc", raw_rpm_threshold=10000.0)

        eff_speed: list[float] = []
        eff_accel: list[float] = []
        for idx in range(len(JOINT_LIMITS_DEG)):
            # Use the tightest of the rated, drive and controller limits.
            speeds = [v[idx] for v in (drive_speed, ctrl_speed) if v is not None]
            accels = [a[idx] for a in (drive_accel, ctrl_accel) if a is not None]
            eff_speed.append(min([JOINT_MAX_SPEED_DEG_S[idx], *speeds]))
            eff_accel.append(min([JOINT_MAX_ACCEL_DEG_S2[idx], *accels]))

        meta = {
            "effective_max_speed_deg_s": [round(v, 2) for v in eff_speed],
            "effective_max_accel_deg_s2": [round(a, 2) for a in eff_accel],
            "drive_max_speed_deg_s": [round(v, 2) for v in drive_speed] if drive_speed else None,
            "controller_max_speed_deg_s": [round(v, 2) for v in ctrl_speed] if ctrl_speed else None,
            "drive_max_accel_deg_s2": [round(a, 2) for a in drive_accel] if drive_accel else None,
            "controller_max_accel_deg_s2": [round(a, 2) for a in ctrl_accel] if ctrl_accel else None,
        }
        with self._lock:
            first_read = self._cached_kinematic_meta is None
            self._cached_kinematic_meta = meta
        if first_read:
            print(f"[rm75 teach] joint limits: {json.dumps(meta)}", flush=True)
        return eff_speed, eff_accel, meta

    def _read_joints(self, limits=None) -> list[float]:
        values = self.client.call("rm_get_joint_degree")
        return check_joints(values, limits=limits)

    def _confirm_rest(self, cancel: threading.Event, timeout_s: float) -> list[float]:
        """Confirm two consecutive joint polls with angular velocity <= REST_SPEED_DEG_S."""
        deadline = time.monotonic() + timeout_s
        prev_joints = self._read_joints()
        prev_t = time.monotonic()
        settled = 0
        dt_step = min(0.05, max(0.01, self.poll_interval))
        while time.monotonic() < deadline:
            if cancel.is_set():
                raise RuntimeError("teaching interrupted")
            if cancel.wait(dt_step):
                raise RuntimeError("teaching interrupted")
            self._preflight(require_enabled=False)
            now = time.monotonic()
            joints = self._read_joints()
            dt = max(1e-3, now - prev_t)
            max_speed = max(abs(b - a) / dt for a, b in zip(prev_joints, joints))
            prev_joints, prev_t = joints, now
            if max_speed <= REST_SPEED_DEG_S:
                settled += 1
                if settled >= 2:
                    return joints
            else:
                settled = 0
        raise TimeoutError(f"arm did not come to rest within {timeout_s:g} s")

    # ── Admission & dispatch ─────────────────────────────────────────────────

    def _start_action(self, action: str, raw_args: dict) -> dict:
        if action != "stop_motion" and not self.enabled:
            raise PermissionError(
                "drag teaching is disabled by deployment configuration; "
                "set RM75_TEACH_ENABLED=1 in the deployment environment"
            )
        if action != "stop_motion" and not self.client.motion_enabled:
            raise PermissionError("motion is locked; set RM_MOTION_ENABLED=1 before teaching or playback")
        if action != "stop_motion" and raw_args.get("confirm_motion") is not True:
            raise ValueError("confirm_motion=true is required")

        args = dict(raw_args)
        if action == "start_trajectory":
            args["name"] = self.store.check_new(args.get("name"))
        elif action == "play":
            args["name"] = self.store.normalize(args.get("name"))
            if not self.store.exists(args["name"]):
                raise FileNotFoundError(f"trajectory not found: {args['name']}")
            speed = args.get("speed", "1x")
            approach = args.get("approach_speed", "slow")
            if type(speed) is not str or speed not in SPEED_TIERS:
                raise ValueError(f"speed must be one of {', '.join(SPEED_TIERS)}")
            if type(approach) is not str or approach not in APPROACH_RATIOS:
                raise ValueError(f"approach_speed must be one of {', '.join(APPROACH_RATIOS)}")
            pause_at_start = self._flag(args, "pause_at_start", False)
            return_to_start = self._flag(args, "return_to_start", False)
            allow_large_approach = self._flag(args, "allow_large_approach", False)
            if allow_large_approach and not pause_at_start:
                raise ValueError(
                    "allow_large_approach=true requires pause_at_start=true for two-stage start confirmation"
                )
            args = {
                "name": args["name"],
                "speed": speed,
                "approach_speed": approach,
                "pause_at_start": pause_at_start,
                "return_to_start": return_to_start,
                "allow_large_approach": allow_large_approach,
                "confirm_motion": True,
            }

        # Validate TLS callback availability upfront (except controlled stop/drag exit).
        if self._notify is None and action not in ("stop_trajectory", "stop_motion"):
            if not os.environ.get("AGENT_CORE_CA_CERT"):
                raise RuntimeError("AGENT_CORE_CA_CERT is required for motion completion callbacks")

        with self._lock:
            recording = self.recorder is not None and not self.recorder.finished.is_set()
            drag_pending = self._drag_cleanup_failed or (self._drag_state != "none" and not recording)
            if drag_pending and action not in ("stop_trajectory", "stop_motion"):
                raise RuntimeError(
                    "previous drag exit is not yet confirmed; recover connection and call stop_motion or stop_trajectory first"
                )
            if self._stop_unconfirmed and action != "stop_motion":
                raise RuntimeError(
                    "previous arm stop is not yet confirmed; recover connection and call stop_motion first"
                )
            # A recording that already ended by itself (e.g. at max_recording_s) returns its result.
            if action == "stop_trajectory" and self.recorder is None and not drag_pending:
                raise RuntimeError("no recording has been started")
            if action in ("pause", "resume") and self._resume_context is None and self._active is None:
                raise RuntimeError("no teaching playback is active or paused")
            if self._resume_context is not None and self._active is None and action not in ("resume", "stop_motion"):
                raise RuntimeError("resume or stop_motion the paused trajectory first")
            if recording and action not in ("stop_trajectory", "stop_motion"):
                raise RuntimeError("stop recording before starting another teaching action")
            if self._active is not None and action not in ("pause", "stop_motion"):
                raise RuntimeError(f"another teach action is active: {self._active['action']}")
            if action == "pause":
                if recording:
                    raise RuntimeError("cannot pause drag recording; use stop_trajectory to finish recording")
                if self._active is not None and self._active["action"] == "pause":
                    raise RuntimeError("a pause is already in progress")

            needs_acquire = action in ("start_trajectory", "play")
            if needs_acquire:
                self._acquire_arm()

            interrupted = self._active
            other_jobs = [j for j in self._jobs.values() if not j.get("finishing")] if action == "stop_motion" else []
            stream_pause = bool(
                action == "pause"
                and interrupted is not None
                and "pause" in interrupted
                and not interrupted.get("moving")
            )
            approach_pause = bool(
                action == "pause"
                and interrupted is not None
                and interrupted.get("moving")
            )

            if action == "stop_motion":
                for job in other_jobs:
                    job["cancel"].set()
            elif interrupted is not None:
                if stream_pause or approach_pause:
                    interrupted["pause"].set()
                else:
                    interrupted["cancel"].set()

            action_token = AcceptedTeachAction(f"rm75_teach_{action}_{uuid4().hex[:12]}")
            active = {
                "action_id": action_token,
                "action": action,
                "stage": "stopping" if action == "stop_motion" else action,
                "cancel": threading.Event(),
                "pause": threading.Event(),
                "dispatched": action_token.dispatched,
                "interrupted": interrupted,
                "other_jobs": other_jobs,
                "stream_pause": stream_pause,
                "approach_pause": approach_pause,
                "moving": action == "play",
                "submitted": False,
                "hold": False,
            }
            self._active = active
            self._jobs[str(action_token)] = active
            thread = threading.Thread(
                target=self._run_action,
                args=(active, action, args),
                daemon=True,
                name=f"rm75-teach-{action}",
            )
            active["thread"] = thread
            try:
                thread.start()
            except Exception:
                self._active = None
                self._jobs.pop(str(action_token), None)
                if needs_acquire:
                    self._release_arm()
                raise

        return {"state": "running", "action_id": action_token}

    # ── Drag recording ───────────────────────────────────────────────────────

    def _leave_drag(self, *, release_if_idle: bool = True) -> str | None:
        """Exit drag teach, confirm rest, and release ownership only when no foreground action holds the baton.

        `_drag_state` is cleared ONLY after both drag exit and rest confirmation succeed,
        so any failed or interrupted recovery retries `rm_stop_drag_teach` and keeps arm
        ownership latched until verified stationary.
        """
        with self._lock:
            drag_state = self._drag_state
            needs_drag_exit = drag_state != "none" or self._drag_cleanup_failed
        try:
            if needs_drag_exit:
                try:
                    self.client.command("rm_stop_drag_teach")
                    # Drag exit was accepted by the controller, but rest is not yet confirmed;
                    # downgrade "active" -> "uncertain" so a retry after a drop during _confirm_rest
                    # can still recover if Gen-3 replies code 1 ("not in drag").
                    with self._lock:
                        if self._drag_state == "active":
                            self._drag_state = "uncertain"
                except Exception as exc:
                    # Gen-3 replies code 1 ("not in drag") to `rm_stop_drag_teach` either when an
                    # ambiguous `rm_start_drag_teach` never entered drag (`uncertain`) or when the
                    # operator already exited drag via the arm's physical teach button (`active`).
                    # Issue a controlled slow-stop and still verify healthy, stationary joint
                    # feedback before clearing the drag latch.
                    if (
                        drag_state in ("active", "uncertain")
                        and isinstance(exc, RealManSDKError)
                        and not exc.ambiguous
                        and exc.code == 1
                    ):
                        self.client.command("rm_set_arm_slow_stop")
                    else:
                        raise
            self._preflight(require_enabled=False)
            self._confirm_rest(threading.Event(), self.drag_exit_timeout_s)
            with self._lock:
                self._drag_state = "none"
                self._drag_cleanup_failed = False
                if (
                    release_if_idle
                    and self._active is None
                    and not self._stop_unconfirmed
                    and self._resume_context is None
                ):
                    self._release_arm()
            return None
        except Exception as exc:
            with self._lock:
                self._drag_cleanup_failed = True
            return str(exc)

    def _begin_record(self, active: dict, args: dict) -> dict:
        self._preflight(require_enabled=True)
        limits = self._effective_limits()
        self._read_joints(limits=limits)

        record = self.store.create(args["name"], self._endpoint())
        name = record["name"]
        recorder: TrajectoryRecorder | None = None
        try:
            if callable(self._on_pose_changed):
                self._on_pose_changed()
            # Mark drag uncertain BEFORE sending the command so an unanswered/dropped
            # TCP response (`-1`/`-2`/timeout) never skips drag exit or releases ownership.
            with self._lock:
                self._drag_state = "uncertain"
            try:
                self.client.command("rm_start_drag_teach", 0)
            except Exception as drag_exc:
                if isinstance(drag_exc, RealManSDKError) and not drag_exc.ambiguous:
                    # Controller explicitly rejected start_drag over an intact link; still
                    # verify healthy, stationary feedback before clearing the drag latch.
                    try:
                        self._preflight(require_enabled=False)
                        self._confirm_rest(threading.Event(), min(2.0, self.drag_exit_timeout_s))
                    except Exception as rest_exc:
                        with self._lock:
                            self._drag_cleanup_failed = True
                        raise RuntimeError(
                            f"{drag_exc}; could not confirm arm at rest after rejected drag start: {rest_exc}"
                        ) from drag_exc
                    with self._lock:
                        self._drag_state = "none"
                raise
            with self._lock:
                self._drag_state = "active"
            recorder = TrajectoryRecorder(
                self.store,
                record,
                lambda: self.client.call("rm_get_joint_degree"),
                lambda: self._leave_drag(release_if_idle=True),
                check_health=lambda: self._preflight(require_enabled=False),
                limits=limits,
                poll_interval_s=min(0.025, SAMPLE_MS / 2000.0),
                max_gap_ms=self.max_gap_ms,
                max_duration_s=self.max_recording_s,
            )
            with self._lock:
                if active["cancel"].is_set():
                    recorder = None  # never started: leave drag directly below
                    raise RuntimeError("teaching interrupted")
                self.recorder = recorder
                recorder.start()

            deadline = time.monotonic() + self.drag_start_timeout_s
            while not recorder.first_sample.is_set():
                if active["cancel"].is_set():
                    raise RuntimeError("teaching interrupted")
                if recorder.finished.is_set():
                    raise RuntimeError(recorder.record.get("reason") or "recording ended before first sample")
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"arm did not produce drag samples within {self.drag_start_timeout_s:g} s")
                recorder.first_sample.wait(0.02)

            return {**self.store.summary(record), "drag": "entered"}
        except Exception as exc:
            if recorder is not None and not recorder.finished.is_set():
                recorder.stop(str(exc))
                if not recorder.finished.wait(self.drag_exit_timeout_s + 5.0):
                    with self._lock:
                        self._drag_cleanup_failed = True
            elif self._drag_state != "none":
                cleanup_err = self._leave_drag(release_if_idle=False)
                if cleanup_err:
                    if recorder is None or (recorder.finished.is_set() and not recorder.first_sample.is_set()):
                        try:
                            self.store.discard(name)
                        except Exception:
                            record.update(state="incomplete", reason=str(exc))
                            self.store.save(record)
                    raise RuntimeError(f"{exc}; {cleanup_err}") from exc
            if recorder is None or (recorder.finished.is_set() and not recorder.first_sample.is_set()):
                try:
                    self.store.discard(name)
                except Exception:
                    record.update(state="incomplete", reason=str(exc))
                    self.store.save(record)
            raise

    def _end_record(self, *, aborted: bool = False) -> dict:
        with self._lock:
            recorder = self.recorder
            drag_pending = self._drag_cleanup_failed or self._drag_state != "none"
        if recorder is None:
            if drag_pending:
                err = self._leave_drag(release_if_idle=False)
                if err:
                    raise RuntimeError(f"could not confirm exit from drag: {err}")
                return {"state": "idle", "reason": "drag_recovered"}
            raise RuntimeError("no recording has been started")

        if not recorder.finished.is_set():
            recorder.stop("recording cancelled" if aborted else None)
            if not recorder.finished.wait(self.drag_exit_timeout_s + 5.0):
                with self._lock:
                    self._drag_cleanup_failed = True
                raise TimeoutError("recording cleanup did not finish within deadline")
        with self._lock:
            still_pending = self._drag_cleanup_failed or self._drag_state != "none"
        if still_pending:
            err = self._leave_drag(release_if_idle=False)
            if err:
                raise RuntimeError(f"could not confirm exit from drag: {err}")

        summary = self.store.summary(recorder.record)
        if recorder.record.get("state") != "recorded" and not aborted:
            raise RuntimeError(f"recording incomplete ({summary['name']}): {summary.get('reason')}")
        return summary

    def _has_active_recording_locked(self) -> bool:
        return (
            (self.recorder is not None and not self.recorder.finished.is_set())
            or self._drag_cleanup_failed
            or self._drag_state != "none"
        )

    def _has_active_recording(self) -> bool:
        with self._lock:
            return self._has_active_recording_locked()

    # ── Trajectory motion & CANFD playback ───────────────────────────────────

    def _motion_deadline_s(self, start: list[float], target: list[float], speed_pct: int) -> float:
        estimates = [
            abs(b - a) / max(1e-3, max_spd * speed_pct / 100.0)
            for a, b, max_spd in zip(start, target, JOINT_MAX_SPEED_DEG_S)
        ]
        return min(self.motion_timeout_s, max(20.0, max(estimates, default=0.0) * 3.0 + 10.0))

    def _move_joints(self, active: dict, target: list[float], speed_pct: int, stage: str) -> dict:
        """Execute bounded `rm_movej` to `target` with pause, cancel, and stall detection.

        Returns `{"outcome": "reached", ...}` or `{"outcome": "paused", "current": [...]}`.
        """
        active["moving"] = True
        active["stage"] = stage
        self._preflight(require_enabled=True)
        start = self._read_joints()
        initial_err = max(abs(a - b) for a, b in zip(start, target))
        if initial_err <= self.tolerance:
            return {"outcome": "reached", "moved": False, "max_error_deg": round(initial_err, 4)}

        max_duration = self._motion_deadline_s(start, target, speed_pct)
        if callable(self._on_pose_changed):
            self._on_pose_changed()
        # Mark motion submitted BEFORE transmitting `rm_movej` so a dropped ACK (`-1`/`-2`)
        # forces slow-stop + rest confirmation rather than releasing ownership early.
        active["submitted"] = True
        self.client.command("rm_movej", target, speed_pct, 0, 0, 0)

        started = time.monotonic()
        deadline = started + max_duration
        last_progress = started + self.start_grace_s
        best_err = initial_err

        while time.monotonic() < deadline:
            if active["cancel"].is_set():
                self.client.command("rm_set_arm_slow_stop")
                raise RuntimeError("teaching interrupted")
            if active["pause"].is_set():
                self.client.command("rm_set_arm_slow_stop")
                rested = self._confirm_rest(active["cancel"], self.drag_exit_timeout_s)
                return {"outcome": "paused", "current": rested}

            self._preflight(require_enabled=True)
            current = self._read_joints()
            err = max(abs(a - b) for a, b in zip(current, target))
            now = time.monotonic()
            if err <= self.tolerance:
                return {"outcome": "reached", "moved": True, "max_error_deg": round(err, 4)}
            if best_err - err >= self.progress_threshold_deg:
                best_err = err
                last_progress = now
            elif now >= started + self.start_grace_s and now - last_progress >= self.stall_timeout_s:
                self.client.command("rm_set_arm_slow_stop")
                raise RuntimeError(f"motion stalled ({err:.2f} deg from target after {self.stall_timeout_s:g} s)")

            if active["cancel"].wait(self.poll_interval):
                self.client.command("rm_set_arm_slow_stop")
                raise RuntimeError("teaching interrupted")

        self.client.command("rm_set_arm_slow_stop")
        raise TimeoutError(f"movej deadline ({max_duration:.1f} s) exceeded")

    def _stream_canfd(self, active: dict, playback: ServoPlayback) -> str:
        """Stream `rm_movej_canfd` along the planned profile with per-frame step guards."""
        active["moving"] = False
        active["stage"] = "playing"
        cancel, pause = active["cancel"], active["pause"]
        if pause.is_set():
            return "paused"

        profile = playback.profile
        elapsed_s = 0.0
        rate = 0.0
        pausing = False

        last_commanded = list(playback.at(playback.position_ms))
        max_frame_steps = [
            max_spd * self.servo_period_s * 1.05
            for max_spd in playback.max_speed_deg_s
        ]

        sent = deque([(time.monotonic(), list(last_commanded))])
        deadline = time.monotonic()
        last_health = deadline
        last_tracking = -math.inf
        tick_count = 0

        while True:
            if cancel.is_set():
                if active.get("submitted"):
                    self.client.command("rm_set_arm_slow_stop")
                raise RuntimeError("teaching interrupted")

            if pause.is_set() and not pausing:
                pausing = True
                profile = playback.plan_pause(rate)
                elapsed_s = 0.0
            if elapsed_s >= profile.duration_s:
                return "paused" if pausing and playback.position_ms < playback.duration_ms - 1e-6 else "finished"

            elapsed_s += self.servo_period_s
            next_s, rate = profile.at(elapsed_s)
            next_pos = min(playback.duration_ms, next_s * 1000.0)
            target = playback.at(next_pos)
            for j, (prev_q, next_q, max_step) in enumerate(zip(last_commanded, target, max_frame_steps), 1):
                step_deg = abs(next_q - prev_q)
                if step_deg > max_step + 1e-6:
                    if active.get("submitted"):
                        self.client.command("rm_set_arm_slow_stop")
                    raise RuntimeError(
                        f"CANFD frame step {step_deg:.2f} deg on joint{j} exceeds safety limit {max_step:.2f} deg"
                    )

            now = time.monotonic()
            while len(sent) > 1 and now - sent[0][0] > SERVO_TRACKING_WINDOW_S:
                sent.popleft()

            # At most one extra TCP round-trip per frame, each on its own timer, to keep the frame period steady.
            if now - last_health >= SERVO_HEALTH_CHECK_S:
                self._preflight(require_enabled=True)
                last_health = now
            elif now - last_tracking >= SERVO_TRACKING_CHECK_S:
                last_tracking = now
                actual = self._read_joints()
                sent_targets = [ref_target for _, ref_target in sent]
                tracking_err = min(
                    max(abs(a - b) for a, b in zip(actual, ref_target))
                    for ref_target in sent_targets
                )
                # Interpolate between consecutive streamed frames so step spacing at 30 Hz
                # does not add artificial midpoint discretization error.
                for prev_ref, next_ref in zip(sent_targets, sent_targets[1:]):
                    for alpha in (0.25, 0.5, 0.75):
                        seg_err = max(
                            abs(a - (p + alpha * (n - p)))
                            for a, p, n in zip(actual, prev_ref, next_ref)
                        )
                        if seg_err < tracking_err:
                            tracking_err = seg_err
                playback.record_tracking_error(tracking_err)
                if tracking_err > self.tracking_tolerance_deg:
                    if active.get("submitted"):
                        self.client.command("rm_set_arm_slow_stop")
                    raise RuntimeError(
                        f"playback interrupted: arm deviated {tracking_err:.2f} deg from streamed trajectory"
                    )

            if tick_count == 0 and callable(self._on_pose_changed):
                self._on_pose_changed()
            # Mark submitted BEFORE the first CANFD packet so a dropped ACK cannot release ownership early.
            active["submitted"] = True
            self.client.command("rm_movej_canfd", target, False)
            last_commanded = list(target)
            playback.position_ms = next_pos
            sent.append((time.monotonic(), target))
            tick_count += 1

            deadline += self.servo_period_s
            delay = deadline - time.monotonic()
            if delay < 0:
                if -delay > SERVO_STALL_S:
                    self.client.command("rm_set_arm_slow_stop")
                    raise RuntimeError(f"CANFD playback stream stalled for {-delay * 1000.0:.0f} ms")
                deadline = time.monotonic()
            elif cancel.wait(delay):
                self.client.command("rm_set_arm_slow_stop")
                raise RuntimeError("teaching interrupted")

    def _wait_settle_at_target(self, cancel: threading.Event, target: list[float], timeout_s: float) -> float:
        deadline = time.monotonic() + timeout_s
        last_err = float("inf")
        prev_joints: list[float] | None = None
        prev_t = time.monotonic()
        settled = 0
        dt_step = min(0.05, max(0.01, self.poll_interval))
        while time.monotonic() < deadline:
            if cancel.is_set():
                raise RuntimeError("teaching interrupted")
            self._preflight(require_enabled=True)
            now = time.monotonic()
            actual = self._read_joints()
            last_err = max(abs(a - b) for a, b in zip(actual, target))
            at_rest = False
            if prev_joints is not None:
                dt = max(1e-3, now - prev_t)
                max_spd = max(abs(b - a) / dt for a, b in zip(prev_joints, actual))
                at_rest = max_spd <= REST_SPEED_DEG_S
            prev_joints, prev_t = actual, now
            if last_err <= self.tolerance and (at_rest or settled >= 1):
                settled += 1
                if settled >= 2:
                    return round(last_err, 4)
            else:
                settled = 0
            if cancel.wait(dt_step):
                raise RuntimeError("teaching interrupted")
        raise TimeoutError(
            f"playback ended {last_err:.2f} deg from final target (tolerance {self.tolerance:g} deg)"
        )

    def _execute_playback_flow(self, active: dict, playback: ServoPlayback, *, moved_to_start: bool):
        outcome = self._stream_canfd(active, playback)
        if outcome == "paused":
            self._confirm_rest(active["cancel"], self.drag_exit_timeout_s)
            with self._lock:
                self._resume_context = {
                    "kind": "stream",
                    "name": playback.name,
                    "playback": playback,
                    "moved_to_start": moved_to_start,
                }
            active["hold"] = True
            return "cancelled", {
                "reason": "paused",
                "name": playback.name,
                "position_s": round(playback.position_ms / 1000.0, 3),
                "moved_to_start": moved_to_start,
            }

        final_err = self._wait_settle_at_target(
            active["cancel"], playback.at(playback.duration_ms), SERVO_SETTLE_S
        )
        playback.record_tracking_error(final_err)
        result = {
            "reason": "target_reached",
            "name": playback.name,
            "moved_to_start": moved_to_start,
            "returned_to_start": False,
            "max_error_deg": final_err,
            "final_max_error_deg": final_err,
            "max_tracking_error_deg": round(playback.max_tracking_error_deg, 4),
            "mean_tracking_error_deg": round(playback.mean_tracking_error_deg(), 4),
            "rate_clamped": playback.rate_clamped,
            "min_scheduled_rate": playback.min_scheduled_rate,
        }

        if playback.plan.get("return_to_start"):
            speed_pct = playback.plan["approach_speed_pct"]
            start_pose = playback.points[0]
            try:
                back = self._move_joints(active, start_pose, speed_pct, "returning_to_start")
            except Exception as exc:
                if active["cancel"].is_set():
                    raise
                raise RuntimeError(f"playback finished but returning to start failed: {exc}") from exc
            if back["outcome"] == "paused":
                with self._lock:
                    self._resume_context = {
                        "kind": "return_to_start",
                        "name": playback.name,
                        "target": start_pose,
                        "speed_pct": speed_pct,
                        "moved_to_start": moved_to_start,
                    }
                active["hold"] = True
                return "cancelled", {
                    "reason": "paused",
                    "stage": "returning_to_start",
                    "name": playback.name,
                    "moved_to_start": moved_to_start,
                }
            result["returned_to_start"] = True
            result["return_max_error_deg"] = back["max_error_deg"]

        with self._lock:
            self._resume_context = None
        return "completed", result

    def _begin_play(self, active: dict, args: dict):
        self._preflight(require_enabled=True)
        limits = self._effective_limits()
        hw_max_speed, hw_max_accel, _ = self._effective_kinematic_limits()
        actual = self._read_joints(limits=limits)

        # Loading also rejects joints outside the controller limits and jumps beyond the rated speed.
        record, data = self.store.playback(args["name"], self._endpoint(), limits=limits)
        points = [p["joints_deg"] for p in data["points"]]
        speed_mult = SPEED_TIERS[args["speed"]]
        plan = {
            "max_speed_deg_s": [v * self.max_playback_speed_percent / 100.0 for v in hw_max_speed],
            "max_accel_deg_s2": [a * self.max_playback_accel_percent / 100.0 for a in hw_max_accel],
            "approach_speed_pct": self._approach_speed_percent(args["approach_speed"]),
            "pause_at_start": args["pause_at_start"],
            "return_to_start": args["return_to_start"],
        }
        playback = ServoPlayback(record["name"], points, speed_mult, plan)

        start_pose = points[0]
        allow_large = bool(args.get("allow_large_approach", False))
        start_devs = [abs(a - b) for a, b in zip(actual, start_pose)]
        max_start_dev = max(start_devs, default=0.0)
        if max_start_dev > self.max_auto_approach_deg:
            worst_joint = start_devs.index(max_start_dev) + 1
            if not allow_large:
                raise RuntimeError(
                    f"current arm pose deviates {max_start_dev:.2f} deg on joint{worst_joint} from trajectory start "
                    f"(limit {self.max_auto_approach_deg:g} deg); clear workspace and move near start pose first, "
                    f"or pass allow_large_approach=true with pause_at_start=true for two-stage confirmation"
                )
            if not args["pause_at_start"]:
                raise ValueError(
                    "allow_large_approach=true requires pause_at_start=true so start pose arrival is confirmed first"
                )

        if args["return_to_start"]:
            ret_devs = [abs(a - b) for a, b in zip(points[-1], start_pose)]
            max_ret_dev = max(ret_devs, default=0.0)
            if max_ret_dev > self.max_auto_approach_deg and not allow_large:
                ret_joint = ret_devs.index(max_ret_dev) + 1
                raise RuntimeError(
                    f"return_to_start requires {max_ret_dev:.2f} deg swing on joint{ret_joint} "
                    f"(limit {self.max_auto_approach_deg:g} deg); verify workspace and pass allow_large_approach=true "
                    f"with pause_at_start=true, or set return_to_start=false"
                )

        approach_pct = plan["approach_speed_pct"]
        move_res = self._move_joints(active, start_pose, approach_pct, "moving_to_start")
        if move_res["outcome"] == "paused":
            with self._lock:
                self._resume_context = {
                    "kind": "approach_start",
                    "name": record["name"],
                    "target": start_pose,
                    "speed_pct": approach_pct,
                    "playback": playback,
                }
            active["hold"] = True
            return "cancelled", {
                "reason": "paused",
                "stage": "moving_to_start",
                "name": record["name"],
            }

        moved = bool(move_res["moved"])
        if plan["pause_at_start"]:
            with self._lock:
                if active["cancel"].is_set():
                    raise RuntimeError("teaching interrupted")
                self._resume_context = {
                    "kind": "stream",
                    "at_start": True,
                    "name": record["name"],
                    "playback": playback,
                    "moved_to_start": moved,
                }
            active["hold"] = True
            return "cancelled", {
                "reason": "paused_at_start",
                "name": record["name"],
                "moved_to_start": moved,
            }

        return self._execute_playback_flow(active, playback, moved_to_start=moved)

    def _begin_resume(self, active: dict):
        with self._lock:
            pending = self._resume_context
        if pending is None:
            raise RuntimeError("no paused teaching motion is available to resume")

        kind = pending["kind"]
        name = pending["name"]

        if kind == "stream":
            playback: ServoPlayback = pending["playback"]
            self._preflight(require_enabled=True)
            actual = self._confirm_rest(active["cancel"], self.drag_exit_timeout_s)
            expected = playback.at(playback.position_ms)
            drift = max(abs(a - b) for a, b in zip(actual, expected))
            if drift > max(self.tolerance * 2.0, 1.5):
                raise RuntimeError(
                    f"arm drifted {drift:.2f} deg away from paused position; call stop_motion then play again"
                )
            playback.replan_from_here()
            with self._lock:
                self._resume_context = None
            return self._execute_playback_flow(
                active,
                playback,
                moved_to_start=bool(pending.get("moved_to_start", False)),
            )

        if kind == "approach_start":
            playback = pending["playback"]
            move_res = self._move_joints(active, pending["target"], pending["speed_pct"], "moving_to_start")
            if move_res["outcome"] == "paused":
                active["hold"] = True
                return "cancelled", {"reason": "paused", "stage": "moving_to_start", "name": name}
            with self._lock:
                self._resume_context = None
            if playback.plan["pause_at_start"]:
                with self._lock:
                    self._resume_context = {
                        "kind": "stream",
                        "at_start": True,
                        "name": name,
                        "playback": playback,
                        "moved_to_start": True,
                    }
                active["hold"] = True
                return "cancelled", {"reason": "paused_at_start", "name": name, "moved_to_start": True}
            return self._execute_playback_flow(active, playback, moved_to_start=True)

        if kind == "return_to_start":
            move_res = self._move_joints(active, pending["target"], pending["speed_pct"], "returning_to_start")
            if move_res["outcome"] == "paused":
                active["hold"] = True
                return "cancelled", {"reason": "paused", "stage": "returning_to_start", "name": name}
            with self._lock:
                self._resume_context = None
            return "completed", {
                "reason": "target_reached",
                "name": name,
                "moved_to_start": bool(pending.get("moved_to_start", False)),
                "returned_to_start": True,
                "return_max_error_deg": move_res["max_error_deg"],
            }

        raise RuntimeError(f"unknown resume state: {kind}")

    # ── Worker & lifecycle ───────────────────────────────────────────────────

    def _run_action(self, active: dict, action: str, args: dict) -> None:
        status = "error"
        result: dict = {"reason": "unknown"}
        keep_owner = False
        began = time.monotonic()
        try:
            if action == "start_trajectory":
                result = self._begin_record(active, args)
                keep_owner = True
                status = "completed"
            elif action == "stop_trajectory":
                result = self._end_record(aborted=False)
                status = "completed"
            elif action == "pause":
                interrupted = active.get("interrupted")
                if interrupted is None:
                    raise RuntimeError("no active playback to pause")
                wait_limit = SERVO_RAMP_S + self.drag_exit_timeout_s + 5.0
                interrupted["thread"].join(wait_limit)
                if interrupted["thread"].is_alive():
                    with self._lock:
                        self._stop_unconfirmed = True
                    keep_owner = True
                    raise TimeoutError("playback did not pause within deadline")
                with self._lock:
                    ctx = self._resume_context
                if ctx is None:
                    raise RuntimeError("playback finished before pause took effect")
                keep_owner = True
                status = "completed"
                result = {
                    "reason": "paused",
                    "name": ctx["name"],
                    **(
                        {"position_s": round(ctx["playback"].position_ms / 1000.0, 3)}
                        if ctx["kind"] == "stream"
                        else {"stage": ctx["kind"]}
                    ),
                }
            elif action == "stop_motion":
                active["stage"] = "stopping"
                other_jobs = list(active.get("other_jobs") or [])
                interrupted = active.get("interrupted")
                if interrupted is not None and interrupted not in other_jobs:
                    other_jobs.append(interrupted)
                for job in other_jobs:
                    thread = job.get("thread")
                    if thread is not None and thread.is_alive() and thread is not threading.current_thread():
                        thread.join(self.drag_exit_timeout_s + 5.0)
                        if thread.is_alive():
                            with self._lock:
                                self._stop_unconfirmed = True
                            keep_owner = True
                            raise TimeoutError("active teaching worker did not terminate within stop deadline")
                if self._has_active_recording():
                    rec_summary = self._end_record(aborted=True)
                    with self._lock:
                        self._stop_unconfirmed = False
                        self._resume_context = None
                    status = "completed"
                    result = {**rec_summary, "reason": "recording_stopped", "stop_state": "stopped"}
                elif self._owns_arm:
                    self.client.command("rm_set_arm_slow_stop")
                    self._confirm_rest(threading.Event(), self.drag_exit_timeout_s)
                    with self._lock:
                        self._stop_unconfirmed = False
                        self._resume_context = None
                    status = "completed"
                    result = {"reason": "stopped", "stop_state": "stopped"}
                elif not self.enabled:
                    # Disabled teach card never owns the arm; keep interrupt fan-out hooks non-invasive.
                    status = "completed"
                    result = {
                        "reason": "teach_disabled",
                        "stop_state": "idle",
                        "already_idle": True,
                    }
                elif not self.client.connected:
                    raise ConnectionError("RM75 controller is disconnected; cannot confirm arm state")
                elif hasattr(self.client, "reserved_by_other") and self.client.reserved_by_other():
                    # Never interfere with sibling cards (e.g. weigh / vision_pick_and_drop / joint_control)
                    # when Agent Core fans out on_interrupt_motion / on_interrupt_all hooks while teach is idle.
                    status = "completed"
                    result = {
                        "reason": "teach_idle_arm_owned_by_other_card",
                        "stop_state": "idle",
                        "already_idle": True,
                    }
                else:
                    # Connected and idle: verify live controller feedback before reporting stopped.
                    self._preflight(require_enabled=False)
                    self._confirm_rest(threading.Event(), min(2.0, self.drag_exit_timeout_s))
                    status = "completed"
                    result = {"reason": "stopped", "stop_state": "stopped", "already_idle": True}
            elif action == "play":
                status, result = self._begin_play(active, args)
                if active.get("hold"):
                    keep_owner = True
                raise _Finished
            elif action == "resume":
                status, result = self._begin_resume(active)
                if active.get("hold"):
                    keep_owner = True
                raise _Finished
            else:
                raise ValueError(f"unsupported action: {action}")
        except _Finished:
            if status == "completed":
                result["elapsed_s"] = round(time.monotonic() - began, 3)
        except Exception as exc:
            status = "cancelled" if active["cancel"].is_set() else "error"
            result = {"reason": str(exc)}
            with self._lock:
                is_current = self._active is active
                drag_unconfirmed = self._drag_cleanup_failed or self._drag_state != "none"
            if action == "stop_motion":
                if self._owns_arm or self._stop_unconfirmed or drag_unconfirmed:
                    with self._lock:
                        self._stop_unconfirmed = True
                    keep_owner = True
                result["stop_state"] = "unknown" if not self.client.connected else "stop_failed"
            elif action == "resume" and self._resume_context is not None:
                keep_owner = True
            if drag_unconfirmed:
                keep_owner = True
                result.setdefault("stop_state", "unknown" if not self.client.connected else "stop_failed")
            if (
                action != "stop_motion"
                and active.get("submitted")
                and (status == "error" or self._shutting_down or is_current)
            ):
                try:
                    self.client.command("rm_set_arm_slow_stop")
                    self._confirm_rest(threading.Event(), self.drag_exit_timeout_s)
                    with self._lock:
                        self._stop_unconfirmed = False
                        self._resume_context = None
                    if not drag_unconfirmed:
                        keep_owner = False
                except Exception as stop_exc:
                    with self._lock:
                        self._stop_unconfirmed = True
                    result["stop_error"] = str(stop_exc)
                    result["stop_state"] = "unknown" if not self.client.connected else "stop_failed"
                    keep_owner = True
        finally:
            with self._lock:
                active["finishing"] = True
                is_current = self._active is active
                if is_current:
                    self._active = None
                if active.get("hold") and self._resume_context is not None:
                    keep_owner = True
                # Only the current baton holder may release ownership, and only after
                # confirming no drag/stop uncertainty, active recording, or pause remains.
                if (
                    is_current
                    and not keep_owner
                    and not self._drag_cleanup_failed
                    and not self._stop_unconfirmed
                    and self._drag_state == "none"
                    and self._resume_context is None
                    and not self._has_active_recording_locked()
                ):
                    try:
                        self._release_arm()
                    except Exception:
                        pass
            try:
                self._deliver_completion(active["action_id"], status, result, dispatched_event=active["dispatched"])
            finally:
                with self._lock:
                    self._jobs.pop(str(active["action_id"]), None)

    def _deliver_completion(
        self,
        action_id: str,
        status: str,
        result: dict,
        *,
        dispatched_event: threading.Event | None,
    ) -> None:
        if dispatched_event is not None:
            # Wait briefly for DriverBundle HTTP handler to flush tools/call reply;
            # direct unit-test dispatch() calls time out cleanly after 0.1s.
            dispatched_event.wait(0.1)
        record = {
            "action_id": str(action_id),
            "status": status,
            "result": jsonable(dict(result)),
            "callback": "sending",
        }
        with self._lock:
            self._last_completion = record
        if self._notify is not None:
            self._notify(str(action_id), status, dict(result))
            with self._lock:
                record["callback"] = "accepted"
            return
        outcome, error = _post_acp_completion(str(action_id), status, result, self.PREFIX)
        with self._lock:
            record["callback"] = outcome
            if error is not None:
                record["callback_error"] = error

    def shutdown(self) -> None:
        self._shutting_down = True
        try:
            with self._lock:
                jobs = list(self._jobs.values())
                for job in jobs:
                    job["cancel"].set()
                recorder = self.recorder
            if recorder is not None and not recorder.finished.is_set():
                recorder.stop("driver stopped during recording")
                recorder.finished.wait(self.drag_exit_timeout_s + 5.0)
            for job in jobs:
                thread = job.get("thread")
                if thread is not None and thread.is_alive() and thread is not threading.current_thread():
                    thread.join(timeout=self.drag_exit_timeout_s + 5.0)
            with self._lock:
                has_paused = self._resume_context is not None
                self._resume_context = None
                needs_stop = has_paused or self._owns_arm or self._drag_state != "none"
            if needs_stop:
                if self.client.connected:
                    try:
                        if self._drag_state != "none":
                            err = self._leave_drag(release_if_idle=False)
                            if err:
                                raise RuntimeError(err)
                        else:
                            self.client.command("rm_set_arm_slow_stop")
                            self._confirm_rest(threading.Event(), min(3.0, self.drag_exit_timeout_s))
                        with self._lock:
                            self._stop_unconfirmed = False
                    except Exception as exc:
                        with self._lock:
                            self._stop_unconfirmed = True
                        print(f"[rm75 teach] shutdown stop failed: {exc}", flush=True)
                else:
                    with self._lock:
                        self._stop_unconfirmed = True
                        if self._drag_state != "none":
                            self._drag_cleanup_failed = True
            with self._lock:
                if (
                    self._owns_arm
                    and not self._drag_cleanup_failed
                    and not self._stop_unconfirmed
                    and self._drag_state == "none"
                ):
                    try:
                        self._release_arm()
                    except Exception:
                        pass
        finally:
            self._shutting_down = False

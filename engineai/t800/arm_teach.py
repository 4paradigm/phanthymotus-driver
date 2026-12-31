"""Single-arm, dual-arm, and upper-body gravity-compensated teaching cards for EngineAI T800."""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from uuid import uuid4

if __package__:
    from .control import action_schema
    from .teach_dynamics import (
        ARM_DOF,
        DEFAULT_APPROACH_TOLERANCE_DEG,
        DEFAULT_CONTROL_RATE_HZ,
        DEFAULT_DRAG_DAMPING,
        DEFAULT_ENTRY_BLEND_SEC,
        DEFAULT_FEEDBACK_TIMEOUT_SEC,
        DEFAULT_GRAVITY_SCALE,
        DEFAULT_HEAD_DRAG_DAMPING,
        DEFAULT_HEAD_MAX_GRAVITY_TORQUE_NM,
        DEFAULT_HEAD_PLAYBACK_DAMPING,
        DEFAULT_HEAD_PLAYBACK_STIFFNESS,
        DEFAULT_HEAD_VELOCITY_LIMIT_DEG_S,
        DEFAULT_IMU_TIMEOUT_SEC,
        DEFAULT_LIMIT_MARGIN_RAD,
        DEFAULT_MAX_DRAG_SPEED_RAD_S,
        DEFAULT_MAX_GRAVITY_TORQUE_NM,
        DEFAULT_MAX_TILT_RAD,
        DEFAULT_MAX_TRACKING_ERROR_DEG,
        DEFAULT_PLAYBACK_DAMPING,
        DEFAULT_PLAYBACK_STIFFNESS,
        DEFAULT_RECORD_HZ,
        DEFAULT_RELEASE_RAMP_SEC,
        DEFAULT_RETURN_SPEED_PCT,
        DEFAULT_SOFT_LIMIT_MARGIN_RAD,
        DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S,
        DEFAULT_TORSO_DRAG_DAMPING,
        DEFAULT_TORSO_MAX_GRAVITY_TORQUE_NM,
        DEFAULT_TORSO_PLAYBACK_DAMPING,
        DEFAULT_TORSO_PLAYBACK_STIFFNESS,
        DEFAULT_TORSO_VELOCITY_LIMIT_DEG_S,
        TEACH_GROUPS,
        TEACH_INDICES,
        TEACH_JOINT_NAMES,
        TORSO_JOINT_INDEX,
        T800ArmGravityModel,
        compose_group_vector,
        group_dof,
        group_includes_head,
        validate_side,
    )
    from .teach_store import TeachStore, label
    from .trajectory_data import (
        MAX_RECORD_S,
        RATES,
        Trajectory,
        build_smooth_path_trajectory,
        build_waypoint_trajectory,
        distance,
        preview_points,
        trim_edges,
    )
else:
    from control import action_schema
    from teach_dynamics import (
        ARM_DOF,
        DEFAULT_APPROACH_TOLERANCE_DEG,
        DEFAULT_CONTROL_RATE_HZ,
        DEFAULT_DRAG_DAMPING,
        DEFAULT_ENTRY_BLEND_SEC,
        DEFAULT_FEEDBACK_TIMEOUT_SEC,
        DEFAULT_GRAVITY_SCALE,
        DEFAULT_HEAD_DRAG_DAMPING,
        DEFAULT_HEAD_MAX_GRAVITY_TORQUE_NM,
        DEFAULT_HEAD_PLAYBACK_DAMPING,
        DEFAULT_HEAD_PLAYBACK_STIFFNESS,
        DEFAULT_HEAD_VELOCITY_LIMIT_DEG_S,
        DEFAULT_IMU_TIMEOUT_SEC,
        DEFAULT_LIMIT_MARGIN_RAD,
        DEFAULT_MAX_DRAG_SPEED_RAD_S,
        DEFAULT_MAX_GRAVITY_TORQUE_NM,
        DEFAULT_MAX_TILT_RAD,
        DEFAULT_MAX_TRACKING_ERROR_DEG,
        DEFAULT_PLAYBACK_DAMPING,
        DEFAULT_PLAYBACK_STIFFNESS,
        DEFAULT_RECORD_HZ,
        DEFAULT_RELEASE_RAMP_SEC,
        DEFAULT_RETURN_SPEED_PCT,
        DEFAULT_SOFT_LIMIT_MARGIN_RAD,
        DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S,
        DEFAULT_TORSO_DRAG_DAMPING,
        DEFAULT_TORSO_MAX_GRAVITY_TORQUE_NM,
        DEFAULT_TORSO_PLAYBACK_DAMPING,
        DEFAULT_TORSO_PLAYBACK_STIFFNESS,
        DEFAULT_TORSO_VELOCITY_LIMIT_DEG_S,
        TEACH_GROUPS,
        TEACH_INDICES,
        TEACH_JOINT_NAMES,
        TORSO_JOINT_INDEX,
        T800ArmGravityModel,
        compose_group_vector,
        group_dof,
        group_includes_head,
        validate_side,
    )
    from teach_store import TeachStore, label
    from trajectory_data import (
        MAX_RECORD_S,
        RATES,
        Trajectory,
        build_smooth_path_trajectory,
        build_waypoint_trajectory,
        distance,
        preview_points,
        trim_edges,
    )

_LOGGER = logging.getLogger(__name__)


def _default_acp_notify(action_id: str, status: str, result: dict, plugin: str) -> bool:
    if __package__:
        from .device import _t800_acp_notify
    else:
        from device import _t800_acp_notify
    return _t800_acp_notify(action_id, status, result, plugin)


DEFAULT_TEACH_DB = "/opt/phanthy-motus/data/t800_teach/teach.db"
POINT2POINT_TIMEOUT_S = 330
TRAJECTORY_TIMEOUT_S = int(MAX_RECORD_S / min(RATES.values())) + 360


def _error_reply(code: str, message: str, **extra) -> dict:
    return {"state": "error", "code": str(code), "error": str(message), **extra}


def _finite_number(value: object, name: str, *, minimum: float, maximum: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} 必须是数字")
    num = float(value)
    if not math.isfinite(num) or not (minimum <= num <= maximum):
        raise ValueError(f"{name} 必须在 [{minimum}, {maximum}] 范围内")
    return num


def _positive_vector(values: object, name: str, *, count: int = ARM_DOF) -> tuple[float, ...]:
    if not isinstance(values, (list, tuple)) or len(values) != count:
        raise ValueError(f"{name} 长度必须为 {count}")
    out: list[float] = []
    for item in values:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise TypeError(f"{name} 元素必须是数字")
        num = float(item)
        if not math.isfinite(num) or num <= 0.0:
            raise ValueError(f"{name} 元素必须为正有限实数")
        out.append(num)
    return tuple(out)


def _qos_best_effort():
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
        durability=DurabilityPolicy.VOLATILE,
    )


def _qos_reliable():
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        durability=DurabilityPolicy.VOLATILE,
    )


@dataclass(frozen=True)
class _TelemetryFrame:
    stamp: float
    positions_rad: list[float]
    velocities_rad_s: list[float]


class T800ArmTeachController:
    """Shared hardware owner for T800 single-arm gravity-compensated drag and playback."""

    # [estimated] 0.5 s cosine ramp-in for gravity compensation at drag entry and release-ramp
    # entry so torque never jumps abruptly under the operator's hand (matches motion_recorder).
    _RAMP_SEC = 0.5
    # [estimated] Post-playback settle hold (20 ticks at 100 Hz) before measuring end_error_deg
    # and starting smooth weight release.
    _END_SETTLE_SEC = 0.2
    # [estimated] Extended settle before checking approach arrival so low-stiffness (kp=15)
    # T800 shoulder/elbow yaw joints finish settling against planetary-gear stiction.
    _APPROACH_SETTLE_SEC = 0.4
    # [measured] Shanghai 008 T800 straight-down mechanical elbow stops sit at +15.87 deg
    # (2.57 deg above URDF soft limit +13.29 deg); clamp tiny mechanical-stop overshoots
    # during live capture back inside URDF soft limits and report clamped_joints explicitly.
    _MEASURED_CLAMP_TOL_DEG = 3.5
    # [estimated] Burst 5 zero-weight release frames (50 ms at 100 Hz) to guard against
    # single-packet UDP/CycloneDDS drop.
    _RELEASE_FRAMES = 5
    # [estimated] 10 Hz cache window for slow-changing StatePlugin health snapshots
    # (motion_state, battery, motor_health) inside 100 Hz control loops.
    _HEALTH_CACHE_TTL_SEC = 0.1
    # [estimated] Playback rate slew slope (2.0x/s -> 1x to 0x pause decelerates in 0.5 s).
    _RATE_SLEW_PER_SEC = 2.0

    def __init__(
        self,
        config: dict,
        ros2,
        state,
        *,
        model: T800ArmGravityModel | None = None,
        store: TeachStore | None = None,
        acp_notify: Callable[[str, str, dict, str], bool] | None = None,
        clock: Callable[[], float] | None = None,
        sleeper: Callable[[float], None] | None = None,
    ):
        self._config = config
        self._ros2 = ros2
        self._state = state
        self._model = model or T800ArmGravityModel()
        plugins_cfg = config.get("plugins", {})
        teach_cfg = dict(plugins_cfg.get("arm_teach", {}))

        raw_default_dry_run = teach_cfg.get("dry_run", True)
        if not isinstance(raw_default_dry_run, bool):
            raise TypeError("arm_teach.dry_run must be boolean")
        self._dry_run_by_owner: dict[str, bool] = {}
        for owner_name in ("point2point_teach", "trajectory_teach"):
            owner_cfg = plugins_cfg.get(owner_name, {}) or {}
            owner_dry_run = owner_cfg.get("dry_run", raw_default_dry_run)
            if not isinstance(owner_dry_run, bool):
                raise TypeError(f"{owner_name}.dry_run must be boolean")
            self._dry_run_by_owner[owner_name] = owner_dry_run

        db_path = os.environ.get("T800_TEACH_DB") or teach_cfg.get("db_path") or DEFAULT_TEACH_DB
        self.store = store or TeachStore(db_path)
        self._acp_notify = acp_notify or _default_acp_notify
        self._clock = clock or time.monotonic
        self._custom_sleeper = sleeper

        self._gravity_scale = _finite_number(
            teach_cfg.get("gravity_scale", DEFAULT_GRAVITY_SCALE),
            "arm_teach.gravity_scale",
            minimum=0.0,
            maximum=1.2,
        )
        self._record_hz = _finite_number(
            teach_cfg.get("record_hz", DEFAULT_RECORD_HZ),
            "arm_teach.record_hz",
            minimum=10.0,
            maximum=200.0,
        )
        self._control_rate_hz = _finite_number(
            teach_cfg.get("control_rate_hz", DEFAULT_CONTROL_RATE_HZ),
            "arm_teach.control_rate_hz",
            minimum=50.0,
            maximum=200.0,
        )
        self._return_speed_pct = _finite_number(
            teach_cfg.get("return_speed_pct", DEFAULT_RETURN_SPEED_PCT),
            "arm_teach.return_speed_pct",
            minimum=1.0,
            maximum=100.0,
        )
        self._entry_blend_sec = _finite_number(
            teach_cfg.get("entry_blend_sec", DEFAULT_ENTRY_BLEND_SEC),
            "arm_teach.entry_blend_sec",
            minimum=0.0,
            maximum=2.0,
        )
        self._release_ramp_sec = _finite_number(
            teach_cfg.get("release_ramp_sec", DEFAULT_RELEASE_RAMP_SEC),
            "arm_teach.release_ramp_sec",
            minimum=0.0,
            maximum=3.0,
        )
        self._approach_tolerance_deg = _finite_number(
            teach_cfg.get("approach_tolerance_deg", DEFAULT_APPROACH_TOLERANCE_DEG),
            "arm_teach.approach_tolerance_deg",
            minimum=0.2,
            maximum=15.0,
        )
        self._max_tracking_error_deg = _finite_number(
            teach_cfg.get("max_tracking_error_deg", DEFAULT_MAX_TRACKING_ERROR_DEG),
            "arm_teach.max_tracking_error_deg",
            minimum=2.0,
            maximum=90.0,
        )
        self._max_drag_speed_rad_s = _finite_number(
            teach_cfg.get("max_drag_speed_rad_s", DEFAULT_MAX_DRAG_SPEED_RAD_S),
            "arm_teach.max_drag_speed_rad_s",
            minimum=0.2,
            maximum=10.0,
        )
        self._max_tilt_rad = _finite_number(
            teach_cfg.get("max_tilt_rad", DEFAULT_MAX_TILT_RAD),
            "arm_teach.max_tilt_rad",
            minimum=0.05,
            maximum=0.8,
        )
        self._soft_limit_margin_rad = _finite_number(
            teach_cfg.get("soft_limit_margin_rad", DEFAULT_SOFT_LIMIT_MARGIN_RAD),
            "arm_teach.soft_limit_margin_rad",
            minimum=0.0,
            maximum=0.5,
        )
        self._limit_margin_rad = _finite_number(
            teach_cfg.get("limit_margin_rad", DEFAULT_LIMIT_MARGIN_RAD),
            "arm_teach.limit_margin_rad",
            minimum=0.0,
            maximum=0.5,
        )
        self._feedback_timeout_sec = _finite_number(
            teach_cfg.get("feedback_timeout_sec", DEFAULT_FEEDBACK_TIMEOUT_SEC),
            "arm_teach.feedback_timeout_sec",
            minimum=0.05,
            maximum=2.0,
        )
        self._imu_timeout_sec = _finite_number(
            teach_cfg.get("imu_timeout_sec", DEFAULT_IMU_TIMEOUT_SEC),
            "arm_teach.imu_timeout_sec",
            minimum=0.05,
            maximum=2.0,
        )
        self._velocity_limits_deg_s = _positive_vector(
            teach_cfg.get("velocity_limits_deg_s", DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S),
            "arm_teach.velocity_limits_deg_s",
        )
        torso_vel_limit = _finite_number(
            teach_cfg.get("torso_velocity_limit_deg_s", DEFAULT_TORSO_VELOCITY_LIMIT_DEG_S),
            "arm_teach.torso_velocity_limit_deg_s",
            minimum=1.0,
            maximum=360.0,
        )
        head_vel_limits = _positive_vector(
            teach_cfg.get("head_velocity_limits_deg_s", DEFAULT_HEAD_VELOCITY_LIMIT_DEG_S),
            "arm_teach.head_velocity_limits_deg_s",
            count=2,
        )
        self._max_gravity_torque_nm = _positive_vector(
            teach_cfg.get("max_gravity_torque_nm", DEFAULT_MAX_GRAVITY_TORQUE_NM),
            "arm_teach.max_gravity_torque_nm",
        )
        torso_max_torque = _finite_number(
            teach_cfg.get("torso_max_gravity_torque_nm", DEFAULT_TORSO_MAX_GRAVITY_TORQUE_NM),
            "arm_teach.torso_max_gravity_torque_nm",
            minimum=0.1,
            maximum=50.0,
        )
        head_max_torque = _positive_vector(
            teach_cfg.get("head_max_gravity_torque_nm", DEFAULT_HEAD_MAX_GRAVITY_TORQUE_NM),
            "arm_teach.head_max_gravity_torque_nm",
            count=2,
        )
        left_kp = _positive_vector(
            teach_cfg.get("left_playback_stiffness", DEFAULT_PLAYBACK_STIFFNESS["left"]),
            "arm_teach.left_playback_stiffness",
        )
        right_kp = _positive_vector(
            teach_cfg.get("right_playback_stiffness", DEFAULT_PLAYBACK_STIFFNESS["right"]),
            "arm_teach.right_playback_stiffness",
        )
        torso_kp = _finite_number(
            teach_cfg.get("torso_playback_stiffness", DEFAULT_TORSO_PLAYBACK_STIFFNESS),
            "arm_teach.torso_playback_stiffness",
            minimum=1.0,
            maximum=500.0,
        )
        head_kp = _positive_vector(
            teach_cfg.get("head_playback_stiffness", DEFAULT_HEAD_PLAYBACK_STIFFNESS),
            "arm_teach.head_playback_stiffness",
            count=2,
        )
        arm_kd = _positive_vector(
            teach_cfg.get("playback_damping", DEFAULT_PLAYBACK_DAMPING),
            "arm_teach.playback_damping",
        )
        torso_kd = _finite_number(
            teach_cfg.get("torso_playback_damping", DEFAULT_TORSO_PLAYBACK_DAMPING),
            "arm_teach.torso_playback_damping",
            minimum=0.1,
            maximum=50.0,
        )
        head_kd = _positive_vector(
            teach_cfg.get("head_playback_damping", DEFAULT_HEAD_PLAYBACK_DAMPING),
            "arm_teach.head_playback_damping",
            count=2,
        )
        arm_drag_kd = _positive_vector(
            teach_cfg.get("drag_damping", DEFAULT_DRAG_DAMPING),
            "arm_teach.drag_damping",
        )
        torso_drag_kd = _finite_number(
            teach_cfg.get("torso_drag_damping", DEFAULT_TORSO_DRAG_DAMPING),
            "arm_teach.torso_drag_damping",
            minimum=0.1,
            maximum=50.0,
        )
        head_drag_kd = _positive_vector(
            teach_cfg.get("head_drag_damping", DEFAULT_HEAD_DRAG_DAMPING),
            "arm_teach.head_drag_damping",
            count=2,
        )

        self._velocity_limits_by_group = {
            group: compose_group_vector(
                group,
                left=self._velocity_limits_deg_s,
                right=self._velocity_limits_deg_s,
                torso=torso_vel_limit,
                head=head_vel_limits,
            )
            for group in TEACH_GROUPS
        }
        self._max_gravity_torque_by_group = {
            group: compose_group_vector(
                group,
                left=self._max_gravity_torque_nm,
                right=self._max_gravity_torque_nm,
                torso=torso_max_torque,
                head=head_max_torque,
            )
            for group in TEACH_GROUPS
        }
        self._playback_stiffness = {
            group: compose_group_vector(
                group,
                left=left_kp,
                right=right_kp,
                torso=torso_kp,
                head=head_kp,
            )
            for group in TEACH_GROUPS
        }
        self._playback_damping_by_group = {
            group: compose_group_vector(
                group,
                left=arm_kd,
                right=arm_kd,
                torso=torso_kd,
                head=head_kd,
            )
            for group in TEACH_GROUPS
        }
        self._drag_damping_by_group = {
            group: compose_group_vector(
                group,
                left=arm_drag_kd,
                right=arm_drag_kd,
                torso=torso_drag_kd,
                head=head_drag_kd,
            )
            for group in TEACH_GROUPS
        }
        # Validate limit margins early against URDF for every supported group.
        for group in TEACH_GROUPS:
            self._model.limits_deg(group, margin_rad=self._limit_margin_rad)

        self._admission_lock = threading.Lock()
        self._lock = threading.RLock()
        self._telemetry_lock = threading.Lock()
        self._interrupt_group = None
        self._joint_plan = None
        self._head_owned_by: str | None = None

        self._node = None
        self._override_pub = None
        self._override_msg_type = None
        self._started = False
        self._started_owners: set[str] = set()

        self._latest_joints: _TelemetryFrame | None = None
        self._latest_imu: tuple[float, float, float] | None = None  # (stamp, roll, pitch)
        self._health_cache_stamp: float | None = None
        self._health_cache_side: str | None = None

        self._owner: str | None = None
        self._active_operation: str | None = None
        self._worker: threading.Thread | None = None
        self._cancel = threading.Event()
        self._hard_stop = threading.Event()
        self._graceful_stop = False
        self._save_recording = False
        self._release_failed = False
        self._acp_already_sent = False
        self._active_side: str | None = None
        self._last_release_side: str = "right"

        # Pause/resume state owned by trajectory_teach
        self._pause_requested = False
        self._paused = False
        self._pause_event = threading.Event()
        self._pause_checkpoint: dict | None = None
        self._resume_event = threading.Event()
        self._resume_payload: dict | None = None
        self._requested_rate = "1x"
        self._allowed_rates: tuple[str, ...] = ()

        self._status_by_owner: dict[str, dict] = {
            "point2point_teach": {"state": "idle"},
            "trajectory_teach": {"state": "idle"},
        }
        self._last_op_by_owner: dict[str, dict | None] = {
            "point2point_teach": None,
            "trajectory_teach": None,
        }

    @property
    def admission_lock(self) -> threading.Lock:
        return self._admission_lock

    def set_interrupt_group(self, group) -> None:
        self._interrupt_group = group

    def set_joint_plan(self, joint_plan) -> None:
        self._joint_plan = joint_plan

    def _release_head_owner(self) -> None:
        with self._lock:
            head_owner = self._head_owned_by
            self._head_owned_by = None
        if head_owner is not None and self._joint_plan is not None:
            release = getattr(self._joint_plan, "release_head", None)
            if callable(release):
                release(head_owner)

    def _teardown_ros_node(self) -> None:
        with self._lock:
            node = self._node
            self._node = None
            if self._ros2 is not None:
                self._override_pub = None
            self._started = False
        if node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_robot.remove_node(node)
            except (RuntimeError, ValueError, AttributeError) as exc:
                _LOGGER.debug("remove_node warning during arm_teach stop: %s", exc)
            try:
                node.destroy_node()
            except (RuntimeError, ValueError, AttributeError) as exc:
                _LOGGER.debug("destroy_node warning during arm_teach stop: %s", exc)

    def start(self, owner: str | None = None) -> None:
        with self._lock:
            if owner is not None:
                self._started_owners.add(owner)
            if self._started:
                return
            if self._ros2 is not None and self._node is None:
                from interface_protocol.msg import (
                    ImuInfo,
                    JointOverrideCommand,
                    JointState,
                )
                from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
                from rclpy.node import Node

                topics = self._config["topics"]
                self._node = Node("t800_arm_teach", context=self._ros2.ctx_robot)
                self._override_msg_type = JointOverrideCommand
                self._override_pub = self._node.create_publisher(
                    JointOverrideCommand,
                    topics["joint_override"],
                    _qos_reliable(),
                    callback_group=MutuallyExclusiveCallbackGroup(),
                )
                self._node.create_subscription(
                    JointState,
                    topics["joint_state"],
                    self._on_joint_state,
                    _qos_best_effort(),
                    callback_group=MutuallyExclusiveCallbackGroup(),
                )
                self._node.create_subscription(
                    ImuInfo,
                    topics["imu"],
                    self._on_imu,
                    _qos_best_effort(),
                    callback_group=MutuallyExclusiveCallbackGroup(),
                )
                self._ros2.executor_robot.add_node(self._node)
            self._started = True

    def dry_run(self, owner: str) -> bool:
        with self._lock:
            return bool(self._dry_run_by_owner.get(owner, True))

    def configure(self, owner: str, args: dict) -> dict:
        if "dry_run" in args and args["dry_run"] is not None:
            new_dry_run = args["dry_run"]
            if not isinstance(new_dry_run, bool):
                return _error_reply("invalid_argument", "dry_run 必须是布尔值")
            if not new_dry_run:
                with self._lock:
                    was_dry_run = bool(self._dry_run_by_owner.get(owner, True))
                if was_dry_run and args.get("confirm") is not True:
                    return _error_reply(
                        "confirm_required",
                        f"解除 {owner} 安全空跑模式 (dry_run=false) 需要显式确认 confirm=true",
                        dry_run=True,
                    )
            else:
                halt_res = self.stop_session(owner)
                if halt_res.get("state") == "stopping":
                    return _error_reply("busy", "示教会话仍在停止中，暂无法切换安全空跑模式", **halt_res)
                if halt_res.get("release_failed"):
                    return _error_reply(
                        "override_release_failed",
                        "切换 dry_run 时覆盖释放失败，请调用 stop_motion 确认释放后重试",
                        release_failed=True,
                    )
            with self._lock:
                self._dry_run_by_owner[owner] = new_dry_run
        with self._lock:
            cur_dry_run = bool(self._dry_run_by_owner.get(owner, True))
            started = self._started
        return {"state": "ready" if started else "idle", "dry_run": cur_dry_run}

    def can_halt(self, owner: str) -> bool:
        """Return whether `owner` currently owns hardware or must clear a sticky release failure."""
        with self._lock:
            return self._owner == owner or self._release_failed

    def stop_session(self, owner: str) -> dict:
        """Halt any active session for `owner` without tearing down the shared ROS node.

        Runtime MCP ``stop`` actions (such as Agent Core stop-project teardown) must keep
        the shared node attached so ``MultiThreadedExecutor`` never races against
        ``destroy_node()`` and telemetry remains live for subsequent canvas actions.
        """
        halt_res: dict = {}
        if self.can_halt(owner):
            halt_res = self.halt()
        if halt_res.get("state") == "stopping":
            return dict(halt_res)
        if halt_res.get("release_failed"):
            return {"state": "idle", "release_failed": True}
        return {"state": "idle"}

    def stop(self, owner: str | None = None) -> dict:
        if owner is None:
            res = self.halt()
            with self._lock:
                self._started_owners.clear()
                worker_alive = self._worker is not None and self._worker.is_alive()
            if not worker_alive:
                self._teardown_ros_node()
            if res.get("state") == "stopping":
                return dict(res)
            return {"state": "idle", "release_failed": True} if res.get("release_failed") else {"state": "idle"}

        with self._lock:
            should_halt = self._owner == owner
        halt_res: dict = {}
        if should_halt:
            halt_res = self.halt()
        with self._lock:
            self._started_owners.discard(owner)
            any_running = (self._worker is not None and self._worker.is_alive()) or self._paused
            should_teardown = not self._started_owners and not any_running
        if should_teardown:
            self._teardown_ros_node()
        if halt_res.get("state") == "stopping":
            return dict(halt_res)
        if halt_res.get("release_failed"):
            return {"state": "idle", "release_failed": True}
        return {"state": "idle"}

    def halt(self) -> dict:
        """Immediately cancel any active drag, playback, or paused hold and release override."""
        with self._lock:
            worker = self._worker
            owner = self._owner
            side = self._active_side or self._last_release_side
            had_session = worker is not None or self._paused
            self._graceful_stop = False
            self._save_recording = False
            self._pause_requested = False
            self._hard_stop.set()
            self._cancel.set()
            self._resume_event.set()
            self._pause_event.set()
            self._invalidate_health_cache()
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=3.0)
        with self._lock:
            still_running = self._worker is not None and self._worker.is_alive()
            if still_running:
                return {"state": "stopping", "owner": owner}
            if self._paused:
                self._paused = False
                self._pause_checkpoint = None
                self._allowed_rates = ()
                self._owner = None
                self._active_operation = None
                self._active_side = None
                if owner:
                    self._status_by_owner[owner] = {"state": "cancelled", "operation": owner}
                    self._last_op_by_owner[owner] = dict(self._status_by_owner[owner])
        self._release_head_owner()
        release_ok = True
        if had_session or self._release_failed:
            release_ok = self._publish_release(side)
        return {
            "state": "idle" if release_ok and not had_session else ("stopped" if release_ok else "error"),
            "owner": owner,
            "release_failed": not release_ok,
        }

    def motion_active(self, owner: str) -> bool:
        with self._lock:
            if self._release_failed and self._owner in (None, owner):
                return True
            if self._owner != owner:
                return False
            return (
                (self._worker is not None and self._worker.is_alive())
                or self._paused
            )

    def _on_joint_state(self, msg) -> None:
        frame = _TelemetryFrame(
            stamp=self._clock(),
            positions_rad=[float(v) for v in msg.position],
            velocities_rad_s=[float(v) for v in msg.velocity],
        )
        with self._telemetry_lock:
            self._latest_joints = frame

    def _on_imu(self, msg) -> None:
        imu = (self._clock(), float(msg.rpy.x), float(msg.rpy.y))
        with self._telemetry_lock:
            self._latest_imu = imu

    def _wait_step(self, delay: float) -> bool:
        if delay <= 0.0:
            return self._cancel.is_set()
        if self._custom_sleeper is not None:
            self._custom_sleeper(delay)
            return self._cancel.is_set()
        return self._cancel.wait(delay)

    # ── Telemetry & Safety Gates ──────────────────────────────────────────────

    def _snapshot_arm(self, side: str) -> dict:
        side = validate_side(side)
        with self._telemetry_lock:
            frame = self._latest_joints
        if frame is None:
            raise RuntimeError("尚未收到关节状态反馈")
        age = self._clock() - frame.stamp
        if age > self._feedback_timeout_sec:
            raise RuntimeError(f"关节状态反馈已过期 ({age:.3f}s)")
        indices = TEACH_INDICES[side]
        if len(frame.positions_rad) <= max(indices):
            raise RuntimeError("关节状态维度不足")
        group_rad = [frame.positions_rad[i] for i in indices]
        if not all(math.isfinite(v) for v in group_rad):
            raise RuntimeError("关节角存在非有限值")
        lows_deg, highs_deg = self._model.limits_deg(side, margin_rad=self._limit_margin_rad)
        return {
            "side": side,
            "joints_deg": [math.degrees(v) for v in group_rad],
            "min_deg": lows_deg,
            "max_deg": highs_deg,
        }

    def _clamp_measured_to_soft_limits(self, side: str, angles_deg: Sequence[float]) -> tuple[list[float], list[dict]]:
        lows_deg, highs_deg = self._model.limits_deg(side, margin_rad=self._limit_margin_rad)
        names = TEACH_JOINT_NAMES[side]
        tol = self._MEASURED_CLAMP_TOL_DEG
        out: list[float] = []
        clamped: list[dict] = []
        for name, val, lo, hi in zip(names, angles_deg, lows_deg, highs_deg):
            raw = float(val)
            q = raw
            if lo - tol <= raw < lo:
                q = lo
            elif hi < raw <= hi + tol:
                q = hi
            if q != raw:
                clamped.append(
                    {
                        "joint": name,
                        "measured_deg": round(raw, 3),
                        "clamped_deg": round(q, 3),
                    }
                )
            out.append(q)
        return out, clamped

    @staticmethod
    def _format_limit_violations(side: str, margins_deg: Sequence[float]) -> str:
        names = TEACH_JOINT_NAMES[side]
        bad = [
            f"{name} 超限 {abs(margin):.2f}°"
            for name, margin in zip(names, margins_deg)
            if margin < 0.0
        ]
        if not bad:
            return ""
        shown = "、".join(bad[:3])
        if len(bad) > 3:
            shown += f" 等 {len(bad)} 个关节"
        return f"（{shown}）"

    def _read_control_feedback(self, side: str) -> tuple[list[float], list[float], float, float, float]:
        with self._telemetry_lock:
            frame = self._latest_joints
            imu = self._latest_imu
        now = self._clock()
        if frame is None:
            raise RuntimeError("尚未收到关节状态反馈")
        if now - frame.stamp > self._feedback_timeout_sec:
            raise RuntimeError("关节状态反馈更新中断")
        indices = TEACH_INDICES[side]
        if len(frame.positions_rad) <= max(*indices, TORSO_JOINT_INDEX) or len(frame.velocities_rad_s) <= max(indices):
            raise RuntimeError("关节反馈维度不足")
        q_group = [frame.positions_rad[i] for i in indices]
        dq_group = [frame.velocities_rad_s[i] for i in indices]
        torso_yaw = frame.positions_rad[TORSO_JOINT_INDEX]
        if not all(math.isfinite(v) for v in (*q_group, *dq_group, torso_yaw)):
            raise RuntimeError("关节反馈包含非有限值")
        roll: float | None = None
        pitch: float | None = None
        if imu is not None and now - imu[0] <= self._imu_timeout_sec:
            roll, pitch = imu[1], imu[2]
        elif self._state is not None and hasattr(self._state, "dispatch"):
            imu_snap = self._state.dispatch("imu", {})
            rpy = imu_snap.get("rpy_rad") if isinstance(imu_snap, dict) else None
            if (
                isinstance(imu_snap, dict)
                and not imu_snap.get("stale", True)
                and isinstance(rpy, (list, tuple))
                and len(rpy) >= 2
            ):
                roll, pitch = float(rpy[0]), float(rpy[1])
        if roll is None or pitch is None:
            raise RuntimeError("尚未收到机身 IMU 反馈" if imu is None else "机身 IMU 反馈更新中断")
        if not (math.isfinite(roll) and math.isfinite(pitch)):
            raise RuntimeError("IMU 倾角包含非有限值")
        if max(abs(roll), abs(pitch)) >= self._max_tilt_rad:
            raise RuntimeError(f"机身倾角过大 (roll={roll:.3f}, pitch={pitch:.3f} rad)")
        return q_group, dq_group, torso_yaw, roll, pitch

    def _invalidate_health_cache(self) -> None:
        with self._telemetry_lock:
            self._health_cache_stamp = None
            self._health_cache_side = None

    def _check_ready(
        self,
        side: str,
        *,
        force_state_check: bool = False,
    ) -> tuple[list[float], list[float], float, float, float]:
        if self._release_failed:
            raise RuntimeError("上次覆盖释放失败，请先调用 stop_motion 确认释放后再试")
        if not self._started:
            raise RuntimeError("示教卡片尚未启动，请先调用 start")
        if self._override_pub is None:
            raise RuntimeError("关节覆盖发布器未初始化")
        if self._state is not None:
            now = self._clock()
            with self._telemetry_lock:
                cache_valid = (
                    not force_state_check
                    and self._health_cache_side == side
                    and self._health_cache_stamp is not None
                    and 0.0 <= now - self._health_cache_stamp < self._HEALTH_CACHE_TTL_SEC
                )
            if not cache_valid:
                try:
                    motion, _available = self._state.current_motion()
                    if motion != "lower_body_balance":
                        raise RuntimeError(f"需要处于 lower_body_balance 模式（当前: {motion or 'unknown'}）")
                    if hasattr(self._state, "dispatch"):
                        motion_snap = self._state.dispatch("motion_state", {})
                        if motion_snap.get("stale", True):
                            raise RuntimeError("运动状态反馈不可用或已过期")
                        # Best-effort battery health check: T800 /hardware/power_info pauses for 20-30 s
                        # during lower_body_balance, so stale BMS frames are tolerated while any fresh
                        # fault or disabled power state immediately fails closed.
                        battery = self._state.dispatch("battery", {})
                        if not battery.get("stale", True) and (
                            not battery.get("enabled") or int(battery.get("error_code", 0) or 0) != 0
                        ):
                            raise RuntimeError(f"电源未使能或存在错误码 {battery.get('error_code')}")
                        motor = self._state.dispatch("motor_health", {})
                        if motor.get("stale", True):
                            raise RuntimeError("电机健康反馈不可用或已过期")
                        offline = motor.get("offline", [])
                        enabled = motor.get("enabled", [])
                        error_code = motor.get("error_code", [])
                        for idx in TEACH_INDICES[side]:
                            if idx >= len(offline) or idx >= len(enabled) or idx >= len(error_code):
                                raise RuntimeError("电机健康反馈维度不足")
                            if offline[idx] or not enabled[idx] or int(error_code[idx]) != 0:
                                raise RuntimeError(f"关节 J{idx} 电机离线、未使能或故障")
                    with self._telemetry_lock:
                        self._health_cache_stamp = now
                        self._health_cache_side = side
                except Exception:
                    self._invalidate_health_cache()
                    raise
        return self._read_control_feedback(side)

    def _publish_override(
        self,
        side: str,
        *,
        weight: float,
        position_rad: Sequence[float],
        velocity_rad_s: Sequence[float],
        stiffness: Sequence[float],
        damping: Sequence[float],
        feed_forward_torque: Sequence[float],
    ) -> None:
        if self._override_pub is None:
            raise RuntimeError("关节覆盖发布器未初始化")
        if float(weight) > 0.0:
            with self._lock:
                active_owner = self._owner
                if active_owner is not None and self._dry_run_by_owner.get(active_owner, True):
                    raise RuntimeError(f"{active_owner} 处于安全空跑模式 (dry_run=true)，禁止下发非零关节覆盖")
        indices = TEACH_INDICES[side]
        dof = len(indices)
        self._last_release_side = side
        msg = self._override_msg_type() if self._override_msg_type is not None else _SimpleOverrideMsg()
        if self._node is not None:
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.header.frame_id = ""
        msg.weight = float(weight)
        msg.joint_indices = list(indices)
        msg.position = [float(v) for v in position_rad]
        msg.velocity = [float(v) for v in velocity_rad_s]
        msg.feed_forward_torque = [float(v) for v in feed_forward_torque]
        msg.torque = [0.0] * dof
        msg.stiffness = [float(v) for v in stiffness]
        msg.damping = [float(v) for v in damping]
        self._override_pub.publish(msg)

    def _publish_release(self, side: str) -> bool:
        if self._override_pub is None:
            return True
        self._last_release_side = side
        zeros = [0.0] * group_dof(side)
        try:
            for _ in range(self._RELEASE_FRAMES):
                self._publish_override(
                    side,
                    weight=0.0,
                    position_rad=zeros,
                    velocity_rad_s=zeros,
                    stiffness=zeros,
                    damping=zeros,
                    feed_forward_torque=zeros,
                )
            with self._lock:
                self._release_failed = False
            return True
        except Exception:  # noqa: BLE001 — safety release must mark sticky failure on any transport fault
            with self._lock:
                self._release_failed = True
            return False

    # ── Status & Inspection ───────────────────────────────────────────────────

    def status(self, owner: str) -> dict:
        with self._lock:
            cur_dry_run = bool(self._dry_run_by_owner.get(owner, True))
            active_here = self._owner == owner and (
                (self._worker is not None and self._worker.is_alive()) or self._paused
            )
            if active_here:
                return {"dry_run": cur_dry_run, **self._status_by_owner[owner]}
            out = {"state": "idle", "dry_run": cur_dry_run, "release_failed": self._release_failed}
            if self._last_op_by_owner.get(owner):
                out["last_operation"] = dict(self._last_op_by_owner[owner])
            return out

    def check_interrupt_blockers(self, *, exclude: tuple[str, ...] = ()) -> list[str]:
        if self._interrupt_group is None:
            return []
        return list(self._interrupt_group.blocking_outputs(exclude=exclude))

    # ── Worker Launch & Lifecycle ─────────────────────────────────────────────

    def _launch(
        self,
        owner: str,
        operation: str,
        side: str,
        runner,
        *,
        async_action: bool,
        meta: dict | None = None,
    ) -> dict:
        blockers = self.check_interrupt_blockers(exclude=(owner,))
        if blockers:
            return _error_reply(
                "motion_busy",
                f"其他运动或示教输出正在占用设备: {', '.join(blockers)}",
                blocking_outputs=blockers,
            )
        ready_ev = threading.Event()
        start_error: Exception | None = None
        with self._lock:
            if self._dry_run_by_owner.get(owner, True):
                return _error_reply(
                    "dry_run_active",
                    f"{owner} 当前处于安全空跑模式 (dry_run=true)，未下发关节控制指令；"
                    "请先通过卡片配置或 config 动作设置 dry_run=false 后再执行",
                    dry_run=True,
                )
            if self._release_failed:
                return _error_reply("override_release_failed", "上次覆盖释放失败，请先调用 stop_motion 确认释放后再试")
            if self._worker is not None and self._worker.is_alive():
                return _error_reply("busy", "已有示教会话，请先结束录制、拖动或回放")
            if self._paused:
                return _error_reply("busy", "当前存在已暂停的回放，请先 resume 或 stop_motion")
            try:
                self._check_ready(side, force_state_check=True)
            except (RuntimeError, ValueError, TypeError) as exc:
                return _error_reply("not_ready", str(exc))

            if group_includes_head(side) and self._joint_plan is not None:
                acquire = getattr(self._joint_plan, "acquire_head", None)
                if callable(acquire):
                    busy = acquire(owner)
                    if busy is not None:
                        head_owner = busy.get("owner") or busy.get("error") or "head"
                        return _error_reply("head_busy", f"头部正被其他模块占用: {head_owner}")
                    self._head_owned_by = owner

            self._owner = owner
            self._active_operation = operation
            self._active_side = side
            self._cancel = threading.Event()
            self._hard_stop = threading.Event()
            self._graceful_stop = False
            self._save_recording = False
            self._acp_already_sent = False
            self._pause_requested = False
            self._paused = False
            self._pause_event = threading.Event()
            self._pause_checkpoint = None
            self._resume_event = threading.Event()
            self._resume_payload = None

            action_id = f"t800_{owner}_{uuid4().hex[:12]}" if async_action else None
            base_status = {"state": "starting", "operation": operation, "side": side, **(meta or {})}
            if action_id is not None:
                base_status["action_id"] = action_id
            self._status_by_owner[owner] = dict(base_status)

            def report(state: str, **fields) -> None:
                with self._lock:
                    if state != self._status_by_owner[owner].get("state"):
                        self._status_by_owner[owner].pop("waypoint", None)
                        self._status_by_owner[owner].pop("waypoint_index", None)
                    self._status_by_owner[owner].update(state=state, **fields)
                ready_ev.set()

            def target() -> None:
                final: dict
                try:
                    final = runner(report, action_id)
                except Exception as exc:  # noqa: BLE001 — worker boundary must clean up session and notify ACP
                    final = {
                        "state": "error",
                        "code": "execution_error",
                        "error": str(exc) or type(exc).__name__,
                    }
                with self._lock:
                    if (
                        self._release_failed
                        and final.get("state") == "error"
                        and final.get("code") == "execution_error"
                    ):
                        final["code"] = "override_release_failed"
                    self._status_by_owner[owner].update(final)
                    acp_already_sent = self._acp_already_sent
                    self._acp_already_sent = False
                    final_snapshot = dict(self._status_by_owner[owner])
                    self._last_op_by_owner[owner] = final_snapshot
                    self._worker = None
                    self._paused = False
                    self._pause_checkpoint = None
                    self._allowed_rates = ()
                    self._owner = None
                    self._active_operation = None
                    self._active_side = None
                    self._invalidate_health_cache()
                self._release_head_owner()
                self._pause_event.set()
                ready_ev.set()
                notify_id = final_snapshot.get("action_id") or action_id
                if notify_id is not None and not acp_already_sent:
                    acp_status = final_snapshot.get("state", "error")
                    if acp_status not in ("completed", "cancelled", "error"):
                        acp_status = "error" if "error" in final_snapshot else "completed"
                    self._acp_notify(notify_id, acp_status, final_snapshot, owner)

            thread = threading.Thread(
                target=target,
                daemon=True,
                name=f"t800-{owner}-{operation}",
            )
            self._worker = thread
            try:
                thread.start()
            except Exception as exc:  # noqa: BLE001 — target() never runs, so undo what it would clean up
                self._worker = None
                self._owner = None
                self._active_operation = None
                self._active_side = None
                self._invalidate_health_cache()
                self._status_by_owner[owner].update(state="error", code="start_failed", error=str(exc))
                start_error = exc

        if start_error is not None:
            # The head was acquired above; release it outside our lock, as target() does.
            self._release_head_owner()
            return _error_reply("start_failed", f"示教线程启动失败: {start_error}")

        if async_action:
            return dict(base_status)
        if not ready_ev.wait(timeout=3.0):
            self.halt()
            return _error_reply("start_timeout", "开启示教会话超时")
        with self._lock:
            return dict(self._status_by_owner[owner])

    def _finish_drag(self, owner: str, expected_op: str, *, save: bool) -> dict:
        with self._lock:
            worker = self._worker
            status = self._status_by_owner[owner]
            if self._owner != owner or worker is None or not worker.is_alive():
                if self._release_failed:
                    return _error_reply(
                        "override_release_failed",
                        "拖动已停止但覆盖释放失败，请调用 stop_motion 确认释放",
                    )
                return {"state": "idle", "message": "本卡当前没有活动示教会话"}
            if status.get("operation") != expected_op:
                return _error_reply("invalid_operation", "当前操作类型不匹配，请使用 stop_motion")
            self._graceful_stop = True
            self._save_recording = save
            self._cancel.set()
        worker.join(timeout=5.0)
        with self._lock:
            if worker.is_alive():
                return _error_reply("stop_timeout", "停止请求尚未确认，请使用 stop_motion 或检查本体")
            return dict(self._last_op_by_owner[owner] or self._status_by_owner[owner])

    # ── Drag & Record Implementation ──────────────────────────────────────────

    def _run_drag(self, side: str, report, *, name: str | None = None, record: bool = False) -> dict:
        dof = group_dof(side)
        period = 1.0 / self._control_rate_hz
        sample_period = 1.0 / self._record_hz
        samples: list[tuple[float, list[float]]] = []
        aborted_reason: str | None = None
        last_sample_t = -sample_period
        smooth_released = False

        def step_drag(q_group: list[float], torso_yaw: float, roll: float, pitch: float, scale: float) -> None:
            ff, _soft, _clamped = self._model.drag_feedforward(
                side,
                q_group,
                torso_yaw,
                roll,
                pitch,
                scale=scale,
                max_torque_nm=self._max_gravity_torque_by_group[side],
                soft_limit_margin_rad=self._soft_limit_margin_rad,
            )
            self._publish_override(
                side,
                weight=1.0,
                position_rad=q_group,
                velocity_rad_s=[0.0] * dof,
                stiffness=[0.0] * dof,
                damping=self._drag_damping_by_group[side],
                feed_forward_torque=ff,
            )

        def run_loop(append_cb=None) -> dict:
            nonlocal last_sample_t, aborted_reason, smooth_released
            t0 = self._clock()
            next_tick = t0
            last_report = t0
            report("recording" if record else "dragging", **({"name": name, "samples": 0, "elapsed_s": 0.0} if record else {}))
            try:
                while not self._cancel.is_set():
                    q_arm, dq_arm, torso_yaw, roll, pitch = self._check_ready(side)
                    if max(abs(v) for v in dq_arm) > self._max_drag_speed_rad_s:
                        raise RuntimeError("拖动角速度过快，已触发保护释放")
                    now = self._clock()
                    elapsed = now - t0
                    if record and elapsed >= MAX_RECORD_S:
                        raise TimeoutError("录制超过 5 分钟，已结束拖动，请分段录制")

                    scale = self._gravity_scale * min(1.0, elapsed / self._RAMP_SEC) if self._RAMP_SEC > 0 else self._gravity_scale
                    step_drag(q_arm, torso_yaw, roll, pitch, scale)

                    if record and append_cb is not None and elapsed - last_sample_t >= sample_period - 1e-6:
                        q_deg = [math.degrees(v) for v in q_arm]
                        append_cb(now, q_deg)
                        samples.append((now, q_deg))
                        last_sample_t = elapsed
                    if record and samples and now - last_report >= 0.25:
                        report("recording", name=name, samples=len(samples), elapsed_s=round(elapsed, 2))
                        last_report = now

                    next_tick += period
                    sleep_for = next_tick - self._clock()
                    if sleep_for > 0.0:
                        if self._wait_step(sleep_for):
                            break
                    elif self._clock() - next_tick > 0.05:
                        next_tick = self._clock()

                if self._graceful_stop and self._RAMP_SEC > 0:
                    ramp_t0 = self._clock()
                    ramp_next = ramp_t0
                    while self._graceful_stop and not self._hard_stop.is_set():
                        dt = self._clock() - ramp_t0
                        if dt >= self._RAMP_SEC:
                            break
                        q_arm, dq_arm, torso_yaw, roll, pitch = self._check_ready(side)
                        if max(abs(v) for v in dq_arm) > self._max_drag_speed_rad_s:
                            break
                        scale = self._gravity_scale * max(0.0, 1.0 - dt / self._RAMP_SEC)
                        step_drag(q_arm, torso_yaw, roll, pitch, scale)
                        ramp_next += period
                        rem = ramp_next - self._clock()
                        if rem > 0.0:
                            if self._custom_sleeper is not None:
                                self._custom_sleeper(rem)
                            elif self._hard_stop.wait(rem):
                                break
            except Exception as exc:
                aborted_reason = str(exc) or type(exc).__name__
                raise
            finally:
                smooth_released = self._publish_release(side)

            if not record:
                return {"state": "drag_ended" if self._graceful_stop else "cancelled"}
            if not self._save_recording:
                return {"state": "cancelled", "name": name, "complete": False, "samples": len(samples)}
            kept: list[tuple[float, list[float]]] = []
            worst_clamped: dict[str, dict] = {}
            try:
                trimmed = trim_edges(samples)
            except ValueError as exc:
                return {"_empty_recording": str(exc)}
            for t, q in trimmed:
                clamped_q, clamped_items = self._clamp_measured_to_soft_limits(side, q)
                kept.append((t, clamped_q))
                for item in clamped_items:
                    jname = item["joint"]
                    overshoot = abs(item["measured_deg"] - item["clamped_deg"])
                    prev = worst_clamped.get(jname)
                    if prev is None or overshoot > abs(prev["measured_deg"] - prev["clamped_deg"]):
                        worst_clamped[jname] = item
            try:
                trace = Trajectory(kept, expected_dof=dof)
            except ValueError as exc:
                return {"_empty_recording": str(exc)}
            return {"_kept": kept, "_trace": trace, "_clamped": list(worst_clamped.values())}

        if not record:
            out = run_loop()
            if not smooth_released:
                return _error_reply("override_release_failed", "拖动退出释放覆盖失败，请调用 stop_motion 重试")
            return out

        assert name is not None
        try:
            with self.store.buffered_recording(side, name) as append:
                res = run_loop(append)
        except Exception as exc:  # noqa: BLE001 — interrupted recording boundary must persist partial frames
            reason = aborted_reason or str(exc) or type(exc).__name__
            self.store.mark_interrupted(side, name, reason)
            if not smooth_released:
                return _error_reply("override_release_failed", f"{reason}（且释放覆盖失败）", name=name, complete=False)
            return _error_reply("recording_failed", reason, name=name, complete=False, samples=len(samples))

        if not smooth_released:
            self.store.mark_interrupted(side, name, "释放覆盖失败")
            return _error_reply("override_release_failed", "释放覆盖失败，请调用 stop_motion 重试", name=name, complete=False)
        if res.get("state") == "cancelled":
            self.store.mark_interrupted(side, name, "操作已中止")
            return res
        if res.get("_empty_recording"):
            try:
                self.store.delete_trajectory(side, name)
            except ValueError:
                pass
            return _error_reply(
                "recording_failed",
                str(res["_empty_recording"]),
                name=name,
                complete=False,
                samples=len(samples),
            )
        kept = res["_kept"]
        trace = res["_trace"]
        clamped = res.get("_clamped") or []
        self.store.save_trajectory(side, name, kept, finish_recording=True)
        out = {"state": "saved", "name": name, **trace.summary()}
        if clamped:
            out["clamped_joints"] = clamped
        return out

    # ── Playback & Pause/Resume Implementation ────────────────────────────────

    def _publish_position_hold(self, side: str, q_cmd_deg: Sequence[float], qd_cmd_deg_s: Sequence[float], q_meas_rad: Sequence[float], torso_yaw: float, roll: float, pitch: float, weight: float = 1.0) -> float:
        q_meas_deg = [math.degrees(v) for v in q_meas_rad]
        err_deg = distance(q_meas_deg, q_cmd_deg)
        if err_deg > self._max_tracking_error_deg:
            raise RuntimeError(f"关节跟踪误差超过 {self._max_tracking_error_deg}° 安全阈值，已中止回放")
        q_cmd_rad = [math.radians(v) for v in q_cmd_deg]
        qd_cmd_rad_s = [math.radians(v) for v in qd_cmd_deg_s]
        lo_rad, hi_rad = self._model.limits_rad(side, margin_rad=0.0)
        for idx, val in enumerate(q_cmd_rad):
            if val < lo_rad[idx] - 1e-4 or val > hi_rad[idx] + 1e-4:
                raise RuntimeError(f"目标角越过关节硬限位 (axis={idx + 1})")
        ff = self._model.playback_feedforward(
            side,
            q_cmd_rad,
            torso_yaw,
            roll,
            pitch,
            scale=1.0,
            max_torque_nm=self._max_gravity_torque_by_group[side],
        )
        self._publish_override(
            side,
            weight=weight,
            position_rad=q_cmd_rad,
            velocity_rad_s=qd_cmd_rad_s,
            stiffness=self._playback_stiffness[side],
            damping=self._playback_damping_by_group[side],
            feed_forward_torque=ff,
        )
        return err_deg

    def _smooth_release_hold(self, side: str, end_pose_deg: Sequence[float]) -> bool:
        """Cosine-fade override weight 1.0 -> 0.0 on normal completion to avoid snap-back.

        T800 firmware scales the override stiffness/torque contribution by ``weight``, so
        fading ``weight`` from 1.0 to 0.0 smoothly hands joint effort back to the native
        ``lower_body_balance`` controller (verified snap-free on Shanghai 008 US1 playback).
        """
        ramp_sec = self._release_ramp_sec
        if ramp_sec <= 0.0:
            return not self._cancel.is_set()
        dof = group_dof(side)
        period = 1.0 / self._control_rate_hz
        q_hold_rad = [math.radians(v) for v in end_pose_deg]
        zeros = [0.0] * dof
        t0 = self._clock()
        next_tick = t0
        while not self._cancel.is_set():
            dt = self._clock() - t0
            if dt >= ramp_sec:
                return True
            q_meas, _dq, torso_yaw, roll, pitch = self._check_ready(side)
            u = min(1.0, max(0.0, dt / ramp_sec))
            w = 0.5 * (1.0 + math.cos(math.pi * u))
            ff = self._model.playback_feedforward(
                side,
                q_meas,
                torso_yaw,
                roll,
                pitch,
                scale=1.0,
                max_torque_nm=self._max_gravity_torque_by_group[side],
            )
            self._publish_override(
                side,
                weight=w,
                position_rad=q_hold_rad,
                velocity_rad_s=zeros,
                stiffness=self._playback_stiffness[side],
                damping=self._playback_damping_by_group[side],
                feed_forward_torque=ff,
            )
            next_tick += period
            sleep_for = next_tick - self._clock()
            if sleep_for > 0.0:
                rem = max(0.0, ramp_sec - (self._clock() - t0))
                if self._wait_step(min(sleep_for, rem)):
                    return False
            elif self._clock() - next_tick > 0.05:
                next_tick = self._clock()
        return False

    def _execute_waypoint_trajectory(
        self,
        side: str,
        traj,
        report,
        *,
        phase: str,
        extra_meta: dict | None = None,
        release_on_end: bool = True,
        settle_sec: float | None = None,
    ) -> dict:
        dof = group_dof(side)
        period = 1.0 / self._control_rate_hz
        t0 = self._clock()
        next_tick = t0
        last_report = t0
        report(phase, progress=0.0, **(extra_meta or {}))
        result: dict | None = None
        peak_err_deg = 0.0
        try:
            while not self._cancel.is_set():
                q_arm, _dq, torso_yaw, roll, pitch = self._check_ready(side)
                elapsed = self._clock() - t0
                t_eval = min(elapsed, traj.duration)
                q_cmd_deg, qd_cmd_deg_s = traj.sample(t_eval)
                tick_err = self._publish_position_hold(
                    side, q_cmd_deg, qd_cmd_deg_s, q_arm, torso_yaw, roll, pitch, weight=1.0
                )
                peak_err_deg = max(peak_err_deg, tick_err)
                if elapsed >= traj.duration:
                    break
                if self._clock() - last_report >= 0.25:
                    progress = min(1.0, elapsed / max(traj.duration, 1e-6))
                    report(phase, progress=round(progress, 3), **(extra_meta or {}))
                    last_report = self._clock()
                next_tick += period
                sleep_for = next_tick - self._clock()
                if sleep_for > 0.0:
                    if self._wait_step(sleep_for):
                        result = {"state": "cancelled"}
                        return result
                elif self._clock() - next_tick > 0.05:
                    next_tick = self._clock()
            if self._cancel.is_set():
                result = {"state": "cancelled"}
                return result

            # Short final settle hold, then check endpoint arrival.
            hold_sec = self._END_SETTLE_SEC if settle_sec is None else float(settle_sec)
            settle_end = self._clock() + hold_sec
            while not self._cancel.is_set() and self._clock() < settle_end:
                q_arm, _dq, torso_yaw, roll, pitch = self._check_ready(side)
                tick_err = self._publish_position_hold(
                    side, traj.end_deg, [0.0] * dof, q_arm, torso_yaw, roll, pitch, weight=1.0
                )
                peak_err_deg = max(peak_err_deg, tick_err)
                if self._wait_step(min(period, max(0.0, settle_end - self._clock()))):
                    result = {"state": "cancelled"}
                    return result
            if self._cancel.is_set():
                result = {"state": "cancelled"}
                return result
            q_arm, _dq, _torso, _roll, _pitch = self._check_ready(side)
            end_err_deg = distance([math.degrees(v) for v in q_arm], traj.end_deg)
            peak_err_deg = max(peak_err_deg, end_err_deg)
            if release_on_end and not self._smooth_release_hold(side, traj.end_deg):
                result = {"state": "cancelled"}
                return result
            result = {
                "state": "completed",
                "max_error_deg": round(peak_err_deg, 3),
                "end_error_deg": round(end_err_deg, 3),
            }
            return result
        finally:
            if release_on_end:
                release_ok = self._publish_release(side)
                if not release_ok and result is not None:
                    raise RuntimeError("回放结束释放覆盖失败")

    def _run_point2point_play(self, side: str, points: list[dict], speed_pct: float, blend_deg: float, report, action_id: str | None) -> dict:
        snapshot = self._snapshot_arm(side)
        checked = preview_points(snapshot, points)
        if not checked["within_limits"]:
            worst = [min(row["limit_margin_deg"][i] for row in checked["points"]) for i in range(group_dof(side))]
            detail = self._format_limit_violations(side, worst)
            raise ValueError(f"目标超出当前软限位{detail}，请预览并重新示教")
        start_deg, _ = self._clamp_measured_to_soft_limits(side, snapshot["joints_deg"])
        waypoints = [item["joints_deg"] for item in points]
        traj = build_waypoint_trajectory(
            start_deg,
            waypoints,
            self._velocity_limits_by_group[side],
            speed_pct=speed_pct,
            blend_deg=blend_deg,
        )
        res = self._execute_waypoint_trajectory(side, traj, report, phase="playing", release_on_end=True)
        if res["state"] == "completed":
            res["points"] = len(waypoints)
            res["duration_s"] = round(traj.duration, 3)
        if action_id is not None:
            res["action_id"] = action_id
        return res

    def _estimate_approach_duration_s(
        self,
        side: str,
        start_deg: Sequence[float],
        target_deg: Sequence[float],
        tol_deg: float,
    ) -> float:
        if distance(start_deg, target_deg) <= tol_deg:
            return 0.0
        approach_traj = build_waypoint_trajectory(
            start_deg,
            [target_deg],
            self._velocity_limits_by_group[side],
            speed_pct=self._return_speed_pct,
            blend_deg=0.0,
        )
        return float(approach_traj.duration) + self._APPROACH_SETTLE_SEC

    def _approach_start(self, side: str, trace: Trajectory, report, name: str) -> bool:
        snapshot = self._snapshot_arm(side)
        tol = trace.tolerance(max_tol_deg=self._approach_tolerance_deg)
        if distance(snapshot["joints_deg"], trace.angles[0]) <= tol:
            return not self._cancel.is_set()
        start_deg, _ = self._clamp_measured_to_soft_limits(side, snapshot["joints_deg"])
        approach_traj = build_waypoint_trajectory(
            start_deg,
            [trace.angles[0]],
            self._velocity_limits_by_group[side],
            speed_pct=self._return_speed_pct,
            blend_deg=0.0,
        )
        res = self._execute_waypoint_trajectory(
            side,
            approach_traj,
            report,
            phase="returning_to_start",
            extra_meta={"name": name},
            release_on_end=False,
            settle_sec=self._APPROACH_SETTLE_SEC,
        )
        if res["state"] != "completed":
            return False
        q_now = self._snapshot_arm(side)["joints_deg"]
        errs = [abs(a - b) for a, b in zip(q_now, trace.angles[0])]
        worst_idx = max(range(len(errs)), key=lambda i: errs[i])
        if errs[worst_idx] > tol:
            joint_name = TEACH_JOINT_NAMES[side][worst_idx]
            raise RuntimeError(
                f"实测关节尚未到达示教起点 ({joint_name} 偏差 {errs[worst_idx]:.2f}° > {tol:.2f}°)"
            )
        return not self._cancel.is_set()

    def _run_trajectory_play(
        self,
        side: str,
        name: str,
        trace: Trajectory,
        timing: str,
        rate: str,
        speed_pct: float,
        report,
        initial_action_id: str | None,
        *,
        simplified_path: list[list[float]] | None = None,
    ) -> dict:
        dof = group_dof(side)
        v_limits = self._velocity_limits_by_group[side]
        snapshot = self._snapshot_arm(side)
        preview = trace.preview(snapshot, v_limits, approach_max_tol_deg=self._approach_tolerance_deg)
        if not preview["within_limits"]:
            detail = self._format_limit_violations(side, preview["limit_margin_deg"])
            raise ValueError(f"轨迹超出所选部位当前软限位{detail}，请预览并重新示教")

        if timing == "path":
            entered_exec = False
            try:
                if not self._approach_start(side, trace, report, name):
                    self._publish_release(side)
                    return {"state": "cancelled", "name": name}
                simplified = list(simplified_path) if simplified_path is not None else trace.path()[1:]
                if not simplified:
                    self._publish_release(side)
                    return {"state": "completed", "name": name, "max_error_deg": 0.0, "end_error_deg": 0.0}
                start_now, _ = self._clamp_measured_to_soft_limits(side, self._snapshot_arm(side)["joints_deg"])
                path_traj = build_smooth_path_trajectory(
                    start_now,
                    simplified,
                    v_limits,
                    speed_pct=speed_pct,
                )
                entered_exec = True
                res = self._execute_waypoint_trajectory(
                    side, path_traj, report, phase="playing", extra_meta={"name": name}, release_on_end=True
                )
                res["name"] = name
                return res
            except Exception:
                if not entered_exec:
                    self._publish_release(side)
                raise

        allowed = trace.allowed_rates(v_limits)
        if rate not in allowed:
            peaks = preview["peak_speed_deg_s"]
            raise ValueError(
                f"按 {rate} 倍速回放超出关节示教速度上限 {list(v_limits)}°/s "
                f"(轨迹峰值 {peaks}°/s)"
            )
        with self._lock:
            self._requested_rate = rate
            self._allowed_rates = allowed
            self._pause_requested = False

        released = False
        exc_propagating = False
        active_action_id = initial_action_id
        try:
            if not self._approach_start(side, trace, report, name):
                return {"state": "cancelled", "name": name}

            position_s = 0.0
            speed_mult = RATES[rate]
            tolerance = trace.tolerance()
            period = 1.0 / self._control_rate_hz
            peak_err_deg = 0.0

            # Optionally blend out residual approach offset (up to _approach_tolerance_deg)
            # over _entry_blend_sec when enabled in config.yaml (defaults to 0.0 / disabled).
            if self._entry_blend_sec > 0.0:
                q_entry_start, _ = self._clamp_measured_to_soft_limits(side, self._snapshot_arm(side)["joints_deg"])
                entry_delta = [tgt - cur for cur, tgt in zip(q_entry_start, trace.angles[0])]
            else:
                q_entry_start = []
                entry_delta = []
            if max((abs(d) for d in entry_delta), default=0.0) > 0.1 and self._entry_blend_sec > 0.0:
                blend_t0 = self._clock()
                blend_next = blend_t0
                while not self._cancel.is_set():
                    q_arm, _dq, torso_yaw, roll, pitch = self._check_ready(side)
                    elapsed = self._clock() - blend_t0
                    u = min(1.0, max(0.0, elapsed / self._entry_blend_sec))
                    s = 0.5 * (1.0 - math.cos(math.pi * u))
                    ds_dt = (0.5 * math.pi / self._entry_blend_sec) * math.sin(math.pi * u) if u < 1.0 else 0.0
                    blend_pos = [q0 + s * d for q0, d in zip(q_entry_start, entry_delta)]
                    blend_vel = [ds_dt * d for d in entry_delta]
                    tick_err = self._publish_position_hold(
                        side, blend_pos, blend_vel, q_arm, torso_yaw, roll, pitch, weight=1.0
                    )
                    peak_err_deg = max(peak_err_deg, tick_err)
                    if u >= 1.0:
                        break
                    blend_next += period
                    sleep_for = blend_next - self._clock()
                    if sleep_for > 0.0:
                        if self._wait_step(sleep_for):
                            return {"state": "cancelled", "name": name}
                    elif self._clock() - blend_next > 0.05:
                        blend_next = self._clock()
                if self._cancel.is_set():
                    return {"state": "cancelled", "name": name}
                prev_t = self._clock()
                if self._wait_step(period):
                    return {"state": "cancelled", "name": name}
            else:
                prev_t = self._clock()
            next_tick = self._clock()
            last_report = next_tick

            while not self._cancel.is_set():
                q_arm, _dq, torso_yaw, roll, pitch = self._check_ready(side)
                now = self._clock()
                dt = min(max(0.0, now - prev_t), 0.1)
                prev_t = now

                with self._lock:
                    cur_rate = self._requested_rate
                    pausing = self._pause_requested
                goal_mult = 0.0 if pausing else RATES[cur_rate]
                step = self._RATE_SLEW_PER_SEC * max(dt, period)
                new_mult = min(speed_mult + step, max(speed_mult - step, goal_mult))
                advance = dt * (speed_mult + new_mult) / 2.0
                speed_mult = new_mult
                position_s = min(trace.duration, position_s + advance)

                target_deg = trace.at(position_s)
                raw_vel_deg_s = trace.vel_at(position_s)
                vel_deg_s = [v * speed_mult for v in raw_vel_deg_s]
                tick_err = self._publish_position_hold(
                    side, target_deg, vel_deg_s, q_arm, torso_yaw, roll, pitch, weight=1.0
                )
                peak_err_deg = max(peak_err_deg, tick_err)

                if pausing and speed_mult == 0.0:
                    # Enter active hover-hold pause state while keeping arm suspended.
                    pause_pose = list(target_deg)
                    checkpoint = {
                        "state": "paused",
                        "side": side,
                        "name": name,
                        "position_s": round(position_s, 4),
                        "rate": cur_rate,
                        "allowed_rates": list(allowed),
                        "action_id": active_action_id,
                    }
                    with self._lock:
                        self._paused = True
                        self._pause_checkpoint = dict(checkpoint)
                        self._status_by_owner["trajectory_teach"].update(checkpoint)
                        self._resume_event.clear()
                        self._resume_payload = None
                    self._pause_event.set()
                    if active_action_id is not None:
                        self._acp_notify(
                            active_action_id,
                            "cancelled",
                            {**checkpoint, "state": "cancelled", "reason": "paused"},
                            "trajectory_teach",
                        )
                        with self._lock:
                            self._acp_already_sent = True

                    # Hover hold loop until resume or cancel/halt.
                    hold_next = self._clock()
                    while not self._cancel.is_set() and not self._resume_event.is_set():
                        hq, _hdq, h_torso, h_roll, h_pitch = self._check_ready(side)
                        hold_err = self._publish_position_hold(
                            side, pause_pose, [0.0] * dof, hq, h_torso, h_roll, h_pitch, weight=1.0
                        )
                        peak_err_deg = max(peak_err_deg, hold_err)
                        hold_next += period
                        rem = hold_next - self._clock()
                        if rem > 0.0:
                            if self._custom_sleeper is not None:
                                self._custom_sleeper(rem)
                            else:
                                self._resume_event.wait(rem)
                        elif self._clock() - hold_next > 0.05:
                            hold_next = self._clock()

                    if self._cancel.is_set():
                        return {"state": "cancelled", "name": name}

                    with self._lock:
                        resume_data = dict(self._resume_payload or {})
                        self._paused = False
                        self._pause_requested = False
                        self._pause_checkpoint = None
                        self._acp_already_sent = False
                        active_action_id = resume_data.get("action_id")
                        if active_action_id is not None:
                            self._status_by_owner["trajectory_teach"]["action_id"] = active_action_id
                    # Verify arm has not drifted away from paused pose before resuming.
                    q_check, _dq, _t, _r, _p = self._check_ready(side)
                    if distance([math.degrees(v) for v in q_check], pause_pose) > tolerance:
                        raise RuntimeError("实测位置偏离暂停点，已拒绝续播")
                    prev_t = self._clock()
                    next_tick = prev_t
                    last_report = prev_t
                    speed_mult = 0.0
                    report("playing", name=name, position_s=round(position_s, 3), rate=self._requested_rate)
                    continue

                if position_s >= trace.duration:
                    break
                if now - last_report >= 0.25:
                    report(
                        "pausing" if pausing else "playing",
                        name=name,
                        position_s=round(position_s, 3),
                        duration_s=trace.duration,
                        rate=cur_rate,
                    )
                    last_report = now

                next_tick += period
                sleep_for = next_tick - self._clock()
                if sleep_for > 0.0:
                    if self._wait_step(sleep_for):
                        return {"state": "cancelled", "name": name}
                elif self._clock() - next_tick > 0.05:
                    next_tick = self._clock()

            if self._cancel.is_set():
                return {"state": "cancelled", "name": name}

            settle_end = self._clock() + self._END_SETTLE_SEC
            while not self._cancel.is_set() and self._clock() < settle_end:
                q_arm, _dq, torso_yaw, roll, pitch = self._check_ready(side)
                settle_err = self._publish_position_hold(
                    side, trace.angles[-1], [0.0] * dof, q_arm, torso_yaw, roll, pitch, weight=1.0
                )
                peak_err_deg = max(peak_err_deg, settle_err)
                if self._wait_step(min(period, max(0.0, settle_end - self._clock()))):
                    return {"state": "cancelled", "name": name}
            if self._cancel.is_set():
                return {"state": "cancelled", "name": name}

            q_arm, _dq, _t, _r, _p = self._check_ready(side)
            final_err = distance([math.degrees(v) for v in q_arm], trace.angles[-1])
            peak_err_deg = max(peak_err_deg, final_err)
            if not self._smooth_release_hold(side, trace.angles[-1]):
                return {"state": "cancelled", "name": name}
            return {
                "state": "completed",
                "name": name,
                "max_error_deg": round(peak_err_deg, 3),
                "end_error_deg": round(final_err, 3),
                "duration_s": trace.duration,
                "action_id": active_action_id,
            }
        except Exception:
            exc_propagating = True
            raise
        finally:
            released = self._publish_release(side)
            if not released:
                with self._lock:
                    self._status_by_owner["trajectory_teach"]["release_failed"] = True
                if not exc_propagating:
                    raise RuntimeError("回放结束释放覆盖失败")

    def _interrupt_motion(self, owner: str) -> dict:
        if self._interrupt_group is not None:
            group_result = self._interrupt_group.interrupt()
            own_out = group_result["outputs"].get(owner)
            if own_out is not None:
                out = dict(own_out)
            elif group_result.get("state") == "already_interrupting":
                out = {
                    "state": "stopping" if self.motion_active(owner) else "idle",
                    "already_interrupting": True,
                }
            else:
                out = {"state": group_result["state"]}
            out["interrupted_outputs"] = group_result["outputs"]
            return out
        return self.halt()

    # ── Card-Specific Dispatch Helpers ────────────────────────────────────────

    def _can_record_point_locked(self, side: str) -> bool:
        active = (self._owner is not None and self._worker is not None and self._worker.is_alive()) or self._paused
        if not active:
            return True
        return (
            self._owner == "point2point_teach"
            and self._active_operation == "begin_drag"
            and self._active_side == side
            and not self._cancel.is_set()
        )

    def p2p_dispatch(self, action: str, args: dict) -> dict:
        if action in ("start", "point2point_teach"):
            if "dry_run" in args and args["dry_run"] is not None:
                cfg_res = self.configure("point2point_teach", args)
                if cfg_res.get("state") == "error":
                    return cfg_res
            self.start("point2point_teach")
            return {"state": "ready", "dry_run": self.dry_run("point2point_teach")}
        if action == "config":
            return self.configure("point2point_teach", args)
        if action == "info":
            return {
                "state": "ready" if self._started else "idle",
                "sides": list(TEACH_GROUPS),
                "gravity_scale": self._gravity_scale,
                "required_motion_state": "lower_body_balance",
                **self.status("point2point_teach"),
            }
        if action == "stop":
            return self.stop_session("point2point_teach")
        if action == "status":
            return self.status("point2point_teach")
        if action == "end_drag":
            return self._finish_drag("point2point_teach", "begin_drag", save=False)
        if action == "stop_motion":
            return self._interrupt_motion("point2point_teach")

        if action not in ("list", "begin_drag", "record_point", "save_sequence", "preview", "play", "delete"):
            return _error_reply("unknown_action", f"未知示教动作: {action}")

        if action in ("begin_drag", "play") and args.get("confirm") is not True:
            return _error_reply("confirm_required", f"{action} 需要显式确认 confirm=true")

        try:
            side = validate_side(args.get("side"))
        except ValueError as exc:
            return _error_reply("invalid_argument", str(exc))

        if action == "list":
            return self.store.list(side)

        if action == "begin_drag":
            return self._launch(
                "point2point_teach",
                "begin_drag",
                side,
                lambda report, _aid: self._run_drag(side, report, record=False),
                async_action=False,
            )

        try:
            name = label(args.get("name"))
        except ValueError as exc:
            return _error_reply("invalid_argument", str(exc))

        if action == "record_point":
            with self._lock:
                if not self._can_record_point_locked(side):
                    return _error_reply("busy", "只能在观察或所选部位拖动期间记录点位")
                session_marker = self._worker
            try:
                angles_deg, clamped = self._clamp_measured_to_soft_limits(side, self._snapshot_arm(side)["joints_deg"])
                with self._lock:
                    if session_marker is not self._worker or (self._worker is not None and self._cancel.is_set()):
                        return _error_reply("busy", "取样期间示教会话发生变化，请重新记录")
                saved = self.store.record(side, name, angles_deg)
                if clamped:
                    saved["clamped_joints"] = clamped
                return saved
            except (TypeError, ValueError, RuntimeError) as exc:
                return _error_reply("record_failed", str(exc))

        if action == "save_sequence":
            raw_names = args.get("point_names")
            try:
                if isinstance(raw_names, str):
                    raw_names = json.loads(raw_names)
                if not isinstance(raw_names, list):
                    raise TypeError('point_names 应为点名数组，如 ["P1","P2"]')
                return self.store.save_sequence(side, name, [label(item) for item in raw_names])
            except (TypeError, ValueError, json.JSONDecodeError) as exc:
                return _error_reply("invalid_argument", str(exc))

        kind = args.get("kind", "point")
        if action == "delete":
            try:
                return self.store.delete(side, str(kind), name)
            except (TypeError, ValueError) as exc:
                return _error_reply("invalid_argument", str(exc))

        try:
            points = self.store.get(side, str(kind), name)
        except (TypeError, ValueError) as exc:
            return _error_reply("not_found", str(exc))

        if action == "preview":
            try:
                return preview_points(self._snapshot_arm(side), points)
            except (TypeError, ValueError, RuntimeError) as exc:
                return _error_reply("preview_failed", str(exc))

        # action == "play"
        try:
            speed_pct = _finite_number(args.get("speed_pct", 10.0), "speed_pct", minimum=1.0, maximum=100.0)
            blend_deg = _finite_number(args.get("blend_deg", 0.0), "blend_deg", minimum=0.0, maximum=180.0)
            snapshot = self._snapshot_arm(side)
            checked = preview_points(snapshot, points)
            if not checked["within_limits"]:
                worst = [min(row["limit_margin_deg"][i] for row in checked["points"]) for i in range(group_dof(side))]
                detail = self._format_limit_violations(side, worst)
                raise ValueError(f"目标超出当前软限位{detail}，请预览并重新示教")
            start_deg, _ = self._clamp_measured_to_soft_limits(side, snapshot["joints_deg"])
            est_traj = build_waypoint_trajectory(
                start_deg,
                [item["joints_deg"] for item in points],
                self._velocity_limits_by_group[side],
                speed_pct=speed_pct,
                blend_deg=blend_deg,
            )
            est_total_s = est_traj.duration + self._END_SETTLE_SEC + self._release_ramp_sec + 30.0
            if est_total_s > POINT2POINT_TIMEOUT_S:
                raise ValueError(
                    f"当前 speed_pct={speed_pct:g}% 预计耗时 {est_total_s:.0f}s，"
                    f"超过回放超时阈值 {POINT2POINT_TIMEOUT_S:.0f}s，请调高 speed_pct"
                )
        except (TypeError, ValueError, RuntimeError) as exc:
            return _error_reply("limit_exceeded" if "软限位" in str(exc) else "invalid_argument", str(exc))

        return self._launch(
            "point2point_teach",
            "play",
            side,
            lambda report, aid: self._run_point2point_play(side, points, speed_pct, blend_deg, report, aid),
            async_action=True,
            meta={"kind": str(kind), "name": name},
        )

    def traj_dispatch(self, action: str, args: dict) -> dict:
        if action in ("start", "trajectory_teach"):
            if "dry_run" in args and args["dry_run"] is not None:
                cfg_res = self.configure("trajectory_teach", args)
                if cfg_res.get("state") == "error":
                    return cfg_res
            self.start("trajectory_teach")
            return {"state": "ready", "dry_run": self.dry_run("trajectory_teach")}
        if action == "config":
            return self.configure("trajectory_teach", args)
        if action == "info":
            return {
                "state": "ready" if self._started else "idle",
                "sides": list(TEACH_GROUPS),
                "gravity_scale": self._gravity_scale,
                "record_hz": self._record_hz,
                "rates": list(RATES),
                "required_motion_state": "lower_body_balance",
                **self.status("trajectory_teach"),
            }
        if action == "stop":
            return self.stop_session("trajectory_teach")
        if action == "status":
            return self.status("trajectory_teach")
        if action == "stop_recording":
            return self._finish_drag("trajectory_teach", "start_recording", save=True)
        if action == "stop_motion":
            return self._interrupt_motion("trajectory_teach")
        if action == "pause":
            with self._lock:
                st = self._status_by_owner["trajectory_teach"]
                if self._owner != "trajectory_teach" or self._worker is None or not self._worker.is_alive():
                    return _error_reply("invalid_state", "仅可暂停正在按录制节奏播放的轨迹")
                if not self._allowed_rates or st.get("state") not in ("playing", "pausing"):
                    return _error_reply("invalid_state", "仅可暂停正在按录制节奏播放的轨迹")
                self._pause_event.clear()
                self._pause_requested = True
            self._pause_event.wait(timeout=5.0)
            with self._lock:
                if self._paused:
                    return dict(self._pause_checkpoint or self._status_by_owner["trajectory_teach"])
                if self._worker is None or not self._worker.is_alive():
                    return dict(self._status_by_owner["trajectory_teach"])
            return _error_reply("pause_timeout", "暂停尚未确认，请查看 status")

        if action in ("resume", "set_rate") and args.get("confirm") is not True:
            return _error_reply("confirm_required", f"{action} 需要显式确认 confirm=true")

        if action == "set_rate":
            rate = args.get("rate")
            with self._lock:
                paused = self._paused and self._owner == "trajectory_teach"
                st = self._status_by_owner["trajectory_teach"]
                playing = self._owner == "trajectory_teach" and st.get("state") == "playing" and not self._pause_requested
                if not paused and not playing:
                    return _error_reply("invalid_state", "仅可调整正在回放或已暂停的录制节奏")
                if rate not in self._allowed_rates:
                    return _error_reply(
                        "limit_exceeded",
                        f"倍率不可用或超过关节速度上限，可选 {', '.join(self._allowed_rates)}",
                    )
                self._requested_rate = str(rate)
                st["rate"] = str(rate)
                if self._pause_checkpoint is not None:
                    self._pause_checkpoint["rate"] = str(rate)
                return {"state": st["state"], "rate": str(rate)}

        if action == "resume":
            if self.dry_run("trajectory_teach"):
                return _error_reply(
                    "dry_run_active",
                    "trajectory_teach 当前处于安全空跑模式 (dry_run=true)，未下发关节控制指令；"
                    "请先通过卡片配置或 config 动作设置 dry_run=false 后再执行",
                    dry_run=True,
                )
            blockers = self.check_interrupt_blockers(exclude=("trajectory_teach",))
            if blockers:
                return _error_reply("motion_busy", f"其他运动输出正在占用设备: {', '.join(blockers)}", blocking_outputs=blockers)
            with self._lock:
                if not self._paused or self._owner != "trajectory_teach" or self._pause_checkpoint is None:
                    return _error_reply("invalid_state", "当前没有可继续的暂停回放")
                side = self._pause_checkpoint["side"]
                try:
                    self._check_ready(side, force_state_check=True)
                except (RuntimeError, ValueError, TypeError) as exc:
                    return _error_reply("not_ready", str(exc))
                new_action_id = f"t800_trajectory_teach_{uuid4().hex[:12]}"
                resumed = {
                    **self._pause_checkpoint,
                    "state": "playing",
                    "action_id": new_action_id,
                    "rate": self._requested_rate,
                }
                self._resume_payload = {"action_id": new_action_id}
                self._resume_event.set()
                return resumed

        if action not in ("list", "start_recording", "preview", "play", "delete"):
            return _error_reply("unknown_action", f"未知轨迹动作: {action}")

        if action in ("start_recording", "play") and args.get("confirm") is not True:
            return _error_reply("confirm_required", f"{action} 需要显式确认 confirm=true")

        try:
            side = validate_side(args.get("side"))
        except ValueError as exc:
            return _error_reply("invalid_argument", str(exc))

        if action == "list":
            return {"side": side, "trajectories": self.store.trajectories(side)}

        try:
            name = label(args.get("name"))
        except ValueError as exc:
            return _error_reply("invalid_argument", str(exc))

        if action == "start_recording":
            if self.store.has_trajectory_name(side, name):
                return _error_reply("duplicate_name", "同侧已有同名轨迹，请另取名称或先删除")
            return self._launch(
                "trajectory_teach",
                "start_recording",
                side,
                lambda report, _aid: self._run_drag(side, report, name=name, record=True),
                async_action=False,
                meta={"name": name},
            )

        if action == "delete":
            with self._lock:
                if (self._worker is not None and self._worker.is_alive()) or self._paused:
                    return _error_reply("busy", "请先结束当前示教会话再删除轨迹")
            try:
                self.store.delete_trajectory(side, name)
                return {"side": side, "deleted": name}
            except ValueError as exc:
                return _error_reply("not_found", str(exc))

        if action == "preview":
            partial = self.store.partial_summary(side, name)
            if partial is not None:
                return {"side": side, "name": name, **partial}
            try:
                trace = Trajectory(self.store.trajectory(side, name), expected_dof=group_dof(side))
                return {
                    "side": side,
                    "name": name,
                    **trace.preview(
                        self._snapshot_arm(side),
                        self._velocity_limits_by_group[side],
                        approach_max_tol_deg=self._approach_tolerance_deg,
                    ),
                }
            except (ValueError, RuntimeError) as exc:
                return _error_reply("preview_failed", str(exc))

        # action == "play"
        timing = args.get("timing", "recorded")
        if timing not in ("recorded", "path"):
            return _error_reply("invalid_argument", "timing 必须是 recorded 或 path")
        rate = args.get("rate", "1x")
        if timing == "recorded" and rate not in RATES:
            return _error_reply("invalid_argument", f"rate 可选 {', '.join(RATES)}")
        try:
            speed_pct = _finite_number(args.get("speed_pct", 10.0), "speed_pct", minimum=1.0, maximum=100.0) if timing == "path" else 10.0
            v_limits = self._velocity_limits_by_group[side]
            snapshot = self._snapshot_arm(side)
            trace = Trajectory(self.store.trajectory(side, name), expected_dof=group_dof(side))
            preview = trace.preview(snapshot, v_limits, approach_max_tol_deg=self._approach_tolerance_deg)
            if not preview["within_limits"]:
                detail = self._format_limit_violations(side, preview["limit_margin_deg"])
                raise ValueError(f"轨迹超出所选部位当前软限位{detail}，请预览并重新示教")
            if timing == "recorded" and rate not in preview["allowed_rates"]:
                raise ValueError(
                    f"按 {rate} 倍速回放超出关节示教速度上限 {list(v_limits)}°/s"
                )
            simplified_path: list[list[float]] | None = None
            if timing == "path":
                start_deg, _ = self._clamp_measured_to_soft_limits(side, snapshot["joints_deg"])
                approach_s = self._estimate_approach_duration_s(
                    side,
                    start_deg,
                    trace.angles[0],
                    trace.tolerance(max_tol_deg=self._approach_tolerance_deg),
                )
                simplified_path = trace.path()[1:]
                path_s = (
                    build_smooth_path_trajectory(
                        trace.angles[0], simplified_path, v_limits, speed_pct=speed_pct
                    ).duration
                    if simplified_path
                    else 0.0
                )
                est_total_s = approach_s + path_s + self._END_SETTLE_SEC + self._release_ramp_sec + 30.0
                if est_total_s > TRAJECTORY_TIMEOUT_S:
                    raise ValueError(
                        f"当前 speed_pct={speed_pct:g}% 预计耗时 {est_total_s:.0f}s，"
                        f"超过回放超时阈值 {TRAJECTORY_TIMEOUT_S:.0f}s，请调高 speed_pct"
                    )
        except (TypeError, ValueError, RuntimeError) as exc:
            code = "limit_exceeded" if ("软限位" in str(exc) or "速度上限" in str(exc)) else "invalid_argument"
            return _error_reply(code, str(exc))

        return self._launch(
            "trajectory_teach",
            "play",
            side,
            lambda report, aid: self._run_trajectory_play(
                side,
                name,
                trace,
                str(timing),
                str(rate),
                speed_pct,
                report,
                aid,
                simplified_path=simplified_path,
            ),
            async_action=True,
            meta={"name": name, "timing": str(timing), "rate": str(rate)},
        )


class _SimpleOverrideMsg:
    """Minimal fallback message used in non-ROS unit tests."""

    def __init__(self):
        self.weight = 0.0
        self.joint_indices: list[int] = []
        self.position: list[float] = []
        self.velocity: list[float] = []
        self.feed_forward_torque: list[float] = []
        self.torque: list[float] = []
        self.stiffness: list[float] = []
        self.damping: list[float] = []


def _teach_config_schema() -> dict:
    """Shared instance-scoped canvas configSchema exposing both dry_run and confirm together."""
    return {
        "type": "object",
        "additionalProperties": False,
        "properties": {
            "dry_run": {
                "type": "boolean",
                "default": True,
                "scope": "instance",
                "title": "安全空跑模式（true 禁止下发关节控制 / false 允许真机示教）",
                "description": "默认 true（安全空跑，不下发关节覆盖指令）；确认周围安全并准备真机示教前与 confirm=true 一起设为 false。",
            },
            "confirm": {
                "type": "boolean",
                "default": False,
                "scope": "instance",
                "title": "确认解除安全空跑（dry_run=false 时必须勾选 true）",
                "description": "仅在将 dry_run 从 true 切换为 false 时要求为 true；切回 dry_run=true 无需勾选。",
            },
        },
    }


class Point2PointTeachPlugin:
    """Single-arm, dual-arm, and upper-body gravity-compensated drag point & sequence teaching card."""

    PREFIX = "point2point_teach"

    def __init__(self, controller: T800ArmTeachController):
        self._controller = controller

    @property
    def admission_lock(self):
        return self._controller.admission_lock

    @staticmethod
    def needs_exclusive_output(action: str, _args: dict) -> bool:
        return action in ("begin_drag", "play")

    def motion_active(self) -> bool:
        return self._controller.motion_active(self.PREFIX)

    def start(self) -> None:
        self._controller.start(self.PREFIX)

    def stop(self) -> None:
        self._controller.stop(self.PREFIX)

    def halt(self) -> dict:
        if self._controller.can_halt(self.PREFIX):
            return self._controller.halt()
        return {"state": "idle"}

    def get_tool(self) -> dict:
        actions = {
            "start": (["dry_run", "confirm"], "启动点位示教卡片；解除空跑（dry_run=false）需 confirm=true"),
            "stop": ([], "停用卡片并停止当前拖动或回放"),
            "config": (["dry_run", "confirm"], "更新本卡安全空跑开关（dry_run=false 解除空跑需 confirm=true，true 切回空跑免确认）"),
            "info": ([], "返回点位示教能力与状态"),
            "status": ([], "查看拖动、回放进度和最近一次结果"),
            "list": (["side"], "列出所选部位的点位和序列"),
            "begin_drag": (["side", "confirm"], "开启所选部位重力补偿自由拖动"),
            "end_drag": ([], "平滑卸力并退出本卡开启的拖动"),
            "record_point": (["side", "name"], "记录所选部位当前实测关节位置"),
            "save_sequence": (["side", "name", "point_names"], "按给定点名顺序保存序列，同名序列更新"),
            "preview": (["side", "kind", "name"], "查看各点目标、相对当前角度差和软限位余量"),
            "play": (["side", "kind", "name", "speed_pct", "blend_deg", "confirm"], "一次回放一个点或整个序列"),
            "stop_motion": ([], "触发设备级运动中断，立即结束拖动/回放并同步停止其他运行中的运动输出"),
            "delete": (["side", "kind", "name"], "删除点位或序列"),
        }
        schema = action_schema(
            actions,
            {
                "dry_run": {
                    "type": "boolean",
                    "enum": [False, True],
                    "description": "安全空跑模式（true 禁止下发关节控制指令，false 允许真机示教）",
                },
                "side": {
                    "type": "string",
                    "enum": list(TEACH_GROUPS),
                    "description": "示教部位：left（左臂 5 轴）、right（右臂 5 轴）、arms（双臂 10 轴）、upper_body（上半身 13 轴：腰+双臂+头）",
                },
                "confirm": {
                    "type": "boolean",
                    "enum": [False, True],
                    "default": False,
                    "description": "确认本次进入重力补偿拖动或开始回放",
                },
                "kind": {"type": "string", "enum": ["point", "sequence"], "default": "point", "description": "目标类型"},
                "name": {"type": "string", "description": "点位或序列名称"},
                "point_names": {"type": "string", "description": '有序点名 JSON 数组，如 ["P1","P2","P1"]'},
                "speed_pct": {"type": "number", "minimum": 1, "maximum": 100, "default": 10, "description": "示教回放速度比例（%）"},
                "blend_deg": {"type": "number", "minimum": 0, "default": 0, "description": "中间点圆滑角度（°），0 为逐点到位"},
            },
            "T800 点位示教动作",
            completion=(["play"], POINT2POINT_TIMEOUT_S),
        )
        optional = {"dry_run", "kind", "speed_pct", "blend_deg"}
        for act_name, (params, _desc) in actions.items():
            schema["x-action-params"][act_name]["required"] = [p for p in params if p not in optional]
        schema["x-action-params"]["start"]["required"] = []
        schema["x-action-params"]["config"]["required"] = []
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stop_motion"},
            "on_interrupt_all": {"action": "stop_motion"},
        }
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": "T800 无 VR 单臂/双臂/上半身重力补偿拖动点位示教、实测点位记录、预览与有序回放（默认 dry_run=true 安全空跑，真机动作需先配置 dry_run=false 且 confirm=true；运动/电机/关节/IMU 严格 fail-closed，电源遥测新鲜时校验）。",
            "configSchema": _teach_config_schema(),
            "inputSchema": schema,
        }

    def dispatch(self, action: str, args: dict) -> dict:
        return self._controller.p2p_dispatch(action, args or {})


class TrajectoryTeachPlugin:
    """Single-arm, dual-arm, and upper-body gravity-compensated continuous trajectory teaching card."""

    PREFIX = "trajectory_teach"

    def __init__(self, controller: T800ArmTeachController):
        self._controller = controller

    @property
    def admission_lock(self):
        return self._controller.admission_lock

    @staticmethod
    def needs_exclusive_output(action: str, _args: dict) -> bool:
        return action in ("start_recording", "play", "resume")

    def motion_active(self) -> bool:
        return self._controller.motion_active(self.PREFIX)

    def start(self) -> None:
        self._controller.start(self.PREFIX)

    def stop(self) -> None:
        self._controller.stop(self.PREFIX)

    def halt(self) -> dict:
        if self._controller.can_halt(self.PREFIX):
            return self._controller.halt()
        return {"state": "idle"}

    def get_tool(self) -> dict:
        actions = {
            "start": (["dry_run", "confirm"], "启动轨迹示教卡片；解除空跑（dry_run=false）需 confirm=true"),
            "stop": ([], "停用卡片并停止当前录制或回放"),
            "config": (["dry_run", "confirm"], "更新本卡安全空跑开关（dry_run=false 解除空跑需 confirm=true，true 切回空跑免确认）"),
            "info": ([], "返回轨迹示教能力与状态"),
            "status": ([], "查看录制、回起点、回放进度和最近结果"),
            "list": (["side"], "列出所选部位已保存的轨迹"),
            "start_recording": (["side", "name", "confirm"], "切入重力补偿拖动，开始录制所选部位连续轨迹"),
            "stop_recording": ([], "平滑退出拖动，裁首尾静止段并保存轨迹"),
            "preview": (["side", "name"], "查看时长、起终点、当前到起点的差值、允许倍率与软限位"),
            "play": (["side", "name", "timing", "rate", "speed_pct", "confirm"], "低速自动回起点，然后按设定节奏回放一次轨迹"),
            "pause": ([], "按录制节奏回放时减速悬停在轨迹上，保留续播位置"),
            "resume": (["confirm"], "核对关节仍在暂停位置，从该处继续按录制节奏播放"),
            "set_rate": (["rate", "confirm"], "调整播放中或暂停中的节奏倍率"),
            "stop_motion": ([], "触发设备级运动中断，中止录制或回放（已采样数据保留为不完整录制）并同步停止其他运行中的运动输出"),
            "delete": (["side", "name"], "删除所选部位的指定轨迹"),
        }
        schema = action_schema(
            actions,
            {
                "dry_run": {
                    "type": "boolean",
                    "enum": [False, True],
                    "description": "安全空跑模式（true 禁止下发关节控制指令，false 允许真机示教）",
                },
                "side": {
                    "type": "string",
                    "enum": list(TEACH_GROUPS),
                    "description": "示教部位：left（左臂 5 轴）、right（右臂 5 轴）、arms（双臂 10 轴）、upper_body（上半身 13 轴：腰+双臂+头）",
                },
                "name": {"type": "string", "description": "轨迹名称"},
                "timing": {
                    "type": "string",
                    "enum": ["recorded", "path"],
                    "default": "recorded",
                    "description": "recorded 保留示范节奏和停顿，path 抽稀后重新定速",
                },
                "rate": {
                    "type": "string",
                    "enum": list(RATES),
                    "default": "1x",
                    "description": "保留节奏时的播放倍率",
                },
                "speed_pct": {
                    "type": "number",
                    "minimum": 1,
                    "maximum": 100,
                    "default": 10,
                    "description": "仅 path 模式使用的速度比例（%）",
                },
                "confirm": {
                    "type": "boolean",
                    "enum": [False, True],
                    "default": False,
                    "description": "确认所选部位进入拖动，或自动回起点并回放/续播/调速",
                },
            },
            "T800 轨迹示教动作",
            completion=(["play", "resume"], TRAJECTORY_TIMEOUT_S),
        )
        optional = {"dry_run", "timing", "rate", "speed_pct"}
        for act_name, (params, _desc) in actions.items():
            schema["x-action-params"][act_name]["required"] = [p for p in params if p not in optional]
        schema["x-action-params"]["start"]["required"] = []
        schema["x-action-params"]["config"]["required"] = []
        schema["x-action-params"]["set_rate"]["required"] = ["rate", "confirm"]
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stop_motion"},
            "on_interrupt_all": {"action": "stop_motion"},
        }
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": "T800 无 VR 单臂/双臂/上半身重力补偿拖动轨迹录制、预览、自动回起点与可暂停调速回放（默认 dry_run=true 安全空跑，真机动作需先配置 dry_run=false 且 confirm=true；运动/电机/关节/IMU 严格 fail-closed，电源遥测新鲜时校验）。",
            "configSchema": _teach_config_schema(),
            "inputSchema": schema,
        }

    def dispatch(self, action: str, args: dict) -> dict:
        return self._controller.traj_dispatch(action, args or {})

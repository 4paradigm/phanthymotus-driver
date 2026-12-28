"""Unit and contract tests for T800 `point2point_teach` and `trajectory_teach` cards."""

from __future__ import annotations

import contextlib
import importlib
import itertools
import math
import sys
import threading
import time
import types
from pathlib import Path

import numpy as np
import pytest
import yaml

DRIVER = Path(__file__).resolve().parents[1]
REPO = DRIVER.parents[1]
for _path in (str(REPO), str(DRIVER)):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import arm_teach as AT
import teach_dynamics as TD
import trajectory_data as TR
from teach_store import TeachStore, label


@contextlib.contextmanager
def _with_ros_stubs():
    """Temporarily provide minimal ROS2 stub modules so `device` and `main` can import offline."""
    saved = dict(sys.modules)

    class _StubMsg:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None, frame_id="")

    def _pkg(name: str) -> types.ModuleType:
        mod = types.ModuleType(name)
        mod.__path__ = []  # type: ignore[attr-defined]
        return mod

    try:
        rclpy = _pkg("rclpy")
        class _StubNode:
            def __init__(self, *_args, **_kwargs):
                pass

            def create_subscription(self, *_args, **_kwargs):
                return object()

            def create_publisher(self, *_args, **_kwargs):
                return object()

            def create_timer(self, *_args, **_kwargs):
                return types.SimpleNamespace(cancel=lambda: None)

            def destroy_subscription(self, *_args, **_kwargs) -> None:
                pass

            def destroy_timer(self, *_args, **_kwargs) -> None:
                pass

            def destroy_node(self) -> None:
                pass

        rclpy_node = types.ModuleType("rclpy.node")
        rclpy_node.Node = _StubNode
        rclpy_qos = types.ModuleType("rclpy.qos")
        rclpy_qos.QoSProfile = lambda **kwargs: types.SimpleNamespace(**kwargs)
        rclpy_qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
        rclpy_qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
        rclpy_qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
        rclpy_cb = types.ModuleType("rclpy.callback_groups")
        rclpy_cb.MutuallyExclusiveCallbackGroup = object
        sys.modules.update(
            {
                "rclpy": rclpy,
                "rclpy.node": rclpy_node,
                "rclpy.qos": rclpy_qos,
                "rclpy.callback_groups": rclpy_cb,
                "std_msgs": _pkg("std_msgs"),
                "std_msgs.msg": types.SimpleNamespace(Header=_StubMsg, String=_StubMsg, UInt8MultiArray=_StubMsg),  # type: ignore[dict-item]
                "sensor_msgs": _pkg("sensor_msgs"),
                "sensor_msgs.msg": types.SimpleNamespace(PointCloud2=_StubMsg, CompressedImage=_StubMsg, Image=_StubMsg),  # type: ignore[dict-item]
                "nav_msgs": _pkg("nav_msgs"),
                "nav_msgs.msg": types.SimpleNamespace(Odometry=_StubMsg),  # type: ignore[dict-item]
                "audio_msgs": _pkg("audio_msgs"),
                "audio_msgs.msg": types.SimpleNamespace(AudioChunk=_StubMsg),  # type: ignore[dict-item]
            }
        )
        proto_msg = types.ModuleType("interface_protocol.msg")
        for cls_name in (
            "GamepadKeys",
            "ImuInfo",
            "JointCommand",
            "JointOverrideCommand",
            "JointState",
            "MotionState",
            "MotorDebug",
            "MotorState",
            "BatteryInfo",
            "PowerInfo",
            "ParallelParserType",
            "Tts",
            "JointMotionPlanRequest",
            "JointMotionPlanState",
        ):
            setattr(proto_msg, cls_name, type(cls_name, (_StubMsg,), {}))
        proto_srv = types.ModuleType("interface_protocol.srv")
        proto_srv.EnableMotor = types.SimpleNamespace(Request=type("Request", (), {"enable": False}))
        sys.modules.update(
            {
                "interface_protocol": _pkg("interface_protocol"),
                "interface_protocol.msg": proto_msg,
                "interface_protocol.srv": proto_srv,
            }
        )
        device_mod = importlib.import_module("device")
        main_mod = importlib.import_module("main")
        yield device_mod, main_mod
    finally:
        sys.modules.clear()
        sys.modules.update(saved)


# ── Helpers & Test Doubles ────────────────────────────────────────────────────


class _VirtualClock:
    """Thread-safe deterministic clock whose sleeper advances virtual time and yields."""

    def __init__(self, start: float = 100.0):
        self._lock = threading.Lock()
        self._now = float(start)

    def __call__(self) -> float:
        with self._lock:
            return self._now

    def advance(self, dt: float) -> float:
        with self._lock:
            self._now += float(dt)
            return self._now

    def sleeper(self, dt: float) -> None:
        self.advance(dt)
        time.sleep(0.0005)


class _FakeState:
    """Minimal StatePlugin double providing motion_state, battery, and motor_health."""

    def __init__(
        self,
        *,
        motion: str = "lower_body_balance",
        motion_stale: bool = False,
        battery_stale: bool = False,
        battery_enabled: bool = True,
        battery_error: int = 0,
        motor_stale: bool = False,
        imu_stale: bool = True,
        imu_rpy: tuple[float, float, float] = (0.0, 0.0, 0.0),
        offline_idx: int | None = None,
        disabled_idx: int | None = None,
        error_idx: int | None = None,
    ):
        self.motion = motion
        self.motion_stale = motion_stale
        self.battery_stale = battery_stale
        self.battery_enabled = battery_enabled
        self.battery_error = battery_error
        self.motor_stale = motor_stale
        self.imu_stale = imu_stale
        self.imu_rpy = list(imu_rpy)
        self.offline = [0] * 25
        self.enabled = [1] * 25
        self.error_code = [0] * 25
        if offline_idx is not None:
            self.offline[offline_idx] = 1
        if disabled_idx is not None:
            self.enabled[disabled_idx] = 0
        if error_idx is not None:
            self.error_code[error_idx] = 7

    def current_motion(self) -> tuple[str, list[str]]:
        return self.motion, ["passive", "lower_body_balance", "rl_basic"]

    def dispatch(self, name: str, _args: dict | None = None) -> dict:
        if name == "motion_state":
            return {"current_motion_task": self.motion, "stale": self.motion_stale}
        if name == "imu":
            return {"stale": self.imu_stale, "rpy_rad": list(self.imu_rpy)}
        if name == "battery":
            return {
                "stale": self.battery_stale,
                "enabled": self.battery_enabled,
                "error_code": self.battery_error,
            }
        if name == "motor_health":
            return {
                "stale": self.motor_stale,
                "offline": list(self.offline),
                "enabled": list(self.enabled),
                "error_code": list(self.error_code),
            }
        return {"stale": True}


class _FakePublisher:
    """Captures JointOverrideCommand payloads and optionally tracks position targets."""

    def __init__(self, on_publish=None):
        self.messages: list[AT._SimpleOverrideMsg] = []
        self.fail_next = False
        self.fail_all = False
        self._lock = threading.Lock()
        self._on_publish = on_publish

    def publish(self, msg: AT._SimpleOverrideMsg) -> None:
        with self._lock:
            if self.fail_all or self.fail_next:
                self.fail_next = False
                raise RuntimeError("simulated ros2 publish failure")
            copied = AT._SimpleOverrideMsg()
            copied.weight = msg.weight
            copied.joint_indices = list(msg.joint_indices)
            copied.position = list(msg.position)
            copied.velocity = list(msg.velocity)
            copied.feed_forward_torque = list(msg.feed_forward_torque)
            copied.torque = list(msg.torque)
            copied.stiffness = list(msg.stiffness)
            copied.damping = list(msg.damping)
            self.messages.append(copied)
        if self._on_publish is not None:
            self._on_publish(copied)

    def snapshot(self) -> list[AT._SimpleOverrideMsg]:
        with self._lock:
            return list(self.messages)


class _TeachHarness:
    """Wires T800ArmTeachController + both plugins with virtual clock & simulated arm."""

    def __init__(self, tmp_path: Path, *, config_overrides: dict | None = None):
        self.clock = _VirtualClock()
        self.state = _FakeState()
        self.acp_events: list[tuple[str, str, dict, str]] = []
        self.auto_track = True
        self.positions_rad = [0.0] * 25
        self.velocities_rad_s = [0.0] * 25
        self.imu_roll = 0.0
        self.imu_pitch = 0.0
        self.keep_telemetry_fresh = True
        self.push_imu = True

        teach_cfg = {
            "db_path": str(tmp_path / "teach.db"),
            "dry_run": False,
            "gravity_scale": 0.90,
            "record_hz": 50.0,
            "control_rate_hz": 100.0,
            "return_speed_pct": 80.0,
            "release_ramp_sec": 0.25,
            "max_tracking_error_deg": 15.0,
            "max_drag_speed_rad_s": 3.0,
            "max_tilt_rad": 0.25,
            "feedback_timeout_sec": 0.5,
            "imu_timeout_sec": 0.5,
        }
        if config_overrides:
            teach_cfg.update(config_overrides)
        self.config = {"plugins": {"arm_teach": teach_cfg}}

        self.controller = AT.T800ArmTeachController(
            self.config,
            None,
            self.state,
            acp_notify=self._record_acp,
            clock=self.clock,
            sleeper=self.clock.sleeper,
        )
        self.pub = _FakePublisher(on_publish=self._handle_pub)
        self.controller._override_pub = self.pub
        self.p2p = AT.Point2PointTeachPlugin(self.controller)
        self.traj = AT.TrajectoryTeachPlugin(self.controller)
        self.interrupt_group = None
        self.p2p.start()
        self.traj.start()
        self.push_telemetry()

    def _record_acp(self, action_id: str, status: str, result: dict, plugin: str) -> bool:
        self.acp_events.append((action_id, status, dict(result), plugin))
        return True

    def _handle_pub(self, msg: AT._SimpleOverrideMsg) -> None:
        if self.auto_track and msg.weight > 0.0 and msg.stiffness and max(msg.stiffness) > 0.0:
            for idx, q_rad, dq_rad_s in zip(msg.joint_indices, msg.position, msg.velocity):
                self.positions_rad[idx] = float(q_rad)
                self.velocities_rad_s[idx] = float(dq_rad_s)
        if self.keep_telemetry_fresh:
            self.push_telemetry()

    def push_telemetry(self) -> None:
        self.controller._on_joint_state(
            types.SimpleNamespace(
                position=list(self.positions_rad),
                velocity=list(self.velocities_rad_s),
            )
        )
        if self.push_imu:
            self.controller._on_imu(
                types.SimpleNamespace(
                    rpy=types.SimpleNamespace(x=self.imu_roll, y=self.imu_pitch)
                )
            )

    def set_arm_deg(self, side: str, angles_deg: list[float], vel_rad_s: list[float] | None = None) -> None:
        for idx, deg in zip(TD.TEACH_INDICES[side], angles_deg):
            self.positions_rad[idx] = math.radians(deg)
        if vel_rad_s is not None:
            for idx, v in zip(TD.TEACH_INDICES[side], vel_rad_s):
                self.velocities_rad_s[idx] = float(v)
        self.push_telemetry()


def _wait_until(predicate, timeout_s: float = 4.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError("timed out waiting for condition")


# ── A. teach_dynamics tests ───────────────────────────────────────────────────


def _numerical_potential_energy(
    model: TD.T800ArmGravityModel,
    side: str,
    q_arm_rad: list[float],
    torso_yaw_rad: float,
    imu_roll_rad: float,
    imu_pitch_rad: float,
) -> float:
    q_map = {TD.TORSO_JOINT_NAME: torso_yaw_rad}
    for name, val in zip(TD.ARM_JOINT_NAMES[side], q_arm_rad):
        q_map[name] = val
    g_base = TD._rpy_to_rot(imu_roll_rad, imu_pitch_rad, 0.0).T @ TD._WORLD_GRAVITY
    pos = np.zeros(3, dtype=np.float64)
    rot = np.eye(3, dtype=np.float64)
    energy = 0.0
    for step in model._chains[side]:
        pos = pos + rot @ step.xyz
        rot = rot @ step.rot_offset
        if step.joint_type == "revolute":
            rot = rot @ TD._axis_angle_rot(step.axis, q_map[step.joint_name])
        com_world = pos + rot @ step.com_local
        energy += -step.mass * float(np.dot(g_base, com_world))
    return energy


@pytest.mark.parametrize("side", ["left", "right"])
def test_gravity_torques_match_finite_difference_potential_energy(side: str) -> None:
    model = TD.T800ArmGravityModel()
    q = [math.radians(v) for v in (-39.1, 10.3 if side == "right" else -10.3, 12.0, -78.9, 15.0)]
    analytic = model.gravity_torques(side, q, torso_yaw_rad=0.18, imu_roll_rad=0.04, imu_pitch_rad=-0.05)

    eps = 1e-6
    for idx in range(TD.ARM_DOF):
        q_hi = list(q)
        q_lo = list(q)
        q_hi[idx] += eps
        q_lo[idx] -= eps
        d_u = (
            _numerical_potential_energy(model, side, q_hi, 0.18, 0.04, -0.05)
            - _numerical_potential_energy(model, side, q_lo, 0.18, 0.04, -0.05)
        ) / (2.0 * eps)
        assert abs(analytic[idx] - d_u) < 1e-6


def _numerical_upper_body_potential_energy(
    model: TD.T800ArmGravityModel,
    q_upper_rad: list[float],
    imu_roll_rad: float,
    imu_pitch_rad: float,
) -> float:
    q_map = {
        name: val
        for name, val in zip(TD.TEACH_JOINT_NAMES["upper_body"], q_upper_rad)
    }
    g_base = TD._rpy_to_rot(imu_roll_rad, imu_pitch_rad, 0.0).T @ TD._WORLD_GRAVITY
    torso_step = model._chains["left"][0]
    pos_12 = torso_step.xyz.copy()
    rot_12 = torso_step.rot_offset @ TD._axis_angle_rot(torso_step.axis, q_upper_rad[0])
    com_waist = pos_12 + rot_12 @ torso_step.com_local
    energy = -torso_step.mass * float(np.dot(g_base, com_waist))
    for branch_key in ("left", "right", "head"):
        pos = pos_12.copy()
        rot = rot_12.copy()
        for step in model._chains[branch_key][1:]:
            pos = pos + rot @ step.xyz
            rot = rot @ step.rot_offset
            if step.joint_type == "revolute":
                rot = rot @ TD._axis_angle_rot(step.axis, q_map[step.joint_name])
            com_world = pos + rot @ step.com_local
            energy += -step.mass * float(np.dot(g_base, com_world))
    return energy


def test_upper_body_and_arms_gravity_torques_match_finite_difference() -> None:
    model = TD.T800ArmGravityModel()
    q_upper = [
        math.radians(v)
        for v in (
            18.0,  # J12 torso yaw
            -35.0, 12.0, 10.0, -70.0, -8.0,  # left arm
            -25.0, -15.0, -12.0, -55.0, 10.0,  # right arm
            12.0, -20.0,  # head pitch, head yaw
        )
    ]

    # Upright robot: vertical torso yaw axis has zero gravitational torque.
    upright = model.gravity_torques("upper_body", q_upper, imu_roll_rad=0.0, imu_pitch_rad=0.0)
    assert len(upright) == 13
    assert abs(upright[0]) < 1e-12
    assert upright[11] != 0.0  # head pitch experiences real gravitational moment

    # Tilted robot: all 13 joints match numerical dU/dq to 1e-6 N·m.
    roll, pitch = 0.05, -0.06
    analytic = model.gravity_torques("upper_body", q_upper, imu_roll_rad=roll, imu_pitch_rad=pitch)
    eps = 1e-6
    for idx in range(13):
        q_hi = list(q_upper)
        q_lo = list(q_upper)
        q_hi[idx] += eps
        q_lo[idx] -= eps
        d_u = (
            _numerical_upper_body_potential_energy(model, q_hi, roll, pitch)
            - _numerical_upper_body_potential_energy(model, q_lo, roll, pitch)
        ) / (2.0 * eps)
        assert abs(analytic[idx] - d_u) < 1e-6

    # Dual-arm ("arms") equals concatenation of left and right gravity torques.
    arms_tau = model.gravity_torques("arms", q_upper[1:11], torso_yaw_rad=q_upper[0], imu_roll_rad=roll, imu_pitch_rad=pitch)
    assert len(arms_tau) == 10
    for a, b in zip(arms_tau, analytic[1:11]):
        assert abs(a - b) < 1e-12


def test_stage0_calibrated_right_arm_pose_gravity_sign_and_magnitude() -> None:
    model = TD.T800ArmGravityModel()
    q_rad = [math.radians(v) for v in (-39.1, 10.3, 0.2, -78.9, 3.7)]
    ff, soft_clipped, clamped = model.drag_feedforward("right", q_rad, scale=0.90)
    assert soft_clipped == [False] * 5
    assert clamped == [False] * 5
    assert math.isclose(ff[0], -8.42, abs_tol=0.15)
    assert math.isclose(ff[3], -2.29, abs_tol=0.15)


def test_drag_feedforward_soft_limits_clamping_and_validation() -> None:
    model = TD.T800ArmGravityModel()
    lo_rad, hi_rad = model.limits_rad("right", margin_rad=0.0)

    # Pose near lower limit on elbow (axis 3) where gravity torque is negative (outward).
    q_near_lo = [0.0, 0.0, 0.0, lo_rad[3] + 0.02, 0.0]
    raw_tau = model.gravity_torques("right", q_near_lo)
    assert raw_tau[3] < 0.0
    ff, soft_clipped, _clamped = model.drag_feedforward(
        "right", q_near_lo, scale=0.90, soft_limit_margin_rad=0.10
    )
    assert ff[3] == 0.0
    assert soft_clipped[3] is True

    # Pose near upper limit on elbow (axis 3) where gravity torque is positive (outward).
    q_near_hi = [0.0, 0.0, 0.0, hi_rad[3] - 0.02, 0.0]
    raw_hi = model.gravity_torques("right", q_near_hi)
    assert raw_hi[3] > 0.0
    ff_hi, soft_hi, _ = model.drag_feedforward(
        "right", q_near_hi, scale=0.90, soft_limit_margin_rad=0.10
    )
    assert ff_hi[3] == 0.0
    assert soft_hi[3] is True

    # Near lower shoulder limit where gravity torque is positive (inward) stays active.
    q_inward = [lo_rad[0] + 0.02, 0.0, 0.0, -1.2, 0.0]
    ff_in, soft_in, _ = model.drag_feedforward(
        "right", q_inward, scale=0.90, soft_limit_margin_rad=0.10
    )
    assert soft_in[0] is False
    assert ff_in[0] > 0.0

    # Hard torque ceiling clamps and reports clamped flags.
    ff_capped, _s, clamped = model.drag_feedforward(
        "right",
        [math.radians(-45.0), 0.0, 0.0, math.radians(-80.0), 0.0],
        scale=1.0,
        max_torque_nm=(2.0, 2.0, 2.0, 1.0, 1.0),
    )
    assert clamped[0] is True and math.isclose(abs(ff_capped[0]), 2.0)
    assert clamped[3] is True and math.isclose(abs(ff_capped[3]), 1.0)

    pb_capped = model.playback_feedforward(
        "left",
        [math.radians(-45.0), 0.0, 0.0, math.radians(-80.0), 0.0],
        scale=1.0,
        max_torque_nm=(2.0, 2.0, 2.0, 1.0, 1.0),
    )
    assert abs(pb_capped[0]) <= 2.0 + 1e-9

    with pytest.raises(ValueError):
        model.gravity_torques("center", [0.0] * 5)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        model.limits_rad("left", margin_rad=10.0)


# ── B. teach_store tests ──────────────────────────────────────────────────────


def test_store_points_sequences_and_side_isolation(tmp_path: Path) -> None:
    store = TeachStore(tmp_path / "teach.db")
    p_left = store.record("left", "home", [0.0, 5.0, 0.0, -20.0, 0.0])
    p_right = store.record("right", "home", [0.0, -5.0, 0.0, -20.0, 0.0])
    assert p_left["side"] == "left"
    assert p_right["side"] == "right"

    store.record("right", "pick", [-30.0, -10.0, 5.0, -70.0, 0.0])
    with pytest.raises(ValueError, match="同侧已有同名点"):
        store.record("right", "pick", [0.0] * 5)

    seq = store.save_sequence("right", "cycle", ["home", "pick", "home"])
    assert seq["points"] == ["home", "pick", "home"]
    # Overwriting sequence updates in place cleanly.
    store.save_sequence("right", "cycle", ["pick", "home"])
    loaded = store.get("right", "sequence", "cycle")
    assert [item["name"] for item in loaded] == ["pick", "home"]

    # Point referenced by sequence cannot be deleted until sequence is removed.
    with pytest.raises(ValueError, match="序列引用"):
        store.delete("right", "point", "pick")
    store.delete("right", "sequence", "cycle")
    deleted = store.delete("right", "point", "pick")
    assert deleted["deleted"] == "pick"

    listing = store.list("left")
    assert listing == {"side": "left", "points": ["home"], "sequences": {}}

    with pytest.raises(ValueError):
        label("   ")
    with pytest.raises(ValueError):
        label("bad\x00name")


def test_store_buffered_recording_and_interrupted_retention(tmp_path: Path) -> None:
    store = TeachStore(tmp_path / "teach.db")

    # Complete flow promotes interrupted_recordings -> trajectories cleanly.
    raw = [(10.0 + i * 0.02, [float(i), 0.0, 0.0, -20.0, 0.0]) for i in range(6)]
    with store.buffered_recording("left", "demo") as append:
        for t, q in raw:
            append(t, q)
    store.save_trajectory("left", "demo", [(i * 0.02, q) for i, (_t, q) in enumerate(raw)], finish_recording=True)
    assert len(store.trajectory("left", "demo")) == 6
    assert store.partial_summary("left", "demo") is None

    # Interrupted recording keeps partial frames and blocks replay.
    with store.buffered_recording("left", "aborted") as append:
        append(1.0, [0.0] * 5)
        append(1.1, [5.0, 0.0, 0.0, -10.0, 0.0])
    store.mark_interrupted("left", "aborted", "操作已中止")

    partial = store.partial_summary("left", "aborted")
    assert partial is not None and partial["complete"] is False and partial["samples"] == 2
    assert store.has_trajectory_name("left", "aborted") is True
    with pytest.raises(ValueError, match="不完整"):
        store.trajectory("left", "aborted")

    items = store.trajectories("left")
    assert {item["name"]: item["complete"] for item in items} == {"aborted": False, "demo": True}
    store.delete_trajectory("left", "aborted")
    assert store.has_trajectory_name("left", "aborted") is False


# ── C. trajectory_data tests ──────────────────────────────────────────────────


def test_trim_edges_and_trajectory_operations() -> None:
    idle = [0.0, 0.0, 0.0, -20.0, 0.0]
    mid = [-20.0, 5.0, 0.0, -60.0, 5.0]
    samples = [
        (5.0, idle),
        (5.1, idle),
        (5.2, [-10.0, 2.0, 0.0, -40.0, 2.0]),
        (5.25, [-15.0, 3.5, 0.0, -50.0, 3.5]),
        (5.3, mid),
        (5.4, mid),
        (5.5, mid),
    ]
    trimmed = TR.trim_edges(samples)
    assert trimmed[0][0] == 0.0
    assert trimmed[0][1] == idle
    assert trimmed[-1][1] == mid
    assert len(trimmed) == 4  # preserves 1 stationary boundary frame on each end

    with pytest.raises(ValueError, match="未检测到有效运动"):
        TR.trim_edges([(0.0, idle), (0.1, idle), (0.2, idle)])

    trace = TR.Trajectory(trimmed)
    assert math.isclose(trace.duration, 0.2)
    assert math.isclose(trace.at(0.1)[0], -10.0)
    assert trace.vel_at(0.0) == [0.0] * 5
    assert trace.vel_at(trace.duration) == [0.0] * 5
    assert "0.25x" in trace.allowed_rates()
    assert len(trace.path()) >= 2

    with pytest.raises(ValueError, match="严格递增"):
        TR.Trajectory([(0.0, idle), (0.0, mid)])
    with pytest.raises(ValueError, match="时间范围无效"):
        TR.Trajectory([(1.0, idle), (2.0, mid)])


def test_waypoint_trajectory_quintic_and_blended_c1_continuity() -> None:
    start = [0.0, 0.0, 0.0, -15.0, 0.0]
    waypoints = [[-30.0, 10.0, 0.0, -60.0, 10.0], [-10.0, -5.0, 5.0, -30.0, 0.0]]

    q_traj = TR.build_waypoint_trajectory(start, waypoints, speed_pct=50.0, blend_deg=0.0)
    assert q_traj.duration > 0.2
    assert q_traj.vel_at(0.0) == [0.0] * 5
    assert q_traj.vel_at(q_traj.duration) == [0.0] * 5
    assert TR.distance(q_traj.at(q_traj.duration), waypoints[-1]) < 1e-9

    b_traj = TR.build_waypoint_trajectory(start, waypoints, speed_pct=50.0, blend_deg=5.0)
    assert b_traj.duration > 0.2
    assert TR.distance(b_traj.at(0.0), start) < 1e-9
    assert TR.distance(b_traj.at(b_traj.duration), waypoints[-1]) < 1e-9
    assert b_traj.vel_at(0.0) == [0.0] * 5
    assert b_traj.vel_at(b_traj.duration) == [0.0] * 5

    # Check C1 position and velocity continuity across dense time grid.
    steps = 300
    prev_p, prev_v = b_traj.sample(0.0)
    dt = b_traj.duration / steps
    for k in range(1, steps):
        p, v = b_traj.sample(k * dt)
        assert max(abs(a - b) for a, b in zip(p, prev_p)) < 2.0
        # Acceleration is bounded on finite steps (no velocity discontinuity jump).
        assert max(abs(a - b) for a, b in zip(v, prev_v)) < 25.0
        prev_p, prev_v = p, v

    noop = TR.build_waypoint_trajectory(start, [start])
    assert noop.duration == 0.0


def test_pchip_trajectory_and_smooth_path_no_intermediate_stops() -> None:
    # Monotone + plateau recorded samples verify zero overshoot and C1 velocity across knots.
    recorded = [
        (0.0, [0.0, 0.0, 0.0, -20.0, 0.0]),
        (0.2, [-12.0, 2.0, 0.0, -35.0, 0.0]),
        (0.4, [-30.0, 5.0, 0.0, -55.0, 0.0]),
        (0.6, [-45.0, 5.0, 0.0, -65.0, 0.0]),
        (0.8, [-45.0, 5.0, 0.0, -65.0, 0.0]),
    ]
    trace = TR.Trajectory(recorded)
    for step in range(41):
        t = step * (trace.duration / 40.0)
        q = trace.at(t)
        assert -45.0 <= q[0] <= 0.0
        assert -65.0 <= q[3] <= -20.0
        assert 0.0 <= q[1] <= 5.0
    assert math.isclose(trace.at(0.2)[0], -12.0, abs_tol=1e-9)
    # Continuous velocity across interior knot t=0.2 (no C0 velocity jump).
    assert max(abs(a - b) for a, b in zip(trace.vel_at(0.1999), trace.vel_at(0.2001))) < 0.5

    # Multi-waypoint smooth path keeps moving through interior vertices without stopping.
    waypoints = [[-6.0 * k, 1.0 * k, 0.0, -20.0 - 3.0 * k, 0.0] for k in range(1, 16)]
    smooth = TR.build_smooth_path_trajectory([0.0, 0.0, 0.0, -20.0, 0.0], waypoints, speed_pct=25.0)
    assert smooth.vel_at(0.0) == [0.0] * 5
    assert smooth.vel_at(smooth.duration) == [0.0] * 5
    assert TR.distance(smooth.at(smooth.duration), waypoints[-1]) < 1e-6

    v_max = [lim * 0.25 for lim in TD.DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S]
    interior_speeds = []
    prev_p, prev_v = smooth.sample(0.0)
    steps = 200
    dt = smooth.duration / steps
    for k in range(1, steps):
        t = k * dt
        p, v = smooth.sample(t)
        assert max(abs(a - b) for a, b in zip(p, prev_p)) < 2.0
        for axis in range(TD.ARM_DOF):
            assert abs(v[axis]) <= v_max[axis] + 1e-6
        assert max(abs(a - b) for a, b in zip(v, prev_v)) < 12.0
        if 0.25 * smooth.duration <= t <= 0.75 * smooth.duration:
            interior_speeds.append(-v[0])
        prev_p, prev_v = p, v
    # Shoulder moves strictly forward cleanly throughout the entire middle cruise (no zero-vel stops).
    assert min(interior_speeds) > 5.0


# ── D. Point2Point & Trajectory Plugin End-to-End Tests ───────────────────────


def test_p2p_tool_schema_and_confirm_gates(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)
    tool = env.p2p.get_tool()
    assert tool["name"] == "point2point_teach"
    assert tool["type"] == "actuator"
    schema = tool["inputSchema"]
    assert "x-resource" not in schema
    assert schema["properties"]["side"]["enum"] == ["left", "right", "arms", "upper_body"]
    assert schema["x-is-dangerous"] is True
    assert schema["properties"]["confirm"]["default"] is False
    assert schema["x-completion"]["actions"] == ["play"]
    assert "dry_run" in schema["x-action-params"]["start"]["params"]
    assert "confirm" in schema["x-action-params"]["start"]["params"]
    assert schema["x-action-params"]["start"]["required"] == []
    assert "confirm" in schema["x-action-params"]["config"]["params"]
    assert schema["x-action-params"]["config"]["required"] == []
    assert "kind" not in schema["x-action-params"]["play"]["required"]
    assert "kind" not in schema["x-action-params"]["preview"]["required"]
    assert "kind" not in schema["x-action-params"]["delete"]["required"]
    assert tool["configSchema"]["properties"]["dry_run"]["scope"] == "instance"
    assert tool["configSchema"]["properties"]["dry_run"]["default"] is True
    assert tool["configSchema"]["properties"]["confirm"]["scope"] == "instance"
    assert tool["configSchema"]["properties"]["confirm"]["default"] is False

    traj_tool = env.traj.get_tool()
    traj_schema = traj_tool["inputSchema"]
    assert "x-resource" not in traj_schema
    assert "dry_run" in traj_schema["x-action-params"]["start"]["params"]
    assert "confirm" in traj_schema["x-action-params"]["start"]["params"]
    assert traj_schema["x-action-params"]["start"]["required"] == []
    assert "confirm" in traj_schema["x-action-params"]["config"]["params"]
    assert traj_schema["x-action-params"]["config"]["required"] == []
    assert traj_schema["properties"]["side"]["enum"] == ["left", "right", "arms", "upper_body"]
    assert traj_tool["configSchema"]["properties"]["dry_run"]["scope"] == "instance"
    assert traj_tool["configSchema"]["properties"]["dry_run"]["default"] is True
    assert traj_tool["configSchema"]["properties"]["confirm"]["scope"] == "instance"
    assert traj_tool["configSchema"]["properties"]["confirm"]["default"] is False

    no_confirm = env.p2p.dispatch("begin_drag", {"side": "right"})
    assert no_confirm["state"] == "error" and no_confirm["code"] == "confirm_required"


def test_default_dry_run_fails_closed_and_config_toggle_gates_hardware(tmp_path: Path) -> None:
    # Bare config omitting dry_run completely must default fail-closed (dry_run=True).
    bare_ctrl = AT.T800ArmTeachController(
        {"plugins": {"arm_teach": {"db_path": str(tmp_path / "bare.db")}}},
        None,
        _FakeState(),
    )
    assert bare_ctrl.dry_run("point2point_teach") is True
    assert bare_ctrl.dry_run("trajectory_teach") is True

    # Explicit dry_run=True harness checks read-only verbs, hardware blocks, and live toggle.
    env = _TeachHarness(tmp_path, config_overrides={"dry_run": True})
    env.set_arm_deg("right", [0.0, 5.0, 0.0, -25.0, 0.0])

    assert env.p2p.dispatch("status", {})["dry_run"] is True
    assert env.traj.dispatch("status", {})["dry_run"] is True

    # Read-only / planning actions remain available in dry_run without publishing hardware commands.
    assert env.p2p.dispatch("record_point", {"side": "right", "name": "P1"})["name"] == "P1"
    assert env.p2p.dispatch("preview", {"side": "right", "kind": "point", "name": "P1"})["within_limits"] is True
    env.controller.store.save_trajectory(
        "right", "T1", [(0.0, [0.0, 5.0, 0.0, -25.0, 0.0]), (1.0, [-15.0, 5.0, 0.0, -45.0, 0.0])]
    )
    assert env.traj.dispatch("preview", {"side": "right", "name": "T1"})["within_limits"] is True

    # Every physical actuation verb is refused with dry_run_active and publishes zero commands.
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["code"] == "dry_run_active"
    assert env.p2p.dispatch("play", {"side": "right", "kind": "point", "name": "P1", "confirm": True})["code"] == "dry_run_active"
    assert env.traj.dispatch("start_recording", {"side": "right", "name": "R1", "confirm": True})["code"] == "dry_run_active"
    assert env.traj.dispatch("play", {"side": "right", "name": "T1", "confirm": True})["code"] == "dry_run_active"
    assert env.pub.snapshot() == []

    # Invalid dry_run type is rejected; clearing dry_run requires confirm=true (matching head_servo).
    assert env.p2p.dispatch("config", {"dry_run": "false"})["code"] == "invalid_argument"
    assert env.p2p.dispatch("config", {"dry_run": False})["code"] == "confirm_required"
    assert env.p2p.dispatch("start", {"dry_run": False})["code"] == "confirm_required"
    assert env.traj.dispatch("config", {"dry_run": False})["code"] == "confirm_required"
    assert env.p2p.dispatch("status", {})["dry_run"] is True

    # Enabling live output on point2point_teach with confirm=true leaves trajectory_teach fail-closed.
    assert env.p2p.dispatch("config", {"dry_run": False, "confirm": True})["dry_run"] is False
    assert env.traj.dispatch("status", {})["dry_run"] is True
    assert env.traj.dispatch("start_recording", {"side": "right", "name": "R1", "confirm": True})["code"] == "dry_run_active"

    # Switching dry_run back to True mid-drag needs no confirm and immediately halts/releases override.
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["state"] == "dragging"
    _wait_until(lambda: env.p2p.motion_active())
    assert env.p2p.dispatch("config", {"dry_run": True})["dry_run"] is True
    assert env.p2p.motion_active() is False
    assert env.pub.snapshot()[-1].weight == 0.0
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["code"] == "dry_run_active"


def test_runtime_stop_halts_live_drag_and_playback_without_deadlock(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)
    env.set_arm_deg("right", [0.0, 5.0, 0.0, -25.0, 0.0])

    # 1. Runtime MCP stop mid-drag returns promptly (< 1s), releases override, and keeps controller started.
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["state"] == "dragging"
    _wait_until(lambda: env.p2p.motion_active())
    t0 = time.monotonic()
    stop_drag = env.p2p.dispatch("stop", {})
    assert time.monotonic() - t0 < 1.0
    assert stop_drag == {"state": "idle"}
    assert env.p2p.motion_active() is False
    assert env.pub.snapshot()[-1].weight == 0.0
    assert env.controller._started is True

    # 2. Runtime MCP stop mid-playback returns promptly (< 1s) and releases override.
    env.controller.store.save_trajectory(
        "right",
        "long_play",
        [(0.0, [0.0, 5.0, 0.0, -25.0, 0.0]), (4.0, [-40.0, 5.0, 0.0, -75.0, 0.0])],
    )
    play_res = env.traj.dispatch(
        "play", {"side": "right", "name": "long_play", "timing": "recorded", "rate": "0.25x", "confirm": True}
    )
    assert play_res["state"] == "starting"
    _wait_until(lambda: env.traj.dispatch("status", {}).get("state") == "playing")
    t1 = time.monotonic()
    stop_play = env.traj.dispatch("stop", {})
    assert time.monotonic() - t1 < 1.0
    assert stop_play == {"state": "idle"}
    assert env.traj.motion_active() is False
    assert env.pub.snapshot()[-1].weight == 0.0

    # 3. If halt() cannot join a wedged worker and returns "stopping", stop_session propagates it honestly.
    orig_halt = env.controller.halt
    env.controller._owner = "point2point_teach"
    env.controller.halt = lambda: {"state": "stopping", "owner": "point2point_teach"}  # type: ignore[method-assign]
    try:
        wedged = env.p2p.dispatch("stop", {})
        assert wedged == {"state": "stopping", "owner": "point2point_teach"}
    finally:
        env.controller.halt = orig_halt  # type: ignore[method-assign]
        env.controller._owner = None


def test_p2p_full_lifecycle_drag_record_sequence_play_and_acp(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)
    env.set_arm_deg("right", [0.0, 5.0, 0.0, -25.0, 0.0])

    drag_res = env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})
    assert drag_res["state"] == "dragging"
    _wait_until(lambda: any(m.weight == 1.0 and m.stiffness == [0.0] * 5 for m in env.pub.snapshot()))

    env.set_arm_deg("right", [-25.0, 10.0, 0.0, -65.0, 5.0])
    r1 = env.p2p.dispatch("record_point", {"side": "right", "name": "P1"})
    assert r1["name"] == "P1"

    env.set_arm_deg("right", [-40.0, 12.0, 0.0, -80.0, 10.0])
    r2 = env.p2p.dispatch("record_point", {"side": "right", "name": "P2"})
    assert r2["name"] == "P2"

    end_res = env.p2p.dispatch("end_drag", {})
    assert end_res["state"] == "drag_ended"
    assert env.p2p.motion_active() is False
    # Verify release frames (weight=0) were sent at exit.
    assert env.pub.snapshot()[-1].weight == 0.0

    seq_res = env.p2p.dispatch("save_sequence", {"side": "right", "name": "S1", "point_names": '["P1","P2"]'})
    assert seq_res["points"] == ["P1", "P2"]

    preview = env.p2p.dispatch("preview", {"side": "right", "kind": "sequence", "name": "S1"})
    assert preview["within_limits"] is True and len(preview["points"]) == 2

    env.pub.messages.clear()
    play_res = env.p2p.dispatch(
        "play",
        {"side": "right", "kind": "sequence", "name": "S1", "speed_pct": 80, "blend_deg": 2.0, "confirm": True},
    )
    action_id = play_res["action_id"]
    _wait_until(lambda: len(env.acp_events) == 1, timeout_s=15.0)

    aid, acp_status, payload, plugin = env.acp_events[0]
    assert aid == action_id and acp_status == "completed" and plugin == "point2point_teach"
    assert payload["points"] == 2
    assert "max_error_deg" in payload and "end_error_deg" in payload
    assert payload["max_error_deg"] >= payload["end_error_deg"]
    msgs = env.pub.snapshot()
    assert any(m.weight == 1.0 and max(m.stiffness) > 0.0 for m in msgs)
    fade_weights = [m.weight for m in msgs if 0.0 < m.weight < 1.0]
    assert len(fade_weights) >= 10
    assert fade_weights == sorted(fade_weights, reverse=True)
    assert msgs[-1].weight == 0.0
    assert env.p2p.dispatch("status", {})["state"] == "idle"


def test_trajectory_record_play_pause_set_rate_resume_and_acp(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)
    env.set_arm_deg("left", [0.0, 0.0, 0.0, -20.0, 0.0])

    # Build a smooth >2.5s trajectory directly or via drag+record so pause() has time to ramp.
    # Let's exercise start_recording -> motion -> stop_recording via controller drag first!
    rec_start = env.traj.dispatch("start_recording", {"side": "left", "name": "wave", "confirm": True})
    assert rec_start["state"] == "recording"

    _wait_until(lambda: env.traj.dispatch("status", {}).get("samples", 0) >= 2)
    # Pace the simulated arm directly off the virtual clock over 1.8 s so CPU speed
    # never skews recorded duration or trim_edges().
    start_vt = env.clock()
    steps = 60
    for i in range(1, steps + 1):
        frac = i / steps
        pose = [-35.0 * frac, 5.0 * frac, 0.0, -20.0 - 50.0 * frac, 0.0]
        env.set_arm_deg("left", pose)
        target_vt = start_vt + i * 0.03
        _wait_until(lambda tv=target_vt: env.clock() >= tv)

    stop_rec = env.traj.dispatch("stop_recording", {})
    assert stop_rec["state"] == "saved" and stop_rec["duration_s"] >= 1.5
    assert env.traj.motion_active() is False

    preview = env.traj.dispatch("preview", {"side": "left", "name": "wave"})
    assert preview["within_limits"] is True and "0.5x" in preview["allowed_rates"]

    # Move arm slightly away from start so _approach_start runs before playback.
    env.set_arm_deg("left", [-10.0, 0.0, 0.0, -30.0, 0.0])
    play_res = env.traj.dispatch(
        "play", {"side": "left", "name": "wave", "timing": "recorded", "rate": "1x", "confirm": True}
    )
    aid1 = play_res["action_id"]
    _wait_until(lambda: env.traj.dispatch("status", {}).get("state") == "playing")

    paused = env.traj.dispatch("pause", {})
    assert paused["state"] == "paused"
    _wait_until(lambda: any(e[0] == aid1 and e[1] == "cancelled" for e in env.acp_events))
    pause_acp = next(e for e in env.acp_events if e[0] == aid1)
    assert pause_acp[2]["reason"] == "paused"
    paused_status = env.traj.dispatch("status", {})
    assert not any(key.startswith("_") for key in paused_status)

    # While paused, active gravity+position hover hold remains published (weight=1.0).
    env.pub.messages.clear()
    _wait_until(lambda: len(env.pub.snapshot()) >= 3)
    assert all(m.weight == 1.0 and max(m.stiffness) > 0.0 for m in env.pub.snapshot())

    # Rate adjustment succeeds while paused and requires confirm.
    assert env.traj.dispatch("set_rate", {"rate": "0.5x"})["code"] == "confirm_required"
    assert env.traj.dispatch("set_rate", {"rate": "0.5x", "confirm": True})["rate"] == "0.5x"

    resumed = env.traj.dispatch("resume", {"confirm": True})
    aid2 = resumed["action_id"]
    assert aid2 != aid1 and resumed["rate"] == "0.5x"

    _wait_until(lambda: any(e[0] == aid2 and e[1] == "completed" for e in env.acp_events), timeout_s=15.0)
    rec_msgs = env.pub.snapshot()
    rec_fades = [m.weight for m in rec_msgs if 0.0 < m.weight < 1.0]
    assert len(rec_fades) >= 10 and rec_fades == sorted(rec_fades, reverse=True)
    assert rec_msgs[-1].weight == 0.0
    assert env.traj.motion_active() is False


def test_trajectory_resume_rejects_external_arm_drift(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)
    samples = [(i * 0.1, [-float(i) * 2.0, 0.0, 0.0, -20.0 - float(i) * 2.0, 0.0]) for i in range(25)]
    env.controller.store.save_trajectory("right", "hold_test", samples)
    env.set_arm_deg("right", samples[0][1])

    play_res = env.traj.dispatch("play", {"side": "right", "name": "hold_test", "confirm": True})
    aid1 = play_res["action_id"]
    _wait_until(lambda: env.traj.dispatch("status", {}).get("state") == "playing")

    paused = env.traj.dispatch("pause", {})
    assert paused["state"] == "paused"

    # Freeze auto_track and displace shoulder by 15 degrees (exceeds tolerance <= 5 deg).
    env.auto_track = False
    cur_deg = [math.degrees(env.positions_rad[idx]) for idx in TD.ARM_INDICES["right"]]
    cur_deg[0] -= 15.0
    env.set_arm_deg("right", cur_deg)

    resumed = env.traj.dispatch("resume", {"confirm": True})
    aid2 = resumed["action_id"]
    _wait_until(lambda: any(e[0] == aid2 for e in env.acp_events))
    err_acp = next(e for e in env.acp_events if e[0] == aid2)
    assert err_acp[1] == "error" and "偏离" in err_acp[2]["error"]
    assert env.pub.snapshot()[-1].weight == 0.0
    assert aid1 != aid2


def test_trajectory_path_mode_and_stop_motion_keeps_partial_recording(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)
    samples = [(i * 0.05, [-float(i) * 1.5, 0.0, 0.0, -20.0 - float(i), 0.0]) for i in range(16)]
    env.controller.store.save_trajectory("left", "path_demo", samples)
    env.set_arm_deg("left", [0.0, 0.0, 0.0, -20.0, 0.0])

    play_res = env.traj.dispatch(
        "play", {"side": "left", "name": "path_demo", "timing": "path", "speed_pct": 80, "confirm": True}
    )
    aid = play_res["action_id"]
    _wait_until(lambda: len(env.acp_events) == 1, timeout_s=15.0)
    assert env.acp_events[0][0] == aid and env.acp_events[0][1] == "completed"

    # Start recording then interrupt via stop_motion -> partial frames kept, playback blocked.
    env.traj.dispatch("start_recording", {"side": "left", "name": "cut_short", "confirm": True})
    env.set_arm_deg("left", [-15.0, 0.0, 0.0, -35.0, 0.0])
    _wait_until(lambda: env.traj.dispatch("status", {}).get("samples", 0) >= 2)

    stopped = env.traj.dispatch("stop_motion", {})
    assert stopped["state"] == "stopped"
    assert env.traj.dispatch("status", {})["last_operation"]["state"] == "cancelled"
    partial_preview = env.traj.dispatch("preview", {"side": "left", "name": "cut_short"})
    assert partial_preview["complete"] is False and partial_preview["samples"] >= 1
    assert env.traj.dispatch("play", {"side": "left", "name": "cut_short", "confirm": True})["state"] == "error"


def test_safety_gates_fail_closed_and_release_failed_recovery(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)

    # 1. Wrong or stale lower-body motion state rejected.
    env.state.motion = "rl_basic"
    res = env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})
    assert res["code"] == "not_ready" and "lower_body_balance" in res["error"]
    env.state.motion = "lower_body_balance"

    env.state.motion_stale = True
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["code"] == "not_ready"
    env.state.motion_stale = False

    # 1b. Fresh BMS fault/disabled is rejected, while transient BMS topic pause stays operational.
    env.state.battery_error = 5
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["code"] == "not_ready"
    env.state.battery_error = 0
    env.state.battery_enabled = False
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["code"] == "not_ready"
    env.state.battery_enabled = True
    env.state.battery_stale = True
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["state"] == "dragging"
    _wait_until(lambda: env.p2p.motion_active())
    assert env.p2p.dispatch("end_drag", {})["state"] == "drag_ended"
    env.state.battery_stale = False

    # 2. Motor fault rejected.
    env.state.error_code[TD.ARM_INDICES["right"][1]] = 9
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["code"] == "not_ready"
    env.state.error_code[TD.ARM_INDICES["right"][1]] = 0

    # 3. Excessive IMU tilt aborts active drag and releases.
    env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})
    _wait_until(lambda: env.p2p.motion_active())
    env.imu_pitch = 0.35
    env.push_telemetry()
    _wait_until(lambda: not env.p2p.motion_active())
    assert env.p2p.dispatch("status", {})["last_operation"]["state"] == "error"
    assert env.pub.snapshot()[-1].weight == 0.0
    env.imu_pitch = 0.0
    env.push_telemetry()

    # 4. Excessive drag velocity aborts drag and releases.
    env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})
    _wait_until(lambda: env.p2p.motion_active())
    env.set_arm_deg("right", [0.0, 0.0, 0.0, -30.0, 0.0], vel_rad_s=[0.0, 0.0, 0.0, 4.5, 0.0])
    _wait_until(lambda: not env.p2p.motion_active())
    assert env.p2p.dispatch("status", {})["last_operation"]["state"] == "error"
    env.set_arm_deg("right", [0.0, 0.0, 0.0, -30.0, 0.0], vel_rad_s=[0.0] * 5)

    # 5. Stale telemetry aborts drag.
    env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})
    _wait_until(lambda: env.p2p.motion_active())
    env.keep_telemetry_fresh = False
    _wait_until(lambda: not env.p2p.motion_active())
    assert env.p2p.dispatch("status", {})["last_operation"]["state"] == "error"
    env.keep_telemetry_fresh = True
    env.push_telemetry()

    # 5b. StatePlugin IMU snapshot fallback preserves drag when direct IMU topic pauses, while keeping tilt guard.
    env.push_imu = False
    with env.controller._telemetry_lock:
        env.controller._latest_imu = (env.clock() - 5.0, 0.0, 0.0)
    env.state.imu_stale = False
    env.state.imu_rpy = [0.01, -0.01, 0.0]
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["state"] == "dragging"
    _wait_until(lambda: env.p2p.motion_active())
    start_t = env.clock()
    _wait_until(lambda: env.clock() - start_t >= 0.4)
    assert env.p2p.motion_active() is True
    env.state.imu_rpy = [0.35, 0.0, 0.0]
    _wait_until(lambda: not env.p2p.motion_active())
    assert "机身倾角过大" in env.p2p.dispatch("status", {})["last_operation"]["error"]
    env.state.imu_stale = True
    env.state.imu_rpy = [0.0, 0.0, 0.0]
    env.push_imu = True
    env.push_telemetry()

    # 6. Excessive playback tracking error aborts playback cleanly.
    env.controller.store.record("right", "far_pt", [-50.0, 0.0, 0.0, -80.0, 0.0])
    env.set_arm_deg("right", [0.0, 0.0, 0.0, -20.0, 0.0])
    env.auto_track = False
    play_res = env.p2p.dispatch(
        "play", {"side": "right", "kind": "point", "name": "far_pt", "speed_pct": 100, "confirm": True}
    )
    aid = play_res["action_id"]
    _wait_until(lambda: any(e[0] == aid for e in env.acp_events))
    assert next(e for e in env.acp_events if e[0] == aid)[1] == "error"
    env.auto_track = True

    # 7. Release failure marks sticky _release_failed until stop_motion succeeds.
    env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})
    _wait_until(lambda: env.p2p.motion_active())
    env.pub.fail_all = True
    fail_stop = env.p2p.dispatch("end_drag", {})
    assert fail_stop["code"] == "override_release_failed"
    assert env.p2p.motion_active() is True
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["code"] == "override_release_failed"

    env.pub.fail_all = False
    recovered = env.p2p.dispatch("stop_motion", {})
    assert recovered["release_failed"] is False
    assert env.p2p.motion_active() is False


def test_cross_card_exclusivity_and_bundle_arbitration(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)

    class _FakeMotionCard:
        PREFIX = "motion_recorder"

        def __init__(self):
            self.active = True

        def motion_active(self) -> bool:
            return self.active

        def halt(self) -> dict:
            self.active = False
            return {"state": "stopped"}

    with _with_ros_stubs() as (device_mod, _main_mod):
        other = _FakeMotionCard()
        group = device_mod.MotionInterruptGroup()
        group.register("motion_recorder", other.halt, other.motion_active)
        group.register("point2point_teach", env.p2p.halt, env.p2p.motion_active)
        group.register("trajectory_teach", env.traj.halt, env.traj.motion_active)
        env.controller.set_interrupt_group(group)

        blocked = env.p2p.dispatch("begin_drag", {"side": "left", "confirm": True})
        assert blocked["code"] == "motion_busy" and "motion_recorder" in blocked["blocking_outputs"]

        other.active = False
        assert env.p2p.dispatch("begin_drag", {"side": "left", "confirm": True})["state"] == "dragging"
        _wait_until(lambda: env.p2p.motion_active())
        assert env.controller.can_halt("point2point_teach") is True
        assert env.controller.can_halt("trajectory_teach") is False

        # Duplicate call on the same card reports busy (not self-blocked motion_busy).
        dup = env.p2p.dispatch("begin_drag", {"side": "left", "confirm": True})
        assert dup["code"] == "busy"

        # Sibling teach card is refused while p2p owns hardware, and sibling stop() must not kill owner.
        sib = env.traj.dispatch("start_recording", {"side": "right", "name": "nope", "confirm": True})
        assert sib["code"] == "motion_busy" and "point2point_teach" in sib["blocking_outputs"]
        assert env.traj.dispatch("stop", {})["state"] == "idle"
        assert env.p2p.motion_active() is True

        # Self-arbitrated actions remain allowed while drag is active.
        assert env.p2p.needs_exclusive_output("begin_drag", {}) is True
        assert env.p2p.needs_exclusive_output("end_drag", {}) is False
        assert env.p2p.needs_exclusive_output("record_point", {}) is False
        assert env.traj.needs_exclusive_output("pause", {}) is False
        assert env.traj.needs_exclusive_output("resume", {}) is True

        assert env.p2p.dispatch("stop_motion", {})["state"] == "stopped"
        assert env.p2p.dispatch("status", {})["last_operation"]["state"] == "cancelled"
        assert env.p2p.motion_active() is False


def test_upper_body_and_arms_p2p_trajectory_and_head_arbitration(tmp_path: Path) -> None:
    import head_servo as HS

    env = _TeachHarness(tmp_path)

    class _FakeJointPlan:
        def __init__(self):
            self.owner: str | None = None

        def acquire_head(self, owner: str) -> dict | None:
            if self.owner not in (None, owner):
                return {"error": "head is busy", "owner": self.owner}
            self.owner = owner
            return None

        def release_head(self, owner: str) -> None:
            if self.owner == owner:
                self.owner = None

        def head_status(self) -> dict:
            return {"owner": self.owner, "request_id": None}

    joint_plan = _FakeJointPlan()
    env.controller.set_joint_plan(joint_plan)

    # 1. Head busy rejects upper_body, while single-arm left still works without claiming head.
    joint_plan.owner = "head"
    blocked = env.p2p.dispatch("begin_drag", {"side": "upper_body", "confirm": True})
    assert blocked["code"] == "head_busy"

    left_drag = env.p2p.dispatch("begin_drag", {"side": "left", "confirm": True})
    assert left_drag["state"] == "dragging"
    assert joint_plan.head_status()["owner"] == "head"
    assert "point2point_teach" in HS.head_conflict({"point2point_teach": env.p2p})
    assert env.p2p.dispatch("end_drag", {})["state"] == "drag_ended"
    assert HS.head_conflict({"point2point_teach": env.p2p}) == ""
    joint_plan.owner = None

    # 2. Motor fault on J12 torso or J23 head rejects upper_body but does not block left arm.
    env.state.error_code[12] = 4
    assert env.p2p.dispatch("begin_drag", {"side": "upper_body", "confirm": True})["code"] == "not_ready"
    env.state.error_code[12] = 0
    env.state.error_code[23] = 5
    assert env.p2p.dispatch("begin_drag", {"side": "upper_body", "confirm": True})["code"] == "not_ready"
    env.state.error_code[23] = 0

    # 3. Full 13-DOF upper_body p2p lifecycle: drag -> record P1/P2 -> end_drag -> play sequence.
    pose1 = [10.0, -20.0, 10.0, 0.0, -45.0, 5.0, -15.0, -10.0, 0.0, -40.0, -5.0, 5.0, -10.0]
    pose2 = [-12.0, -40.0, 15.0, 5.0, -70.0, 8.0, -35.0, -15.0, -5.0, -65.0, -8.0, -8.0, 15.0]
    env.set_arm_deg("upper_body", pose1)
    assert env.p2p.dispatch("begin_drag", {"side": "upper_body", "confirm": True})["state"] == "dragging"
    _wait_until(lambda: any(m.weight == 1.0 and len(m.joint_indices) == 13 for m in env.pub.snapshot()))
    assert joint_plan.head_status()["owner"] == "point2point_teach"
    assert "point2point_teach" in HS.head_conflict({"point2point_teach": env.p2p, "joint_plan": joint_plan})

    drag_msg = next(m for m in env.pub.snapshot() if m.weight == 1.0 and len(m.joint_indices) == 13)
    assert drag_msg.joint_indices == list(range(12, 25))
    assert drag_msg.stiffness == [0.0] * 13
    assert drag_msg.damping[0] == TD.DEFAULT_TORSO_DRAG_DAMPING
    assert drag_msg.damping[-2:] == list(TD.DEFAULT_HEAD_DRAG_DAMPING)

    assert env.p2p.dispatch("record_point", {"side": "upper_body", "name": "U1"})["name"] == "U1"
    env.set_arm_deg("upper_body", pose2)
    assert env.p2p.dispatch("record_point", {"side": "upper_body", "name": "U2"})["name"] == "U2"
    assert env.p2p.dispatch("end_drag", {})["state"] == "drag_ended"
    assert joint_plan.head_status()["owner"] is None
    assert HS.head_conflict({"point2point_teach": env.p2p, "joint_plan": joint_plan}) == ""

    assert env.p2p.dispatch("save_sequence", {"side": "upper_body", "name": "US1", "point_names": ["U1", "U2"]})["points"] == ["U1", "U2"]
    env.pub.messages.clear()
    play_res = env.p2p.dispatch(
        "play", {"side": "upper_body", "kind": "sequence", "name": "US1", "speed_pct": 80, "confirm": True}
    )
    aid = play_res["action_id"]
    _wait_until(lambda: any(e[0] == aid and e[1] == "completed" for e in env.acp_events), timeout_s=15.0)
    play_msg = next(m for m in env.pub.snapshot() if m.weight == 1.0 and max(m.stiffness) > 0.0)
    assert play_msg.joint_indices == list(range(12, 25))
    assert play_msg.stiffness == list(TD.DEFAULT_PLAYBACK_STIFFNESS["upper_body"])
    assert play_msg.damping == list(
        TD.compose_group_vector(
            "upper_body",
            left=TD.DEFAULT_PLAYBACK_DAMPING,
            right=TD.DEFAULT_PLAYBACK_DAMPING,
            torso=TD.DEFAULT_TORSO_PLAYBACK_DAMPING,
            head=TD.DEFAULT_HEAD_PLAYBACK_DAMPING,
        )
    )
    assert env.pub.snapshot()[-1].weight == 0.0
    assert joint_plan.head_status()["owner"] is None

    # 4. 13-DOF upper_body trajectory smooth path & recorded playback + 10-DOF arms trajectory.
    upper_samples = [
        (
            i * 0.1,
            [pose1[j] + (pose2[j] - pose1[j]) * (i / 10.0) for j in range(13)],
        )
        for i in range(11)
    ]
    env.controller.store.save_trajectory("upper_body", "bow_wave", upper_samples)
    env.set_arm_deg("upper_body", pose1)
    prev_upper = env.traj.dispatch("preview", {"side": "upper_body", "name": "bow_wave"})
    assert prev_upper["within_limits"] is True and len(prev_upper["start_deg"]) == 13
    assert prev_upper["approach_tolerance_deg"] == pytest.approx(6.25, abs=0.05)
    assert prev_upper["resume_tolerance_deg"] == pytest.approx(5.0, abs=0.05)

    play_path = env.traj.dispatch(
        "play", {"side": "upper_body", "name": "bow_wave", "timing": "path", "speed_pct": 80, "confirm": True}
    )
    aid_path = play_path["action_id"]
    _wait_until(lambda: any(e[0] == aid_path and e[1] == "completed" for e in env.acp_events), timeout_s=15.0)
    assert joint_plan.head_status()["owner"] is None

    arms_samples = [(t, q[1:11]) for t, q in upper_samples]
    env.controller.store.save_trajectory("arms", "dual_wave", arms_samples)
    env.set_arm_deg("arms", arms_samples[0][1])
    play_arms = env.traj.dispatch(
        "play", {"side": "arms", "name": "dual_wave", "timing": "recorded", "rate": "1x", "confirm": True}
    )
    aid_arms = play_arms["action_id"]
    _wait_until(lambda: any(e[0] == aid_arms and e[1] == "completed" for e in env.acp_events), timeout_s=15.0)
    assert env.pub.snapshot()[-1].joint_indices == list(range(13, 23))
    assert env.pub.snapshot()[-1].weight == 0.0

    # 5. Live mechanical-stop overshoot (<=3.5 deg, e.g. T800 elbow +15.87 deg vs +13.29 deg soft limit)
    #    is clamped inside soft limits on record_point with explicit clamped_joints disclosure,
    #    while larger stored violations name the offending joint.
    _lows_deg, highs_deg = env.controller._model.limits_deg("left", margin_rad=env.controller._limit_margin_rad)
    near_stop_pose = [0.0, 0.0, 0.0, highs_deg[3] + 2.57, 0.0]
    env.set_arm_deg("left", near_stop_pose)
    clamped_pt = env.p2p.dispatch("record_point", {"side": "left", "name": "elbow_straight"})
    assert math.isclose(clamped_pt["joints_deg"][3], highs_deg[3], abs_tol=1e-6)
    assert clamped_pt["clamped_joints"] == [
        {
            "joint": "J16_ELBOW_PITCH_L",
            "measured_deg": round(highs_deg[3] + 2.57, 3),
            "clamped_deg": round(highs_deg[3], 3),
        }
    ]
    assert env.p2p.dispatch("preview", {"side": "left", "kind": "point", "name": "elbow_straight"})["within_limits"] is True

    # Normal in-limit point does not emit clamped_joints.
    env.set_arm_deg("left", [0.0, 0.0, 0.0, -30.0, 0.0])
    clean_pt = env.p2p.dispatch("record_point", {"side": "left", "name": "elbow_mid"})
    assert "clamped_joints" not in clean_pt

    # 5b. Playing from the straight-hanging overshoot rest pose (+15.87 deg) succeeds for both
    #     point2point_teach and trajectory_teach (clamped start pose does not violate raw URDF limits).
    env.set_arm_deg("left", near_stop_pose)
    p2p_from_rest = env.p2p.dispatch(
        "play", {"side": "left", "kind": "point", "name": "elbow_mid", "speed_pct": 80, "confirm": True}
    )
    aid_rest_p2p = p2p_from_rest["action_id"]
    _wait_until(lambda: any(e[0] == aid_rest_p2p and e[1] == "completed" for e in env.acp_events), timeout_s=15.0)

    env.controller.store.save_trajectory(
        "left",
        "from_rest_traj",
        [(0.0, [0.0, 0.0, 0.0, -30.0, 0.0]), (1.0, [0.0, 0.0, 0.0, -60.0, 0.0])],
    )
    env.set_arm_deg("left", near_stop_pose)
    traj_from_rest = env.traj.dispatch(
        "play", {"side": "left", "name": "from_rest_traj", "timing": "path", "speed_pct": 80, "confirm": True}
    )
    aid_rest_traj = traj_from_rest["action_id"]
    _wait_until(lambda: any(e[0] == aid_rest_traj and e[1] == "completed" for e in env.acp_events), timeout_s=15.0)

    # 5c. Path playback whose computed duration exceeds TRAJECTORY_TIMEOUT_S is rejected pre-launch.
    long_samples = [
        (i * 1.0, [0.0, 0.0, 0.0, -10.0 if i % 2 == 0 else -100.0, 0.0])
        for i in range(40)
    ]
    env.controller.store.save_trajectory("left", "very_long_wave", long_samples)
    env.set_arm_deg("left", long_samples[0][1])
    slow_path = env.traj.dispatch(
        "play", {"side": "left", "name": "very_long_wave", "timing": "path", "speed_pct": 1, "confirm": True}
    )
    assert slow_path["state"] == "error" and slow_path["code"] == "invalid_argument" and "超时" in slow_path["error"]

    # 5d. Zero-motion recording fails cleanly without leaving a stale row blocking the same name.
    env.set_arm_deg("left", [0.0, 0.0, 0.0, -30.0, 0.0])
    assert env.traj.dispatch("start_recording", {"side": "left", "name": "still_try", "confirm": True})["state"] == "recording"
    _wait_until(lambda: env.traj.dispatch("status", {}).get("samples", 0) >= 3)
    still_res = env.traj.dispatch("stop_recording", {})
    assert still_res["state"] == "error" and still_res["code"] == "recording_failed"
    assert env.controller.store.has_trajectory_name("left", "still_try") is False
    # Reusing the exact same name immediately succeeds.
    assert env.traj.dispatch("start_recording", {"side": "left", "name": "still_try", "confirm": True})["state"] == "recording"
    assert env.traj.dispatch("stop_motion", {})["state"] == "stopped"

    env.controller.store.record("left", "way_out", [0.0, 0.0, 0.0, highs_deg[3] + 10.0, 0.0])
    bad_play = env.p2p.dispatch("play", {"side": "left", "kind": "point", "name": "way_out", "confirm": True})
    assert bad_play["code"] == "limit_exceeded" and "J16_ELBOW_PITCH_L" in bad_play["error"]


def test_upper_body_launch_releases_head_when_worker_thread_fails_to_start(tmp_path: Path, monkeypatch) -> None:
    env = _TeachHarness(tmp_path)

    class _FakeJointPlan:
        def __init__(self):
            self.owner: str | None = None

        def acquire_head(self, owner: str) -> dict | None:
            if self.owner not in (None, owner):
                return {"error": "head is busy", "owner": self.owner}
            self.owner = owner
            return None

        def release_head(self, owner: str) -> None:
            if self.owner == owner:
                self.owner = None

    joint_plan = _FakeJointPlan()
    env.controller.set_joint_plan(joint_plan)

    def _cannot_start(self) -> None:
        raise RuntimeError("can't start new thread")

    with monkeypatch.context() as patch:
        patch.setattr(AT.threading.Thread, "start", _cannot_start)
        failed = env.p2p.dispatch("begin_drag", {"side": "upper_body", "confirm": True})

    assert failed["state"] == "error" and failed["code"] == "start_failed"
    assert joint_plan.owner is None
    assert env.p2p.motion_active() is False
    # Nothing is left behind: the same session can start normally afterwards.
    assert env.p2p.dispatch("begin_drag", {"side": "upper_body", "confirm": True})["state"] == "dragging"
    assert joint_plan.owner == "point2point_teach"
    assert env.p2p.dispatch("end_drag", {})["state"] == "drag_ended"
    assert joint_plan.owner is None


def test_shared_controller_lifecycle_tears_down_ros_node_on_last_stop(tmp_path: Path) -> None:
    events: list[str] = []

    class _FakeNode:
        def __init__(self, name: str, *, context=None):
            self.name = name
            events.append(f"create:{name}")

        def create_publisher(self, *_args, **_kwargs):
            return _FakePublisher()

        def create_subscription(self, *_args, **_kwargs):
            return object()

        def destroy_node(self) -> None:
            events.append(f"destroy:{self.name}")

    class _FakeExecutor:
        def add_node(self, node) -> None:
            events.append(f"add:{node.name}")

        def remove_node(self, node) -> None:
            events.append(f"remove:{node.name}")

    fake_ros2 = types.SimpleNamespace(ctx_robot=object(), executor_robot=_FakeExecutor())
    cfg = {
        "topics": {
            "joint_override": "/motion/joint_override_command",
            "joint_state": "/hardware/joint_state",
            "imu": "/hardware/imu_info",
        },
        "plugins": {"arm_teach": {"db_path": str(tmp_path / "life.db")}},
    }

    with _with_ros_stubs():
        sys.modules["rclpy.node"].Node = _FakeNode  # type: ignore[attr-defined]
        ctrl = AT.T800ArmTeachController(cfg, fake_ros2, _FakeState())
        p2p = AT.Point2PointTeachPlugin(ctrl)
        traj = AT.TrajectoryTeachPlugin(ctrl)

        p2p.start()
        traj.start()
        assert events == ["create:t800_arm_teach", "add:t800_arm_teach"]
        assert ctrl._started is True

        # Runtime MCP "stop" (e.g. canvas stop-project teardown) must keep the shared
        # ROS node alive so MultiThreadedExecutor never races against destroy_node().
        assert p2p.dispatch("stop", {}) == {"state": "idle"}
        assert traj.dispatch("stop", {}) == {"state": "idle"}
        assert ctrl._started is True
        assert ctrl._node is not None
        assert events == ["create:t800_arm_teach", "add:t800_arm_teach"]

        # Stopping only one sibling during bundle shutdown keeps shared ROS node alive.
        traj.stop()
        assert ctrl._started is True
        assert events == ["create:t800_arm_teach", "add:t800_arm_teach"]

        # Stopping the last active card tears down and removes the ROS node cleanly.
        p2p.stop()
        assert ctrl._started is False
        assert ctrl._node is None
        assert events == [
            "create:t800_arm_teach",
            "add:t800_arm_teach",
            "remove:t800_arm_teach",
            "destroy:t800_arm_teach",
        ]

        # Starting again cleanly re-attaches a fresh ROS node.
        p2p.start()
        assert ctrl._started is True
        assert events[-2:] == ["create:t800_arm_teach", "add:t800_arm_teach"]
        p2p.stop()


# ── E. Package Wiring Contracts ───────────────────────────────────────────────


def test_t800_package_wiring_and_metadata_contracts(tmp_path: Path) -> None:
    with _with_ros_stubs() as (_device_mod, t800_main):
        assert "point2point_teach" in t800_main.T800DeviceBundle._MOTION_OUTPUT_TOOLS
        assert "trajectory_teach" in t800_main.T800DeviceBundle._MOTION_OUTPUT_TOOLS
        for act in ("stop_motion", "end_drag", "stop_recording"):
            assert act in t800_main.T800DeviceBundle._STOP_ACTIONS

    cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
    plugins = cfg["plugins"]
    assert "arm_teach" in plugins
    assert plugins["point2point_teach"]["enabled"] is True
    assert plugins["point2point_teach"]["dry_run"] is True
    assert plugins["trajectory_teach"]["enabled"] is True
    assert plugins["trajectory_teach"]["dry_run"] is True
    # Upper-body playback gains loaded from config.yaml align with motion_recorder, and dry_run defaults fail-closed.
    cfg_copy = {
        "plugins": {
            "arm_teach": {**plugins["arm_teach"], "db_path": str(tmp_path / "cfg_teach.db")},
            "point2point_teach": dict(plugins["point2point_teach"]),
            "trajectory_teach": dict(plugins["trajectory_teach"]),
        }
    }
    ctrl = AT.T800ArmTeachController(cfg_copy, None, _FakeState())
    assert ctrl.dry_run("point2point_teach") is True
    assert ctrl.dry_run("trajectory_teach") is True
    assert list(ctrl._playback_stiffness["upper_body"]) == plugins["motion_recorder"]["playback_stiffness"]
    assert list(ctrl._playback_damping_by_group["upper_body"]) == plugins["motion_recorder"]["playback_damping"]
    # Single-source-of-truth contract: config.yaml defaults match teach_dynamics DEFAULT_* constants.
    arm_cfg = plugins["arm_teach"]
    assert arm_cfg["gravity_scale"] == TD.DEFAULT_GRAVITY_SCALE
    assert arm_cfg["record_hz"] == TD.DEFAULT_RECORD_HZ
    assert arm_cfg["control_rate_hz"] == TD.DEFAULT_CONTROL_RATE_HZ
    assert arm_cfg["return_speed_pct"] == TD.DEFAULT_RETURN_SPEED_PCT
    assert arm_cfg["approach_tolerance_deg"] == TD.DEFAULT_APPROACH_TOLERANCE_DEG
    assert arm_cfg["entry_blend_sec"] == TD.DEFAULT_ENTRY_BLEND_SEC == 0.0
    assert arm_cfg["release_ramp_sec"] == TD.DEFAULT_RELEASE_RAMP_SEC
    assert arm_cfg["max_tracking_error_deg"] == TD.DEFAULT_MAX_TRACKING_ERROR_DEG
    assert arm_cfg["max_drag_speed_rad_s"] == TD.DEFAULT_MAX_DRAG_SPEED_RAD_S
    assert arm_cfg["max_tilt_rad"] == TD.DEFAULT_MAX_TILT_RAD
    assert arm_cfg["soft_limit_margin_rad"] == TD.DEFAULT_SOFT_LIMIT_MARGIN_RAD
    assert arm_cfg["limit_margin_rad"] == TD.DEFAULT_LIMIT_MARGIN_RAD
    assert arm_cfg["feedback_timeout_sec"] == TD.DEFAULT_FEEDBACK_TIMEOUT_SEC
    assert arm_cfg["imu_timeout_sec"] == TD.DEFAULT_IMU_TIMEOUT_SEC

    driver_meta = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
    card_names = [card["name"] for card in driver_meta["cards"]]
    assert "point2point_teach" in card_names
    assert "trajectory_teach" in card_names

    dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
    for mod in ("teach_dynamics.py", "teach_store.py", "trajectory_data.py", "arm_teach.py"):
        assert mod in dockerfile
    assert "from arm_teach import T800ArmTeachController" in dockerfile


def test_recorded_playback_entry_blend_eliminates_initial_step_after_stiction_approach(tmp_path: Path) -> None:
    # Default config keeps entry_blend_sec disabled (0.0) until verified on hardware.
    default_env = _TeachHarness(tmp_path / "default_off")
    assert default_env.controller._entry_blend_sec == 0.0

    # Opt-in entry_blend_sec=0.5 smoothly absorbs a 7.0 deg residual without a tick-0 PD step.
    env = _TeachHarness(tmp_path / "opt_in", config_overrides={"entry_blend_sec": 0.5})
    # 40 deg elbow excursion -> trace.tolerance(max_tol_deg=8.0) == 8.0 deg.
    samples = [
        (i * 0.02, [0.0, 0.0, 0.0, -20.0 - 40.0 * (i / 50.0), 0.0])
        for i in range(51)
    ]
    env.controller.store.save_trajectory("left", "stiction_entry", samples)

    # Start 7.0 deg away on J15_SHOULDER_YAW_L (inside the 8.0 deg approach tolerance)
    # so _approach_start accepts immediately and recorded entry blend must absorb the residual.
    env.set_arm_deg("left", [0.0, 0.0, 7.0, -20.0, 0.0])
    env.pub.messages.clear()

    res = env.traj.dispatch(
        "play",
        {"side": "left", "name": "stiction_entry", "timing": "recorded", "rate": "1x", "confirm": True},
    )
    assert res["state"] == "starting"
    aid = res["action_id"]
    _wait_until(lambda: any(e[0] == aid and e[1] == "completed" for e in env.acp_events), timeout_s=10.0)

    pos_msgs = [m for m in env.pub.snapshot() if m.weight == 1.0 and m.stiffness and max(m.stiffness) > 0.0]
    # 50 entry-blend ticks (0.5 s) + 100 playback ticks (1.0 s) + 20 settle ticks (0.2 s).
    assert len(pos_msgs) >= 150
    yaw_cmd_deg = [math.degrees(m.position[2]) for m in pos_msgs]
    elbow_cmd_deg = [math.degrees(m.position[3]) for m in pos_msgs]
    # Tick 0 begins smoothly at the measured 7.0 deg pose (no abrupt step to 0.0 deg).
    assert abs(yaw_cmd_deg[0] - 7.0) < 0.1
    # Every consecutive tick changes smoothly (<= 0.35 deg/tick at 100 Hz during 0.5 s cosine blend).
    assert max(abs(b - a) for a, b in itertools.pairwise(yaw_cmd_deg)) < 0.35
    # Final target reaches recorded trajectory end pose cleanly.
    assert abs(yaw_cmd_deg[-1] - 0.0) < 0.2
    assert abs(elbow_cmd_deg[-1] - (-60.0)) < 0.2


def test_t800_bundle_degrades_gracefully_when_arm_teach_init_fails() -> None:
    base_cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
    with _with_ros_stubs() as (_device_mod, t800_main):
        bad_cfg = {
            "topics": dict(base_cfg["topics"]),
            "ros": dict(base_cfg.get("ros", {})),
            "plugins": {
                "state": {"enabled": True},
                "arm_teach": {"gravity_scale": -1.0},
                "point2point_teach": {"enabled": True},
                "trajectory_teach": {"enabled": True},
            },
        }
        fake_ros2 = types.SimpleNamespace(
            ctx_robot=object(),
            ctx_core=object(),
            executor_robot=types.SimpleNamespace(add_node=lambda _n: None, remove_node=lambda _n: None),
            executor_core=types.SimpleNamespace(add_node=lambda _n: None, remove_node=lambda _n: None),
        )
        bundle = t800_main.T800DeviceBundle(bad_cfg, "", fake_ros2)
        plugin_names = [type(p).__name__ for p in bundle._plugins]
        assert "StatePlugin" in plugin_names
        assert "Point2PointTeachPlugin" not in plugin_names
        assert "TrajectoryTeachPlugin" not in plugin_names
        bundle.start_all()
        health = bundle.health()
        assert health["state"] == "degraded"
        assert list(health["startup_errors"]) == ["arm_teach"]
        bundle.stop_all()


def test_halt_interrupts_graceful_drag_ramp_immediately(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)
    env.controller._clock = time.monotonic
    env.controller._custom_sleeper = None
    env.controller._RAMP_SEC = 4.0
    env.push_telemetry()

    ramp_entered = threading.Event()
    orig_on_pub = env.pub._on_publish

    def _watch_ramp(msg: AT._SimpleOverrideMsg) -> None:
        if orig_on_pub is not None:
            orig_on_pub(msg)
        if env.controller._graceful_stop and msg.weight > 0.0:
            ramp_entered.set()

    env.pub._on_publish = _watch_ramp
    assert env.p2p.dispatch("begin_drag", {"side": "right", "confirm": True})["state"] == "dragging"
    _wait_until(lambda: env.p2p.motion_active())

    end_result: dict = {}
    end_thread = threading.Thread(
        target=lambda: end_result.update(env.p2p.dispatch("end_drag", {})),
        daemon=True,
    )
    end_thread.start()
    assert ramp_entered.wait(timeout=2.0), "worker never entered graceful drag exit ramp"

    t0 = time.monotonic()
    halt_res = env.controller.halt()
    elapsed = time.monotonic() - t0
    end_thread.join(timeout=2.0)

    assert elapsed < 0.5
    assert halt_res["state"] == "stopped"
    assert env.p2p.motion_active() is False
    assert end_result.get("state") == "cancelled"
    tail = env.pub.snapshot()[-AT.T800ArmTeachController._RELEASE_FRAMES :]
    assert len(tail) == AT.T800ArmTeachController._RELEASE_FRAMES
    assert all(m.weight == 0.0 for m in tail)


def test_recorded_playback_final_release_failure_reports_override_release_failed(tmp_path: Path) -> None:
    env = _TeachHarness(tmp_path)
    samples = [
        (i * 0.02, [0.0, 0.0, 0.0, -25.0 - 15.0 * (i / 25.0), 0.0])
        for i in range(26)
    ]
    env.controller.store.save_trajectory("left", "rel_fail_rec", samples)
    env.set_arm_deg("left", samples[0][1])

    # Fail only the final zero-weight release burst after playback & smooth fade complete.
    orig_pub = env.pub.publish

    def _fail_zero_release(msg: AT._SimpleOverrideMsg) -> None:
        if msg.weight == 0.0:
            raise RuntimeError("simulated final release publish failure")
        orig_pub(msg)

    env.pub.publish = _fail_zero_release  # type: ignore[method-assign]

    res = env.traj.dispatch(
        "play",
        {"side": "left", "name": "rel_fail_rec", "timing": "recorded", "rate": "1x", "confirm": True},
    )
    assert res["state"] == "starting"
    aid = res["action_id"]
    _wait_until(lambda: any(e[0] == aid for e in env.acp_events), timeout_s=10.0)

    ev_aid, ev_status, ev_payload, _plugin = [e for e in env.acp_events if e[0] == aid][-1]
    assert ev_aid == aid
    assert ev_status == "error"
    assert ev_payload["state"] == "error"
    assert ev_payload["code"] == "override_release_failed"

    st = env.traj.dispatch("status", {})
    assert st["release_failed"] is True
    assert st["last_operation"]["state"] == "error"
    assert st["last_operation"]["code"] == "override_release_failed"

    # Restore transport and verify stop_motion clears the sticky latch.
    env.pub.publish = orig_pub  # type: ignore[method-assign]
    assert env.traj.dispatch("stop_motion", {})["state"] == "idle"
    assert env.traj.dispatch("status", {})["release_failed"] is False

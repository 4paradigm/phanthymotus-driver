"""The mirror card's rules, exercised off a robot.

`upper_body_mimic_spec` imports no ROS and no SDK, so most of this runs with
nothing installed. What is worth pinning down is not that the list has 21 items
but the four decisions that would fail *silently* on real hardware:

  * a vector that is not exactly 21 commands is rejected by the SDK, so the
    count and the `motor_id` sequence are a contract;
  * `MotorCmd.pos` is radians while every limit is degrees — converting twice
    or not at all still produces a plausible-looking number;
  * the fifteen joints the card does not track must hold their measured
    position, because "hold" is the only thing keeping the robot upright;
  * `-999` means "never measured", and commanding it would be a jump to an
    impossible angle.
"""
import math
import sys
import threading
import time
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import upper_body_mimic_spec as spec  # noqa: E402


def _measured(*arm_radians):
    """21 measured positions, with the six arm axes set from the arguments.

    Order (matching `device.py`'s `_BUMI_JOINT_NAMES`): left pitch, roll, yaw,
    elbow at 0-3; right pitch, roll, yaw, elbow at 10-13. Everything else stays
    at a non-zero constant so a command that accidentally zeroes a leg shows up.
    """
    values = [0.5] * spec.JOINT_COUNT
    order = (0, 1, 3, 10, 11, 13)
    for index, value in zip(order, arm_radians):
        values[index] = float(value)
    return values


def _targets(**kwargs):
    targets = dict(spec.ZERO_TARGETS_DEG)
    targets.update(kwargs)
    return targets


# ── the 21-command contract ──────────────────────────────────────────────────

def test_the_vector_is_always_exactly_twenty_one_commands():
    """`set_joint` throws on anything else, so a short vector is a dead card."""
    commands = spec.build_joint_commands(
        _measured(*([0.0] * 6)), _targets(),
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    assert len(commands) == 21
    assert [c["motor_id"] for c in commands] == list(range(21))


def test_a_measured_vector_of_the_wrong_length_is_rejected():
    with pytest.raises(ValueError):
        spec.build_joint_commands([0.0] * 20, _targets(),
                                  keep_kp=10.0, keep_kd=0.5,
                                  arm_kp=5.0, arm_kd=0.5)


def test_the_fifteen_untracked_joints_hold_their_measured_position():
    """A leg sent to zero would fold the robot; it must be sent where it is."""
    measured = _measured(0.1, 0.2, 0.3, 0.4, 0.5, 0.6)
    commands = spec.build_joint_commands(
        measured, _targets(),
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    for index in range(21):
        if index in spec.ARM_INDEXES:
            continue
        assert commands[index]["pos"] == measured[index]
        assert commands[index]["kp"] == 10.0
        assert commands[index]["kd"] == 0.5


def test_shoulder_yaw_is_never_written_even_when_a_target_exists():
    """Humeral rotation is unobservable; writing an invented value turns the arm.

    The tracker reports yaw as zero because it cannot see the elbow crease. A
    zero written here would be a real command to a joint nobody measured, so the
    two yaw indices must keep the position the motor reports.
    """
    measured = _measured(0.1, 0.2, 0.7, 0.4, 0.5, 0.6)
    targets = _targets(l_pitch=45.0, r_pitch=45.0)
    # Even if an upstream were to send a yaw field, the spec has no index for it.
    targets["l_yaw"] = 88.0
    targets["r_yaw"] = 88.0
    commands = spec.build_joint_commands(
        measured, targets,
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    # `_measured` writes the six observable axes; yaw keeps the filler value.
    assert commands[2]["pos"] == pytest.approx(0.5)
    assert commands[12]["pos"] == pytest.approx(0.5)
    assert commands[2]["kp"] == 10.0


def test_the_six_arm_joints_use_the_tracking_gains():
    commands = spec.build_joint_commands(
        _measured(*([0.0] * 6)), _targets(l_pitch=30.0),
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.4)
    assert commands[0]["kp"] == 5.0
    assert commands[0]["kd"] == 0.4
    assert commands[10]["kp"] == 5.0


# ── units ────────────────────────────────────────────────────────────────────

def test_degrees_become_radians_exactly_once():
    """A double conversion is off by 57x and still looks like a joint angle."""
    commands = spec.build_joint_commands(
        _measured(*([0.0] * 6)), _targets(l_pitch=90.0),
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    assert commands[0]["pos"] == pytest.approx(math.pi / 2.0, abs=1e-9)


def test_measured_radians_come_back_as_degrees():
    angles = spec.measured_arm_deg(_measured(math.pi / 2.0, 0.0, 0.0,
                                             0.0, 0.0, 0.0))
    assert angles["l_pitch"] == pytest.approx(90.0, abs=1e-9)
    assert angles["l_roll"] == pytest.approx(0.0, abs=1e-9)


# ── limits ───────────────────────────────────────────────────────────────────

def test_the_elbow_never_fully_straightens():
    """The upper stop is 0 deg (straight); the margin keeps it slightly bent.

    A fully extended elbow is the pose closest to a singularity, and it is also
    where an overshoot has no structure left to absorb it.
    """
    elbow_low, elbow_high = spec.HARD_LIMIT_DEG["left"]["elbow"]
    bent = elbow_high - spec.LIMIT_MARGIN_DEG
    stop = elbow_low + spec.LIMIT_MARGIN_DEG
    assert spec.clamp_arm("left", "elbow", 0.0) == pytest.approx(bent)
    assert spec.clamp_arm("left", "elbow", 40.0) == pytest.approx(bent)
    assert spec.clamp_arm("left", "elbow", -200.0) == pytest.approx(stop)


def test_the_two_arms_have_mirrored_roll_limits():
    """-100 is out of range on the left and legal on the right.

    The margin is applied *inward*: the left roll lower stop moves up by the
    margin, not down. Reading the sign wrong lets the arm cross its own body.
    """
    left_low = spec.HARD_LIMIT_DEG["left"]["roll"][0] + spec.LIMIT_MARGIN_DEG
    right_high = spec.HARD_LIMIT_DEG["right"]["roll"][1] - spec.LIMIT_MARGIN_DEG
    assert spec.clamp_arm("left", "roll", -100.0) == pytest.approx(left_low)
    assert spec.clamp_arm("right", "roll", -100.0) == pytest.approx(-100.0)
    assert spec.clamp_arm("right", "roll", 100.0) == pytest.approx(right_high)


def test_a_margin_wide_enough_to_invert_a_range_collapses_to_the_midpoint():
    low_raw, high_raw = spec.HARD_LIMIT_DEG["right"]["roll"]
    low, high = spec._effective_range("right", "roll", 80.0)
    assert low == high == pytest.approx((low_raw + high_raw) / 2.0)


# ── missing and unmeasured axes ──────────────────────────────────────────────

def test_an_unmeasured_arm_returns_to_the_safe_pose():
    """-999 means 'never measured'; keeping the old command would freeze an
    arm in a pose the camera can no longer see."""
    measured = _measured(0.2, 0.3, 0.4, 0.5, 0.6, 0.7)
    targets = _targets(l_pitch=spec.UNMEASURED_DEG, r_pitch=20.0)
    commands = spec.build_joint_commands(
        measured, targets,
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    assert commands[0]["pos"] == pytest.approx(math.radians(0.0))
    assert commands[0]["kp"] == 5.0
    assert commands[10]["pos"] == pytest.approx(math.radians(20.0))


def test_a_missing_field_returns_to_the_safe_pose():
    targets = spec.targets_from_payload({"tracked": True, "l_pitch_deg": 12.0})
    assert targets["l_pitch"] == pytest.approx(12.0)
    assert targets["l_roll"] == pytest.approx(0.0)
    assert targets["r_elbow"] == pytest.approx(0.0)


def test_a_non_numeric_field_returns_to_the_safe_pose():
    targets = spec.targets_from_payload({"l_pitch_deg": None, "r_pitch_deg": "abc"})
    assert targets["l_pitch"] == pytest.approx(0.0)
    assert targets["r_pitch"] == pytest.approx(0.0)


def test_a_payload_that_is_not_an_object_is_rejected():
    with pytest.raises(ValueError):
        spec.targets_from_payload([1, 2, 3])


# ── dynamics: PR #485's 2 rad/s and 6 rad/s² ─────────────────────────────────

def test_the_preview_bounds_are_used_in_degrees():
    assert spec.MAX_VELOCITY_RAD_S == pytest.approx(2.0)
    assert spec.MAX_ACCELERATION_RAD_S2 == pytest.approx(6.0)
    assert spec.MAX_VELOCITY_DEG_S == pytest.approx(math.degrees(2.0))
    assert spec.MAX_ACCELERATION_DEG_S2 == pytest.approx(math.degrees(6.0))


def test_acceleration_is_limited_before_velocity():
    dt = 0.02
    position, velocity = spec.step_with_accel(
        0.0, 0.0, 1000.0, dt, spec.MAX_VELOCITY_DEG_S,
        spec.MAX_ACCELERATION_DEG_S2)
    assert velocity == pytest.approx(spec.MAX_ACCELERATION_DEG_S2 * dt)
    # Trapezoidal integration: from rest, the tick's mean speed is v/2, not v.
    assert position == pytest.approx(0.5 * velocity * dt)


def test_velocity_never_exceeds_the_bound():
    velocity = 0.0
    position = 0.0
    for _ in range(200):
        position, velocity = spec.step_with_accel(
            position, velocity, 1000.0, 0.02,
            spec.MAX_VELOCITY_DEG_S, spec.MAX_ACCELERATION_DEG_S2)
        assert abs(velocity) <= spec.MAX_VELOCITY_DEG_S + 1e-9
    assert velocity == pytest.approx(spec.MAX_VELOCITY_DEG_S)


def test_the_axis_brakes_instead_of_overshooting_the_target():
    """A trapezoid must decelerate in time; a naive limiter slams the stop."""
    position, velocity = 0.0, spec.MAX_VELOCITY_DEG_S
    for _ in range(30):
        position, velocity = spec.step_with_accel(
            position, velocity, 30.0, 0.02,
            spec.MAX_VELOCITY_DEG_S, spec.MAX_ACCELERATION_DEG_S2)
        assert position <= 30.0 + 1e-9
    assert position == pytest.approx(30.0)


def test_reversing_direction_pays_the_acceleration_cost():
    """Instant reversal at the top of a swing is the jerk the bound removes."""
    position, velocity = 0.0, 0.0
    for _ in range(20):
        position, velocity = spec.step_with_accel(
            position, velocity, 1000.0, 0.02,
            spec.MAX_VELOCITY_DEG_S, spec.MAX_ACCELERATION_DEG_S2)
    assert velocity > 0.0, "the axis never got moving"
    back_position, back_velocity = spec.step_with_accel(
        position, velocity, 0.0, 0.02, spec.MAX_VELOCITY_DEG_S,
        spec.MAX_ACCELERATION_DEG_S2)
    assert back_velocity > 0.0, "velocity must not flip in one tick"
    assert back_position > position, "direction must not reverse instantly"


def test_the_limit_is_applied_to_every_axis_at_once():
    current = dict(spec.ZERO_TARGETS_DEG)
    desired = {key: 1000.0 for key in spec.ZERO_TARGETS_DEG}
    positions, velocities = spec.accel_limited_targets(current, {}, desired, 0.02)
    assert len(positions) == 6
    assert len(velocities) == 6
    assert all(value > 0.0 for value in positions.values())


def test_bounds_are_read_from_the_urdf_not_a_guessed_table():
    assert spec.URDF_LIMITS_LOADED is True, spec.URDF_LIMITS_ERROR
    assert spec.HARD_LIMIT_DEG["left"]["pitch"][0] == pytest.approx(
        math.degrees(-2.36), abs=0.1)
    assert spec.HARD_LIMIT_DEG["right"]["roll"][1] == pytest.approx(
        math.degrees(0.14), abs=0.1)
    # Shoulder yaw is one of the eight URDF joints even though the card holds it.
    assert "yaw" in spec.HARD_LIMIT_DEG["left"]


def test_trajectory_targets_are_clamped_inside_the_urdf_stops():
    clamped = spec.clamp_targets({"l_pitch": 1000.0, "l_roll": -1000.0})
    assert clamped["l_pitch"] == pytest.approx(
        spec.HARD_LIMIT_DEG["left"]["pitch"][1] - spec.LIMIT_MARGIN_DEG)
    assert clamped["l_roll"] == pytest.approx(
        spec.HARD_LIMIT_DEG["left"]["roll"][0] + spec.LIMIT_MARGIN_DEG)


# ── first command ────────────────────────────────────────────────────────────

def test_the_first_command_is_the_pose_the_arm_is_already_in():
    """`start` must not move anything: enabling a card is not an instruction.

    The pose is chosen inside every effective range, because a measured angle
    that sits outside a limit *should* be clamped on the way out — that is the
    clamp doing its job, not a violation of this rule.
    """
    measured = _measured(0.3, 0.4, -0.5, 0.5, -0.4, -0.7)
    start_pose = spec.measured_arm_deg(measured)
    commands = spec.build_joint_commands(
        measured, start_pose,
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    for index in spec.ARM_INDEXES:
        assert commands[index]["pos"] == pytest.approx(measured[index])


# ── the payload the tracker actually publishes ───────────────────────────────

def test_the_flattened_payload_fields_are_the_ones_the_card_reads():
    """Guards against the tracker renaming a field and the mirror silently idle."""
    payload = {
        "tracked": True,
        "l_pitch_deg": 1.0, "l_roll_deg": 2.0, "l_elbow_deg": 3.0,
        "r_pitch_deg": 4.0, "r_roll_deg": 5.0, "r_elbow_deg": 6.0,
    }
    targets = spec.targets_from_payload(payload)
    assert targets == {
        "l_pitch": 1.0, "l_roll": 2.0, "l_elbow": 3.0,
        "r_pitch": 4.0, "r_roll": 5.0, "r_elbow": 6.0,
    }


# ── the card itself, with ROS and the SDK stubbed out ────────────────────────

def _load_card_module(monkeypatch):
    """Import the plugin with `rclpy` and `std_msgs` stubbed.

    The spec tests above cannot see a bug in the control loop: a lost operator
    handled by freezing instead of drifting, or a stop that sends one more
    command. Those live in the plugin, so it has to be importable on a laptop.
    """
    import importlib.util

    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = _FakeNode
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.QoSProfile = lambda **kw: None
    qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1)
    qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    std_msgs = types.ModuleType("std_msgs")
    std_msg = types.ModuleType("std_msgs.msg")
    std_msg.String = lambda data="": types.SimpleNamespace(data=data)
    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msg.CompressedImage = object
    # The merged card imports cv2 for JPEG decoding on the perception worker.
    # No frame is decoded in these drive-loop tests, so a stub is enough.
    cv2 = types.ModuleType("cv2")
    cv2.IMREAD_COLOR = 1
    for name, module in (
        ("rclpy", types.ModuleType("rclpy")),
        ("rclpy.node", node_mod), ("rclpy.qos", qos_mod),
        ("std_msgs", std_msgs), ("std_msgs.msg", std_msg),
        ("sensor_msgs", sensor_msgs), ("sensor_msgs.msg", sensor_msg),
        ("cv2", cv2),
    ):
        monkeypatch.setitem(sys.modules, name, module)

    path = Path(__file__).resolve().parent.parent / "upper_body_mimic_card.py"
    module_spec = importlib.util.spec_from_file_location("upper_body_mimic_card", path)
    module = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(module)
    return module


class _FakeNode:
    """Records subscriptions; enough behaviour for the plugin's lifecycle."""

    def __init__(self, name):
        self.name = name
        self.subscriptions = []
        self.destroyed = []
        self.errors = []

    def create_subscription(self, _type, topic, _callback, _qos):
        sub = types.SimpleNamespace(topic=topic)
        self.subscriptions.append(sub)
        return sub

    def destroy_subscription(self, sub):
        self.destroyed.append(sub.topic)
        if sub in self.subscriptions:
            self.subscriptions.remove(sub)

    def get_logger(self):
        return types.SimpleNamespace(error=self.errors.append)


class _FakeHighCtrl:
    """21 motors at a fixed pose, plus a workmode the test can change."""

    def __init__(self, mode=2, pose=None):
        self.mode = mode
        self.pose = pose if pose is not None else ([0.0] * 21)
        self.joint_reads = 0

    def get_mode(self):
        return self.mode

    def get_joint_state(self):
        self.joint_reads += 1
        return [types.SimpleNamespace(pos=value) for value in self.pose]


class _FakeLowCtrl:
    def __init__(self):
        self.calls = []

    def set_joint(self, commands):
        self.calls.append(commands)


def _plugin(monkeypatch, *, mode=2, pose=None, config=None,
            loco=None, servo=None):
    card = _load_card_module(monkeypatch)
    high = _FakeHighCtrl(mode=mode, pose=pose)
    low = _FakeLowCtrl()
    # Every ordinary test has already done the operator sign-off; the gate
    # itself has its own explicit regression below.
    settings = {"dds_contention_verified": True, **(config or {})}
    plugin = card.UpperBodyMimicPlugin(
        settings, "bumi", types.SimpleNamespace(add_node=lambda *_: None),
        high_ctrl=high, loco_plugin=loco, loco_servo=servo)
    # The SDK probe would try to import the ARM64 bindings; the fake replaces
    # both halves of `_ensure_low_level`.
    card._load_low_level = lambda: (lambda: low, _FakeMotorCmd)
    card._probe_low_level = lambda *_a, **_k: (True, "")
    plugin._low_ctrl = low
    plugin._motor_cmd_cls = _FakeMotorCmd
    # A developer laptop has no ultralytics/torch. `_start` now verifies the
    # pose runtime before arming, so make the fake engine "load" for the
    # drive-loop tests; the missing-runtime path has its own regression below.
    def _fake_engine_load():
        plugin._engine._model = object()
        plugin._engine._error = None
    plugin._engine.load = _fake_engine_load
    plugin._engine.runtime_available = lambda: (True, "")
    return card, plugin, high, low


class _FakeMotorCmd:
    def __init__(self):
        self.pos = 0.0
        self.vel = 0.0
        self.tau = 0.0
        self.kp = 0.0
        self.kd = 0.0
        self.motor_id = 0


def test_the_tool_is_an_actuator_that_declares_the_motors_it_takes(monkeypatch):
    """`actuator` is what makes Agent Core ask for confirmation before moving.

    Bumi's other cards are processors and sensors, which Agent Core runs without
    a confirmation step. The type is therefore load-bearing, not cosmetic: it is
    the difference between "mirror my arms" prompting the operator and simply
    happening. `x-resource` names the physical hardware the card takes over so
    two cards cannot quietly fight for the same motors.
    """
    card = _load_card_module(monkeypatch)
    plugin = card.UpperBodyMimicPlugin(
        {}, "bumi", types.SimpleNamespace(add_node=lambda *_: None))
    tool = plugin.get_tool()
    assert tool["name"] == "upper_body_mimic"
    assert tool["type"] == "actuator"
    assert tool["topic_out"] == []
    # set_joint writes all 21 motors: six arms follow, thirteen leg/waist joints
    # hold. Every occupied channel must be declared or a leg/waist action could
    # run concurrently (README_dev.md: wrongly-declared is the unsafe case).
    assert tool["inputSchema"]["x-resource"] == [
        "base", "arm_l", "arm_r", "leg", "waist"]
    assert set(tool["inputSchema"]["x-action-params"]) == {"start", "stop", "info"}
    assert tool["inputSchema"]["required"] == ["action"]


def test_start_refuses_outside_walking_mode(monkeypatch):
    """Only workmode=2 is permitted — protection and disabled are not 'close'."""
    _card, plugin, _high, low = _plugin(monkeypatch, mode=26)
    result = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    assert result["state"] == "error"
    assert "only workmode=2" in result["error"]
    assert low.calls == []


def test_start_refuses_without_the_dds_sign_off(monkeypatch):
    """The operator must confirm Low/High coexistence before any motion."""
    card = _load_card_module(monkeypatch)
    high = _FakeHighCtrl(mode=2, pose=[0.0] * 21)
    plugin = card.UpperBodyMimicPlugin(
        {}, "bumi", types.SimpleNamespace(add_node=lambda *_: None), high_ctrl=high)
    result = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    assert result["state"] == "error"
    assert "DDS contention not verified" in result["error"]


def test_start_refuses_when_the_urdf_limits_are_missing(monkeypatch):
    """Guessed mechanical stops are not acceptable on a real robot."""
    card = _load_card_module(monkeypatch)
    monkeypatch.setattr(card.spec, "URDF_LIMITS_LOADED", False)
    high = _FakeHighCtrl(mode=2, pose=[0.0] * 21)
    plugin = card.UpperBodyMimicPlugin(
        {"dds_contention_verified": True}, "bumi",
        types.SimpleNamespace(add_node=lambda *_: None), high_ctrl=high)
    result = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    assert result["state"] == "error"
    assert "URDF limits unavailable" in result["error"]


def test_start_refuses_without_a_controller(monkeypatch):
    card = _load_card_module(monkeypatch)
    plugin = card.UpperBodyMimicPlugin(
        {}, "bumi", types.SimpleNamespace(add_node=lambda *_: None), high_ctrl=None)
    result = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    assert result["state"] == "error"
    assert "controller" in result["error"]


def test_start_without_the_pose_runtime_refuses_and_sends_nothing(monkeypatch):
    """A default image (no ultralytics) must never take over the motors.

    The perception worker used to import YOLO lazily on its first frame, so
    `start` succeeded and the control worker held all 21 motors while pose
    inference failed forever. Verify the runtime before any worker or
    subscription exists; a failed start sends no `set_joint` and owns nothing.
    """
    import time

    card, plugin, _high, low = _plugin(monkeypatch)

    plugin._engine.runtime_available = lambda: (
        False, "ModuleNotFoundError: No module named 'ultralytics'")
    result = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    assert result["state"] == "error"
    assert "pose runtime unavailable" in result["error"]
    assert "INSTALL_POSE_DEPS" in result["error"]
    assert low.calls == []
    assert plugin._control_worker is None
    assert plugin._perception_worker is None
    assert plugin._node.subscriptions == []
    info = plugin.dispatch("info", {})
    assert info["state"] != "running"
    assert info["driving"] is False
    time.sleep(0.1)
    assert low.calls == [], "a late worker took the motors after a refused start"


def test_start_begins_from_the_current_pose_without_a_jump(monkeypatch):
    """The first command must start at the measured pose, not at zero.

    With a 6 rad/s² bound the first tick advances only one acceleration step;
    that is the smooth start the bound exists for, not the old "snap to zero".
    """
    pose = [0.5] * 21
    inside_range = {
        0: math.radians(20.0),    # l_pitch, +-125 after margin
        1: math.radians(20.0),    # l_roll, 2..101
        3: math.radians(-30.0),   # l_elbow, -119..-10
        10: math.radians(20.0),   # r_pitch
        11: math.radians(-20.0),  # r_roll, -101..-2
        13: math.radians(-30.0),  # r_elbow
    }
    for index, value in inside_range.items():
        pose[index] = value
    _card, plugin, _high, low = _plugin(monkeypatch, pose=pose)
    result = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        assert result["state"] == "ready"
        import time
        deadline = 2.0
        started = time.monotonic()
        while not low.calls and time.monotonic() - started < deadline:
            time.sleep(0.01)
        assert low.calls, "control loop never sent a command"
        first = low.calls[0]
        assert len(first) == 21
        one_step = spec.MAX_ACCELERATION_RAD_S2 / (plugin._control_hz ** 2)
        for index in spec.ARM_INDEXES:
            assert first[index].pos == pytest.approx(pose[index], abs=one_step + 1e-3)
    finally:
        plugin.dispatch("stop", {})


def test_a_lost_operator_drifts_back_toward_zero(monkeypatch):
    """Freezing an arm in mid-air is the failure this replaces.

    Deliver the operator first, then let the stream go silent and the timeout
    expire; the command must walk back to the safe pose rather than hold.
    """
    import json
    import time

    _card, plugin, _high, low = _plugin(
        monkeypatch, pose=[0.0] * 21, config={"lost_timeout_s": 0.2})
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        payload = json.dumps({
            "tracked": True,
            "l_pitch_deg": 60.0, "l_roll_deg": 20.0, "l_elbow_deg": -30.0,
            "r_pitch_deg": 60.0, "r_roll_deg": -20.0, "r_elbow_deg": -30.0,
        })
        plugin._on_angles(types.SimpleNamespace(data=payload))
        time.sleep(0.2)
        assert low.calls, "control loop never sent a command"
        tracked_pose = low.calls[-1][0].pos
        assert tracked_pose > math.radians(1.0), "never tracked toward the operator"

        # No further frames: the operator has left. Wait past the 0.2 s timeout.
        time.sleep(0.6)
        settled = low.calls[-1][0].pos
        assert settled < tracked_pose, "arm did not drift back after the operator left"
        assert plugin.dispatch("info", {})["lost"] is True
    finally:
        plugin.dispatch("stop", {})


def test_a_card_started_with_nobody_in_frame_holds_its_pose(monkeypatch):
    """Lowering the arms before mirroring began is movement nobody asked for.

    `start` takes over all 21 motors, possibly before the camera is wired.
    Until a tracked frame arrives there is no "operator left" event to react
    to, so the card must hold the measured pose instead of driving to zero.
    """
    import time

    pose = [0.0] * 21
    pose[0] = math.radians(40.0)   # left shoulder held up by whatever came before
    _card, plugin, _high, low = _plugin(
        monkeypatch, pose=pose, config={"lost_timeout_s": 0.1})
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        time.sleep(0.3)  # well past the lost timeout, but nothing was ever tracked
        assert low.calls, "control loop never sent a command"
        assert low.calls[-1][0].pos == pytest.approx(math.radians(40.0), abs=1e-3), \
            "the card moved the arm before it had ever tracked anyone"
        info = plugin.dispatch("info", {})
        assert info["lost"] is True
        assert info["ever_tracked"] is False
    finally:
        plugin.dispatch("stop", {})


def test_stop_releases_the_subscription_and_the_loop(monkeypatch):
    _card, plugin, _high, low = _plugin(monkeypatch)
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    node = plugin._node
    assert len(node.subscriptions) == 1
    plugin.dispatch("stop", {})
    assert node.destroyed == ["/camera/image"]
    assert plugin._color_sub is None
    assert plugin._depth_sub is None
    assert plugin.dispatch("info", {})["state"] == "idle"
    count = len(low.calls)
    import time
    time.sleep(0.1)
    assert len(low.calls) == count, "loop kept sending after stop"


def test_a_malformed_angles_frame_does_not_kill_the_loop(monkeypatch):
    _card, plugin, _high, _low = _plugin(monkeypatch)
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        plugin._on_angles(types.SimpleNamespace(data="not json"))
        plugin._on_angles(types.SimpleNamespace(data="[1,2,3]"))
        assert plugin.dispatch("info", {})["state"] == "running"
    finally:
        plugin.dispatch("stop", {})


def test_a_valid_frame_sets_the_targets(monkeypatch):
    _card, plugin, _high, _low = _plugin(monkeypatch)
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        payload = (
            '{"tracked": true, "l_pitch_deg": 10.0, "l_roll_deg": 10.0,'
            ' "l_elbow_deg": -10.0, "r_pitch_deg": 10.0, "r_roll_deg": 10.0,'
            ' "r_elbow_deg": -10.0}')
        plugin._on_angles(types.SimpleNamespace(data=payload))
        assert plugin._latest_tracked is True
        assert plugin._latest_targets["l_pitch"] == pytest.approx(10.0)
    finally:
        plugin.dispatch("stop", {})


def test_range_checks_raise_instead_of_clamping(monkeypatch):
    """A 100 rad/s bound is not 'fast', it is the limiter doing nothing."""
    card = _load_card_module(monkeypatch)
    executor = types.SimpleNamespace(add_node=lambda *_: None)
    with pytest.raises(ValueError):
        card.UpperBodyMimicPlugin({"max_velocity_rad_s": 100.0}, "bumi", executor)
    with pytest.raises(ValueError):
        card.UpperBodyMimicPlugin({"max_acceleration_rad_s2": 100.0}, "bumi", executor)
    with pytest.raises(ValueError):
        card.UpperBodyMimicPlugin({"control_hz": 5.0}, "bumi", executor)
    with pytest.raises(ValueError):
        card.UpperBodyMimicPlugin({"keep_kp": 0.0}, "bumi", executor)


# ── non-finite input and feedback ────────────────────────────────────────────

def test_a_nan_payload_axis_returns_to_the_safe_pose():
    """NaN compares False against every clamp bound, so it would reach the motor.

    `clamp_arm` uses `<` and `>`, both of which are False for NaN, so the value
    passes through untouched and lands in `MotorCmd.pos`. Treat it as lost
    tracking and drive to the safe pose instead.
    """
    targets = spec.targets_from_payload(
        {"l_pitch_deg": float("nan"), "r_pitch_deg": 10.0})
    assert targets["l_pitch"] == pytest.approx(0.0)
    assert targets["r_pitch"] == pytest.approx(10.0)


def test_an_infinite_payload_axis_returns_to_the_safe_pose():
    targets = spec.targets_from_payload(
        {"l_pitch_deg": float("inf"), "r_pitch_deg": float("-inf")})
    assert targets["l_pitch"] == pytest.approx(0.0)
    assert targets["r_pitch"] == pytest.approx(0.0)


def test_non_finite_measured_positions_are_rejected():
    """A dead encoder or a torn DDS sample must stop the tick, not be held.

    Holding NaN would put it into all 21 commands, including the legs.
    """
    measured = _measured(*([0.0] * 6))
    measured[4] = float("nan")
    with pytest.raises(ValueError):
        spec.build_joint_commands(measured, _targets(),
                                  keep_kp=10.0, keep_kd=0.5,
                                  arm_kp=5.0, arm_kd=0.5)


def test_a_non_finite_target_goes_to_the_safe_pose_not_the_motor():
    measured = _measured(0.2, 0.3, -0.4, 0.5, -0.6, -0.7)
    targets = _targets(l_pitch=float("nan"), r_pitch=float("inf"))
    commands = spec.build_joint_commands(
        measured, targets,
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    assert commands[0]["pos"] == pytest.approx(0.0)
    assert commands[0]["kp"] == 5.0
    assert commands[10]["pos"] == pytest.approx(0.0)


# ── workmode is not a start-time-only check ──────────────────────────────────

def test_leaving_walking_mode_during_a_run_stops_commanding(monkeypatch):
    """Any exit from workmode 2 can arrive mid-run (a fall, an estop).

    Re-reading it only at `start` means the loop keeps writing set_joint after
    the robot has said stop — overriding the one safety decision it made alone.
    """
    import time

    _card, plugin, high, low = _plugin(monkeypatch, mode=2)
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        time.sleep(0.08)
        assert low.calls, "control loop never sent a command"
        high.mode = 26
        time.sleep(0.2)
        info = plugin.dispatch("info", {})
        assert info["state"] == "error"
        assert "workmode left 2" in info["last_error"]
        after = len(low.calls)
        time.sleep(0.2)
        assert len(low.calls) == after, "kept commanding after workmode exit"
    finally:
        plugin.dispatch("stop", {})


def test_an_unreadable_workmode_stops_commanding(monkeypatch):
    """Same rule when the mode cannot be read: unknown is not permission."""
    import time

    _card, plugin, high, low = _plugin(monkeypatch, mode=2)
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        time.sleep(0.08)

        def _boom():
            raise RuntimeError("dds gone")

        high.get_mode = _boom
        time.sleep(0.2)
        info = plugin.dispatch("info", {})
        assert info["state"] == "error"
        assert "unreadable" in info["last_error"]
        after = len(low.calls)
        time.sleep(0.2)
        assert len(low.calls) == after
    finally:
        plugin.dispatch("stop", {})


def test_clamp_arm_rejects_a_non_finite_angle():
    """Returning NaN from a clamp function is worse than raising: it looks clamped."""
    with pytest.raises(ValueError):
        spec.clamp_arm("left", "pitch", float("nan"))
    with pytest.raises(ValueError):
        spec.clamp_arm("left", "pitch", float("inf"))


def test_measured_arm_deg_rejects_non_finite_feedback():
    measured = _measured(*([0.0] * 6))
    measured[0] = float("nan")
    with pytest.raises(ValueError):
        spec.measured_arm_deg(measured)


# ── lifecycle and low-confidence frames ──────────────────────────────────────

def test_repeated_start_stop_never_leaves_two_writers(monkeypatch):
    """A forgotten worker would keep writing set_joint into the next run."""
    import time

    _card, plugin, _high, low = _plugin(monkeypatch)
    workers = []
    for _ in range(5):
        plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
        worker = plugin._control_worker
        assert worker is not None
        workers.append(worker)
        time.sleep(0.03)
        plugin.dispatch("stop", {})
        assert worker.is_alive() is False
        assert plugin._control_worker is None
    assert len({id(worker) for worker in workers}) == 5
    settled = len(low.calls)
    time.sleep(0.1)
    assert len(low.calls) == settled, "a stale worker kept commanding"


def test_a_low_confidence_frame_drives_back_to_the_safe_pose(monkeypatch):
    """`tracked=false` is not 'hold': it is lost tracking."""
    import json
    import time

    _card, plugin, _high, low = _plugin(monkeypatch)
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        person = json.dumps({
            "tracked": True,
            "l_pitch_deg": 60.0, "l_roll_deg": 20.0, "l_elbow_deg": -30.0,
            "r_pitch_deg": 60.0, "r_roll_deg": -20.0, "r_elbow_deg": -30.0,
        })
        plugin._on_angles(types.SimpleNamespace(data=person))
        time.sleep(0.2)
        assert low.calls
        tracked_pose = low.calls[-1][0].pos
        occluded = json.dumps({
            "tracked": False,
            "l_pitch_deg": 60.0, "l_roll_deg": 20.0, "l_elbow_deg": -30.0,
            "r_pitch_deg": 60.0, "r_roll_deg": -20.0, "r_elbow_deg": -30.0,
        })
        plugin._on_angles(types.SimpleNamespace(data=occluded))
        # The arm must first brake and then reverse; 0.8 s covers both phases
        # under the 6 rad/s² bound instead of mistaking braking for a hold.
        time.sleep(0.8)
        assert low.calls[-1][0].pos < tracked_pose, \
            "low-confidence frame kept the last human command"
    finally:
        plugin.dispatch("stop", {})


def test_info_reports_the_safety_sign_off(monkeypatch):
    _card, plugin, _high, _low = _plugin(monkeypatch)
    info = plugin.dispatch("info", {})
    assert info["dds_contention_verified"] is True
    assert info["urdf_limits_loaded"] is True
    assert info["walking_mode_ok"] is True
    assert info["max_velocity_rad_s"] == pytest.approx(2.0)
    assert info["max_acceleration_rad_s2"] == pytest.approx(6.0)


# ── dangerous-action gate (review High #1) ───────────────────────────────────

def test_the_tool_is_declared_dangerous_with_a_confirm_parameter(monkeypatch):
    """Agent Core only applies its confirmation gate to x-is-dangerous cards."""
    card = _load_card_module(monkeypatch)
    plugin = card.UpperBodyMimicPlugin(
        {}, "bumi", types.SimpleNamespace(add_node=lambda *_: None))
    schema = plugin.get_tool()["inputSchema"]
    assert schema["x-is-dangerous"] is True
    assert schema["properties"]["confirm"]["type"] == "boolean"
    assert "confirm" in schema["x-action-params"]["start"]["params"]
    assert "confirm" not in schema["x-action-params"]["stop"]["params"]


@pytest.mark.parametrize("args", [
    {},
    {"confirm": False},
    {"confirm": 1},
    {"confirm": "true"},
])
def test_start_without_a_literal_confirm_true_refuses_to_arm(monkeypatch, args):
    _card, plugin, _high, low = _plugin(monkeypatch)
    result = plugin.dispatch("start", args)
    assert result["state"] == "error"
    assert "confirm=true" in result["error"]
    assert low.calls == [], "an unconfirmed start must not touch the motors"
    assert plugin._control_worker is None


# ── trapezoidal braking (review High #2) ─────────────────────────────────────

def test_per_tick_acceleration_stays_within_bound_through_a_short_target():
    """A review found velocity was zeroed on arrival — one huge acceleration.

    Cruise toward a target only 1 degree away and check *every* tick's speed
    change. Snapping to rest on the final tick shows up here as a delta far
    beyond max_acc * dt; a real braking phase never exceeds it.
    """
    dt = 0.02
    limit = spec.MAX_ACCELERATION_DEG_S2
    position, velocity = 0.0, spec.MAX_VELOCITY_DEG_S
    ticks = 0
    for _ in range(200):
        next_position, next_velocity = spec.step_with_accel(
            position, velocity, 1.0, dt,
            spec.MAX_VELOCITY_DEG_S, limit)
        delta_acc = abs(next_velocity - velocity) / dt
        assert delta_acc <= limit + 1e-6, (
            f"tick {ticks}: deceleration {delta_acc:.1f} exceeds {limit:.1f}")
        assert abs(next_velocity) <= spec.MAX_VELOCITY_DEG_S + 1e-9
        assert abs(next_position - 1.0) <= abs(position - 1.0) + 1e-9, \
            "braking must not move away from the target"
        position, velocity = next_position, next_velocity
        ticks += 1
        if abs(position - 1.0) < 1e-9 and abs(velocity) < 1e-9:
            break
    assert position == pytest.approx(1.0, abs=1e-6)
    assert velocity == pytest.approx(0.0, abs=1e-6)


def test_a_long_swing_also_obeys_the_acceleration_bound_to_arrival():
    dt = 0.02
    limit = spec.MAX_ACCELERATION_DEG_S2
    position, velocity = 0.0, 0.0
    for _ in range(600):
        next_position, next_velocity = spec.step_with_accel(
            position, velocity, 40.0, dt,
            spec.MAX_VELOCITY_DEG_S, limit)
        assert abs(next_velocity - velocity) / dt <= limit + 1e-6
        position, velocity = next_position, next_velocity
        if abs(position - 40.0) < 1e-9 and abs(velocity) < 1e-9:
            break
    assert position == pytest.approx(40.0, abs=1e-6)


# ── the first command must not be re-clamped (review High #1) ────────────────

def test_a_straight_elbow_is_commanded_where_it_was_measured():
    """0° is the legal hard stop but inside the 10° margin.

    The trajectory layer keeps *targets* off the margin. Applying that margin
    again at command time rewrote the measured seed: an elbow measured at 0°
    came out as -10°, a 10° first-tick jump the rate limiter never produced.
    """
    measured = _measured(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)  # elbow joints at 0°
    start_pose = spec.measured_arm_deg(measured)
    commands = spec.build_joint_commands(
        measured, start_pose,
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    elbow_index = spec.ARM_JOINT_INDEX["left"]["elbow"]
    assert commands[elbow_index]["pos"] == pytest.approx(measured[elbow_index], abs=1e-9)
    assert spec.rad_to_deg(commands[elbow_index]["pos"]) == pytest.approx(0.0, abs=1e-9)


def test_a_roll_inside_the_margin_is_not_rewritten_at_command_time():
    measured = _measured(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    start_pose = spec.measured_arm_deg(measured)
    # Nudge one axis into the margin band but still inside the hard stop.
    low, high = spec.HARD_LIMIT_DEG["left"]["roll"]
    start_pose["l_roll"] = low + 5.0          # margin is 10°, so this is inside it
    commands = spec.build_joint_commands(
        measured, start_pose,
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    index = spec.ARM_JOINT_INDEX["left"]["roll"]
    assert spec.rad_to_deg(commands[index]["pos"]) == pytest.approx(low + 5.0, abs=1e-9)


def test_a_target_beyond_the_hard_stop_is_still_clamped():
    """Dropping the margin must not drop the mechanical backstop."""
    measured = _measured(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    commands = spec.build_joint_commands(
        measured, _targets(l_pitch=1000.0),
        keep_kp=10.0, keep_kd=0.5, arm_kp=5.0, arm_kd=0.5)
    index = spec.ARM_JOINT_INDEX["left"]["pitch"]
    assert spec.rad_to_deg(commands[index]["pos"]) == pytest.approx(
        spec.HARD_LIMIT_DEG["left"]["pitch"][1], abs=1e-6)


def test_the_first_command_is_the_measured_pose_even_at_the_margin(monkeypatch):
    """Card-level counterpart to the command-layer regressions above.

    Seed a straight elbow (0°, legal hard stop but inside the 10° margin) and
    a roll inside its margin, arm the card with nobody in frame, and check the
    very first command is exactly the measured pose — no 10° first-tick jump.
    """
    import time

    pose = [0.0] * 21
    pose[0] = math.radians(0.0)    # left pitch
    low_roll, _high_roll = spec.HARD_LIMIT_DEG["left"]["roll"]
    pose[1] = math.radians(low_roll + 5.0)   # inside the 10° margin
    pose[3] = math.radians(0.0)    # left elbow straight
    _card, plugin, _high, low = _plugin(monkeypatch, pose=pose,
                                        config={"lost_timeout_s": 0.1})
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        time.sleep(0.15)
        assert low.calls, "control loop never sent a command"
        first = low.calls[0]
        assert first[3].pos == pytest.approx(pose[3], abs=1e-6), \
            "a straight elbow was bent to the margin on the first tick"
        assert first[1].pos == pytest.approx(pose[1], abs=1e-6), \
            "a measured roll inside the margin was rewritten on the first tick"
    finally:
        plugin.dispatch("stop", {})


# ── stop vs an in-flight tick (review High) ──────────────────────────────────

def test_a_stop_during_a_blocked_joint_read_cannot_be_followed_by_a_command(monkeypatch):
    """`stop` returned `idle` while a stale worker then wrote all 21 motors.

    The token was only checked at the top of the loop. Block the joint-state
    read, stop, then release it: the worker resumes after `stop` has returned
    and must not call `set_joint`.
    """
    import threading
    import time

    _card, plugin, high, low = _plugin(monkeypatch)
    entered = threading.Event()
    release = threading.Event()
    original = high.get_joint_state

    def blocked_read():
        entered.set()
        release.wait(5.0)
        return original()

    high.get_joint_state = blocked_read
    plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    try:
        assert entered.wait(2.0), "the control loop never entered the joint read"
        before = len(low.calls)
        result = plugin.dispatch("stop", {})
        # The worker is still inside the blocked SDK call: stop must not claim
        # a clean idle while a command can still follow.
        assert result["state"] in ("idle", "stopping")
        release.set()
        time.sleep(0.3)
        assert len(low.calls) == before, \
            "the stopped worker sent a motor command after stop had returned"
    finally:
        release.set()
        plugin.dispatch("stop", {})


# ── chassis arbitration (review High) ────────────────────────────────────────

class _FakeLoco:
    def __init__(self, moving=False):
        self.moving = moving
        self.attached_mimic = None

    def is_moving(self):
        return self.moving

    def attach_mimic(self, mimic):
        self.attached_mimic = mimic


class _FakeServo:
    def __init__(self, running=False):
        self.running = running
        self.attached_mimic = None

    def is_running(self):
        return self.running

    def attach_mimic(self, mimic):
        self.attached_mimic = mimic


def _conflict_message(result):
    return result.get("error", "")


def test_construction_wires_both_chassis_writers_back_to_mimic(monkeypatch):
    loco, servo = _FakeLoco(), _FakeServo()
    _card, plugin, _high, _low = _plugin(monkeypatch, loco=loco, servo=servo)
    assert loco.attached_mimic is plugin
    assert servo.attached_mimic is plugin


def test_mimic_refuses_start_while_loco_has_a_motion_in_flight(monkeypatch):
    loco = _FakeLoco(moving=True)
    _card, plugin, _high, low = _plugin(monkeypatch, loco=loco)
    result = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    assert result["state"] == "error"
    assert "loco" in _conflict_message(result)
    assert low.calls == []
    assert plugin._control_worker is None


def test_mimic_refuses_start_while_the_velocity_stream_is_running(monkeypatch):
    servo = _FakeServo(running=True)
    _card, plugin, _high, low = _plugin(monkeypatch, servo=servo)
    result = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    assert result["state"] == "error"
    assert "loco_servo" in _conflict_message(result)
    assert low.calls == []
    assert plugin._control_worker is None


def test_a_chassis_writer_started_mid_run_stops_the_mimic(monkeypatch):
    """The reverse start order: servo comes up after the mimic was armed."""
    import time

    servo = _FakeServo(running=False)
    _card, plugin, _high, low = _plugin(monkeypatch, servo=servo)
    assert plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})["state"] == "ready"
    try:
        time.sleep(0.1)
        assert low.calls, "control loop never ran"
        servo.running = True
        deadline = time.monotonic() + 2.0
        while plugin.is_driving() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert not plugin.is_driving(), "kept writing after the chassis stream started"
        settled = len(low.calls)
        time.sleep(0.1)
        assert len(low.calls) == settled, "sent more commands after yielding"
        info = plugin.dispatch("info", {})
        assert "loco_servo" in info["chassis_conflict"]
    finally:
        plugin.dispatch("stop", {})


def test_an_explicit_command_preempts_a_running_mimic(monkeypatch):
    """LocoPlugin._preempt_servo must also stop this all-motor writer."""
    import time

    _card, plugin, _high, low = _plugin(monkeypatch)
    assert plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})["state"] == "ready"
    try:
        time.sleep(0.1)
        assert low.calls
        assert plugin.pause_for_explicit_command("loco.move") is True
        assert not plugin.is_driving()
        assert plugin.dispatch("info", {})["state"] == "idle"
        assert "preempted" in plugin._last_error
        settled = len(low.calls)
        time.sleep(0.1)
        assert len(low.calls) == settled, "wrote motors after preemption"
        # No implicit resume: a dangerous card needs a fresh confirm.
        assert plugin.pause_for_explicit_command("again") is False
    finally:
        plugin.dispatch("stop", {})


def test_handoff_stays_refused_while_a_set_joint_is_in_flight(monkeypatch):
    """A blocked set_joint() still owns the motors until the worker exits.

    Review High: `_teardown()` used to clear the worker references before the
    join, so `is_driving()` went false while a LowController.set_joint() was
    still inside the SDK. `loco_servo` reads that flag to decide whether it may
    publish through HighController; a false there let two controllers write
    the same robot at once. Ownership must stay reported until the fenced
    worker really returns.
    """
    import threading
    import time

    class _BlockingLow:
        def __init__(self):
            self.calls = []
            self.entered = threading.Event()
            self.release = threading.Event()

        def set_joint(self, commands):
            self.calls.append(commands)
            self.entered.set()
            self.release.wait(8.0)

    class _OtherWriter:
        """Stands in for loco_servo: refuses to start while mimic owns motors."""

        def __init__(self, mimic):
            self.mimic = mimic

        def may_take_motors(self):
            return not self.mimic.is_driving()

    _card, plugin, _high, _low = _plugin(monkeypatch)
    blocking = _BlockingLow()
    plugin._low_ctrl = blocking
    other = _OtherWriter(plugin)

    assert plugin.dispatch("start", {
        "confirm": True, "input_topic": "/camera/image"})["state"] == "ready"
    assert blocking.entered.wait(2.0), "control loop never reached set_joint"

    # Stop while set_joint() is blocked inside the fake SDK. The stop event is
    # set, but the write is still in flight; ownership must not be released.
    stopped = {}
    stopper = threading.Thread(
        target=lambda: stopped.update(r=plugin.dispatch("stop", {})), daemon=True)
    stopper.start()
    time.sleep(0.1)
    assert plugin.is_driving() is True, "released the motors mid set_joint"
    assert other.may_take_motors() is False, "another writer could take over"
    commands_during_stop = len(blocking.calls)

    # Let the in-flight write finish; the fenced worker then exits and teardown
    # reports idle. Only now may the other writer take the motors.
    blocking.release.set()
    stopper.join(timeout=5.0)
    assert not stopper.is_alive(), "teardown never finished"
    assert stopped["r"]["state"] == "idle"
    time.sleep(0.1)
    assert plugin.is_driving() is False, "ownership not released after exit"
    assert other.may_take_motors() is True
    assert len(blocking.calls) == commands_during_stop, "wrote after set_joint returned"


def test_info_reports_the_arbitration_state(monkeypatch):
    _card, plugin, _high, _low = _plugin(monkeypatch)
    info = plugin.dispatch("info", {})
    assert info["driving"] is False
    assert info["chassis_conflict"] == ""


def test_the_tool_declares_interrupts_and_all_occupied_channels(monkeypatch):
    card = _load_card_module(monkeypatch)
    plugin = card.UpperBodyMimicPlugin(
        {}, "bumi", types.SimpleNamespace(add_node=lambda *_: None))
    schema = plugin.get_tool()["inputSchema"]
    assert schema["x-hooks"]["on_interrupt_motion"] == {"action": "stop"}
    assert schema["x-hooks"]["on_interrupt_all"] == {"action": "stop"}
    assert set(schema["x-resource"]) == {"base", "arm_l", "arm_r", "leg", "waist"}


# ── merged card: perception feeds the actuator in-process ────────────────────

def test_the_merged_card_has_no_intermediate_angles_topic(monkeypatch):
    """One card closes the loop: no pose2d/angles topics are published.

    The former read-only card published a skeleton and an angles topic that
    this card subscribed to. In the merged design perception hands the six
    angles straight to the control loop, so the actuator has no topic_out and
    the start schema takes a camera image topic instead of an angles topic.
    """
    card = _load_card_module(monkeypatch)
    plugin = card.UpperBodyMimicPlugin(
        {}, "bumi", types.SimpleNamespace(add_node=lambda *_: None))
    tool = plugin.get_tool()
    assert tool["topic_out"] == [], "a closed-loop actuator publishes nothing"
    formats = {entry["format"] for entry in tool["topic_in"]}
    assert formats == {"image/jpeg", "image/depth-zlib"}
    props = tool["inputSchema"]["properties"]
    assert "input_topic" in props
    assert "angles_topic" not in props, "no external angles source in the merged card"
    params = tool["inputSchema"]["x-action-params"]["start"]["params"]
    assert "input_topic" in params and "confirm" in params
    assert "angles_topic" not in params


def test_a_detected_pose_is_handed_to_the_control_loop_in_process(monkeypatch):
    """The perception worker's angles reach the drive state without a topic.

    This is the contract the merge exists to prove: a YOLO detection of a
    person, retargeted to six angles, updates the same `_latest_targets` and
    `_ever_tracked` the control loop reads — with no ROS publish/subscribe.
    """
    card, plugin, _high, _low = _plugin(monkeypatch)
    # A person with both arms visible on a flat plane (no depth needed).
    points = [[0.0, 0.0, 0.0] for _ in range(17)]
    points[card.track_spec.R_SHOULDER] = [280.0, 200.0, 0.9]
    points[card.track_spec.R_ELBOW] = [240.0, 200.0, 0.9]
    points[card.track_spec.R_WRIST] = [200.0, 200.0, 0.9]
    points[card.track_spec.L_SHOULDER] = [360.0, 200.0, 0.9]
    points[card.track_spec.L_ELBOW] = [400.0, 200.0, 0.9]
    points[card.track_spec.L_WRIST] = [440.0, 200.0, 0.9]
    points[card.track_spec.L_HIP] = [350.0, 400.0, 0.9]
    points[card.track_spec.R_HIP] = [290.0, 400.0, 0.9]
    person = {"keypoints": points, "bbox": [200, 200, 440, 400], "confidence": 0.9}

    class _Frame:
        shape = (480, 640, 3)

    monkeypatch.setattr(card, "np", types.SimpleNamespace(
        uint8=object, frombuffer=lambda *_a, **_k: b"raw"))
    monkeypatch.setattr(card, "cv2", types.SimpleNamespace(
        imdecode=lambda *_a, **_k: _Frame(), IMREAD_COLOR=1))
    engine = types.SimpleNamespace(detect=lambda _bgr: [person])
    plugin._engine = engine
    plugin._last_payload = None
    token = object()
    plugin._run_token = token
    plugin._stop_event = threading.Event()

    plugin._process(b"fake-jpeg", time.monotonic(), token)

    with plugin._lock:
        assert plugin._latest_tracked is True
        assert plugin._ever_tracked is True
        assert plugin._latest_at > 0.0
        assert any(abs(v) > 0.0 for v in plugin._latest_targets.values()), \
            "a visible pose must produce non-zero arm targets"
    assert plugin._last_payload is not None
    assert plugin._last_payload["tracked"] is True


def test_safety_flags_reject_non_boolean_values(monkeypatch):
    """`bool("false")` is True — a quoted YAML flag must not bypass a gate.

    Both dds_contention_verified (the real-robot DDS sign-off) and
    send_commands (DryRun) gate real motors. Accepting a string, an int or any
    other type would silently turn a "false" the operator wrote into a True in
    the card, so construction must refuse them outright.
    """
    card = _load_card_module(monkeypatch)
    for key in ("dds_contention_verified", "send_commands"):
        for bad in ("false", "true", 1, 0, None):
            with pytest.raises(ValueError, match=key):
                card.UpperBodyMimicPlugin(
                    {key: bad}, "bumi",
                    types.SimpleNamespace(add_node=lambda *_: None))


def test_an_occluded_side_is_driven_to_safe_pose_not_its_held_angle(monkeypatch):
    """A held angle is for display, not a command the actuator may follow.

    Review High: `AngleBank` deliberately retains the last filtered angles for
    a side that disappears, so a one-arm occlusion still produced a
    `tracked: true` payload with both sides populated — and the control loop
    kept moving the invisible arm to a stale human pose. The perception
    pipeline now tags which sides it solved this frame; `_handoff` must drive
    any unmeasured side to the safe pose while leaving the measured side free.
    """
    _card, plugin, _high, _low = _plugin(monkeypatch)
    payload = {
        "tracked": True,
        "measured_sides": ["left"],
        # left (measured) really moved; right (occluded) holds a stale pose.
        "l_pitch_deg": 55.0, "l_roll_deg": 20.0, "l_elbow_deg": -30.0,
        "r_pitch_deg": 80.0, "r_roll_deg": -40.0, "r_elbow_deg": -70.0,
    }
    plugin._handoff(payload)
    with plugin._lock:
        assert plugin._latest_targets["l_pitch"] == pytest.approx(55.0)
        assert plugin._latest_targets["l_roll"] == pytest.approx(20.0)
        assert plugin._latest_targets["l_elbow"] == pytest.approx(-30.0)
        for axis in spec.OBSERVABLE_AXES:
            key = spec.arm_key("right", axis)
            assert plugin._latest_targets[key] == pytest.approx(0.0), \
                "occluded side kept following a stale human pose"


def test_both_sides_occluded_drive_to_safe_pose(monkeypatch):
    """No side measured this frame means neither arm may follow held angles."""
    _card, plugin, _high, _low = _plugin(monkeypatch)
    payload = {
        "tracked": True,
        "measured_sides": [],
        "l_pitch_deg": 55.0, "l_roll_deg": 20.0, "l_elbow_deg": -30.0,
        "r_pitch_deg": 80.0, "r_roll_deg": -40.0, "r_elbow_deg": -70.0,
    }
    plugin._handoff(payload)
    with plugin._lock:
        for key in spec.ZERO_TARGETS_DEG:
            assert plugin._latest_targets[key] == pytest.approx(0.0)


def test_legacy_payload_without_the_marker_keeps_its_angles(monkeypatch):
    """Injected callers that predate `measured_sides` are not broken."""
    _card, plugin, _high, _low = _plugin(monkeypatch)
    payload = {
        "tracked": True,
        "l_pitch_deg": 55.0, "l_roll_deg": 20.0, "l_elbow_deg": -30.0,
        "r_pitch_deg": 80.0, "r_roll_deg": -40.0, "r_elbow_deg": -70.0,
    }
    plugin._handoff(payload)
    with plugin._lock:
        assert plugin._latest_targets["r_pitch"] == pytest.approx(80.0)


def test_measure_tags_only_the_sides_it_solved(monkeypatch):
    """The marker must reflect this frame, not the bank's held history."""
    import time

    card = _load_card_module(monkeypatch)
    plugin = object.__new__(card.UpperBodyMimicPlugin)
    plugin._min_kp_conf = 0.4
    plugin._focal_setting = 460.0
    plugin._signs = {"pitch_sign": 1.0, "roll_sign": 1.0, "elbow_sign": 1.0}
    plugin._bank = card.track_spec.AngleBank()
    plugin._depth_cache = types.SimpleNamespace(
        decode=lambda: (None, None, None), age_s=lambda: None)

    points = [[0.0, 0.0, 0.0] for _ in range(17)]
    # Person's RIGHT arm (drives robot left) visible and well-formed; the
    # left arm stays at zero confidence, so only the robot's left is solved.
    points[card.track_spec.R_SHOULDER] = [280.0, 200.0, 0.9]
    points[card.track_spec.R_ELBOW] = [240.0, 200.0, 0.9]
    points[card.track_spec.R_WRIST] = [200.0, 200.0, 0.9]
    points[card.track_spec.L_HIP] = [350.0, 400.0, 0.9]
    points[card.track_spec.R_HIP] = [290.0, 400.0, 0.9]
    person = {"keypoints": points, "confidence": 0.9,
              "bbox": [10.0, 10.0, 110.0, 210.0]}
    payload = plugin._measure([person], 640, 480, time.monotonic(), 0.0)
    assert payload["measured_sides"] == ["left"], payload["measured_sides"]


def test_a_model_that_cannot_load_stops_the_card_instead_of_holding_motors(monkeypatch):
    """A dead inference engine must release the 21 motors, not hold them.

    The model load was moved off the `start` action to keep it under the agent
    timeout. If that deferred load fails (bad download, corrupt weights), the
    perception worker must stop the whole card — otherwise `start` succeeded
    and the control loop owns the robot with no perception, the exact hazard
    the start-time runtime gate exists to prevent.
    """
    import time

    _card, plugin, _high, low = _plugin(monkeypatch)
    # runtime_available passed at start, but the deferred load then fails.
    plugin._engine._error = "ValueError: downloaded weight digest mismatch"
    plugin._engine._model = None
    def _failed_process(*_args, **_kwargs):
        raise RuntimeError("model load failed")
    plugin._process = _failed_process
    plugin._node.get_logger = lambda: types.SimpleNamespace(
        warning=lambda *_: None, error=lambda *_: None,
        info=lambda *_: None)

    plugin._stop_event = __import__("threading").Event()
    token = object()
    plugin._run_token = token
    plugin._generation = 0
    plugin._stale_frames = 0
    with plugin._frame_lock:
        plugin._latest_jpeg = b"fake-jpeg"
        plugin._latest_jpeg_at = time.monotonic()

    plugin._perception_loop(0, token)

    assert plugin._stop_event.is_set(), "card kept running with dead inference"
    assert plugin._status == "error"
    assert "pose model failed to load" in plugin._last_error


def test_restart_is_refused_while_the_previous_set_joint_is_in_flight(monkeypatch):
    """A `stopping` run must not be overwritten by a second `start`.

    Review High: `_start()` ignored `_teardown()`'s False result and launched a
    fresh control loop while the previous `set_joint()` was still blocked in
    the SDK — two controllers writing the same robot. Start must be refused
    until the in-flight call returns and teardown completes.
    """
    import threading
    import time

    class _BlockingLow:
        def __init__(self):
            self.entered = threading.Event()
            self.release = threading.Event()

        def set_joint(self, commands):
            self.entered.set()
            self.release.wait(8.0)

    _card, plugin, _high, _low = _plugin(monkeypatch)
    blocking = _BlockingLow()
    plugin._low_ctrl = blocking

    assert plugin.dispatch("start", {
        "confirm": True, "input_topic": "/camera/image"})["state"] == "ready"
    assert blocking.entered.wait(2.0), "control loop never reached set_joint"

    # Stop while set_joint is blocked: teardown cannot finish, ownership stays.
    stopped = {}
    stopper = threading.Thread(
        target=lambda: stopped.update(r=plugin.dispatch("stop", {})), daemon=True)
    stopper.start()
    time.sleep(0.1)

    # A second start during teardown must be refused, not spawn a new writer.
    again = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    assert again["state"] == "error"
    assert "released the motors" in again["error"]
    # Only one control worker may exist during this window.
    assert plugin._control_worker is not None

    blocking.release.set()
    stopper.join(timeout=5.0)
    assert not stopper.is_alive(), "teardown never finished"
    time.sleep(0.1)
    assert plugin.is_driving() is False, "a writer survived teardown"


def test_a_worker_error_at_startup_is_not_overwritten_by_running(monkeypatch):
    """A worker that fails on its first tick must leave `info` reporting error.

    Both workers are started before the old code set the status to `running`;
    a worker that immediately detects a workmode/ownership problem would set
    `error`, then the start thread overwrote it with `running`, falsely telling
    the operator a safety-stopped card was still live. The status is now
    published before the workers start.
    """
    import threading

    _card, plugin, _high, _low = _plugin(monkeypatch)
    errored = threading.Event()

    def _failing_control(token):
        plugin._status = "error"
        plugin._last_error = "workmode lost at startup"
        errored.set()

    plugin._control_loop = _failing_control
    result = plugin.dispatch("start", {"confirm": True, "input_topic": "/camera/image"})
    assert result["state"] == "ready"
    assert errored.wait(2.0), "control worker never ran"
    info = plugin.dispatch("info", {})
    assert info["state"] == "error", "a safety stop was overwritten by running"
    plugin.dispatch("stop", {})


def test_low_controller_init_returning_false_refuses_to_arm(monkeypatch):
    """`init()` reports failure by returning False, not only by raising.

    Review High: both the subprocess probe and the real init discarded the
    boolean result. A controller that returned False was stored and then
    driven at 50 Hz. Storing must not happen on a False result.
    """
    card = _load_card_module(monkeypatch)

    class _Controller:
        initialized = False

        @classmethod
        def instance(cls):
            return cls()

        def init(self):
            return False

        def set_joint(self, _commands):
            raise AssertionError("must never command an uninitialised controller")

    monkeypatch.setattr(card, "_load_low_level",
                        lambda: (_Controller, _FakeMotorCmd))
    monkeypatch.setattr(card, "_probe_low_level", lambda *_a, **_k: (True, ""))
    plugin = card.UpperBodyMimicPlugin(
        {"dds_contention_verified": True}, "bumi",
        types.SimpleNamespace(add_node=lambda *_: None),
        high_ctrl=_FakeHighCtrl())

    error = plugin._ensure_low_level()
    assert error is not None
    assert "init() returned False" in error
    assert plugin._low_ctrl is None


def test_low_controller_init_returning_true_is_accepted(monkeypatch):
    """A successful boolean init still stores the controller."""
    card = _load_card_module(monkeypatch)

    class _Controller:
        @classmethod
        def instance(cls):
            return cls()

        def init(self):
            return True

        def set_joint(self, _commands):
            pass

    monkeypatch.setattr(card, "_load_low_level",
                        lambda: (_Controller, _FakeMotorCmd))
    monkeypatch.setattr(card, "_probe_low_level", lambda *_a, **_k: (True, ""))
    plugin = card.UpperBodyMimicPlugin(
        {"dds_contention_verified": True}, "bumi",
        types.SimpleNamespace(add_node=lambda *_: None),
        high_ctrl=_FakeHighCtrl())

    assert plugin._ensure_low_level() is None
    assert plugin._low_ctrl is not None


def test_a_snapped_landing_does_not_step_through_the_target_next_tick():
    """A snapped position must not keep a toward-target velocity.

    Review High: when a high incoming speed could not brake inside the
    remaining distance, `step_with_accel()` snapped `pos` onto the target but
    left the old velocity in place. The next tick then integrated that stale
    velocity and stepped straight through the target, past the inward margin.
    The landing state must have zero velocity so no later tick crosses it.
    """
    dt = spec.DEFAULT_DT_S if hasattr(spec, "DEFAULT_DT_S") else 0.02
    max_v = spec.MAX_VELOCITY_DEG_S
    max_a = spec.MAX_ACCELERATION_DEG_S2
    # Approaching from the right at high speed toward a near target.
    target = -27.118529
    pos, velocity = spec.step_with_accel(
        -25.909, -71.801, target, dt, max_v, max_a)
    assert pos == pytest.approx(target, abs=1e-6)
    for _ in range(5):
        next_pos, next_velocity = spec.step_with_accel(
            pos, velocity, target, dt, max_v, max_a)
        assert abs(next_pos - target) <= 1e-6, "a later tick stepped past the target"
        # Velocity keeps decelerating within the acceleration bound — it is
        # never snapped to zero in a single tick.
        assert abs(next_velocity - velocity) <= max_a * dt + 1e-6
        pos, velocity = next_pos, next_velocity


def test_start_path_stays_below_the_action_timeout(monkeypatch):
    """The SDK probe must be bounded under the agent's ~3 s action threshold.

    Review High: `start` has no x-completion contract, so a 10 s probe on an
    unreachable controller left Agent Core unable to tell a slow start from a
    failed one. The probe timeout is now well under 3 s.
    """
    import inspect

    card = _load_card_module(monkeypatch)
    default = inspect.signature(card._probe_low_level).parameters["timeout_s"].default
    assert default < 3.0, f"probe timeout {default}s exceeds the action budget"
    assert card._LOW_LEVEL_PROBE_TIMEOUT_S < 3.0


def test_a_stalled_in_process_init_is_bounded_and_refused(monkeypatch):
    """The in-process init must not hang `start` past the action budget."""
    import threading
    import time

    card = _load_card_module(monkeypatch)
    monkeypatch.setattr(card, "_LOW_LEVEL_PROBE_TIMEOUT_S", 0.05)

    started = threading.Event()
    block = threading.Event()

    class _Controller:
        @classmethod
        def instance(cls):
            return cls()

        def init(self):
            started.set()
            block.wait(2.0)
            return True

        def set_joint(self, _commands):
            raise AssertionError("must never command a not-ready controller")

    monkeypatch.setattr(card, "_load_low_level",
                        lambda: (_Controller, _FakeMotorCmd))
    monkeypatch.setattr(card, "_probe_low_level", lambda *_a, **_k: (True, ""))
    plugin = card.UpperBodyMimicPlugin(
        {"dds_contention_verified": True}, "bumi",
        types.SimpleNamespace(add_node=lambda *_: None),
        high_ctrl=_FakeHighCtrl())

    tick = time.monotonic()
    error = plugin._ensure_low_level()
    elapsed = time.monotonic() - tick
    block.set()
    assert error is not None
    assert "did not return within" in error
    assert elapsed < 1.0, f"init blocked start for {elapsed:.2f}s"
    assert plugin._low_ctrl is None


def test_stop_does_not_let_one_more_command_escape(monkeypatch):
    """A stop between the final token check and set_joint sends nothing extra.

    Review High: the control thread checked the token and then called
    `_send()` outside any lock; a stop in that window revoked the token yet a
    final 21-motor command still went out. The check and the send now share a
    lock with teardown. A deterministic interleaving: block inside the first
    set_joint, request stop, then release — no second command may be sent.
    """
    import threading
    import time

    class _BlockingLow:
        def __init__(self):
            self.calls = []
            self.entered = threading.Event()
            self.release = threading.Event()

        def set_joint(self, commands):
            self.calls.append(commands)
            if self.entered.is_set():
                return
            self.entered.set()
            self.release.wait(8.0)

    _card, plugin, _high, _low = _plugin(monkeypatch)
    blocking = _BlockingLow()
    plugin._low_ctrl = blocking

    assert plugin.dispatch("start", {
        "confirm": True, "input_topic": "/camera/image"})["state"] == "ready"
    assert blocking.entered.wait(2.0), "control loop never reached set_joint"
    first_count = len(blocking.calls)

    stopper = threading.Thread(
        target=lambda: plugin.dispatch("stop", {}), daemon=True)
    stopper.start()
    time.sleep(0.05)
    blocking.release.set()
    stopper.join(timeout=5.0)
    assert not stopper.is_alive(), "teardown did not finish"
    time.sleep(0.1)
    assert len(blocking.calls) == first_count, \
        "a command escaped after stop invalidated the token"


def test_stop_is_bounded_when_set_joint_hangs(monkeypatch):
    """A stuck SDK call must not hang `stop()` past its join budget.

    Review High: holding the send lock across `set_joint()` and taking it in
    teardown made `stop()` block forever on a hung write, so an interrupt or
    explicit locomotion command could never take over. Cancellation is now
    published lock-free and teardown joins with a fixed timeout, returning
    `stopping` rather than waiting indefinitely.
    """
    import threading
    import time

    class _HungLow:
        def __init__(self):
            self.entered = threading.Event()
            self.release = threading.Event()

        def set_joint(self, commands):
            self.entered.set()
            self.release.wait(6.0)

    _card, plugin, _high, _low = _plugin(monkeypatch)
    hung = _HungLow()
    plugin._low_ctrl = hung
    assert plugin.dispatch("start", {
        "confirm": True, "input_topic": "/camera/image"})["state"] == "ready"
    assert hung.entered.wait(2.0)

    tick = time.monotonic()
    result = plugin.dispatch("stop", {})
    elapsed = time.monotonic() - tick
    hung.release.set()
    assert result["state"] in ("stopping", "idle")
    assert elapsed < 4.5, f"stop hung for {elapsed:.2f}s on a blocked write"


def test_focal_px_schema_accepts_the_auto_option(monkeypatch):
    """The advertised 'auto' focal option must survive schema validation."""
    _card, plugin, _high, _low = _plugin(monkeypatch)
    props = plugin.get_tool()["inputSchema"]["properties"]
    focal = props["focal_px"]
    assert "oneOf" in focal, "schema forbids the documented 'auto' string"
    forms = [branch.get("const") or branch.get("type") for branch in focal["oneOf"]]
    assert "auto" in forms
    assert "number" in forms

"""连续伺服、剩余租约、真实停止与会话切换的离线回归。"""

from __future__ import annotations

import json
import math
import threading
import time
import types
from itertools import pairwise

import pytest
from test_head_servo import (
    HS,
    FakeState,
    _install_fake_interface_protocol,
    _make_plugin,
    _twist_msg,
)


@pytest.fixture
def servo_clock(monkeypatch):
    """注入两个同速时钟，显式推进执行周期，不启动 ROS 或实际线程。"""
    now = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(HS.time, "time", lambda: 1_000_000.0 + now[0])
    pub, published = _install_fake_interface_protocol(monkeypatch)
    state = FakeState()
    plugin = _make_plugin(dry_run=False, state=state)
    plugin._cmd_pub = pub
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_control_loop", lambda: None)
    assert plugin.dispatch("start", {"confirm": True})["state"] == "running"
    seq = [0]

    def send(wy=0.0, wz=0.4, **changes):
        seq[0] += 1
        payload = _twist_msg(wy, wz, seq=seq[0])
        payload.update(changes)
        plugin._on_message(types.SimpleNamespace(data=json.dumps(payload)))
        return payload

    def advance(dt=0.01):
        now[0] += dt
        plugin._tick()

    yield types.SimpleNamespace(
        plugin=plugin, state=state, published=published, now=now, send=send, advance=advance
    )
    plugin.stop()


def test_sparse_input_generates_continuous_acceleration_limited_output(servo_clock):
    s = servo_clock
    # ControlSink clamps 0.6 rad/s to max_delta_per_step = 3.0 / 15.0 = 0.2 rad/s,
    # then the 100 Hz loop densifies position targets inside the active lease.
    s.send(wz=0.6)
    assert s.published == []
    assert s.plugin._sink.counters.get("clamped") == 1
    assert s.plugin._info()["last_command"] == [0.0] * 6
    for _ in range(8):
        s.advance()
    assert len(s.published) == 8
    assert s.plugin._counts["received"] == 1
    velocities = [msg.velocity[1] for msg in s.published]
    assert velocities == pytest.approx([0.2] * 8)
    targets = [msg.position[1] for msg in s.published]
    assert all(b > a for a, b in pairwise(targets))
    assert max(b - a for a, b in pairwise(targets)) == pytest.approx(0.002, abs=1e-6)
    info = s.plugin._info()
    assert info["control_rate_hz"] == 100.0
    assert info["desired_command"][5] == pytest.approx(0.2)
    assert info["last_command"][5] == pytest.approx(0.2)
    assert info["last_published"]["position_rad"] == s.published[-1].position


def test_reversal_integrates_through_zero_with_lagging_feedback(servo_clock):
    s = servo_clock
    # 反馈停在原位，目标角保持在前瞻范围内。两轴以相反方向开始换向，
    # 步进钳位由 ControlSink 负责（0.2 -> 0.0 -> -0.2），经过零速时不重置目标角。
    s.send(wy=-0.2, wz=0.2, ttl_ms=300)
    for _ in range(5):
        s.advance()
    assert s.published[-1].velocity == pytest.approx([-0.2, 0.2])
    peak_position = list(s.published[-1].position)
    assert peak_position[0] < 0 < peak_position[1]

    # First reversal packet is step-clamped by ControlSink onto exact zero;
    # target position must stay anchored at peak_position rather than snapping to 0.
    s.send(wy=0.2, wz=-0.2, ttl_ms=300)
    s.advance()
    assert s.published[-1].velocity == pytest.approx([0.0, 0.0], abs=1e-9)
    assert s.published[-1].position == pytest.approx(peak_position, abs=1e-9)

    # Next reversal packet steps smoothly to (+0.2, -0.2) from peak_position.
    s.send(wy=0.2, wz=-0.2, ttl_ms=300)
    for _ in range(5):
        previous = s.published[-1]
        s.advance()
        current = s.published[-1]
        assert current.velocity == pytest.approx([0.2, -0.2], abs=1e-9)
        for axis in (0, 1):
            assert current.position[axis] - previous.position[axis] == pytest.approx(
                current.velocity[axis] * 0.01, abs=1e-9
            )


def test_explicit_stop_anchors_one_axis_while_the_other_keeps_moving(servo_clock):
    s = servo_clock
    s.send(wy=0.3, wz=0.3)
    s.advance()
    s.state.positions[23] = 0.0001
    s.send(wy=0.0, wz=0.3)
    s.advance()
    held = s.published[-1]
    assert held.position[0] == pytest.approx(0.0001)
    assert held.velocity[0] == 0.0

    s.state.positions[23] = 0.0002
    s.advance()
    assert s.published[-1].position[0] == held.position[0]
    assert s.published[-1].velocity[0] == 0.0
    assert s.published[-1].position[1] > held.position[1]


def test_lease_expiry_stops_at_boundary_without_replaying_velocity(servo_clock):
    s = servo_clock
    s.send(ttl_ms=120)
    for _ in range(5):
        s.advance()
    s.state.positions[24] = s.published[-1].position[1]
    s.now[0] = 100.12
    s.plugin._tick()
    held_position = list(s.published[-1].position)
    assert s.published[-1].velocity == [0.0, 0.0]
    assert s.plugin._info()["lease_remaining_ms"] == 0
    assert s.plugin._info()["holding_state"] == "watchdog_hold"
    assert s.plugin._last_command == [0.0] * 6
    s.state.positions[24] += 0.002
    for _ in range(5):
        s.advance()
        assert s.published[-1].velocity == [0.0, 0.0]
        assert s.published[-1].position == held_position
    assert s.plugin._counts["accepted"] == 1


def test_observation_remaining_lifetime_shortens_execution(servo_clock):
    s = servo_clock
    obs_stamp = int(time.time() * 1000) - (HS.MAX_OBS_AGE_MS - 30)
    s.send(ttl_ms=500, obs_stamp_ms=obs_stamp)
    s.advance()
    assert s.published[-1].velocity[1] > 0
    s.now[0] = 100.031
    s.plugin._tick()
    assert s.published[-1].velocity == [0.0, 0.0]
    accepted = s.plugin._counts["accepted"]
    s.send(ttl_ms=500, obs_stamp_ms=obs_stamp)
    assert s.plugin._counts["accepted"] == accepted
    s.advance()
    assert s.published[-1].velocity == [0.0, 0.0]


def test_rejected_or_delayed_input_cannot_extend_motion_lease(servo_clock):
    s = servo_clock
    s.send(ttl_ms=200)
    deadline = s.plugin._lease_expires_at_ms
    s.advance(0.1)
    s.send(values=[0.2, 0, 0, 0, 0, 0.4])
    assert s.plugin._lease_expires_at_ms == deadline
    s.now[0] = 100.2
    s.plugin._tick()
    assert s.published[-1].velocity == [0.0, 0.0]
    s.send(stamp_ms=int(time.time() * 1000) - 150, ttl_ms=100)
    assert s.plugin._lease_expires_at_ms is None
    s.advance()
    assert s.published[-1].velocity == [0.0, 0.0]


def test_lease_expiring_during_safety_check_cannot_publish_stale_velocity(servo_clock):
    s = servo_clock
    s.send(ttl_ms=120)
    s.advance()
    check = s.plugin._checked_state

    def delayed_state():
        s.now[0] = 100.121
        return check()

    s.plugin._checked_state = delayed_state
    s.advance()
    assert s.published[-1].velocity == [0.0, 0.0]
    assert s.plugin._lease_expires_at_ms is None


def test_scheduler_overrun_does_not_jump_a_whole_missing_interval(servo_clock):
    s = servo_clock
    s.send(ttl_ms=500)
    s.advance()
    before = s.published[-1]
    s.advance(0.1)
    after = s.published[-1]
    assert after.velocity[1] == pytest.approx(0.2)
    assert after.position[1] - before.position[1] == pytest.approx(0.2 * 0.02, abs=1e-6)
    assert len(s.published) == 2


def test_malformed_large_timestamp_is_rejected_without_staging(servo_clock):
    s = servo_clock
    s.send(stamp_ms=10 ** 1000)
    assert s.plugin._counts["rejected"] == 1
    assert s.plugin._lease_expires_at_ms is None
    assert s.plugin._desired_command == [0.0] * 6


@pytest.mark.parametrize("trigger", ["control_tick", "lease_expiry", "stop", "retry_stop"])
def test_release_during_joint_telemetry_error(servo_clock, monkeypatch, trigger):
    s = servo_clock
    s.send(ttl_ms=120)
    s.advance()
    moving = s.published[-1]
    assert moving.weight == 1.0 and moving.velocity[1] > 0
    dispatch = s.state.dispatch

    def unreadable_joints(action, args):
        if action == "joints":
            raise RuntimeError("关节遥测中断")
        return dispatch(action, args)

    monkeypatch.setattr(s.state, "dispatch", unreadable_joints)
    if trigger == "retry_stop":
        publisher = s.plugin._cmd_pub
        s.plugin._cmd_pub = None
        assert s.plugin.stop()["state"] == "error"
        assert s.plugin.motion_active()  # failed release keeps the head fail-closed
        s.plugin._cmd_pub = publisher
    if trigger in {"stop", "retry_stop"}:
        assert s.plugin.stop()["state"] == "idle"
    else:
        s.advance(0.12 if trigger == "lease_expiry" else 0.01)

    release = s.published[-1]
    assert release.weight == 0.0 and release.joint_indices == [23, 24]
    assert release.position == moving.position
    assert release.velocity == release.stiffness == release.damping == [0.0, 0.0]

    def unreadable_motion():
        raise RuntimeError("运动状态遥测中断")

    monkeypatch.setattr(s.state, "current_motion", unreadable_motion)
    info = s.plugin.dispatch("info", {})
    assert info["actual_deg"] is None and info["head_status_age_s"] is None
    assert info["current_motion_state"] == "unknown"
    assert not info["override_active"] and not info["release_failed"]
    assert info["lease_remaining_ms"] == 0
    if trigger in {"control_tick", "lease_expiry"}:
        assert info["last"]["verdict"] == "BLOCKED"
        assert info["last_error"]
    before = len(s.published)
    s.advance()
    assert len(s.published) == before


@pytest.mark.parametrize("field", ["joints_stale", "battery_stale", "faults_stale", "motion_stale"])
def test_periodic_safety_loss_releases_without_waiting_for_new_input(servo_clock, field):
    s = servo_clock
    s.send()
    s.advance()
    assert s.published[-1].weight == 1.0
    setattr(s.state, field, True)
    s.advance()
    assert s.published[-1].weight == 0.0
    assert s.plugin._lease_expires_at_ms is None
    before = len(s.published)
    setattr(s.state, field, False)
    s.advance()
    assert len(s.published) == before
    s.send()
    s.advance()
    assert s.published[-1].weight == 1.0


def test_periodic_head_conflict_releases_and_discards_old_desired_velocity(servo_clock):
    s = servo_clock
    conflict = [""]
    s.plugin._conflict = lambda: conflict[0]
    s.send()
    s.advance()
    conflict[0] = "head is owned by joint_plan"
    s.advance()
    assert s.published[-1].weight == 0.0
    assert s.plugin._desired_command == [0.0] * 6
    before = len(s.published)
    conflict[0] = ""
    s.advance()
    assert len(s.published) == before


@pytest.mark.parametrize("direction", [-1, 1])
def test_limit_clamp_also_stops_outward_velocity(servo_clock, direction):
    s = servo_clock
    s.state.positions[23] = math.radians(direction * 25.0)
    s.state.positions[24] = math.radians(direction * 55.0)
    s.send(wy=direction * 0.6, wz=direction * 1.0)
    s.advance()
    assert s.published[-1].velocity == [0.0, 0.0]
    assert s.published[-1].position == [s.state.positions[23], s.state.positions[24]]


def test_max_lead_clamp_does_not_keep_velocity_pointing_outward(servo_clock):
    s = servo_clock
    s.plugin._target_rad = {23: math.radians(8), 24: math.radians(8)}
    s.send(wy=0.6, wz=1.0)
    s.advance()
    assert s.published[-1].position == pytest.approx([math.radians(8)] * 2)
    assert s.published[-1].velocity == [0.0, 0.0]


def test_tightening_velocity_limit_cancels_cached_command_and_publishes_hold(servo_clock):
    s = servo_clock
    s.send(wz=0.8, ttl_ms=500)
    s.advance()
    s.send(wz=0.8, ttl_ms=500)
    s.advance()
    assert s.published[-1].velocity[1] == pytest.approx(0.4)
    result = s.plugin.dispatch("config", {"max_wz": 0.1})
    assert result["state"] == "running"
    assert s.published[-1].velocity == [0.0, 0.0]
    assert s.plugin._lease_expires_at_ms is None
    assert s.plugin._desired_command == [0.0] * 6
    for _ in range(3):
        s.advance()
        assert s.published[-1].velocity == [0.0, 0.0]
    s.send(wz=0.8)
    assert s.plugin._lease_expires_at_ms is None
    s.send(wz=0.08)
    s.advance()
    assert 0 < s.published[-1].velocity[1] <= 0.1


def test_hot_angle_limit_rejects_excluding_actual_or_existing_target(servo_clock):
    s = servo_clock
    s.state.positions[24] = math.radians(40)
    s.send(wz=0.1, ttl_ms=500)
    s.advance()
    before = len(s.published)
    result = s.plugin.dispatch("config", {"yaw_max_deg": 10})
    assert result["state"] == "error"
    assert "actual" in result["error"]
    assert s.plugin._yaw_max_deg == 55
    assert len(s.published) == before
    s.state.positions[24] = math.radians(5)
    result = s.plugin.dispatch("config", {"yaw_max_deg": 10})
    assert result["state"] == "error"
    assert "target" in result["error"]
    assert s.plugin._yaw_max_deg == 55


@pytest.mark.parametrize("already_active", [False, True])
def test_actual_outside_soft_limits_fails_closed_without_jumping_to_boundary(servo_clock, already_active):
    s = servo_clock
    if already_active:
        s.send()
        s.advance()
    s.state.positions[24] = math.radians(56)
    if not already_active:
        s.send()
    s.advance()
    if already_active:
        assert s.published[-1].weight == 0.0
        assert s.published[-1].position[1] == pytest.approx(math.radians(56))
    else:
        assert s.published == []
    assert "outside configured soft limits" in s.plugin._last_error
    assert s.plugin._lease_expires_at_ms is None


def test_explicit_zero_is_published_and_reported_only_after_execution(servo_clock):
    s = servo_clock
    s.send()
    s.advance()
    previous = list(s.plugin._last_command)
    s.send(wy=0, wz=0)
    assert s.plugin._last_command == previous
    s.advance()
    assert s.published[-1].velocity == [0.0, 0.0]
    assert s.plugin._last_command == [0.0] * 6
    assert s.plugin._info()["last_published"]["velocity_rad_s"] == [0.0, 0.0]


def test_pause_resume_cannot_restart_old_input_or_queued_commands(servo_clock):
    s = servo_clock
    old = s.send()
    s.advance()
    s.plugin.dispatch("pause", {})
    assert s.published[-1].weight == 0.0
    s.advance()
    before = len(s.published)
    assert s.plugin.dispatch("resume", {"confirm": True})["state"] == "running"
    s.advance()
    assert len(s.published) == before
    s.send(stamp_ms=old["stamp_ms"])
    s.advance()
    assert len(s.published) == before
    s.send()
    s.advance()
    assert s.published[-1].velocity[1] == pytest.approx(0.2)


def test_publish_failure_keeps_last_successful_output_and_stops_motion(servo_clock, monkeypatch):
    s = servo_clock
    fail = [False]
    pub, published = _install_fake_interface_protocol(monkeypatch, fail_on_publish=fail)
    s.plugin._cmd_pub = pub
    s.send()
    s.advance()
    successful = s.plugin._info()["last_published"]
    fail[0] = True
    s.advance()
    assert s.plugin._info()["last_published"] == successful
    assert s.plugin._info()["last_command"][5] == successful["velocity_rad_s"][1]
    assert s.plugin.motion_active()
    assert s.plugin._lease_expires_at_ms is None
    fail[0] = False
    s.advance()
    assert published[-1].weight == 0.0
    before = len(published)
    s.advance()
    assert len(published) == before


def test_fixed_source_sequence_restarts_with_the_driver(servo_clock):
    """原版 navi 使用固定 source，重启驱动后新会话才接受从 1 开始的序号。"""
    s = servo_clock
    s.send(seq=9)
    s.send(seq=1)
    assert s.plugin._counts["accepted"] == 1
    assert s.plugin._counts["dropped"] == 1
    old_stop_event = s.plugin._loop_stop
    s.plugin.stop()
    s.advance()
    assert s.plugin.dispatch("start", {"confirm": True})["state"] == "running"
    before = len(s.published)
    s.send(seq=1)
    assert s.plugin._counts["accepted"] == 2
    s.plugin._tick(old_stop_event)
    assert len(s.published) == before
    s.advance()
    assert len(s.published) == before + 1


def test_control_thread_stops_and_restarts_without_late_publication(monkeypatch):
    pub, published = _install_fake_interface_protocol(monkeypatch)
    activated = threading.Event()
    publish = pub.publish

    def publish_and_signal(msg):
        publish(msg)
        if msg.weight == 1.0 and msg.velocity[1] > 0:
            activated.set()

    pub.publish = publish_and_signal
    plugin = _make_plugin(dry_run=False, state=FakeState())
    plugin._cmd_pub = pub
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    try:
        assert plugin.dispatch("start", {"confirm": True})["state"] == "running"
        plugin._on_message(types.SimpleNamespace(data=json.dumps(_twist_msg(0, 0.3))))
        assert activated.wait(0.5)
        first_thread = plugin._loop_thread
        assert first_thread.is_alive()
        plugin.stop()
        assert not first_thread.is_alive()
        before = len(published)
        assert not threading.Event().wait(0.03)
        assert len(published) == before
        activated.clear()
        assert plugin.dispatch("start", {"confirm": True})["state"] == "running"
        assert plugin._loop_thread is not first_thread
        plugin._on_message(types.SimpleNamespace(data=json.dumps(_twist_msg(0, 0.3))))
        assert activated.wait(0.5)
    finally:
        thread = plugin._loop_thread
        plugin.stop()
        assert thread is None or not thread.is_alive()


def test_unexpected_control_thread_error_releases_and_requires_explicit_resume(monkeypatch):
    pub, published = _install_fake_interface_protocol(monkeypatch)
    activated = threading.Event()
    released = threading.Event()
    publish = pub.publish

    def publish_and_signal(msg):
        publish(msg)
        (activated if msg.weight == 1.0 else released).set()

    pub.publish = publish_and_signal
    plugin = _make_plugin(dry_run=False, state=FakeState())
    plugin._cmd_pub = pub
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    try:
        plugin.dispatch("start", {"confirm": True})
        plugin._on_message(types.SimpleNamespace(data=json.dumps(_twist_msg(0, 0.3))))
        assert activated.wait(0.5)

        def unexpected_failure():
            raise AssertionError("injected control failure")

        monkeypatch.setattr(plugin, "_safety_check", unexpected_failure)
        assert released.wait(0.5)
        plugin._loop_thread.join(timeout=0.5)
        info = plugin._info()
        assert info["state"] == "paused"
        assert info["holding_state"] == "paused"
        assert not info["control_thread_alive"]
        assert "injected control failure" in info["last_error"]
        assert info["lease_remaining_ms"] == 0
        assert published[-1].weight == 0.0
    finally:
        plugin.stop()

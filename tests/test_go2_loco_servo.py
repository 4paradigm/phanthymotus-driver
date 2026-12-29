"""The Go2 loco_servo card: the `control/velocity` sink navi drives Go2 through.

Mirrors deep_robotics/s10_pro's servo: descriptor, holding and rebasing, the
stale-command barrier, posture refusal and arbitration with `loco`. Settings
validation lives in test_go2_loco_servo_settings.py.

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_go2_loco_servo.py -q
"""

from __future__ import annotations

import ast
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from unittest import mock
from unittest.mock import Mock

import pytest

from go2_loco_servo_fakes import (AGILE, DAMPING, STAND_LOCK, FakeLoco, FakeProxy, FakeState,
                                  Msg, card, command, device_classes, loco_servo, send, started,
                                  walk_then_lock)
from common.control import parse_descriptor

STEP = 0.25              # default min_vx equals linear_acceleration / expected_hz
YAW_STEP = 2.0 / 10


# ── the descriptor ───────────────────────────────────────────────────────────

def test_the_descriptor_is_valid():
    parse_descriptor(loco_servo.build_descriptor())


def test_vy_and_unactuated_axes_are_pinned_to_zero():
    limits = loco_servo.build_descriptor()["limits"]
    for i in (1, 2, 3, 4):
        assert limits["lower"][i] == limits["upper"][i] == 0


def test_the_normal_preset_bounds_vx_and_zero_stops_immediately():
    limits = loco_servo.build_descriptor()["limits"]
    assert limits["upper"][0] == pytest.approx(0.60)
    assert limits["upper"][5] == pytest.approx(loco_servo.WZ_LIMIT)
    assert limits["zero_immediate"] is True
    assert limits["max_delta_per_step"][0] == pytest.approx(STEP)
    assert limits["max_delta_per_step"][5] == pytest.approx(YAW_STEP)


def test_rate_and_footprint_use_the_go2_measurements():
    d = loco_servo.build_descriptor()
    assert d["rate"]["watchdog_ms"] == 500
    assert d["rate"]["max_command_ttl_ms"] == 500
    assert d["rate"]["max_obs_age_ms"] == 500
    assert d["footprint"] == {"half_width": pytest.approx(0.155),
                              "half_length": pytest.approx(0.35), "source": "vendor-spec"}
    assert d["force_torque"] is None
    assert "max_velocity" not in d["limits"]


def test_the_card_takes_control_velocity_and_names_the_base():
    tool = card().get_tool()
    assert tool["topic_in"][0]["format"] == "control/velocity"
    assert tool["inputSchema"]["x-resource"] == "base"
    assert tool["inputSchema"]["x-is-dangerous"] is True


def test_dry_run_reaches_navi_through_the_interface():
    c = card(dry_run=True)
    assert c.dispatch("info", {})["control_interface"]["dry_run"] is True


# ── commands ─────────────────────────────────────────────────────────────────

def test_a_command_reaches_move_as_vx_vy_vyaw():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    send(c, [0.02, 0, 0, 0, 0, 0.1])
    assert proxy.moves == [(0.02, 0.0, 0.1)]
    assert proxy.move_timeouts == [loco_servo.MOVE_TIMEOUT_S]
    assert loco_servo.MOVE_TIMEOUT_S == loco_servo.WATCHDOG_MS / 1000.0
    assert c.dispatch("info", {})["applied"] == 1


def test_the_first_command_is_step_limited_from_zero():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    send(c, [0.6, 0, 0, 0, 0, 1.0])
    vx, _, wz = proxy.moves[-1]
    assert vx == pytest.approx(STEP) and wz == pytest.approx(YAW_STEP)


def test_forward_step_limits_the_change_between_commands():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    for seq in (1, 2):
        send(c, [0.45, 0, 0, 0, 0, 0], seq=seq)
    assert proxy.moves == [(0.25, 0., 0.), (0.45, 0., 0.)]


def test_a_zero_command_stops_at_once_not_at_the_step_rate():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    for seq in range(1, 12):
        send(c, [0.3, 0, 0, 0, 0, 0], seq=seq)
    assert proxy.moves[-1][0] > STEP
    send(c, [0, 0, 0, 0, 0, 0], seq=12)
    assert proxy.moves[-1][0] == 0.0


def test_a_command_on_a_pinned_axis_does_not_reach_the_chassis():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    send(c, [0, 0.1, 0, 0, 0, 0])
    assert proxy.moves == []


def test_a_non_finite_value_does_not_reach_the_chassis():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    send(c, [float("nan"), 0, 0, 0, 0, 0])
    assert proxy.moves == []


def test_a_command_older_than_start_is_dropped():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    send(c, [0.02, 0, 0, 0, 0, 0], stamp_ms=int(time.time() * 1000) - 5000)
    assert proxy.moves == []
    assert c.dispatch("info", {})["last_command"]["verdict"] == "DROPPED"


@pytest.mark.parametrize("field", ["stamp_ms", "obs_stamp_ms"])
@pytest.mark.parametrize("ahead_ms", [100, 101, 60_000])
def test_future_timestamp_tolerance(field, ahead_ms):
    c = started()
    now = c._barrier_ms + 1
    c._sink._clock = c._sink._wall_clock = lambda: now
    payload = command([0.02, 0, 0, 0, 0, 0], stamp_ms=now)
    payload[field] += ahead_ms
    c._on_message(Msg(payload))
    last = c.dispatch("info", {})["last_command"]
    if ahead_ms == 100:
        assert (last["verdict"], last["reason"]) == ("APPLIED", "")
        assert c._proxy.moves == [(0.02, 0., 0.)]
    else:
        assert last["verdict"] == "REJECTED" and "future" in last["reason"]
        assert c._proxy.moves == [] and c._proxy.stops == 0


@pytest.mark.parametrize("observation", ["missing", "null"])
def test_an_observation_timestamp_is_required(observation):
    c = started()
    now = c._barrier_ms + 1
    c._sink._clock = c._sink._wall_clock = lambda: now
    payload = command([0.02, 0, 0, 0, 0, 0], stamp_ms=now)
    if observation == "missing":
        del payload["obs_stamp_ms"]
    else:
        payload["obs_stamp_ms"] = None
    c._on_message(Msg(payload))
    last = c.dispatch("info", {})["last_command"]
    assert last["verdict"] == "REJECTED" and "obs_stamp_ms" in last["reason"]
    assert c._proxy.moves == [] and c._proxy.stops == 0


def test_rotate_only_zeroes_translation_but_keeps_the_turn():
    proxy = FakeProxy()
    c = started(proxy=proxy, rotate_only=True)
    send(c, [0.3, 0, 0, 0, 0, 0.1])
    assert proxy.moves == [(0.0, 0.0, 0.1)]


def test_rotate_only_sink_rejects_out_of_descriptor_translation():
    proxy = FakeProxy()
    c = started(proxy=proxy, rotate_only=True)
    send(c, [0.3, 0, 0, 0, 0, 0.1])
    send(c, [0.7, 0, 0, 0, 0, 0.1], seq=2)
    send(c, [0, 0.1, 0, 0, 0, 0.1], seq=3)
    assert proxy.moves == [(0.0, 0.0, 0.1)]


def test_runtime_rotate_only_and_wz_limit_reconfigure_sink_limits():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    send(c, [0.3, 0, 0, 0, 0, 0.1])
    assert c.dispatch("config", {"rotate_only": True})["ok"] is True
    send(c, [0.3, 0, 0, 0, 0, 0.1], seq=2)
    assert proxy.moves[-1] == (0.0, 0.0, 0.1)
    assert c.dispatch("config", {"wz_limit": 0.1})["ok"] is True
    moves = list(proxy.moves)
    send(c, [0, 0, 0, 0, 0, 0.2], seq=3)
    assert proxy.moves == moves


def test_dry_run_reaches_neither_move_nor_stop():
    proxy = FakeProxy()
    c = started(proxy=proxy, dry_run=True)
    send(c, [0.02, 0, 0, 0, 0, 0])
    c.dispatch("pause", {})
    assert proxy.moves == [] and proxy.stops == 0
    assert c.dispatch("info", {})["dry_run_commands"] == 1


# ── holding and stopping ─────────────────────────────────────────────────────

def _assert_tick_closes(c, tick):
    pair = c._node, c._ticker
    assert all(pair)
    original = c._close
    entered, release = threading.Event(), threading.Event()
    caller = threading.current_thread()

    def close(node, ticker):
        nonlocal worker
        worker = threading.current_thread()
        entered.set()
        if worker is not caller:
            release.wait(timeout=2)
        original(node, ticker)

    worker = None
    c._close = Mock(side_effect=close)
    try:
        tick()
        assert entered.wait(timeout=1)
        assert worker is not caller and worker.daemon
        assert c._lock.acquire(timeout=1)
        try:
            assert c._node is c._ticker is None
        finally:
            c._lock.release()
    finally:
        release.set()
    worker.join(timeout=1)
    assert not worker.is_alive()
    c._close.assert_called_once_with(*pair)


def test_receive_fault_stops_once_and_requires_a_new_start():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    velocity = [0.02, 0, 0, 0, 0, 0]
    send(c, velocity)
    reason = "ROS 收消息线程异常：RuntimeError: callback failed"
    c.receive_fault(reason, broken=True)
    info = c.dispatch("info", {})
    assert info["state"] == "error" and reason in info["message"]
    assert proxy.stops == 1 and not info["stop_pending"]
    c.receive_fault("another fault", broken=True)
    send(c, velocity, seq=2)
    assert c.dispatch("resume", {}) == {"state": "error", "message": info["message"]}
    send(c, velocity, seq=3)
    assert len(proxy.moves) == 1 and proxy.stops == 1
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "ready"
    assert c.dispatch("info", {})["state"] == "running"
    send(c, velocity)
    assert len(proxy.moves) == 2 and proxy.stops == 1


def test_receive_fault_retries_an_unconfirmed_stop_without_a_tick():
    proxy = FakeProxy(stop_ret=3104)
    c = started(proxy=proxy)
    c.receive_fault("spin failed", broken=True)
    assert proxy.stops == 1 and c.dispatch("info", {})["stop_pending"]
    proxy.stop_ret = 0
    _assert_tick_closes(c, lambda: c.receive_fault("still failing", broken=True))
    info = c.dispatch("info", {})
    assert proxy.stops == 2 and not info["stop_pending"]
    assert info["state"] == "error" and "spin failed" in info["message"]
    assert info["receive_error"] == "still failing"
    c.receive_fault("again", broken=True)
    c._close.assert_called_once()
    assert proxy.stops == 2


def test_receive_fault_leaves_an_idle_card_alone():
    proxy = FakeProxy()
    c = card(proxy=proxy)
    assert c.dispatch("info", {})["receive_error"] is None
    c.receive_fault("spin failed", broken=True)
    assert proxy.stops == 0 and c.dispatch("info", {})["state"] == "idle"


def test_receive_fault_disarms_without_stopping_a_stand_locked_dog():
    proxy = FakeProxy()
    c = started(proxy=proxy, state=FakeState(code=STAND_LOCK))
    c.receive_fault("spin failed", broken=True)
    assert proxy.stops == 0 and c.dispatch("info", {})["state"] == "error"


def test_receive_fault_leaves_a_loco_move_alone():
    proxy = FakeProxy()
    loco = _device_loco()({}, "go2", None, proxy)
    c = started(proxy=proxy, loco=loco)
    loco.dispatch("move", {"vx": 0.1})
    assert c.dispatch("info", {})["state"] == "paused" and loco.is_moving()
    stops = proxy.stops
    c.receive_fault("spin failed", broken=True)
    assert proxy.stops == stops and loco.is_moving()
    assert c.dispatch("info", {})["state"] == "error"


@pytest.mark.parametrize("callback,reason", [
    ("tick", "loco_servo 定时器异常"), ("submit", "处理速度指令异常"),
])
def test_unexpected_servo_callback_error_stops_once_and_disarms(callback, reason):
    proxy = FakeProxy()
    c = started(proxy=proxy)
    velocity = [0.3, 0, 0, 0, 0, 0]
    send(c, velocity)
    setattr(c._sink, callback, Mock(side_effect=RuntimeError("boom")))
    if callback == "tick":
        c._tick()
    else:
        send(c, velocity, seq=2)
    info = c.dispatch("info", {})
    assert info["state"] == "error" and f"{reason}：RuntimeError: boom" in info["message"]
    c._tick()
    send(c, velocity, seq=3)
    assert proxy.stops == 1 and len(proxy.moves) == 1


def test_ended_timer_error_propagates_without_losing_the_deferred_stop():
    c, proxy, state = walk_then_lock()
    owed = c.dispatch("stop", {})
    state.standing_problem = Mock(side_effect=RuntimeError("state failed"))
    with pytest.raises(RuntimeError, match="state failed"):
        c._tick()
    assert c.dispatch("resume", {}) == owed and proxy.stops == 0


def test_malformed_messages_count_as_refusals_and_do_not_disarm():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    for data in (None, "{", "[" * 100000):
        c._on_message(Mock(data=data))
    info = c.dispatch("info", {})
    assert info["refused"] == 3 and info["state"] == "running"
    send(c, [0.3, 0, 0, 0, 0, 0])
    assert len(proxy.moves) == 1 and proxy.stops == 0


def test_a_move_timeout_stops_the_chassis_and_disarms_the_stream():
    proxy = FakeProxy(move_ret=3104)
    c = started(proxy=proxy)
    send(c, [0.02, 0, 0, 0, 0, 0])
    send(c, [0.02, 0, 0, 0, 0, 0], seq=2)
    info = c.dispatch("info", {})
    assert info["sdk_errors"] == 1 and info["last_ret"] == 3104
    assert info["state"] == "error" and proxy.stops == 1
    assert "Move returned 3104" in info["message"] and "start" in info["message"]
    assert len(proxy.moves) == 1


@pytest.mark.parametrize("stop_ret", [0, 3104])
def test_pause_and_resume_preserve_the_disarm_error_without_sending(stop_ret):
    proxy = FakeProxy(move_ret=RuntimeError("offline"), stop_ret=stop_ret)
    c = started(proxy=proxy)
    send(c, [0.02, 0, 0, 0, 0, 0])
    info = c.dispatch("info", {})
    assert info["state"] == "error"
    assert "Move RPC failed: offline" in info["message"] and "start" in info["message"]
    for action in ("resume", "pause"):
        assert c.dispatch(action, {}) == {"state": "error", "message": info["message"]}
    send(c, [0.02, 0, 0, 0, 0, 0], seq=2)
    assert len(proxy.moves) == 1 and proxy.stops == 1
    assert c.dispatch("info", {}) == info


def test_disarm_error_survives_stop_retries_until_an_explicit_stop():
    proxy = FakeProxy(move_ret=3104, stop_ret=42)
    c = started(proxy=proxy)
    send(c, [0.02, 0, 0, 0, 0, 0])
    pair = c._node, c._ticker
    c._close = Mock()
    disarmed = c.dispatch("info", {})["message"]
    stopped = c.dispatch("stop", {})
    assert stopped == {"state": "error", "message": f"StopMove returned 42，仍在重试停车。{disarmed}"}
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "error"
    info = c.dispatch("info", {})
    assert info["state"] == "error" and "Move returned 3104" in info["message"]
    assert info["stop_pending"] and info["stop_error"] == "StopMove returned 42"
    c._tick()
    assert (c._node, c._ticker) == pair and all(pair)
    c._close.assert_not_called()
    proxy.stop_ret = 0
    _assert_tick_closes(c, c._tick)
    assert proxy.stop_timeouts == [0.5] * 5
    assert proxy.stops == 5 and len(proxy.moves) == 1
    retried = c.dispatch("info", {})
    assert not retried["stop_pending"] and retried["stop_error"] is None
    assert retried["state"] == "error" and retried["message"] == info["message"]
    assert c.dispatch("stop", {}) == {"state": "idle"}
    stopped = c.dispatch("info", {})
    assert stopped["state"] == "idle" and "message" not in stopped
    assert c.dispatch("resume", {}) == {"state": "idle"}


def test_a_disarmed_stream_starts_again_cleanly():
    proxy = FakeProxy(move_ret=3104)
    c = started(proxy=proxy)
    send(c, [0.02, 0, 0, 0, 0, 0])
    assert c.dispatch("start", {})["state"] == "error"
    assert "Move returned 3104" in c.dispatch("info", {})["message"]
    proxy.move_ret = 0
    assert c.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "ready"
    info = c.dispatch("info", {})
    assert info["state"] == "running" and "message" not in info
    assert info["sdk_errors"] == 0
    send(c, [0.02, 0, 0, 0, 0, 0])
    assert len(proxy.moves) == 2


def test_a_queued_tick_cannot_touch_a_restarted_stream(monkeypatch):
    first, second = Mock(), Mock()
    monkeypatch.setitem(sys.modules, "rclpy.node", Mock(Node=Mock(side_effect=[first, second])))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", Mock())
    c = loco_servo.LocoServoPlugin({}, "go2", Mock(), FakeProxy())
    assert c.dispatch("start", {"input_topic": "/old"})["state"] == "ready"
    old_tick = first.create_timer.call_args.args[1]
    c.receive_fault("disconnected", broken=True)
    info = c.dispatch("info", {})
    _assert_tick_closes(c, old_tick)
    first.create_timer.return_value.cancel.assert_called_once()
    first.destroy_node.assert_called_once()
    assert c.dispatch("info", {}) == info
    assert info["state"] == "error" and "disconnected" in info["message"]

    assert c.dispatch("start", {"input_topic": "/new"})["state"] == "ready"
    assert c.dispatch("info", {})["state"] == "running"
    c._sink.tick = Mock()
    old_tick()
    c._sink.tick.assert_not_called()
    c.receive_fault("second fault", broken=True)
    old_tick()
    assert c._node is second and c._ticker is second.create_timer.return_value
    c._close.assert_called_once()


def test_resume_after_pause_ramps_up_from_zero():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    for seq in range(1, 25):
        send(c, [0.5, 0, 0, 0, 0, 0], seq=seq)
    assert proxy.moves[-1][0] == pytest.approx(0.5)
    c.dispatch("pause", {})
    c.dispatch("resume", {})
    send(c, [0.5, 0, 0, 0, 0, 0], seq=25)
    assert proxy.moves[-1][0] == pytest.approx(STEP)


def test_a_silent_stream_trips_the_watchdog_into_a_stop():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    send(c, [0.02, 0, 0, 0, 0, 0], ttl_ms=500)
    stops = proxy.stops
    time.sleep((loco_servo.WATCHDOG_MS + 80) / 1000.0)
    c._tick()
    assert proxy.stops == stops + 1


def test_an_expired_command_stops_the_chassis():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    send(c, [0.02, 0, 0, 0, 0, 0], ttl_ms=50)
    stops = proxy.stops
    time.sleep(0.1)
    c._tick()
    assert proxy.stops == stops + 1


@pytest.mark.parametrize("vx", [0.1, 0.0])
def test_a_refused_command_neither_stops_nor_extends_the_previous_move(vx):
    c = started()
    now = c._barrier_ms + 1
    c._sink._clock = c._sink._wall_clock = lambda: now
    c._on_message(Msg(command([0.02, 0, 0, 0, 0, 0], stamp_ms=now, ttl_ms=100)))
    now += 50
    payload = command([vx, 0, 0, 0, 0, 0], seq=2, stamp_ms=now)
    payload["obs_stamp_ms"] += 60_000
    c._on_message(Msg(payload))
    assert c.dispatch("info", {})["last_command"]["verdict"] == "REJECTED"
    assert c._proxy.moves == [(0.02, 0., 0.)] and c._proxy.stops == 0
    now += 49
    c._tick()
    assert c._proxy.stops == 0
    now += 1
    c._tick()
    assert c._proxy.stops == 1


def test_a_long_command_ttl_is_clamped_to_500_ms():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    stamp = c._barrier_ms + 1
    now = stamp + 20
    c._sink._clock = c._sink._wall_clock = lambda: now
    payload = command([0.02, 0, 0, 0, 0, 0], ttl_ms=1000, stamp_ms=stamp)
    payload["obs_stamp_ms"] = now
    c._on_message(Msg(payload))
    last = c.dispatch("info", {})["last_command"]
    assert (last["verdict"], last["reason"]) == ("APPLIED", "")
    assert proxy.moves == [(0.02, 0.0, 0.0)]
    now = stamp + 499
    c._tick()
    assert proxy.stops == 0
    now = stamp + 500
    c._tick()
    assert proxy.stops == 1


@pytest.mark.parametrize("trigger", ["pause", "watchdog"])
def test_unconfirmed_hold_retries_with_a_short_timeout_and_stays_paused(trigger):
    proxy = FakeProxy(stop_ret=3104)
    c = started(proxy=proxy)
    stream = c._node, c._ticker, c._sink
    now = c._barrier_ms + 1
    c._sink._clock = c._sink._wall_clock = lambda: now
    send(c, [0.02, 0, 0, 0, 0, 0], stamp_ms=now, ttl_ms=500)
    if trigger == "pause":
        reply = c.dispatch("pause", {})
        assert reply["state"] == "error" and "stream remains paused" in reply["message"]
    else:
        now += loco_servo.WATCHDOG_MS
        c._tick()
    assert proxy.stop_timeouts == [loco_servo.STOP_TIMEOUT_S]
    assert c.dispatch("info", {})["state"] == "paused"
    proxy.stop_ret = 0
    c._tick()
    info = c.dispatch("info", {})
    assert info["state"] == "paused" and not info["stop_pending"]
    assert (c._node, c._ticker, c._sink) == stream
    send(c, [0.02, 0, 0, 0, 0, 0], seq=2, stamp_ms=now)
    assert proxy.stop_timeouts == [0.5, 0.5]
    assert proxy.stops == 2 and len(proxy.moves) == 1
    assert c.dispatch("resume", {})["state"] == "running"
    now = max(now, c._barrier_ms + 1)
    send(c, [0.02, 0, 0, 0, 0, 0], seq=3, stamp_ms=now)
    assert proxy.stops == 3 and len(proxy.moves) == 2


@pytest.mark.parametrize("action", ["pause", "stop"])
def test_an_unconfirmed_stop_is_retried_until_confirmed(capsys, action):
    proxy = FakeProxy(stop_ret=3104)
    c = started(proxy=proxy)
    pair = c._node, c._ticker
    c._close = Mock()
    assert c.dispatch(action, {})["state"] == "error"
    for _ in range(5):
        c._tick()
    info = c.dispatch("info", {})
    assert info["stop_pending"] is True and "3104" in info["stop_error"]
    assert capsys.readouterr().out.count("retrying until confirmed") == 1
    assert proxy.stops == 6 and proxy.moves == []
    assert (c._node, c._ticker) == pair
    c._close.assert_not_called()
    proxy.stop_ret = 0
    if action == "stop":
        _assert_tick_closes(c, c._tick)
    else:
        c._tick()
        c._close.assert_not_called()
    assert proxy.stops == 7 and proxy.moves == []
    assert c.dispatch("info", {})["stop_pending"] is False


def test_stop_stops_the_chassis_before_tearing_down():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    pair = c._node, c._ticker
    c._close = Mock()
    assert c.dispatch("stop", {}) == {"state": "idle"}
    assert proxy.stops == 1 and c._node is c._ticker is None
    c._close.assert_called_once_with(*pair)


def _unconfirmed_stop():
    proxy = FakeProxy(stop_ret=3104)
    c = started(proxy=proxy, loco=FakeLoco())
    send(c, [0.02, 0, 0, 0, 0, 0])
    pair = c._node, c._ticker
    c._close = Mock()
    error = {"state": "error", "message": "StopMove returned 3104，仍在重试停车"}
    assert c.dispatch("stop", {}) == error
    info = c.dispatch("info", {})
    assert info["state"] == "error" and info["message"] == error["message"]
    assert info["stop_pending"] and info["stop_error"] == "StopMove returned 3104"
    assert not c._running and not c._paused and c._sink is None and info["input"] == ""
    assert (c._node, c._ticker) == pair and all(pair)
    c._close.assert_not_called()
    assert proxy.stops == 1 and len(proxy.moves) == 1
    return c, proxy, pair, error


@pytest.mark.parametrize("retry", ["tick", "receive_fault", "unlock"])
def test_unconfirmed_stop_ends_the_stream_and_closes_once_after_retry(retry):
    c, proxy, pair, error = _unconfirmed_stop()
    for action in ("resume", "pause"):
        assert c.dispatch(action, {}) == error
    send(c, [0.02, 0, 0, 0, 0, 0], seq=2)
    if retry == "unlock":
        c._state.code = STAND_LOCK
        c._tick()
        info = c.dispatch("info", {})
        assert info["stop_deferred"] and not info["stop_pending"] and info["stop_error"] is None
        assert c.dispatch("resume", {}) == {"state": "idle", "message": loco_servo.STOP_DEFERRED_MESSAGE}
        c._tick()
        c._state.code = AGILE
    assert proxy.stops == 1 and len(proxy.moves) == 1
    assert (c._node, c._ticker) == pair
    c._close.assert_not_called()
    proxy.stop_ret = 0
    if retry == "receive_fault":
        _assert_tick_closes(c, lambda: c.receive_fault("spin failed", broken=True))
    else:
        _assert_tick_closes(c, c._tick)
    info = c.dispatch("info", {})
    assert info["state"] == "idle" and "message" not in info
    assert not info["stop_pending"] and not info["stop_deferred"] and info["stop_error"] is None
    for action in ("resume", "pause"):
        assert c.dispatch(action, {}) == {"state": "idle"}
    send(c, [0.02, 0, 0, 0, 0, 0], seq=3)
    c._tick()
    assert proxy.stops == 2 and len(proxy.moves) == 1
    assert c.dispatch("start", {"input_topic": "/new"})["state"] == "ready"
    send(c, [0.02, 0, 0, 0, 0, 0])
    assert proxy.stops == 2 and len(proxy.moves) == 2
    c._close.assert_called_once_with(*pair)


@pytest.mark.parametrize("action", ["stop", "start"])
def test_stop_or_start_retries_immediately_and_closes_only_on_confirmation(action):
    c, proxy, pair, error = _unconfirmed_stop()
    args = {"input_topic": "/new"} if action == "start" else {}
    assert c.dispatch(action, args) == error
    assert proxy.stops == 2 and len(proxy.moves) == 1
    assert (c._node, c._ticker) == pair
    c._close.assert_not_called()
    proxy.stop_ret = 0
    reply = c.dispatch(action, args)
    if action == "start":
        assert reply["state"] == "ready" and reply["input"] == "/new"
        assert c._node is not pair[0] and c._ticker is not pair[1]
        send(c, [0.02, 0, 0, 0, 0, 0])
        assert len(proxy.moves) == 2
    else:
        assert reply == {"state": "idle"} and c._node is c._ticker is None
        assert len(proxy.moves) == 1
    assert proxy.stops == 3 and not c.dispatch("info", {})["stop_pending"]
    c._close.assert_called_once_with(*pair)


def test_config_cannot_reopen_a_stopped_stream_during_retry():
    c, proxy, pair, error = _unconfirmed_stop()
    changes = {"speed_preset": "slow"}
    assert not c.dispatch("config", changes)["ok"]
    assert c.dispatch("info", {})["speed_preset"] == "normal"
    assert c.dispatch("resume", {}) == error and c._sink is None
    assert proxy.stops == 2 and len(proxy.moves) == 1
    proxy.stop_ret = 0
    assert c.dispatch("config", changes)["state"] == "idle"
    assert proxy.stops == 3 and c.dispatch("info", {})["speed_preset"] == "slow"
    assert c._sink is None and c.dispatch("resume", {}) == {"state": "idle"}
    c._close.assert_not_called()
    send(c, [0.02, 0, 0, 0, 0, 0], seq=2)
    _assert_tick_closes(c, c._tick)
    c._close.assert_called_once_with(*pair)
    assert proxy.stops == 3 and len(proxy.moves) == 1


def test_loco_cannot_take_over_a_stopped_stream_until_confirmation():
    c, proxy, pair, _ = _unconfirmed_stop()
    assert c.pause_for_explicit_command("loco.move")["code"] == "STOP_UNCONFIRMED"
    assert proxy.stops == 2 and len(proxy.moves) == 1
    proxy.stop_ret = 0
    assert c.pause_for_explicit_command("loco.move") is None
    assert proxy.stops == 3 and not c.dispatch("info", {})["stop_pending"]
    c._close.assert_not_called()
    _assert_tick_closes(c, c._tick)
    c._close.assert_called_once_with(*pair)
    assert proxy.stops == 3 and len(proxy.moves) == 1


@pytest.mark.parametrize("args", [{}, {"input_topic": " ", "input_topics": ["", " "]}])
def test_start_without_a_topic_says_what_to_wire(args):
    assert card().dispatch("start", args) == {
        "state": "error", "message": "缺少 input_topic，请连接 control/velocity 输出"}


def test_start_accepts_the_canvas_input_topics_list():
    c = card()
    r = c.dispatch("start", {"input_topics": ["/actucore/navi/cmd"], "instance_id": "x"})
    assert r["state"] == "ready" and r["input"] == "/actucore/navi/cmd"


@pytest.mark.parametrize("args", [
    {"input_topics": ["/z", "/a"]},
    {"input_topic": "/z", "input_topics": ["/z", "/a"]},
    {"input_topic": " /z ", "input_topics": ["", " /a ", "/a"]},
])
def test_start_rejects_multiple_velocity_inputs_before_configuring_or_opening(args):
    c = card()
    before = c.dispatch("info", {})
    reply = c.dispatch("start", {**args, "speed_preset": "slow", "dry_run": True})
    assert reply["state"] == "error"
    assert "control/velocity" in reply["message"] and "/z、/a" in reply["message"]
    assert "删除" in reply["message"]
    assert c._node is c._ticker is c._sink is None
    assert c.dispatch("info", {}) == before
    assert c._proxy.moves == [] and c._proxy.stops == 0
    assert c.dispatch("start", {"input_topic": "/z"})["state"] == "ready"


@pytest.mark.parametrize("args", [
    {"input_topics": [" ", "/t", " /t "]},
    {"input_topic": " /t ", "input_topics": ["/t"]},
    {"input_topic": "/t", "input_topics": None},
])
def test_start_merges_duplicate_velocity_inputs(args):
    reply = card().dispatch("start", args)
    assert reply["state"] == "ready" and reply["input"] == "/t"


@pytest.mark.parametrize("topics", [42, "/t", ["/t", None]])
def test_start_rejects_malformed_input_topics(topics):
    assert card().dispatch("start", {"input_topics": topics})["state"] == "error"


# ── posture ──────────────────────────────────────────────────────────────────

def test_starting_does_not_depend_on_posture():
    assert card(state=FakeState(code=DAMPING)).dispatch(
        "start", {"input_topic": "/t"})["state"] == "ready"


@pytest.mark.parametrize("code,age,locked", [
    (DAMPING, 0, True), (DAMPING, 0.501, True), (DAMPING, 60, True),
    (STAND_LOCK, 0, True), (STAND_LOCK, 0.501, True), (STAND_LOCK, 60, True),
    (AGILE, 0, False), (AGILE, 60, False), (2016, 0, False),
    (2016, 60, False), (None, 0, False), (None, 60, False),
    (9999, 0, False), (9999, 60, False),
])
def test_legs_locked_uses_the_last_received_fsm_code(code, age, locked):
    assert FakeState(code=code, age=age).legs_locked() is locked


@pytest.mark.parametrize("code,stops", [(2016, 1), (DAMPING, 0), (STAND_LOCK, 0)])
def test_posture_refusal_stops_once_unless_legs_are_locked(code, stops):
    proxy = FakeProxy()
    c = started(proxy=proxy, state=FakeState(code=code))
    for seq in range(1, 4):
        send(c, [0.02, 0, 0, 0, 0, 0], seq=seq)
    info = c.dispatch("info", {})
    assert proxy.moves == [] and proxy.stops == stops
    assert info["refused"] == 3
    assert info["last_command"]["verdict"] == "REFUSED"
    assert str(code) in info["last_command"]["reason"]
    assert "balance_stand" in info["last_command"]["reason"]


@pytest.mark.parametrize("code", [DAMPING, STAND_LOCK])
def test_pause_watchdog_and_stop_owe_no_stop_if_never_driven(code):
    proxy = FakeProxy()
    state = FakeState(code=code)
    c = started(proxy=proxy, state=state)
    assert c.dispatch("pause", {})["state"] == "paused"
    assert c.dispatch("resume", {})["state"] == "running"
    now = c._barrier_ms + 1
    c._sink._clock = c._sink._wall_clock = lambda: now
    c._on_message(Msg(command([0.] * 6, stamp_ms=now)))
    now += loco_servo.WATCHDOG_MS + 1
    c._tick()
    assert c._sink.holding
    assert c.dispatch("stop", {})["state"] == "idle"
    assert proxy.moves == [] and proxy.stops == 0
    state.code = AGILE
    c._tick()
    assert proxy.stops == 0


@pytest.mark.parametrize("code", [DAMPING, STAND_LOCK])
def test_driving_then_locked_defers_one_stop_until_walkable_even_while_paused(code):
    proxy = FakeProxy()
    state = FakeState()
    c = started(proxy=proxy, state=state)
    send(c, [0.02, 0, 0, 0, 0, 0])
    state.code = code
    for seq in (2, 3):
        send(c, [0.02, 0, 0, 0, 0, 0], seq=seq)
    assert c.dispatch("info", {})["refused"] == 2
    assert c.dispatch("pause", {})["state"] == "paused"
    c._tick()
    assert len(proxy.moves) == 1 and proxy.stops == 0
    state.code = AGILE
    c._tick()
    assert proxy.stops == 1
    c._tick()
    assert proxy.stops == 1


@pytest.mark.parametrize("before_stop", ["direct", "pause", "refusals_and_watchdog"])
def test_stop_while_locked_keeps_one_stop_for_unlock(before_stop):
    c, proxy, state = walk_then_lock()
    pair = c._node, c._ticker
    assert all(pair)
    c._close = Mock()
    if before_stop == "pause":
        assert c.dispatch("pause", {})["state"] == "paused"
    elif before_stop == "refusals_and_watchdog":
        now = c._barrier_ms + 10
        c._sink._clock = c._sink._wall_clock = lambda: now
        for seq in (2, 3):
            send(c, [0.3, 0, 0, 0, 0, 0], seq=seq, stamp_ms=now)
        assert c.dispatch("info", {})["refused"] == 2
        now += loco_servo.WATCHDOG_MS + 1
        c._tick()
        assert c._sink.holding

    owed = {"state": "idle", "message": "腿已锁定，解锁后会补发一次停车"}
    assert c.dispatch("stop", {}) == owed
    info = c.dispatch("info", {})
    assert info["stop_deferred"] and not info["stop_pending"]
    assert info["state"] == "idle" and info["message"] == owed["message"]
    assert info["input"] == "" and c._sink is None
    assert (c._node, c._ticker) == pair
    c._close.assert_not_called()
    c._tick()
    assert (c._node, c._ticker) == pair
    c._close.assert_not_called()
    assert proxy.stops == 0
    state.code = AGILE
    send(c, [0.3, 0, 0, 0, 0, 0], seq=4)
    assert len(proxy.moves) == 1
    _assert_tick_closes(c, c._tick)
    c._tick()
    info = c.dispatch("info", {})
    assert proxy.stops == 1 and not info["stop_deferred"]
    assert info["state"] == "idle" and "message" not in info
    assert c.dispatch("stop", {}) == {"state": "idle"}
    c._close.assert_called_once_with(*pair)
    assert c._node is c._ticker is None and proxy.stops == 1


def test_unconfirmed_deferred_stop_reports_error_then_idle_without_resuming():
    c, proxy, state = walk_then_lock()
    owed = c.dispatch("stop", {})
    for action in ("resume", "pause"):
        assert c.dispatch(action, {}) == owed
    assert c.dispatch("config", {"speed_preset": "slow"})["state"] == "idle"
    state.code = AGILE
    proxy.stop_ret = 3104
    c._tick()
    info = c.dispatch("info", {})
    assert proxy.stops == 1 and info["stop_pending"] and info["stop_deferred"]
    assert info["state"] == "error" and info["message"] == "StopMove returned 3104，仍在重试停车"
    assert c.dispatch("stop", {}) == {"state": "error", "message": info["message"]}
    assert proxy.stops == 2
    proxy.stop_ret = 0
    c._tick()
    info = c.dispatch("info", {})
    assert proxy.stops == 3 and not info["stop_pending"] and not info["stop_deferred"]
    assert info["state"] == "idle" and "message" not in info
    for action in ("resume", "pause"):
        assert c.dispatch(action, {}) == {"state": "idle"}
    assert c.dispatch("config", {"speed_preset": "normal"})["state"] == "idle"
    send(c, [0.3, 0, 0, 0, 0, 0], seq=2)
    c._tick()
    assert len(proxy.moves) == 1 and proxy.stops == 3


def test_an_unconfirmed_stop_keeps_retrying_even_if_loco_claims_the_chassis():
    loco = FakeLoco()
    c, proxy, state = walk_then_lock(loco=loco)
    c.dispatch("stop", {})
    state.code = AGILE
    proxy.stop_ret = 3104
    c._tick()
    loco.moving = True
    proxy.stop_ret = 0
    c._tick()
    assert proxy.stops == 2 and not c.dispatch("info", {})["stop_pending"]


def test_ended_stream_waits_for_loco_before_paying_the_deferred_stop():
    loco = FakeLoco()
    c, proxy, state = walk_then_lock(loco=loco)
    c.dispatch("stop", {})
    state.code = AGILE
    loco.moving = True
    pair = c._node, c._ticker
    c._close = Mock()
    c._tick()
    assert (c._node, c._ticker) == pair and all(pair)
    c._close.assert_not_called()
    assert proxy.stops == 0 and c.dispatch("info", {})["stop_deferred"]
    loco.moving = False
    c._tick()
    c._tick()
    assert proxy.stops == 1 and not c.dispatch("info", {})["stop_deferred"]


@pytest.mark.parametrize("failure", ["topic", "owner", "settings", "open"])
def test_failed_restart_keeps_the_deferred_stop_and_timer(failure):
    loco = FakeLoco()
    c, proxy, state = walk_then_lock(loco=loco)
    c.dispatch("stop", {})
    pair = c._node, c._ticker
    c._close = Mock()
    args = {} if failure == "topic" else {"input_topic": "/new"}
    loco.moving = failure == "owner"
    if failure == "settings":
        args["min_vx"] = -1
    if failure == "open":
        c._open = Mock(side_effect=RuntimeError("subscription failed"))
    assert c.dispatch("start", args)["state"] == "error"
    assert (c._node, c._ticker) == pair and all(pair)
    c._close.assert_not_called()
    assert c.dispatch("info", {})["stop_deferred"]
    loco.moving = False
    state.code = AGILE
    c._tick()
    assert proxy.stops == 1 and not c.dispatch("info", {})["stop_deferred"]


def test_successful_restart_replaces_the_timer_and_keeps_the_deferred_stop():
    c, proxy, state = walk_then_lock()
    c.dispatch("stop", {})
    pair = c._node, c._ticker
    c._close = Mock()
    assert c.dispatch("start", {"input_topic": "/new"})["state"] == "ready"
    c._close.assert_called_once_with(*pair)
    assert c._node is not pair[0] and c._ticker is not pair[1]
    info = c.dispatch("info", {})
    assert info["state"] == "running" and info["stop_deferred"]
    state.code = AGILE
    c._tick()
    assert proxy.stops == 1 and not c.dispatch("info", {})["stop_deferred"]


def test_deferred_stop_survives_switching_to_dry_run_and_watchdog_resumes():
    proxy = FakeProxy()
    state = FakeState()
    c = started(proxy=proxy, state=state)
    now = c._barrier_ms + 1
    c._sink._clock = c._sink._wall_clock = lambda: now
    send(c, [0.02, 0, 0, 0, 0, 0], stamp_ms=now)
    state.code = STAND_LOCK
    send(c, [0.02, 0, 0, 0, 0, 0], seq=2, stamp_ms=now)
    assert c.dispatch("config", {"dry_run": True})["ok"]
    assert len(proxy.moves) == 1 and proxy.stops == 0
    state.code = AGILE
    c._tick()
    assert proxy.stops == 1 and not c._sink.holding
    now += loco_servo.WATCHDOG_MS + 1
    c._tick()
    assert proxy.stops == 1 and c._sink.holding


def test_a_new_move_after_unlock_cancels_the_deferred_stop():
    proxy = FakeProxy()
    state = FakeState()
    c = started(proxy=proxy, state=state)
    send(c, [0.02, 0, 0, 0, 0, 0])
    state.code = STAND_LOCK
    send(c, [0.02, 0, 0, 0, 0, 0], seq=2)
    state.code = AGILE
    send(c, [0.5, 0, 0, 0, 0, 0], seq=3)
    assert proxy.moves == [(0.02, 0., 0.), (STEP, 0., 0.)]
    c._tick()
    assert proxy.stops == 0


@pytest.mark.parametrize("stop_ret", [0, 3104])
def test_an_unconfirmed_stop_waits_for_unlock_before_retrying(stop_ret):
    proxy = FakeProxy(stop_ret=3104)
    state = FakeState()
    c = started(proxy=proxy, state=state)
    assert c.dispatch("pause", {})["state"] == "error"
    assert proxy.stops == 1 and c.dispatch("info", {})["stop_pending"]
    state.code = STAND_LOCK
    c._tick()
    info = c.dispatch("info", {})
    assert proxy.stops == 1 and not info["stop_pending"] and info["stop_error"] is None
    state.code = AGILE
    proxy.stop_ret = stop_ret
    c._tick()
    assert proxy.stops == 2
    assert c.dispatch("info", {})["stop_pending"] is (stop_ret != 0)
    c._tick()
    assert proxy.stops == (3 if stop_ret else 2)


@pytest.mark.parametrize("trigger", ["watchdog", "pause", "stop"])
@pytest.mark.parametrize("refused", [False, True])
def test_walk_then_stale_lock_defers_watchdog_pause_and_stop_until_fresh_walkable(
        trigger, refused):
    proxy = FakeProxy()
    state = FakeState()
    c = started(proxy=proxy, state=state)
    if trigger == "watchdog":
        now = c._barrier_ms + 1
        c._sink._clock = c._sink._wall_clock = lambda: now
        send(c, [0.3, 0, 0, 0, 0, 0], stamp_ms=now)
        state.code = STAND_LOCK
        if refused:
            send(c, [0.3, 0, 0, 0, 0, 0], seq=2, stamp_ms=now)
    else:
        send(c, [0.3, 0, 0, 0, 0, 0])
        state.code = STAND_LOCK
        if refused:
            send(c, [0.3, 0, 0, 0, 0, 0], seq=2)

    state.age = 60
    if refused:
        info = c.dispatch("info", {})
        assert info["stop_deferred"] and info["last_command"]["output"] == [0.0] * 6
    if trigger == "watchdog":
        now += loco_servo.WATCHDOG_MS + 1
        c._tick()
    else:
        c.dispatch(trigger, {})

    assert proxy.stops == 0
    assert c.dispatch("info", {})["stop_deferred"]
    state.code, state.age = AGILE, 60
    c._tick()
    assert proxy.stops == 0
    state.age = 0.05
    c._tick()
    assert proxy.stops == 1
    c._tick()
    assert proxy.stops == 1


@pytest.mark.parametrize("trigger", ["watchdog", "pause", "stop"])
def test_stale_locked_legs_without_walking_do_not_defer_a_stop(trigger):
    proxy = FakeProxy()
    state = FakeState(code=STAND_LOCK, age=0.05 if trigger == "watchdog" else 60)
    c = started(proxy=proxy, state=state)
    if trigger == "watchdog":
        now = c._barrier_ms + 1
        c._sink._clock = c._sink._wall_clock = lambda: now
        send(c, [0.3, 0, 0, 0, 0, 0], stamp_ms=now)
        assert c.dispatch("info", {})["refused"] == 1
        state.age = 60
        now += loco_servo.WATCHDOG_MS + 1
        c._tick()
    else:
        assert c.dispatch(trigger, {})["state"] == ("paused" if trigger == "pause" else "idle")

    assert proxy.stops == 0 and not c.dispatch("info", {})["stop_deferred"]


@pytest.mark.parametrize("trigger", ["watchdog", "refused", "pause", "stop"])
def test_walk_then_stale_walkable_state_still_sends_stop(trigger):
    proxy = FakeProxy()
    state = FakeState()
    c = started(proxy=proxy, state=state)
    if trigger == "watchdog":
        now = c._barrier_ms + 1
        c._sink._clock = c._sink._wall_clock = lambda: now
        send(c, [0.3, 0, 0, 0, 0, 0], stamp_ms=now)
        state.age = 60
        now += loco_servo.WATCHDOG_MS + 1
        c._tick()
    else:
        send(c, [0.3, 0, 0, 0, 0, 0])
        state.age = 60
        if trigger == "refused":
            send(c, [0.3, 0, 0, 0, 0, 0], seq=2)
        else:
            c.dispatch(trigger, {})
    assert proxy.stops == 1 and not c.dispatch("info", {})["stop_deferred"]


def test_pause_with_no_received_state_still_sends_stop():
    proxy = FakeProxy()
    c = started(proxy=proxy, state=FakeState(code=None, age=60))
    assert c.dispatch("pause", {})["state"] == "paused"
    assert proxy.stops == 1


def test_pause_and_resume_report_deferred_stop_only_when_present():
    c, proxy, _state = walk_then_lock()
    expected = loco_servo.STOP_DEFERRED_MESSAGE
    assert c.dispatch("pause", {}) == {
        "state": "paused", "input": "/actucore/navi/cmd", "message": expected}
    assert c.dispatch("resume", {}) == {
        "state": "running", "input": "/actucore/navi/cmd", "message": expected}
    assert proxy.stops == 0

    proxy = FakeProxy()
    c = started(proxy=proxy, state=FakeState())
    send(c, [0.3, 0, 0, 0, 0, 0])
    assert c.dispatch("pause", {}) == {"state": "paused", "input": "/actucore/navi/cmd"}
    assert proxy.stops == 1
    assert c.dispatch("resume", {}) == {"state": "running", "input": "/actucore/navi/cmd"}
    assert proxy.stops == 2


@pytest.mark.parametrize("code", [2016, 2017, 9999])
def test_cross_step_upright_and_unknown_codes_are_refused(code):
    assert FakeState(code=code).standing_problem()


def test_posture_must_be_fresh_within_the_servo_watchdog():
    assert FakeState(age=0.4).standing_problem() is None
    assert "过期" in FakeState(age=0.6).standing_problem()


def test_no_state_source_refuses_rather_than_assuming_standing():
    c = loco_servo.LocoServoPlugin({"dry_run": False}, "go2", object(), FakeProxy())
    assert c._standing_problem()
    assert not c._legs_locked()


def test_require_standing_off_skips_the_check():
    proxy = FakeProxy()
    c = started(proxy=proxy, state=FakeState(code=STAND_LOCK), require_standing=False)
    send(c, [0.02, 0, 0, 0, 0, 0])
    assert proxy.moves == [(0.02, 0.0, 0.0)]
    assert c.dispatch("pause", {})["state"] == "paused"
    assert proxy.stops == 1


def test_posture_refusal_stretches_hold_once_and_restarts_after_recovery():
    proxy = FakeProxy()
    state = FakeState()
    c = started(proxy=proxy, state=state)
    send(c, [0.5, 0, 0, 0, 0, 0], seq=1)
    state.code = 2016
    send(c, [0.5, 0, 0, 0, 0, 0], seq=2)
    send(c, [0.5, 0, 0, 0, 0, 0], seq=3)
    assert len(proxy.moves) == 1 and proxy.stops == 1
    state.code = 100
    send(c, [0.5, 0, 0, 0, 0, 0], seq=4)
    assert len(proxy.moves) == 2
    state.code = 2016
    send(c, [0.5, 0, 0, 0, 0, 0], seq=5)
    send(c, [0.5, 0, 0, 0, 0, 0], seq=6)
    assert len(proxy.moves) == 2 and proxy.stops == 2


def test_first_refusal_stop_failure_pauses_and_retries_without_move():
    proxy = FakeProxy(stop_ret=3104)
    c = started(proxy=proxy, state=FakeState(code=2016))
    send(c, [0.02, 0, 0, 0, 0, 0])
    info = c.dispatch("info", {})
    assert proxy.moves == [] and proxy.stops == 1
    assert info["state"] == "paused" and info["stop_pending"]
    proxy.stop_ret = 0
    c._tick()
    info = c.dispatch("info", {})
    assert proxy.moves == [] and proxy.stops == 2
    assert not info["stop_pending"]


def test_after_a_refused_stretch_the_stream_ramps_up_from_zero():
    proxy = FakeProxy()
    state = FakeState(code=2016)
    c = started(proxy=proxy, state=state)
    for seq in range(1, 4):
        send(c, [0.5, 0, 0, 0, 0, 0], seq=seq)
    state.code = 100
    send(c, [0.5, 0, 0, 0, 0, 0], seq=4)
    assert proxy.moves[-1][0] == pytest.approx(STEP)


# ── arbitration with loco ────────────────────────────────────────────────────

def test_the_card_registers_with_loco():
    loco = FakeLoco()
    c = card(loco=loco)
    assert loco.servo is c


def test_starting_is_refused_while_loco_is_driving():
    assert card(loco=FakeLoco(moving=True)).dispatch(
        "start", {"input_topic": "/t"})["state"] == "error"


def test_an_explicit_loco_command_pauses_the_stream():
    proxy = FakeProxy()
    c = started(proxy=proxy, loco=FakeLoco())
    assert c.pause_for_explicit_command("loco.move") is None
    assert c.dispatch("info", {})["state"] == "paused" and proxy.stops == 1
    send(c, [0.02, 0, 0, 0, 0, 0])
    assert proxy.moves == []


def test_an_unconfirmed_stop_is_reported_to_loco():
    c = started(proxy=FakeProxy(stop_ret=3104), loco=FakeLoco())
    assert c.pause_for_explicit_command("loco.move")["code"] == "STOP_UNCONFIRMED"


def test_a_paused_stream_does_not_stop_a_loco_move_that_took_over():
    proxy = FakeProxy()
    loco = FakeLoco()
    c = started(proxy=proxy, loco=loco)
    c.pause_for_explicit_command("loco.move")
    stops = proxy.stops
    loco.moving = True
    c.dispatch("pause", {})
    assert proxy.stops == stops


def test_resume_is_refused_while_loco_is_driving():
    loco = FakeLoco()
    c = started(loco=loco)
    c.dispatch("pause", {})
    loco.moving = True
    assert c.dispatch("resume", {})["state"] == "error"


# ── loco's side (device.py) ──────────────────────────────────────────────────

def _device_loco():
    return device_classes("LocoPlugin")["LocoPlugin"]


class FakeServo:
    def __init__(self, error=None):
        import threading
        self.chassis_lifecycle = threading.RLock()
        self.reasons = []
        self.error = error

    def pause_for_explicit_command(self, reason=""):
        self.reasons.append(reason)
        return self.error


def test_loco_move_pauses_the_servo_before_driving():
    proxy = FakeProxy()
    seen_claims = []
    plugin = _device_loco()({}, "go2", None, proxy)
    proxy.Move = lambda *args: seen_claims.append(plugin._claims) or 0
    servo = FakeServo()
    plugin.attach_servo(servo)
    plugin.dispatch("move", {"vx": 0.1})
    assert servo.reasons == ["loco.move"]
    assert seen_claims == [1]


def test_loco_refuses_to_move_when_the_servo_cannot_confirm_its_stop():
    proxy = FakeProxy()
    plugin = _device_loco()({}, "go2", None, proxy)
    plugin.attach_servo(FakeServo(error={"state": "error", "code": "STOP_UNCONFIRMED"}))
    assert plugin.dispatch("move", {"vx": 0.1})["code"] == "STOP_UNCONFIRMED"
    assert proxy.moves == []
    plugin.dispatch("stop_move", {})
    assert proxy.stops == 1


def test_loco_preferences_do_not_pause_the_servo():
    proxy = FakeProxy()
    proxy.SpeedLevel = lambda level: 0
    plugin = _device_loco()({}, "go2", None, proxy)
    servo = FakeServo()
    plugin.attach_servo(servo)
    plugin.dispatch("speed_level", {"level": 0})
    assert servo.reasons == []


def test_switch_joystick_pauses_the_servo_before_handing_off():
    proxy = FakeProxy()
    proxy.SwitchJoystick = lambda flag: 0
    plugin = _device_loco()({}, "go2", None, proxy)
    servo = FakeServo()
    plugin.attach_servo(servo)
    assert plugin.dispatch("switch_joystick", {"flag": True}) == {"ret": 0, "flag": True}
    assert servo.reasons == ["loco.switch_joystick"]


def test_loco_info_and_unknown_do_not_pause_or_claim_the_servo():
    plugin = _device_loco()({}, "go2", None, FakeProxy())
    servo = FakeServo()
    plugin.attach_servo(servo)
    assert plugin.dispatch("info", {}) is None
    assert plugin.dispatch("unknown", {}) is None
    assert servo.reasons == []
    assert plugin._claims == 0


def test_every_loco_dispatch_action_is_classified():
    source = (Path(__file__).resolve().parents[1] / "unitree" / "go2" / "device.py").read_text(
        encoding="utf-8")
    tree = ast.parse(source)
    loco = next(node for node in tree.body
                if isinstance(node, ast.ClassDef) and node.name == "LocoPlugin")
    dispatch = next(node for node in loco.body
                    if isinstance(node, ast.FunctionDef) and node.name == "_dispatch")
    actions = {
        node.comparators[0].value
        for node in ast.walk(dispatch)
        if (isinstance(node, ast.Compare) and isinstance(node.left, ast.Name)
            and node.left.id == "action" and len(node.ops) == 1
            and isinstance(node.ops[0], ast.Eq) and len(node.comparators) == 1
            and isinstance(node.comparators[0], ast.Constant)
            and isinstance(node.comparators[0].value, str))
    }
    cls = _device_loco()
    schema_actions = {
        action
        for tool in cls({}, "go2", None, FakeProxy()).get_tools()
        for action in tool["inputSchema"]["properties"]["action"]["enum"]
    }
    non_motion = {"speed_level", "auto_recovery_set", "auto_recovery_get"}
    assert actions == schema_actions == cls._MOTION_ACTIONS | non_motion
    assert cls._MOTION_ACTIONS.isdisjoint(non_motion)


def test_loco_reports_a_continuous_move_as_moving():
    plugin = _device_loco()({}, "go2", None, FakeProxy())
    assert plugin.is_moving() is False
    plugin.dispatch("move", {"vx": 0.1, "duration": -1})
    assert plugin.is_moving() is True
    plugin.dispatch("stop_move", {})
    assert plugin.is_moving() is False


def test_timed_stop_failure_latches_movement_and_blocks_servo_start():
    proxy = FakeProxy(stop_ret=3104)
    plugin = _device_loco()({}, "go2", None, proxy)
    c = card(proxy=proxy, loco=plugin)
    result = plugin.dispatch("move", {"vx": 0.1, "duration": 0.01})
    assert result["ret"] == 0 and proxy.stops == 1
    assert plugin.is_moving()
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "error"
    proxy.stop_ret = 0
    assert plugin.dispatch("stop_move", {})["ret"] == 0
    assert not plugin.is_moving()
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "ready"


def _start_continuous_move(plugin, move_started):
    before = set(threading.enumerate())
    plugin.dispatch("move", {"vx": 0.1, "duration": -1})
    assert move_started.wait(1)
    return next(thread for thread in threading.enumerate()
                if thread.name == "go2_loco_continuous_move" and thread not in before)


def test_continuous_stop_failure_latches_and_blocks_servo_start():
    proxy = FakeProxy(stop_ret=3104)
    move_started = threading.Event()
    original_move = proxy.Move

    def mark_move(vx, vy, vyaw):
        move_started.set()
        return original_move(vx, vy, vyaw)

    proxy.Move = mark_move
    plugin = _device_loco()({}, "go2", None, proxy)
    c = card(proxy=proxy, loco=plugin)
    worker = _start_continuous_move(plugin, move_started)
    assert plugin.dispatch("stop_move", {})["ret"] == 3104
    worker.join(timeout=1)
    assert not worker.is_alive()
    assert proxy.stops == 1 and plugin.is_moving()
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "error"
    proxy.stop_ret = 0
    assert plugin.dispatch("stop_move", {})["ret"] == 0
    assert not plugin.is_moving()
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "ready"


def test_continuous_stop_failure_latches_after_thread_failure():
    proxy = FakeProxy(stop_ret=3104)
    move_started = threading.Event()
    release_failure = threading.Event()

    def fail_move(_vx, _vy, _vyaw):
        move_started.set()
        release_failure.wait(timeout=1)
        return 3104

    proxy.Move = fail_move
    plugin = _device_loco()({}, "go2", None, proxy)
    c = card(proxy=proxy, loco=plugin)
    worker = _start_continuous_move(plugin, move_started)
    release_failure.set()
    worker.join(timeout=1)
    assert not worker.is_alive()
    assert proxy.stops == 1 and plugin.is_moving()
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "error"
    proxy.stop_ret = 0
    assert plugin.dispatch("stop_move", {})["ret"] == 0
    assert not plugin.is_moving()
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "ready"


def test_damp_during_continuous_move_still_reports_moving():
    proxy = FakeProxy()
    move_started = threading.Event()
    original_move = proxy.Move

    def mark_move(vx, vy, vyaw, timeout=15.0):
        move_started.set()
        return original_move(vx, vy, vyaw, timeout=timeout)

    proxy.Move = mark_move
    proxy.Damp = lambda: 0
    plugin = _device_loco()({}, "go2", None, proxy)
    worker = _start_continuous_move(plugin, move_started)
    assert plugin.dispatch("damp", {})["ret"] == 0
    assert plugin.is_moving()
    assert plugin.dispatch("stop_move", {})["ret"] == 0
    worker.join(timeout=1)
    assert not worker.is_alive()
    assert not plugin.is_moving()


@pytest.mark.parametrize("axis", ["vx", "vy", "vyaw"])
def test_loco_reports_a_raw_move_until_stopped_or_zeroed(axis):
    plugin = _device_loco()({}, "go2", None, FakeProxy())
    plugin.dispatch("move", {axis: 0.1})
    assert plugin.is_moving() is True
    plugin.dispatch("stop_move", {})
    assert plugin.is_moving() is False
    plugin.dispatch("move", {axis: 0.1})
    plugin.dispatch("move", {axis: 0})
    assert plugin.is_moving() is False


def test_a_failed_raw_move_does_not_claim_the_chassis():
    plugin = _device_loco()({}, "go2", None, FakeProxy(move_ret=3104))
    plugin.dispatch("move", {"vx": 0.1})
    assert plugin.is_moving() is False


@pytest.mark.parametrize("action,args,moving", [
    ("damp", {}, False), ("stand_down", {}, False), ("euler", {"roll": 1}, True),
    ("move", {"duration": 0}, False), ("move", {"vx": 0.2, "duration": 0.01}, False),
])
def test_only_stops_and_timed_moves_release_a_raw_move(action, args, moving):
    proxy = FakeProxy()
    proxy.Damp = proxy.StandDown = lambda: 0
    proxy.Euler = lambda roll, pitch, yaw: 0
    plugin = _device_loco()({}, "go2", None, proxy)
    plugin.dispatch("move", {"vx": 0.1})
    assert plugin.is_moving() is True
    plugin.dispatch(action, args)
    assert plugin.is_moving() is moving


def test_a_disarmed_servo_reports_the_error_without_stopping_a_loco_move():
    proxy = FakeProxy(move_ret=3104, stop_ret=3104)
    plugin = _device_loco()({}, "go2", None, proxy)
    c = started(proxy=proxy, loco=plugin)
    send(c, [0.02, 0, 0, 0, 0, 0])
    assert plugin.dispatch("move", {"vx": 0.1})["code"] == "STOP_UNCONFIRMED"
    proxy.move_ret = proxy.stop_ret = 0
    plugin.dispatch("move", {"vx": 0.1})
    assert plugin.is_moving()
    stops = proxy.stops
    c._tick()
    info = c.dispatch("info", {})
    assert info["state"] == "error" and not info["stop_pending"]
    for action in ("pause", "resume"):
        assert c.dispatch(action, {}) == {"state": "error", "message": info["message"]}
    assert c.dispatch("stop", {}) == {"state": "idle"}
    assert proxy.stops == stops and plugin.is_moving()


def test_a_raw_loco_move_blocks_servo_start_and_resume():
    proxy = FakeProxy()
    plugin = _device_loco()({}, "go2", None, proxy)
    c = card(proxy=proxy, loco=plugin)
    plugin.dispatch("move", {"vx": 0.1})
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "error"
    plugin.dispatch("stop_move", {})
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "ready"
    plugin.dispatch("move", {"vy": 0.1})
    assert c.dispatch("resume", {})["state"] == "error"
    plugin.dispatch("move", {"vy": 0})
    assert c.dispatch("resume", {})["state"] == "running"


def test_loco_counts_as_moving_while_a_motion_command_runs():
    seen = []
    proxy = FakeProxy()
    plugin = _device_loco()({}, "go2", None, proxy)
    plugin.attach_servo(FakeServo())
    proxy.StandUp = lambda: seen.append(plugin.is_moving()) or 0
    plugin.dispatch("stand_up", {})
    assert seen == [True] and plugin.is_moving() is False


# ── obstacles_avoid / spatial / controlled_spatial arbitration ───────────────

def _device_obstacles_avoid():
    return device_classes("ObstaclesAvoidPlugin")["ObstaclesAvoidPlugin"]


def _oa_proxy(ret=0):
    return SimpleNamespace(
        OA_SwitchSet=lambda on: ret,
        OA_SwitchGet=lambda: (ret, True),
        OA_UseRemoteCommandFromApi=lambda flag: ret,
        OA_Move=lambda vx, vy, vyaw: ret,
        OA_MoveToIncrementPosition=lambda x, y, yaw: ret,
        OA_MoveToAbsolutePosition=lambda x, y, yaw: ret,
    )


def test_obstacles_avoid_motion_pauses_servo_and_blocks_start_resume():
    oa_proxy = _oa_proxy()
    oa = _device_obstacles_avoid()({}, "go2", None, oa_proxy)
    c = started()
    c.add_chassis_owner("obstacles_avoid", oa)

    # Non-motion queries do not pause loco_servo.
    assert oa.dispatch("get_status", {}) == {"ret": 0, "enabled": True}
    assert oa.dispatch("enable", {}) == {"ret": 0, "enabled": True}
    assert c.dispatch("info", {})["state"] == "running"

    # Motion pauses loco_servo and latches ownership until stopped or disabled.
    assert oa.dispatch("move", {"vx": 0.4})["ret"] == 0
    assert c.dispatch("info", {})["state"] == "paused"
    assert oa.is_moving() is True
    assert "obstacles_avoid" in c.dispatch("resume", {})["message"]

    # Zero-velocity stop releases ownership so loco_servo can resume.
    assert oa.dispatch("move", {"vx": 0, "vy": 0, "vyaw": 0})["ret"] == 0
    assert oa.is_moving() is False
    assert c.dispatch("resume", {})["state"] == "running"

    # Incremental/absolute moves also pause and latch until disable clears them.
    assert oa.dispatch("move_to_increment", {"vx": 0.5})["ret"] == 0
    assert c.dispatch("info", {})["state"] == "paused"
    assert oa.is_moving() is True
    assert c.dispatch("stop", {})["state"] == "idle"
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "error"
    assert oa.dispatch("disable", {})["ret"] == 0
    assert oa.is_moving() is False
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "ready"


def test_obstacles_avoid_refuses_motion_when_servo_stop_unconfirmed_but_allows_zero_stop():
    oa_moves = []
    oa_proxy = _oa_proxy()
    oa_proxy.OA_Move = lambda vx, vy, vyaw: oa_moves.append((vx, vy, vyaw)) or 0
    oa = _device_obstacles_avoid()({}, "go2", None, oa_proxy)
    oa.attach_servo(FakeServo(error={"state": "error", "code": "STOP_UNCONFIRMED"}))

    assert oa.dispatch("move", {"vx": 0.3})["code"] == "STOP_UNCONFIRMED"
    assert oa.dispatch("take_control", {})["code"] == "STOP_UNCONFIRMED"
    assert oa_moves == []

    assert oa.dispatch("move", {"vx": 0, "vy": 0, "vyaw": 0})["ret"] == 0
    assert oa_moves == [(0.0, 0.0, 0.0)]


def _import_go2_module(name):
    import importlib.util
    path = Path(__file__).resolve().parents[1] / "unitree" / "go2" / f"{name}.py"
    unique_name = f"_go2_test_{name}"
    if unique_name in sys.modules:
        return sys.modules[unique_name]

    def _load():
        spec = importlib.util.spec_from_file_location(unique_name, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        sys.modules[unique_name] = module
        return module

    try:
        return _load()
    except ModuleNotFoundError:
        fake_qos = SimpleNamespace(
            QoSProfile=lambda **kw: kw,
            ReliabilityPolicy=SimpleNamespace(BEST_EFFORT="best_effort"),
            HistoryPolicy=SimpleNamespace(KEEP_LAST="keep_last"),
        )
        fake_node = SimpleNamespace(Node=object)
        fake_std = SimpleNamespace(String=object, UInt8MultiArray=object)
        stubs = {
            "rclpy": SimpleNamespace(node=fake_node, qos=fake_qos),
            "rclpy.node": fake_node,
            "rclpy.qos": fake_qos,
            "std_msgs": SimpleNamespace(msg=fake_std),
            "std_msgs.msg": fake_std,
        }
        inserted = {k: v for k, v in stubs.items() if k not in sys.modules}
        sys.modules.update(inserted)
        try:
            return _load()
        finally:
            for k in inserted:
                sys.modules.pop(k, None)


def test_spatial_navigation_pauses_servo_and_blocks_start_until_stopped():
    spatial_mod = _import_go2_module("spatial")
    SpatialPlugin = spatial_mod.SpatialPlugin

    sp = object.__new__(SpatialPlugin)
    sp._nav_executing = False
    sp._nav_active_count = 0
    sp._nav_state_lock = threading.Lock()
    sp._servo = None
    sp._nav_waypoints = []
    sp._nav_target_yaw = 0.0

    started_evt = threading.Event()
    release_evt = threading.Event()
    oa_calls = []
    sp._rpc_proxy = SimpleNamespace(
        OA_SwitchSet=lambda on: oa_calls.append(("switch", on)) or 0,
        OA_UseRemoteCommandFromApi=lambda flag: oa_calls.append(("api", flag)) or 0,
        OA_Move=lambda x, y, z: oa_calls.append(("move", x, y, z)) or 0,
        Move=lambda x, y, z: 0,
    )
    sp._node = SimpleNamespace(
        is_slam_alive=lambda: True,
        get_pose_nav=lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0},
        _nav_arrived=threading.Event(),
        _nav_error=None,
        _nav_path_overlay=None,
        _last_map_publish_time=0,
        _maybe_publish_full_map=lambda: None,
        set_nav_target=lambda name: None,
    )
    sp._ensure_planner_loaded = lambda: True
    sp._planner = SimpleNamespace(
        get_grid_as_points=lambda: None,
        is_reachable=lambda x, y: True,
        plan=lambda start, target: [(0.0, 0.0), (1.0, 0.0)],
    )
    sp._build_path_overlay_with_bias = lambda wps: None

    def fake_execute():
        started_evt.set()
        try:
            release_evt.wait(2)
        finally:
            sp._rpc_proxy.OA_Move(0, 0, 0)
            sp._rpc_proxy.OA_UseRemoteCommandFromApi(False)
            with sp._nav_state_lock:
                sp._nav_active_count = max(0, sp._nav_active_count - 1)
                if sp._nav_active_count == 0:
                    sp._nav_executing = False

    sp._execute_waypoints = fake_execute

    c = started()
    c.add_chassis_owner("spatial", sp)

    res = sp._navigate_with_planner(1.0, 0.0, 0.0, tag_name="desk")
    assert res["status"] == "navigating"
    assert started_evt.wait(2)
    assert c.dispatch("info", {})["state"] == "paused"
    assert sp.is_moving() is True
    assert "spatial" in c.dispatch("resume", {})["message"]

    release_evt.set()
    deadline = time.monotonic() + 2.0
    while sp.is_moving() and time.monotonic() < deadline:
        time.sleep(0.01)
    assert sp.is_moving() is False
    assert c.dispatch("resume", {})["state"] == "running"

    # Real _execute_waypoints clears is_moving() as soon as OA_Move(0,0,0) and
    # OA_UseRemoteCommandFromApi(False) finish, before the 5s overlay sleep.
    sp._execute_waypoints = SpatialPlugin._execute_waypoints.__get__(sp, SpatialPlugin)
    sp._servo = None
    sp._nav_waypoints = [(0.0, 0.0)]
    sp._nav_target_yaw = 0.0
    sp._nav_executing = True
    sp._nav_active_count = 1
    sp._node._nav_arrived.clear()
    sp._node.get_pose_nav = lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0}
    sleep_seen_moving = []

    def fake_sleep(sec):
        if sec >= 5:
            sleep_seen_moving.append(sp.is_moving())

    with mock.patch.object(spatial_mod.time, "sleep", side_effect=fake_sleep):
        sp._execute_waypoints()
    assert sp.is_moving() is False
    assert sleep_seen_moving == [False]

    # If servo cannot confirm its stop, spatial navigation must not start.
    sp.attach_servo(FakeServo(error={"state": "error", "code": "STOP_UNCONFIRMED"}))
    err = sp._navigate_with_planner(1.0, 0.0, 0.0)
    assert err["code"] == "STOP_UNCONFIRMED"
    assert sp.is_moving() is False


def test_controlled_spatial_pauses_servo_and_tracks_navigation_lifecycle():
    cs_mod = _import_go2_module("controlled_spatial")
    ControlledSpatialPlugin = cs_mod.ControlledSpatialPlugin

    cs = object.__new__(ControlledSpatialPlugin)
    cs._servo = None
    cs._nav_active = False
    cs._claims = 0
    cs._claims_lock = threading.Lock()
    cs._nav_arrived = threading.Event()
    cs._nav_error = None
    cs._lock = threading.Lock()
    cs._current_pose = None
    cs._map_status = "idle"
    cs._client = SimpleNamespace(
        NavigateTo=lambda *a, **kw: (0, None),
        PauseNav=lambda: (0, None),
        ResumeNav=lambda: (0, None),
    )

    c = started()
    c.add_chassis_owner("controlled_spatial", cs)

    assert cs.dispatch("navigate_to_pose", {"x": 1.0, "y": 0.0, "yaw": 0.0})["status"] == "navigating"
    assert c.dispatch("info", {})["state"] == "paused"
    assert cs.is_moving() is True
    assert "controlled_spatial" in c.dispatch("resume", {})["message"]

    # SLAM arrival clears movement ownership.
    cs._on_slam_info(SimpleNamespace(data=json.dumps({"type": "ctrl_info", "data": {"is_arrived": True}})))
    assert cs.is_moving() is False
    assert c.dispatch("resume", {})["state"] == "running"

    # resume_nav pauses servo again; stop_nav releases it.
    assert cs.dispatch("resume_nav", {})["status"] == "resumed"
    assert c.dispatch("info", {})["state"] == "paused"
    assert cs.is_moving() is True
    assert cs.dispatch("stop_nav", {})["status"] == "stopped"
    assert cs.is_moving() is False
    assert c.dispatch("resume", {})["state"] == "running"


def test_every_obstacles_avoid_dispatch_action_is_classified():
    cls = _device_obstacles_avoid()
    schema_actions = set(cls({}, "go2", None, _oa_proxy()).get_tool()["inputSchema"]["properties"]["action"]["enum"])
    non_motion = {"enable", "disable", "get_status"}
    assert schema_actions == cls._MOTION_ACTIONS | non_motion
    assert cls._MOTION_ACTIONS.isdisjoint(non_motion)


def test_card_stop_releases_ownership_only_when_chassis_stop_succeeds():
    # Idle stop sends no stop RPC (preserves locked standing).
    proxy = FakeProxy()
    loco = _device_loco()({}, "go2", None, proxy)
    assert loco.dispatch("stop", {}) == {"state": "idle"}
    assert proxy.stops == 0

    # Active raw loco.move: failed stop stays latched (fail-closed), confirmed stop releases.
    loco.dispatch("move", {"vx": 0.2})
    assert loco.is_moving() is True
    proxy.stop_ret = 3104
    assert loco.dispatch("stop", {})["state"] == "error"
    assert loco.is_moving() is True
    proxy.stop_ret = 0
    assert loco.dispatch("stop", {}) == {"state": "idle"}
    assert loco.is_moving() is False

    # Same for obstacles_avoid: idle stop sends no OA_Move; latched move stops & releases on ret=0.
    oa_calls = []
    oa_ret = [0]
    oa_proxy = _oa_proxy()
    oa_proxy.OA_Move = lambda vx, vy, vyaw: oa_calls.append((vx, vy, vyaw)) or oa_ret[0]
    oa = _device_obstacles_avoid()({}, "go2", None, oa_proxy)
    assert oa.dispatch("stop", {}) == {"state": "idle"}
    assert oa_calls == []
    oa.dispatch("move_to_absolute", {"vx": 1.0, "vy": 0.0, "vyaw": 0.0})
    assert oa.is_moving() is True
    oa_ret[0] = 3104
    assert oa.dispatch("stop", {})["state"] == "error"
    assert oa.is_moving() is True
    oa_ret[0] = 0
    assert oa.dispatch("stop", {}) == {"state": "idle"}
    assert oa.is_moving() is False
    assert oa_calls[-1] == (0.0, 0.0, 0.0)


def test_go2_bundle_registers_all_chassis_owners_with_loco_servo():
    source = (Path(__file__).resolve().parents[1] / "unitree" / "go2" / "main.py").read_text(encoding="utf-8")
    tree = ast.parse(source)
    registered = set()
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == "add_chassis_owner" and node.args
                and isinstance(node.args[0], ast.Constant)):
            registered.add(node.args[0].value)
    assert {"obstacles_avoid", "controlled_spatial", "spatial"} <= registered

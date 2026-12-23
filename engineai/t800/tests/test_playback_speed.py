"""Offline replay tests with the T800 ROS stubs and a deterministic tick clock."""

import sys
import threading

import pytest

from test_device_contract import CONFIG, FakeRos, load_device
from test_gait_and_recorder import FakeMotionState, safe_positions
from control import JointTrajectoryInterpolator, T800_JOINT_VELOCITY_LIMITS
from main import T800DeviceBundle
from playback_speed import PLAY_BUDGET, PHASE_RESERVE, PlaybackSpeedCard, ReplayTempo


def frames(*positions, interval=100):
    return [{"timestamp": 500 + i * interval, "positions": safe_positions(torso_yaw=p)}
            for i, p in enumerate(positions)]


def test_ramp_reanchors_without_position_or_velocity_jump():
    tempo = ReplayTempo(0)
    assert tempo.sample(0) == (0, 1.0)
    tempo.set_speed(2, lambda: 0)
    assert tempo.sample(250_000_000) == (312_500_000, 1.5)
    tempo.set_speed(0.5, lambda: 250_000_000)
    assert tempo.sample(250_000_000) == (312_500_000, 1.5)
    assert tempo.sample(750_000_000) == (812_500_000, 0.5)
    assert tempo.position(1_000_000_000) == 937_500_000


def test_bounds_include_interior_velocity_peak_and_acp_budget():
    path = JointTrajectoryInterpolator(frames(0, 1, 0), [12])
    minimum, maximum = path.speed_bounds()
    # The first segment peaks between 100 Hz samples, at u = 1/3.
    assert maximum == pytest.approx(T800_JOINT_VELOCITY_LIMITS[12] / (40 / 3))
    tempo = ReplayTempo(0, maximum, min_scale=minimum)
    result = tempo.set_speed(2, lambda: 0)
    assert result["clamped"] and result["speed_scale"] == maximum
    assert result["requested_speed_scale"] == 2
    assert result["current_speed_scale"] == 1
    with pytest.raises(ValueError, match="velocity"):
        path.speed_bounds(2)
    with pytest.raises(ValueError, match="velocity"):
        JointTrajectoryInterpolator(frames(0, 1, 0, interval=50), [12]).speed_bounds(0.5)
    long = JointTrajectoryInterpolator(frames(0, 0, interval=PLAY_BUDGET * 750), [12])
    assert long.speed_bounds() == (0.75, 2.0)
    slow = ReplayTempo(0, min_scale=long.speed_bounds()[0]).set_speed(0.5, lambda: 0)
    assert slow["clamped"] and slow["speed_scale"] == 0.75


def test_clipped_plateau_has_zero_velocity():
    path = JointTrajectoryInterpolator(frames(0, 1, 1, 0), [12])
    pos, vel = path.sample(0.125)
    assert pos.tolist() == [1.0]
    assert vel.tolist() == [0.0]


class Ticks(threading.Event):
    now_ns = 0

    def wait(self, timeout):
        self.now_ns += round(timeout * 1e9)
        return self.is_set()


@pytest.fixture
def recorder(tmp_path):
    config = {"plugins": {"motion_recorder": {"recordings_dir": str(tmp_path)}}}
    plugin = load_device().MotionRecorderPlugin(config, "t800", FakeRos())
    plugin.start()
    plugin.set_reset_controls(FakeMotionState("lower_body_balance"), None)
    plugin._latest_joint_positions = safe_positions()
    plugin._coarse_clock = False
    plugin.calls = []
    plugin._acp_notify = lambda *args: plugin.calls.append(args)
    return plugin


def run_replay(recorder, on_tick, speed=1.0, *, path=None):
    ticks = Ticks()
    recorder._playback_clock_ns = lambda: ticks.now_ns
    publisher = recorder._override_publisher

    def publish(message):
        publisher.messages.append(message)
        if message.weight:
            on_tick(ticks.now_ns, message)

    publisher.publish = publish
    recorder._start_playback_after_reset(
        path or frames(0, 0.5, interval=500), "demo", speed, "action", ticks,
    )
    recorder._playback_thread.join(timeout=2)
    assert not recorder._playback_thread.is_alive()
    return publisher.messages


def test_live_messages_join_at_zero_and_scale_velocity(recorder):
    card = PlaybackSpeedCard(recorder)
    replies = []
    body = []

    def tick(now, message):
        if now == 0:
            replies.append(card.dispatch("preset", {"preset": "0.5x"}))
        if now >= 500_000_000:
            body.append((message.position[0], message.velocity[0]))
            if len(body) == 1:
                replies.append(card.dispatch("set_speed", {"speed_scale": 1.5}))
                card.stop()
                replies.append(card.dispatch("info", {}))

    messages = run_replay(recorder, tick)
    assert messages[-1].weight == 0
    assert recorder.calls[0][1] == "completed"
    assert replies[0]["code"] == "replay_blending"
    assert replies[1]["current_speed_scale"] == 1.0
    assert replies[2]["active"] and replies[2]["action_id"] == "action"
    assert replies[2]["speed_scale"] == 1.5
    # Unit slope: position equals integrated tempo, velocity equals instantaneous tempo.
    assert body[0] == (0, 1)
    assert body[10] == pytest.approx((0.11, 1.2))
    assert body[30] == pytest.approx((0.3875, 1.5))
    assert body[-1] == (0.5, 1.5)
    assert not recorder.playback_speed_status()["active"]


@pytest.mark.parametrize("speed", [0.25, 3.0])
def test_legacy_fixed_speed_replay(recorder, speed):
    replies = []

    def tick(now, message):
        if now == 500_000_000:
            replies.append(recorder.set_playback_speed(1))

    messages = run_replay(recorder, tick, speed)
    assert replies[0]["code"] == "unadjustable_initial_speed"
    assert messages[-1].weight == 0
    assert messages[-2].position[0] == pytest.approx(0.5)
    assert recorder.calls[0][1] == "completed"


@pytest.mark.parametrize("interrupt", ["stop_playback", "interrupt_motion", "mode_change"])
def test_stop_or_balance_loss_releases_before_next_tick(recorder, interrupt):
    def tick(now, message):
        if now == 550_000_000:
            recorder.set_playback_speed(2)
            if interrupt == "mode_change":
                recorder._state.current = "pd_stand"
            elif interrupt == "interrupt_motion":
                recorder.interrupt_motion()
            else:
                recorder.dispatch("stop_playback", {})

    messages = run_replay(recorder, tick)
    assert len(messages) > 56 and all(m.weight == 0 for m in messages[56:])
    assert recorder.calls[0][1] == ("error" if interrupt == "mode_change" else "cancelled")
    assert recorder.playback_speed_status()["phase"] == "idle"


def test_superseded_worker_cannot_release_or_clear_successor(recorder):
    new_tempo = ReplayTempo(0)

    def tick(now, message):
        if now == 500_000_000:
            with recorder._lock:
                recorder._playback_generation += 1
                recorder._playback_action_id = "successor"
                recorder._replay_tempo = new_tempo
                recorder._playback_stop = threading.Event()

    messages = run_replay(recorder, tick)
    assert len(messages) == 51 and messages[-1].weight == 1
    assert recorder._replay_tempo is new_tempo
    assert recorder.playback_speed_status()["action_id"] == "successor"


def test_bundle_retimes_active_replay_and_caps_fast_segment(recorder):
    # Keep a long lead-in, then run through a short high-speed segment.
    path = frames(*([0] * 21), 1, 0)
    driver = T800DeviceBundle.__new__(T800DeviceBundle)
    driver._active_plugins = [PlaybackSpeedCard(recorder)]
    driver._motion_events = None
    driver._motion_interrupt_group = recorder
    results = []

    def tick(now, message):
        commands = {
            500_000_000: {"action": "preset", "preset": "0.5x"},
            800_000_000: {"action": "set_speed", "speed_scale": 1.5},
            1_300_000_000: {"action": "preset", "preset": "2x"},
            1_500_000_000: {"action": "info"},
        }
        if now in commands:
            results.append(driver.dispatch("motion_speed_control", commands[now]))

    messages = run_replay(recorder, tick, path=path)
    assert recorder.calls[0][1] == "completed"
    assert [r["speed_scale"] for r in results[:2]] == [0.5, 1.5]
    assert results[2]["clamped"] and 1 < results[2]["speed_scale"] < 2
    assert results[3]["current_speed_scale"] == results[2]["speed_scale"]
    peak = max(abs(m.velocity[0]) for m in messages)
    assert 20 < peak <= T800_JOINT_VELOCITY_LIMITS[12]
    assert messages[-1].weight == 0


def test_card_validation_and_lifecycle_never_publish(recorder):
    card = PlaybackSpeedCard(recorder)
    assert card.start() == {"state": "ready"}
    assert card.stop() == {"state": "idle"}
    assert not card.dispatch("info", {})["active"]
    for value in (True, "1", None, float("nan"), float("inf"), 0.49, 2.01):
        assert card.dispatch("set_speed", {"speed_scale": value})["code"] == "invalid_speed_scale"
    for value in ([], None, 1, "3x"):
        assert card.dispatch("preset", {"preset": value})["code"] == "invalid_speed_preset"
    assert card.dispatch("preset", {"preset": "1x"}) == {
        "state": "error", "code": "no_adjustable_replay", "error": "no_adjustable_replay",
    }
    assert not recorder._override_publisher.messages


def test_bundle_routes_without_motion_gate_or_resource_conflict(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, "device", load_device())
    plugins = {"motion_recorder": {"enabled": True, "recordings_dir": str(tmp_path)}}

    def bundle():
        return T800DeviceBundle({**CONFIG, "plugins": plugins}, "t800", FakeRos())

    driver = bundle()
    driver._active_plugins = driver._plugins
    speed = PlaybackSpeedCard.PREFIX
    tools = {tool["name"]: tool for tool in driver.get_all_tools()}
    assert speed not in driver._MOTION_OUTPUT_TOOLS
    assert tools[speed]["type"] == "actuator" and not tools[speed]["multiInstance"]
    resource = tools[speed]["inputSchema"]["x-resource"]
    holder = tools["motion_recorder"]["inputSchema"]
    assert resource == "t800_replay_tempo" and resource not in holder["x-resource"]
    assert holder["x-completion"]["timeout"] == PLAY_BUDGET + PHASE_RESERVE
    assert driver.dispatch(speed, {"action": "set_speed", "speed_scale": 1})["code"] == "no_adjustable_replay"
    plugins["motion_speed_control"] = {"enabled": False}
    assert not any(isinstance(p, PlaybackSpeedCard) for p in bundle()._plugins)
    plugins["motion_speed_control"]["enabled"] = True
    plugins["motion_recorder"]["enabled"] = False
    assert not any(isinstance(p, PlaybackSpeedCard) for p in bundle()._plugins)

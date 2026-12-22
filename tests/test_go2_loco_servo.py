"""The Go2 loco_servo card: the `control/velocity` sink navi drives Go2 through.

Mirrors deep_robotics/s10_pro's servo: descriptor, holding and rebasing, the
stale-command barrier, posture refusal and arbitration with `loco`. Settings
validation lives in test_go2_loco_servo_settings.py.

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_go2_loco_servo.py -q
"""

from __future__ import annotations

import ast
from pathlib import Path
import time

import pytest

from go2_loco_servo_fakes import (DAMPING, FakeLoco, FakeProxy, FakeState, Msg, card, command,
                                  device_classes, loco_servo, send, started)
from common.control import parse_descriptor

STEP = 0.3 / 10          # default linear_acceleration / expected_hz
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
    assert d["footprint"] == {"half_width": pytest.approx(0.205),
                              "half_length": pytest.approx(0.35), "source": "estimate"}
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


def test_a_zero_command_stops_at_once_not_at_the_step_rate():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    for seq in range(1, 12):
        send(c, [0.3, 0, 0, 0, 0, 0], seq=seq)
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
    stopped = c.dispatch("stop", {})
    assert stopped["state"] == "error" and "StopMove returned 42" in stopped["message"]
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "error"
    info = c.dispatch("info", {})
    assert info["state"] == "error" and "Move returned 3104" in info["message"]
    assert info["stop_pending"] and info["stop_error"] == "StopMove returned 42"
    proxy.stop_ret = 0
    c._tick()
    assert proxy.stop_timeouts == [0.5] * 4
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


def test_each_stop_attempt_has_a_short_timeout_and_retries_on_the_next_tick():
    proxy = FakeProxy(stop_ret=3104)
    c = started(proxy=proxy)
    assert c.dispatch("pause", {})["state"] == "error"
    assert proxy.stop_timeouts == [loco_servo.STOP_TIMEOUT_S]
    proxy.stop_ret = 0
    c._tick()
    assert proxy.stop_timeouts == [0.5, 0.5]
    assert not c.dispatch("info", {})["stop_pending"]


def test_an_unconfirmed_stop_is_retried_until_confirmed(capsys):
    proxy = FakeProxy(stop_ret=3104)
    c = started(proxy=proxy)
    assert c.dispatch("pause", {})["state"] == "error"
    for _ in range(5):
        c._tick()
    info = c.dispatch("info", {})
    assert info["stop_pending"] is True and "3104" in info["stop_error"]
    assert capsys.readouterr().out.count("retrying until confirmed") == 1
    proxy.stop_ret = 0
    c._tick()
    assert c.dispatch("info", {})["stop_pending"] is False


def test_stop_stops_the_chassis_before_tearing_down():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    assert c.dispatch("stop", {})["state"] == "idle"
    assert proxy.stops == 1


def test_stop_keeps_the_stream_paused_when_the_stop_is_unconfirmed():
    proxy = FakeProxy(stop_ret=3104)
    c = started(proxy=proxy)
    assert c.dispatch("stop", {})["state"] == "error"
    assert c.dispatch("info", {})["state"] == "paused"


def test_start_without_a_topic_says_what_to_wire():
    assert "input_topic" in card().dispatch("start", {})["message"]


def test_start_accepts_the_canvas_input_topics_list():
    c = card()
    r = c.dispatch("start", {"input_topics": ["/actucore/navi/cmd"], "instance_id": "x"})
    assert r["state"] == "ready" and r["input"] == "/actucore/navi/cmd"


# ── posture ──────────────────────────────────────────────────────────────────

def test_starting_does_not_depend_on_posture():
    assert card(state=FakeState(code=DAMPING)).dispatch(
        "start", {"input_topic": "/t"})["state"] == "ready"


def test_a_command_is_refused_and_held_while_the_dog_is_not_standing():
    proxy = FakeProxy()
    c = started(proxy=proxy, state=FakeState(code=DAMPING))
    send(c, [0.02, 0, 0, 0, 0, 0])
    send(c, [0.02, 0, 0, 0, 0, 0], seq=2)
    assert proxy.moves == [] and proxy.stops == 2
    assert c.dispatch("info", {})["refused"] == 2


@pytest.mark.parametrize("code", [2016, 2017, 9999])
def test_cross_step_upright_and_unknown_codes_are_refused(code):
    assert FakeState(code=code).standing_problem()


def test_posture_must_be_fresh_within_the_servo_watchdog():
    assert FakeState(age=0.4).standing_problem() is None
    assert "过期" in FakeState(age=0.6).standing_problem()


def test_no_state_source_refuses_rather_than_assuming_standing():
    c = loco_servo.LocoServoPlugin({"dry_run": False}, "go2", object(), FakeProxy())
    assert c._standing_problem()


def test_require_standing_off_skips_the_check():
    proxy = FakeProxy()
    c = started(proxy=proxy, state=FakeState(code=DAMPING), require_standing=False)
    send(c, [0.02, 0, 0, 0, 0, 0])
    assert proxy.moves == [(0.02, 0.0, 0.0)]


def test_after_a_refused_stretch_the_stream_ramps_up_from_zero():
    proxy = FakeProxy()
    state = FakeState(code=DAMPING)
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
    assert actions == cls._MOTION_ACTIONS | cls._NON_MOTION
    assert cls._MOTION_ACTIONS.isdisjoint(cls._NON_MOTION)


def test_loco_reports_a_continuous_move_as_moving():
    plugin = _device_loco()({}, "go2", None, FakeProxy())
    assert plugin.is_moving() is False
    plugin.dispatch("move", {"vx": 0.1, "duration": -1})
    assert plugin.is_moving() is True
    plugin.dispatch("stop_move", {})
    assert plugin.is_moving() is False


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

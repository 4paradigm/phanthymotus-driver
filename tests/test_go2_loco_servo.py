"""The Go2 loco_servo card — the `control/velocity` sink navi drives Go2 through.

`ControlSink` is tested on its own in test_control_sink.py. This file covers
what is Go2-shaped:

  - the descriptor navi negotiates against, including the pinned axes
  - commands reaching `RpcProxy.Move` in Go2's (vx, vy, vyaw rad/s) order
  - the posture gate on the FSM code from rt/sportmodestate
  - holding means commanding a stop, and `dry_run` reaching neither
  - the arbitration with `loco`, both directions

No robot, no ROS, no Unitree SDK, so this runs on a laptop.

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_go2_loco_servo.py -q
"""

from __future__ import annotations

import importlib.util
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def _load():
    bundle = ROOT / "unitree" / "go2"
    sys.path.insert(0, str(bundle))
    try:
        spec = importlib.util.spec_from_file_location(
            "go2_loco_servo", bundle / "loco_servo.py")
        module = importlib.util.module_from_spec(spec)
        sys.modules["go2_loco_servo"] = module
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path.remove(str(bundle))


loco_servo = _load()

from common.control import parse_descriptor  # noqa: E402

AGILE = 100
DAMPING = 1001


class FakeProxy:
    """Stands in for RpcProxy. Records instead of moving."""

    def __init__(self, move_ret=0, stop_ret=0):
        self.moves = []
        self.stops = 0
        self.move_ret = move_ret
        self.stop_ret = stop_ret

    def Move(self, vx, vy, vyaw):
        self.moves.append((vx, vy, vyaw))
        if isinstance(self.move_ret, Exception):
            raise self.move_ret
        return self.move_ret

    def StopMove(self):
        self.stops += 1
        return self.stop_ret


class FakeState:
    def __init__(self, code=AGILE, age=0.05):
        self.code = code
        self.age = age

    def latest_fsm(self):
        return self.code, self.age


class FakeLoco:
    def __init__(self, moving=False):
        import threading
        self.motion_lock = threading.RLock()
        self.moving = moving
        self.servo = None

    def attach_servo(self, servo):
        self.servo = servo

    def is_moving(self):
        return self.moving


class Running(loco_servo.LocoServoPlugin):
    """A card whose subscription is faked, so start() works without ROS."""

    def _open(self, topic):
        self._node = None
        self._ticker = None


def _card(proxy=None, state=None, loco=None, **config):
    card = Running(config, "go2", executor=object(), proxy=proxy or FakeProxy(),
                   loco_plugin=loco, state_source=state or FakeState())
    return card


def _started(**kw):
    card = _card(**kw)
    assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
    return card


def _command(values, seq=1, ttl_ms=200):
    stamp_ms = int(time.time() * 1000)
    return {"schema": "motus.control/1", "seq": seq, "stamp_ms": stamp_ms,
            "obs_stamp_ms": stamp_ms, "ttl_ms": ttl_ms, "source": "test",
            "priority": 50, "mode": "twist", "dof": 6, "values": list(values)}


class _Msg:
    def __init__(self, payload):
        import json
        self.data = json.dumps(payload)


def _send(card, values, seq=1):
    card._on_message(_Msg(_command(values, seq=seq)))


# ── the descriptor ───────────────────────────────────────────────────────────

def test_the_descriptor_is_valid():
    parse_descriptor(loco_servo.build_descriptor())


def test_unactuatable_axes_are_pinned_to_zero():
    limits = loco_servo.build_descriptor()["limits"]
    for i in (2, 3, 4):
        assert limits["lower"][i] == limits["upper"][i] == 0.0


def test_max_velocity_is_not_declared():
    assert "max_velocity" not in loco_servo.build_descriptor()["limits"]


def test_force_torque_is_declared_null_rather_than_omitted():
    d = loco_servo.build_descriptor()
    assert "force_torque" in d and d["force_torque"] is None


def test_the_footprint_is_go2_vendor_spec_in_metres():
    fp = loco_servo.build_descriptor()["footprint"]
    assert fp["source"] == "vendor-spec"
    assert fp["half_width"] == pytest.approx(0.155)
    assert fp["front"] + fp["rear"] == pytest.approx(0.70)


def test_no_deadband_is_claimed_until_measured():
    assert "min_magnitude" not in loco_servo.build_descriptor()["limits"]


def test_the_card_takes_control_velocity_and_names_the_base():
    tool = _card().get_tool()
    assert tool["topic_in"][0]["format"] == "control/velocity"
    assert tool["inputSchema"]["x-resource"] == ["base"]
    assert tool["inputSchema"]["x-is-dangerous"] is True


def test_start_and_stop_are_not_offered_to_the_model():
    params = _card().get_tool()["inputSchema"]["x-action-params"]
    assert "start" not in params and "stop" not in params


def test_the_prefix_has_no_underscore():
    assert "_" not in loco_servo.LocoServoPlugin.PREFIX


# ── commands ─────────────────────────────────────────────────────────────────

def test_a_command_reaches_move_as_vx_vy_vyaw():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    _send(card, [0.05, 0.02, 0, 0, 0, 0.1])
    assert proxy.moves == [(0.05, 0.02, 0.1)]
    assert card.dispatch("info", {})["applied"] == 1


def test_a_command_on_a_pinned_axis_is_rejected_not_ignored():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    _send(card, [0.0, 0.0, 0.1, 0, 0, 0])
    assert proxy.moves == []


def test_an_over_velocity_command_does_not_reach_the_chassis():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    _send(card, [loco_servo.VX_LIMIT + 0.5, 0, 0, 0, 0, 0])
    assert all(abs(vx) <= loco_servo.VX_LIMIT for vx, _, _ in proxy.moves)


def test_a_non_finite_value_is_rejected():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    _send(card, [float("nan"), 0, 0, 0, 0, 0])
    assert proxy.moves == []


def test_an_sdk_rejection_is_counted_and_stops_the_chassis():
    proxy = FakeProxy(move_ret=3104)
    card = _started(proxy=proxy)
    _send(card, [0.05, 0, 0, 0, 0, 0])
    info = card.dispatch("info", {})
    assert info["sdk_errors"] == 1 and info["last_ret"] == 3104
    assert proxy.stops >= 1


def test_rotate_only_zeroes_translation_but_keeps_the_turn():
    proxy = FakeProxy()
    card = _started(proxy=proxy, rotate_only=True)
    _send(card, [0.05, 0.02, 0, 0, 0, 0.1])
    assert proxy.moves == [(0.0, 0.0, 0.1)]


def test_dry_run_reaches_neither_move_nor_stop():
    proxy = FakeProxy()
    card = _started(proxy=proxy, dry_run=True)
    _send(card, [0.05, 0, 0, 0, 0, 0])
    card.dispatch("stop", {})
    assert proxy.moves == [] and proxy.stops == 0
    assert card.dispatch("info", {})["control_interface"]["dry_run"] is True


def test_dry_run_is_not_the_default():
    assert _card().dispatch("info", {})["dry_run"] is False


def test_switching_dry_run_on_mid_stream_stops_the_chassis():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    _send(card, [0.05, 0, 0, 0, 0, 0])
    assert card.dispatch("config", {"dry_run": True})["dry_run"] is True
    assert proxy.stops == 1


def test_config_rejects_a_non_boolean_toggle():
    assert _card().dispatch("config", {"dry_run": "no"})["ok"] is False


# ── posture ──────────────────────────────────────────────────────────────────

def test_starting_does_not_depend_on_posture():
    assert _card(state=FakeState(code=DAMPING)).dispatch(
        "start", {"input_topic": "/t"})["state"] == "running"


def test_a_command_is_refused_while_the_dog_is_not_standing():
    proxy = FakeProxy()
    card = _started(proxy=proxy, state=FakeState(code=DAMPING))
    _send(card, [0.05, 0, 0, 0, 0, 0])
    info = card.dispatch("info", {})
    assert proxy.moves == [] and info["refused"] == 1
    assert "1001" in info["posture_problem"]


def test_a_stale_state_reading_refuses_the_command():
    proxy = FakeProxy()
    card = _started(proxy=proxy, state=FakeState(age=5.0))
    _send(card, [0.05, 0, 0, 0, 0, 0])
    assert proxy.moves == []


def test_no_state_source_refuses_rather_than_assuming_standing():
    proxy = FakeProxy()
    card = Running({}, "go2", executor=object(), proxy=proxy)
    card.dispatch("start", {"input_topic": "/t"})
    _send(card, [0.05, 0, 0, 0, 0, 0])
    assert proxy.moves == []


def test_a_refused_stream_stops_once_not_every_command():
    proxy = FakeProxy()
    card = _started(proxy=proxy, state=FakeState(code=DAMPING))
    for seq in range(1, 6):
        _send(card, [0.0, 0, 0, 0, 0, 0], seq=seq)
    assert proxy.stops == 1


def test_standing_up_later_lets_commands_through():
    proxy = FakeProxy()
    state = FakeState(code=DAMPING)
    card = _started(proxy=proxy, state=state)
    _send(card, [0.05, 0, 0, 0, 0, 0], seq=1)
    state.code = AGILE
    _send(card, [0.05, 0, 0, 0, 0, 0], seq=2)
    assert proxy.moves == [(0.05, 0.0, 0.0)]
    assert card.dispatch("info", {})["posture_problem"] == ""


def test_require_standing_off_skips_the_check():
    proxy = FakeProxy()
    card = _started(proxy=proxy, state=FakeState(code=DAMPING),
                    require_standing=False)
    _send(card, [0.05, 0, 0, 0, 0, 0])
    assert proxy.moves == [(0.05, 0.0, 0.0)]


# ── holding ──────────────────────────────────────────────────────────────────

def test_pause_commands_a_stop_and_ignores_the_stream():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    assert card.dispatch("pause", {})["state"] == "paused"
    _send(card, [0.05, 0, 0, 0, 0, 0])
    assert proxy.stops == 1 and proxy.moves == []


def test_stop_commands_a_stop_before_tearing_down():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    assert card.dispatch("stop", {})["state"] == "idle"
    assert proxy.stops == 1


def test_an_unconfirmed_stop_is_visible():
    proxy = FakeProxy(stop_ret=3104)
    card = _started(proxy=proxy)
    card.dispatch("pause", {})
    assert card.dispatch("info", {})["stop_failures"] == 1


def test_start_without_a_topic_says_what_to_wire():
    out = _card().dispatch("start", {})
    assert out["state"] == "error" and "control/velocity" in out["message"]


def test_start_accepts_the_canvas_input_topics_list():
    card = _card()
    out = card.dispatch("start", {"input_topics": ["/actucore/navi/cmd"]})
    assert out["state"] == "running" and out["input"] == "/actucore/navi/cmd"
    assert out["control_interface"]["mode"] == "twist"


# ── arbitration with loco ────────────────────────────────────────────────────

def test_the_card_registers_with_loco_and_shares_its_lock():
    loco = FakeLoco()
    card = _card(loco=loco)
    assert loco.servo is card and card._lock is loco.motion_lock


def test_starting_is_refused_while_loco_is_driving():
    out = _card(loco=FakeLoco(moving=True)).dispatch("start", {"input_topic": "/t"})
    assert out["state"] == "error" and "stop_move" in out["message"]


def test_an_explicit_loco_command_pauses_the_stream():
    proxy = FakeProxy()
    loco = FakeLoco()
    card = _started(proxy=proxy, loco=loco)
    assert card.pause_for_explicit_command("loco.move") is True
    assert card.dispatch("info", {})["state"] == "paused"
    assert card.pause_for_explicit_command("loco.move") is False


def test_a_paused_stream_does_not_stop_a_loco_move_that_took_over():
    proxy = FakeProxy()
    loco = FakeLoco()
    card = _started(proxy=proxy, loco=loco)
    card.pause_for_explicit_command("loco.move")
    stops = proxy.stops
    loco.moving = True
    card.dispatch("stop", {})
    assert proxy.stops == stops


def test_resume_is_refused_while_loco_is_driving():
    loco = FakeLoco()
    card = _started(loco=loco)
    card.dispatch("pause", {})
    loco.moving = True
    assert card.dispatch("resume", {})["state"] == "error"


# ── loco's side (device.py) ──────────────────────────────────────────────────

def _device_loco():
    """LocoPlugin from device.py, without importing rclpy or the SDK."""
    import ast
    import math
    import threading
    source = (ROOT / "unitree" / "go2" / "device.py").read_text(encoding="utf-8")
    tree = ast.parse(source)
    cls = next(n for n in tree.body
               if isinstance(n, ast.ClassDef) and n.name == "LocoPlugin")
    ns = {"threading": threading, "math": math, "time": time}
    exec(compile(ast.Module(body=[cls], type_ignores=[]), "device.py", "exec"), ns)
    return ns["LocoPlugin"]


class FakeServo:
    def __init__(self):
        self.reasons = []

    def pause_for_explicit_command(self, reason=""):
        self.reasons.append(reason)
        return True


def test_loco_move_pauses_the_servo_before_driving():
    plugin = _device_loco()({}, "go2", None, FakeProxy())
    servo = FakeServo()
    plugin.attach_servo(servo)
    plugin.dispatch("move", {"vx": 0.1})
    assert servo.reasons == ["loco.move"]


def test_loco_preferences_do_not_pause_the_servo():
    proxy = FakeProxy()
    proxy.SpeedLevel = lambda level: 0
    plugin = _device_loco()({}, "go2", None, proxy)
    servo = FakeServo()
    plugin.attach_servo(servo)
    plugin.dispatch("speed_level", {"level": 0})
    assert servo.reasons == []


def test_loco_reports_a_continuous_move_as_moving():
    plugin = _device_loco()({}, "go2", None, FakeProxy())
    assert plugin.is_moving() is False
    plugin.dispatch("move", {"vx": 0.1, "duration": -1})
    assert plugin.is_moving() is True
    plugin.dispatch("stop_move", {})
    assert plugin.is_moving() is False


# ── step limit baseline, watchdog, review follow-ups ─────────────────────────

def test_the_first_command_after_start_is_step_limited_from_zero():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    _send(card, [loco_servo.VX_LIMIT, 0, 0, 0, 0, loco_servo.WZ_LIMIT])
    vx, _, wz = proxy.moves[-1]
    assert vx == pytest.approx(loco_servo.VX_STEP)
    assert wz == pytest.approx(loco_servo.WZ_STEP)


def test_resume_after_pause_ramps_up_from_zero_not_the_old_speed():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    for seq in range(1, 6):
        _send(card, [0.5, 0, 0, 0, 0, 0], seq=seq)
    assert proxy.moves[-1][0] == pytest.approx(0.5)
    card.dispatch("pause", {})
    card.dispatch("resume", {})
    _send(card, [0.5, 0, 0, 0, 0, 0], seq=6)
    assert proxy.moves[-1][0] == pytest.approx(loco_servo.VX_STEP)


def test_an_unconfirmed_stop_keeps_the_old_baseline():
    proxy = FakeProxy(stop_ret=3104)
    card = _started(proxy=proxy)
    for seq in range(1, 6):
        _send(card, [0.5, 0, 0, 0, 0, 0], seq=seq)
    card.dispatch("pause", {})
    card.dispatch("resume", {})
    _send(card, [0.5, 0, 0, 0, 0, 0], seq=6)
    # The dog may still be moving at 0.5, so it is not forced back to 0.1.
    assert proxy.moves[-1][0] == pytest.approx(0.5)


def test_after_a_refused_stretch_the_stream_ramps_up_from_zero():
    proxy = FakeProxy()
    state = FakeState(code=DAMPING)
    card = _started(proxy=proxy, state=state)
    for seq in range(1, 4):
        _send(card, [0.5, 0, 0, 0, 0, 0], seq=seq)
    state.code = AGILE
    _send(card, [0.5, 0, 0, 0, 0, 0], seq=4)
    assert proxy.moves == [(pytest.approx(loco_servo.VX_STEP), 0.0, 0.0)]


def test_a_silent_stream_trips_the_watchdog_into_a_stop():
    proxy = FakeProxy()
    card = _started(proxy=proxy)
    _send(card, [0.05, 0, 0, 0, 0, 0])
    stops = proxy.stops
    time.sleep((loco_servo.WATCHDOG_MS + 80) / 1000.0)
    card._tick()
    assert proxy.stops == stops + 1
    assert card.dispatch("info", {})["holds"] >= 1


def test_repeated_stop_failures_do_not_flood_the_log(capsys):
    proxy = FakeProxy(move_ret=3104, stop_ret=3104)
    card = _started(proxy=proxy)
    capsys.readouterr()
    for seq in range(1, 51):
        _send(card, [0.05, 0, 0, 0, 0, 0], seq=seq)
    out = capsys.readouterr().out
    assert card.dispatch("info", {})["stop_failures"] == 50
    assert out.count("StopMove 未被确认") == 1


def test_config_is_not_offered_as_a_tool_action_but_still_works():
    card = _card()
    enum = card.get_tool()["inputSchema"]["properties"]["action"]["enum"]
    assert "config" not in enum
    assert card.dispatch("config", {"rotate_only": True})["ok"] is True


def test_a_new_session_clears_the_previous_sdk_error_count():
    proxy = FakeProxy(move_ret=3104)
    card = _started(proxy=proxy)
    _send(card, [0.05, 0, 0, 0, 0, 0])
    card.dispatch("stop", {})
    proxy.move_ret = 0
    card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
    assert card.dispatch("info", {})["sdk_errors"] == 0

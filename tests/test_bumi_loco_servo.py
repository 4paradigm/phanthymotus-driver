"""The Bumi `loco_servo` card — `motus.control/1` twist onto a normalised SDK.

`ControlSink` is tested on its own in test_control_sink.py and the shared
chassis-shaped concerns in test_r1_loco_servo.py. This file covers what is
*Bumi*-shaped, which is where a Bumi-shaped mistake would be:

  - **the unit conversion**, because `publish_cmd` takes `[-1, 1]` while the
    protocol is m/s, and a factor error there is a robot that travels at the
    wrong speed while every counter reports success
  - **the calibration source being explicit**, because the policy upstream has
    no other way to distinguish measured values from fallback defaults
  - **holding means republishing zero**, not publishing nothing: a Bumi command
    does not persist the way R1's `Move(..., True)` does, so "stop sending" is
    not a stop
  - **arbitration with four call-shaped cards**, not one — the posture, preset
    and teaching actions all change `workmode` out from under a running stream

No robot, no ROS, no Noetix SDK at module level, so this runs on a laptop —
deliberately, because a test that only runs on a Bumi is a test that runs after
the robot has already walked.

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_bumi_loco_servo.py -q
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def _load():
    bundle = ROOT / "noetix" / "bumi"
    sys.path.insert(0, str(bundle))
    try:
        spec = importlib.util.spec_from_file_location(
            "bumi_loco_servo", bundle / "loco_servo.py")
        module = importlib.util.module_from_spec(spec)
        sys.modules["bumi_loco_servo"] = module
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path.remove(str(bundle))


loco_servo = _load()

from common.control import parse_descriptor  # noqa: E402
from common.control.sink import Verdict  # noqa: E402


class FakeHighCtrl:
    """Stands in for `HighController`. Answers the workmode, counts the reads."""

    def __init__(self, mode=loco_servo.WALKING_MODE, raises=False):
        self.mode = mode
        self.mode_reads = 0
        self._raises = raises

    def get_mode(self):
        self.mode_reads += 1
        if self._raises:
            raise RuntimeError("DDS read failed")
        return self.mode


class FakeLoco:
    """Stands in for `LocoPlugin`. Records the normalised commands."""

    def __init__(self, moving=False):
        self._moving = moving
        self.servo = None
        self.published = []

    def attach_servo(self, servo):
        self.servo = servo

    def is_moving(self):
        return self._moving

    def publish_velocity(self, x, y, z):
        self.published.append((round(x, 6), round(y, 6), round(z, 6)))


def _offer(card, **settings):
    result = card.dispatch("request_confirmation", {"config": settings})
    assert result["ok"] and result["config"] == settings
    assert result["input"] == card._input_topic and result["expires_in_ms"] == 30_000
    return {"config": settings, "confirm": True, "confirmation_id": result["confirmation_id"]}


def _authorize(card, **settings):
    return card.dispatch("config", _offer(card, **settings))


def _start_manual(card, topic="/nav/cmd"):
    card._executor = object()
    with patch.object(card, "_open", return_value=object()), patch.object(card, "_start_repeat"):
        result = card.dispatch("start", {"input_topic": topic})
        assert result["state"] == "running" and result["dry_run"]


def _card(high_ctrl=None, loco=None, **config):
    config.setdefault("dry_run", False)
    # Live tests explicitly opt in. A mounted YAML file can no longer do so.
    live = {key: config.pop(key) for key in ("dry_run", "require_standing")
            if config.get(key) is False}
    card = loco_servo.LocoServoPlugin(
        config, "bumi", executor=None,
        high_ctrl=high_ctrl if high_ctrl is not None else FakeHighCtrl(),
        loco_plugin=loco)
    if live:
        _start_manual(card)
        assert _authorize(card, **live)["ok"]
    return card


def _command(values, seq=1, stamp_ms=None, ttl_ms=200):
    # Wall clock, because the sink's ttl and observation-age checks are against
    # the real one unless a clock is injected — a fixed literal here is simply
    # an expired command, which tests the wrong thing.
    stamp_ms = int(time.time() * 1000) if stamp_ms is None else stamp_ms
    return {"schema": "motus.control/1", "seq": seq, "stamp_ms": stamp_ms,
            "obs_stamp_ms": stamp_ms, "ttl_ms": ttl_ms, "source": "test",
            "priority": 50, "mode": "twist", "dof": 6, "values": list(values)}


def _sink(card):
    from common.control import ControlSink
    return ControlSink(card._descriptor, card._apply,
                       on_watchdog=card._hold, on_abort=card._hold)


def test_json_nan_command_is_rejected_before_bumi_velocity_conversion():
    """Python's JSON decoder accepts NaN, but it must not reach publish_cmd."""
    loco = FakeLoco()
    card = _card(loco=loco)
    card._sink = _sink(card)
    card._running = True
    command = _command([float("nan"), 0, 0, 0, 0, 0])

    card._on_message(SimpleNamespace(data=json.dumps(command)))

    assert loco.published == []
    assert card._last_command["verdict"] == "REJECTED"


def _stream_submit(card, command, sink=None):
    """Deliver a command through the same path as the ROS subscription."""
    sink = sink or _sink(card)
    card._sink = sink
    card._on_message(SimpleNamespace(data=json.dumps(command)))
    return sink


# ── the descriptor ───────────────────────────────────────────────────────────

def test_the_descriptor_is_valid():
    parsed = parse_descriptor(loco_servo.build_descriptor(loco_servo.Calibration()))
    assert parsed.mode == "twist"
    assert parsed.dof == 6
    assert parsed.joint_names == ("vx", "vy", "vz", "wx", "wy", "wz")


def test_axis_order_matches_the_odometry_format():
    """Commanded and measured have to line up index by index, or every
    comparison a consumer makes is between two different axes."""
    from common.odom import AXES

    assert tuple(loco_servo.AXIS_NAMES) == AXES


def test_the_declared_ceilings_are_the_calibration():
    """The limits a policy is clamped against and the numbers its commands are
    divided by have to be the same, or it is fitted to a ceiling that does not
    exist and every full-scale command comes back REJECTED."""
    calibration = loco_servo.Calibration({"full_scale_vx_mps": 0.7,
                                          "full_scale_wz_rads": 1.4})
    limits = loco_servo.build_descriptor(calibration)["limits"]
    assert limits["upper"][0] == 0.7 and limits["lower"][0] == -0.7
    assert limits["upper"][5] == 1.4 and limits["lower"][5] == -1.4


def test_unactuatable_axes_are_pinned_to_zero():
    limits = loco_servo.build_descriptor(loco_servo.Calibration())["limits"]
    for i in (2, 3, 4):          # vz, wx, wy
        assert limits["lower"][i] == 0.0 and limits["upper"][i] == 0.0


def test_max_velocity_is_not_declared():
    """In a velocity space `max_velocity` would be jerk — a limit nobody can
    interpret is worse than an absent one."""
    limits = loco_servo.build_descriptor(loco_servo.Calibration())["limits"]
    assert "max_velocity" not in limits


def test_the_step_cap_is_never_finer_than_the_deadband_on_the_same_axis():
    """An acceleration cap below the floor is not a cap, it is dead time: the
    ramp's first steps are all below the deadband and the robot executes none
    of them, then starts at full speed. See `_step_limit`."""
    calibration = loco_servo.Calibration({"min_wz_rads": 0.9,
                                          "full_scale_wz_rads": 1.5})
    limits = loco_servo.build_descriptor(calibration)["limits"]
    assert limits["max_delta_per_step"][5] >= 0.9


def test_force_torque_is_declared_null_rather_than_omitted():
    """A missing protection has to be visible; parse_descriptor requires it."""
    descriptor = loco_servo.build_descriptor(loco_servo.Calibration())
    assert "force_torque" in descriptor and descriptor["force_torque"] is None


def test_the_footprint_records_the_hardware_measurement():
    """The arms-at-rest outside width was measured as 0.42 m."""
    footprint = loco_servo.build_descriptor(loco_servo.Calibration())["footprint"]
    assert footprint["source"] == "measured"
    assert footprint["half_width"] == 0.21


# ── the calibration ──────────────────────────────────────────────────────────

def test_the_calibration_defaults_to_estimate_and_says_so_in_the_descriptor():
    """The whole velocity space is a guess until somebody walks the robot, and
    the policy upstream has no other way to find that out."""
    descriptor = loco_servo.build_descriptor(loco_servo.Calibration())
    assert descriptor["calibration"]["calibration_source"] == "estimate"


def test_metric_commands_become_normalised_stick_values():
    """The conversion this whole file exists for. `publish_cmd` takes the
    joystick's `[-1, 1]`, the protocol is m/s, and getting the factor wrong is a
    robot travelling at the wrong speed with every counter reporting success."""
    calibration = loco_servo.Calibration({"full_scale_vx_mps": 0.5,
                                          "full_scale_vy_mps": 0.4,
                                          "full_scale_wz_rads": 2.0})
    assert calibration.to_normalised(0.25, -0.2, 1.0) == (0.5, -0.5, 0.5)


def test_normalised_output_is_clamped_to_full_stick():
    """A value past 1.0 would mean the descriptor and the conversion disagree,
    and sending it on lets the SDK decide what an out-of-range stick means."""
    calibration = loco_servo.Calibration({"full_scale_vx_mps": 0.5})
    assert calibration.to_normalised(9.0, 0.0, 0.0)[0] == 1.0
    assert calibration.to_normalised(-9.0, 0.0, 0.0)[0] == -1.0


def test_a_zero_calibration_value_is_refused_rather_than_read_as_no_limit():
    """A zero full scale divides by zero; a zero deadband claims this legged
    robot can creep, which is the claim that makes small corrections vanish."""
    with pytest.raises(loco_servo.CalibrationError):
        loco_servo.Calibration({"full_scale_vx_mps": 0})
    with pytest.raises(loco_servo.CalibrationError):
        loco_servo.Calibration({"min_wz_rads": 0})


def test_a_deadband_at_or_above_its_ceiling_is_refused():
    """It would leave one commandable speed, which is a switch and not a
    controller — and the policy's lifted value would then be rejected on the
    hard limit, which reads as 'every command refused'."""
    with pytest.raises(loco_servo.CalibrationError) as excinfo:
        loco_servo.Calibration({"min_vx_mps": 0.6, "full_scale_vx_mps": 0.5})
    assert "min_vx_mps" in str(excinfo.value)
    with pytest.raises(loco_servo.CalibrationError) as excinfo:
        loco_servo.Calibration({"min_wz_moving_rads": 0.83})
    assert "min_wz_moving_rads" in str(excinfo.value)


def test_an_unknown_calibration_source_is_refused():
    with pytest.raises(loco_servo.CalibrationError):
        loco_servo.Calibration({"calibration_source": "probably fine"})


# ── the command path ─────────────────────────────────────────────────────────

def test_an_ordinary_command_reaches_the_sdk_on_three_axes():
    loco = FakeLoco()
    card = _card(loco=loco, full_scale_vx_mps=0.5, full_scale_vy_mps=0.5,
                 full_scale_wz_rads=1.0)
    outcome = _sink(card).submit(_command([0.1, 0.05, 0.0, 0.0, 0.0, -0.3]))
    assert outcome.verdict is Verdict.APPLIED
    assert loco.published == [(0.2, 0.1, -0.3)]


def test_wz_is_taken_from_index_five_not_index_two():
    """An off-by-one here turns a turn command into a vertical one and back,
    which on a chassis reads as 'the robot ignores yaw' rather than as a bug."""
    loco = FakeLoco()
    card = _card(loco=loco, full_scale_wz_rads=1.0)
    _sink(card).submit(_command([0.0, 0.0, 0.0, 0.0, 0.0, 0.5]))
    assert loco.published == [(0.0, 0.0, 0.5)]


def test_a_command_on_a_pinned_axis_is_rejected_not_ignored():
    """The reason the pinned axes are declared at all. A policy that believes it
    commands vertical motion must be told, not quietly two-thirds obeyed."""
    loco = FakeLoco()
    card = _card(loco=loco)
    outcome = _sink(card).submit(_command([0.1, 0.0, 0.5, 0.0, 0.0, 0.0]))
    assert outcome.verdict is Verdict.REJECTED
    assert loco.published == []


def test_an_over_speed_command_is_rejected():
    loco = FakeLoco()
    card = _card(loco=loco, full_scale_vx_mps=0.5)
    outcome = _sink(card).submit(_command([5.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert outcome.verdict is Verdict.REJECTED
    assert loco.published == []


def test_dry_run_reaches_neither_the_sdk_nor_the_repeat_thread():
    loco = FakeLoco()
    card = _card(loco=loco, dry_run=True)
    _sink(card).submit(_command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    card._hold()
    assert loco.published == []
    assert card._applied == 1          # it still counted, so info() is truthful


def test_dry_run_is_on_by_default_until_the_full_pipeline_is_validated():
    """The opposite of R1's default, and the difference is the reason.

    R1's `dry_run` defaults off because a deployed chassis that silently refuses
    to move is worse than one that moves — `applied: 33, refused: 0` on screen
    while the robot stood still cost an afternoon there. That holds once the
    numbers are right. Hardware calibration does not prove that a newly wired
    vision policy has the correct signs, so its first connection still has to
    be an observation of what the card wants to send.
    """
    card = loco_servo.LocoServoPlugin({}, "bumi", None, FakeHighCtrl())
    assert card._dry_run is True
    assert card.get_tool()["configSchema"]["properties"]["dry_run"]["default"] is True


def test_stop_returns_idle_after_tearing_down_the_stream():
    """A stopped actuator must re-enter the framework's restartable idle state."""
    card = _card(loco=FakeLoco())
    card._running = True
    assert card.dispatch("stop", {}) == {"state": "idle"}
    assert card._info()["state"] == "idle"


# ── holding is an action, and it is a repeated one ───────────────────────────

def test_hold_commands_zero_rather_than_doing_nothing():
    """An arm holds by being left alone; a chassis given a velocity keeps
    travelling."""
    loco = FakeLoco()
    card = _card(loco=loco)
    card._hold()
    assert loco.published == [(0.0, 0.0, 0.0)]


def test_hold_also_clears_the_standing_target():
    """The Bumi-specific half. R1's `StopMove` latches; here a repeat thread is
    still sending whatever was accepted last, so a hold that only stopped
    *accepting* would leave the robot walking at its last commanded speed."""
    card = _card(loco=FakeLoco(), full_scale_vx_mps=0.5)
    _sink(card).submit(_command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert card._target != (0.0, 0.0, 0.0)
    card._hold()
    assert card._target == (0.0, 0.0, 0.0)


def test_the_repeat_thread_keeps_sending_the_standing_target():
    """A Bumi command is one DDS message and does not persist — the vendor's own
    example republishes at 50 Hz. Without this the robot takes one step per
    policy tick."""
    loco = FakeLoco()
    card = _card(loco=loco, full_scale_vx_mps=0.5)
    card._target = (0.4, 0.0, 0.0)
    card._start_repeat()
    try:
        deadline = time.monotonic() + 1.0
        while len(loco.published) < 3 and time.monotonic() < deadline:
            time.sleep(0.01)
    finally:
        card._stop_repeat()
    assert len(loco.published) >= 3
    assert set(loco.published) == {(0.4, 0.0, 0.0)}


def test_the_repeat_thread_publishes_nothing_in_dry_run():
    loco = FakeLoco()
    card = _card(loco=loco, dry_run=True)
    card._target = (0.4, 0.0, 0.0)
    card._start_repeat()
    try:
        time.sleep(0.15)
    finally:
        card._stop_repeat()
    assert loco.published == []


def test_a_refused_command_stops_the_robot_rather_than_leaving_it_walking():
    """The failure that only exists because the target persists: if a posture
    refusal merely declined to update the target, the repeat thread would keep
    driving the robot at the last speed it accepted."""
    loco = FakeLoco()
    high_ctrl = FakeHighCtrl()
    card = _card(high_ctrl=high_ctrl, loco=loco, full_scale_vx_mps=0.5)
    sink = _sink(card)
    _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1), sink)
    assert card._target == (0.2, 0.0, 0.0)

    high_ctrl.mode = 30                      # disabled within the former cache window
    _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], seq=2), sink)
    assert card._target == (0.0, 0.0, 0.0)
    assert loco.published[-1] == (0.0, 0.0, 0.0)
    assert high_ctrl.mode_reads == 2


def test_watchdog_activity_reports_hold_stand_down_and_fresh_resume():
    """Silence holds the base; the first fresh command says that it restarted."""
    from common.control import ControlSink

    now = [1]
    wall = [int(time.time() * 1000)]
    card = _card(loco=FakeLoco(), full_scale_vx_mps=0.5)
    sink = ControlSink(card._descriptor, card._apply, on_watchdog=card._hold,
                       on_abort=card._hold, escalate_after=2,
                       clock=lambda: now[0], wall_clock=lambda: wall[0])
    card._sink = sink
    _stream_submit(card, _command([0.1, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]), sink)

    now[0] += loco_servo.WATCHDOG_MS
    first = card._tick_watchdog(sink)
    assert first.verdict is Verdict.DROPPED
    assert card.dispatch("info", {})["activity"]["state"] == "holding"

    now[0] += loco_servo.WATCHDOG_MS
    second = card._tick_watchdog(sink)
    assert second.verdict is Verdict.ABORTED
    assert card.dispatch("info", {})["activity"]["state"] == "stood_down"

    wall[0] += 1
    _stream_submit(card, _command([0.1, 0, 0, 0, 0, 0], seq=2, stamp_ms=wall[0]), sink)
    activity = card.dispatch("info", {})["activity"]
    assert activity["state"] == "running"
    assert activity["event"] == "resumed"


# ── posture ──────────────────────────────────────────────────────────────────

def test_starting_does_not_depend_on_posture():
    """Starting is a wiring event, not a motion one. Refusing while the robot
    happens to be lying down blocks the whole canvas over a fact that says
    nothing about whether the wiring is right."""
    card = _card(high_ctrl=FakeHighCtrl(mode=30), dry_run=True)
    result = card.dispatch("start", {"input_topic": "/nav/cmd"})
    assert "workmode" not in (result.get("message") or "")


def test_a_command_is_refused_while_the_robot_is_not_walking():
    loco = FakeLoco()
    card = _card(high_ctrl=FakeHighCtrl(mode=30), loco=loco)
    sink = _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert card._refused == 1
    assert "stand_up" in card.dispatch("info", {})["posture_problem"]
    assert (0.0, 0.0, 0.0) in loco.published     # and the chassis was stopped
    assert sink.counters.get("applied", 0) == 0
    assert card._last_command["verdict"] == "REJECTED"


def test_resume_after_explicit_preemption_rechecks_workmode():
    """A cached walking result must not survive another card changing posture."""
    high_ctrl = FakeHighCtrl()
    loco = FakeLoco()
    card = _card(high_ctrl=high_ctrl, loco=loco, full_scale_vx_mps=0.5)
    card._running = True
    sink = _sink(card)

    _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1), sink)
    assert high_ctrl.mode_reads == 1

    high_ctrl.mode = 30
    assert card.pause_for_explicit_command("stand_up_lie_prone") is True
    assert card.dispatch("resume", {})["state"] == "running"
    fresh = int(time.time() * 1000) + 1
    _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], seq=2, stamp_ms=fresh), sink)

    assert high_ctrl.mode_reads == 2
    assert card._last_command["verdict"] == "REJECTED"
    assert sink.counters.get("applied", 0) == 1
    assert card._target == (0.0, 0.0, 0.0)


def test_protection_mode_says_protection_rather_than_just_the_number():
    """26 is the mode an operator has to recover from differently, and being
    told 'workmode=26' sends them looking for a stand_up that will be refused."""
    card = _card(high_ctrl=FakeHighCtrl(mode=loco_servo.PROTECTION_MODE))
    _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert "保护模式" in card.dispatch("info", {})["posture_problem"]


def test_a_command_is_refused_when_the_workmode_cannot_be_read():
    """Acting on a failed read is how a safe call becomes a fall."""
    loco = FakeLoco()
    card = _card(high_ctrl=FakeHighCtrl(raises=True), loco=loco)
    _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert card._refused == 1
    assert loco.published == [(0.0, 0.0, 0.0)]


def test_walking_later_lets_commands_through():
    """The case a start-time gate gets wrong: posture changes after start."""
    loco = FakeLoco()
    high_ctrl = FakeHighCtrl(mode=30)
    card = _card(high_ctrl=high_ctrl, loco=loco, full_scale_vx_mps=0.5)
    sink = _sink(card)
    _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1), sink)
    loco.published.clear()

    high_ctrl.mode = loco_servo.WALKING_MODE
    _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], seq=2), sink)
    assert loco.published == [(0.2, 0.0, 0.0)]
    assert card._refused == 0


def test_the_workmode_is_read_for_every_command():
    """An asynchronous mode change must stop the very next stream command."""
    high_ctrl = FakeHighCtrl()
    card = _card(high_ctrl=high_ctrl, loco=FakeLoco())
    sink = _sink(card)
    for seq in range(1, 6):
        _stream_submit(card, _command([0.05, 0.0, 0.0, 0.0, 0.0, 0.0], seq=seq), sink)
    assert high_ctrl.mode_reads == 5


def test_require_standing_off_skips_the_check_entirely():
    high_ctrl = FakeHighCtrl(mode=30)
    loco = FakeLoco()
    card = _card(high_ctrl=high_ctrl, loco=loco, require_standing=False,
                 full_scale_vx_mps=0.5)
    _sink(card).submit(_command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert loco.published == [(0.2, 0.0, 0.0)]
    assert high_ctrl.mode_reads == 0


# ── arbitration with the call-shaped cards ───────────────────────────────────

def test_starting_is_refused_while_loco_is_driving():
    card = _card(loco=FakeLoco(moving=True), dry_run=True)
    result = card.dispatch("start", {"input_topic": "/nav/cmd"})
    assert result["state"] == "error"
    assert "stop_move" in result["message"]


def test_the_card_registers_itself_with_loco_so_it_can_be_preempted():
    loco = FakeLoco()
    card = _card(loco=loco)
    assert loco.servo is card


def test_being_preempted_stops_the_chassis_immediately():
    """Pausing without commanding zero would leave the repeat thread's last
    target standing — the robot keeps walking while the card reports paused."""
    loco = FakeLoco()
    card = _card(loco=loco, full_scale_vx_mps=0.5)
    _sink(card).submit(_command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    card._running = True
    assert card.pause_for_explicit_command("loco.move") is True
    assert card._target == (0.0, 0.0, 0.0)
    assert loco.published[-1] == (0.0, 0.0, 0.0)



def test_explicit_preemption_refreshes_zero_until_loco_owns_velocity():
    """Bumi needs zero refreshes until loco's own 50 Hz loop takes over."""
    loco = FakeLoco()
    card = _card(loco=loco)
    card._running = True
    card._target = (0.4, 0.0, 0.0)
    card._start_repeat()
    try:
        deadline = time.monotonic() + 1.0
        while not loco.published and time.monotonic() < deadline:
            time.sleep(0.01)
        assert card.pause_for_explicit_command("loco.move") is True
        after_pause = len(loco.published)
        time.sleep(0.10)                 # five repeat periods of zero refresh
        assert len(loco.published) > after_pause
        assert set(loco.published[after_pause:]) == {(0.0, 0.0, 0.0)}

        assert card.set_explicit_velocity_owner(True) is True
        time.sleep(0.03)                 # let an already-entered iteration finish
        after_owner = len(loco.published)
        time.sleep(0.10)
        assert len(loco.published) == after_owner
    finally:
        card._stop_repeat()

def test_pause_for_explicit_command_reports_whether_it_did_anything():
    """The caller uses the return value to say it preempted something; a card
    that was already idle must not claim it was interrupted."""
    card = _card(loco=FakeLoco(), dry_run=True)
    assert card.pause_for_explicit_command("x") is False
    card._running = True
    assert card.pause_for_explicit_command("x") is True
    assert card.pause_for_explicit_command("x") is False   # already paused


# ── the operator's switches, settable at runtime ─────────────────────────────

def test_the_three_toggles_are_declared_in_the_config_schema():
    tool = _card().get_tool()
    schema = tool["configSchema"]["properties"]
    assert set(schema) == {"dry_run", "rotate_only", "require_standing"}
    for key in ("dry_run", "require_standing"):
        assert schema[key]["enum"] == [True] and schema[key]["default"] is True
    request = tool["inputSchema"]
    assert "request_confirmation" in request["properties"]["action"]["enum"]
    assert request["properties"]["confirmation_id"]["type"] == "string"
    assert request["properties"]["confirm"]["type"] == "boolean"
    assert set(request["properties"]["config"]["properties"]) == set(schema)
    assert set(request["x-action-params"]) == {"info", "pause"}
    assert all(not item["params"] for item in request["x-action-params"].values())
    assert all(field["type"] == "boolean" for field in schema.values())


def test_config_takes_effect_while_the_card_is_streaming():
    """A toggle that reports success and changes nothing until a restart is the
    shape of failure this bundle keeps hitting — a setting that looks applied."""
    loco = FakeLoco()
    card = _card(loco=loco)
    card.dispatch("config", {"dry_run": True})
    _sink(card).submit(_command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert loco.published == []


def test_dangerous_config_transitions_require_explicit_confirmation():
    card = _card(loco=FakeLoco(), dry_run=True, require_standing=True)

    result = card.dispatch("config", {"dry_run": False})
    assert result["ok"] is False
    assert card._dry_run is True

    result = card.dispatch("config", {"config": {"require_standing": False}, "confirm": 1})
    assert result["ok"] is False
    assert card._require_standing is True

    result = card.dispatch("config", {
        "config": {"dry_run": False, "require_standing": False}, "confirm": True,
    })
    assert not result["ok"] and card._dry_run and card._require_standing
    _start_manual(card)
    assert _authorize(card, dry_run=False, require_standing=False)["ok"]
    assert card._dry_run is False
    assert card._require_standing is False


def test_clearing_dry_run_hands_a_live_stream_to_the_motors():
    """The direction to be careful about, honoured deliberately: nothing else
    stands between this flag and the chassis once a stream is subscribed, so the
    operator's act is the authorisation."""
    loco = FakeLoco()
    card = _card(loco=loco, dry_run=True)
    _start_manual(card)
    assert _authorize(card, dry_run=False)["ok"]
    _sink(card).submit(_command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert len(loco.published) == 1


@pytest.mark.parametrize("saved", [
    {"dry_run": False, "confirm": True},
    {"dry_run": False, "require_standing": False, "confirm": True},
    {"require_standing": False},
    {"dry_run": False},
    {"config": {"dry_run": False}},
    {"config": {"dry_run": False, "confirm": True}},
    {"config": {"dry_run": False}, "confirm": 1},
    {"config": {"dry_run": False}, "confirm": True, "rotate_only": True},
    {"config": {"dry_run": "false"}, "confirm": True},
    {"config": [], "confirm": True},
])
def test_bumi_replayed_or_ambiguous_config_cannot_enable_motion(saved, monkeypatch):
    out = FakeLoco()
    card = loco_servo.LocoServoPlugin({"dry_run": False, "require_standing": False,
                                      "confirm": True}, "bumi", object(), FakeHighCtrl(), out)
    card._open = lambda _: object()
    card._start_repeat = lambda: None
    clock = [10000]
    monkeypatch.setattr(time, "time", lambda: clock[0] / 1000)
    assert card.dispatch("config", {"confirm": True})["ok"]  # Never remembered.
    assert not card.dispatch("config", saved)["ok"]
    assert card.dispatch("start", {"input_topic": "/nav/cmd"})["dry_run"]
    try:
        clock[0] += 10
        assert _deliver(card, [.1, 0, 0, 0, 0, 0])["verdict"] == "APPLIED"
        info = card._info()
        assert info["require_standing"] and not info["rotate_only"] and not info["published"]
    finally:
        card.stop()
    assert not out.published


@pytest.mark.parametrize("end", ["invalid_start", "open_error", "refused_replay", "stop"])
def test_bumi_abandoned_authorization_is_not_reused(end):
    card = _card(loco=FakeLoco(), dry_run=True)
    card._executor = object()
    card._start_repeat = lambda: None
    settings = {"dry_run": False, "require_standing": False}
    assert not card.dispatch("request_confirmation", {"config": settings})["ok"]
    assert not card.dispatch("config", {"config": settings, "confirm": True})["ok"]
    if end == "invalid_start":
        assert card.dispatch("start", {})["state"] == "error"
    elif end == "open_error":
        def fail_open(_topic):
            raise RuntimeError("subscription failed")
        card._open = fail_open
        assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "error"
    elif end == "refused_replay":
        assert not card.dispatch("config", {"confirm": True, "dry_run": False})["ok"]
    else:
        assert card.dispatch("stop", {})["state"] == "idle"
    card._open = lambda _: object()
    assert card.dispatch("start", {"input_topic": "/nav/cmd"})["dry_run"]
    assert card._info()["require_standing"]
    card.stop()
    assert not card._loco.published



@pytest.mark.parametrize("age_ms", [29_999, 30_000, 30_001])
def test_bumi_confirmation_monotonic_expiry_and_consumption(monkeypatch, age_ms, capsys):
    card = _card(loco=FakeLoco(), dry_run=True)
    _start_manual(card)
    now = [1000]
    monkeypatch.setattr(card, "_clock_ms", lambda: now[0])
    request = _offer(card, dry_run=False, require_standing=False)
    assert request["confirmation_id"] not in json.dumps(card.dispatch("info", {}))
    assert card._dry_run and card._require_standing
    now[0] += age_ms
    monkeypatch.setattr(time, "time", lambda: 0.)  # Wall clock rollback cannot extend the offer.
    result = card.dispatch("config", request)
    assert result["ok"] is (age_ms < 30_000)
    assert card._dry_run is card._require_standing is (age_ms >= 30_000)
    assert not card.dispatch("config", request)["ok"]
    assert request["confirmation_id"] not in capsys.readouterr().out
    assert not any(any(v) for v in card._loco.published)


@pytest.mark.parametrize("bad", [
    {"confirm": False}, {"confirm": 1}, {"confirmation_id": None},
    {"confirmation_id": "old"}, {"confirmation_id": "无效"},
    {"config": {"dry_run": False, "require_standing": False}},
    {"config": {"dry_run": False, "rotate_only": False}},
    {"config": {"dry_run": 0}}, {"dry_run": False},
])
def test_bumi_confirmation_mismatch_consumes_offer(bad):
    card = _card(loco=FakeLoco(), dry_run=True)
    _start_manual(card)
    request = _offer(card, dry_run=False)
    assert not card.dispatch("config", {**request, **bad})["ok"]
    assert not card.dispatch("config", request)["ok"]
    assert card._dry_run and card._require_standing and not card._loco.published


@pytest.mark.parametrize("event", [
    "pause", "resume", "preemption", "safe_config", "new_request", "failed_request", "mixed_request",
    "failed_start", "restart", "different_topic", "new_plugin",
])
def test_bumi_confirmation_rejects_unused_offer_after_change(event):
    card = _card(loco=FakeLoco(), dry_run=True)
    _start_manual(card)
    if event == "resume":
        assert card.dispatch("pause", {})["state"] == "paused"
    request = _offer(card, dry_run=False, require_standing=False)
    if event in ("pause", "resume"):
        card.dispatch(event, {})
    elif event == "preemption":
        assert card.pause_for_explicit_command()
    elif event == "safe_config":
        assert card.dispatch("config", {"dry_run": True})["ok"]
    elif event == "new_request":
        other = _offer(card, **request["config"])
        assert other["confirmation_id"] != request["confirmation_id"]
    elif event == "failed_request":
        assert not card.dispatch("request_confirmation", {"config": {}})["ok"]
    elif event == "mixed_request":
        assert not card.dispatch("request_confirmation", request)["ok"]
    elif event == "failed_start":
        assert card.dispatch("start", {})["state"] == "error"
    else:
        assert card.dispatch("stop", {})["state"] == "idle"
        if event == "new_plugin":
            card = _card(loco=FakeLoco(), dry_run=True)
        _start_manual(card, "/nav/other" if event == "different_topic" else "/nav/cmd")
    assert not card.dispatch("config", request)["ok"]
    assert card._dry_run and card._require_standing and not card._loco.published


def test_bumi_confirmation_exact_replay_stays_safe_after_stop():
    card = _card(loco=FakeLoco(), dry_run=True)
    _start_manual(card)
    request = _offer(card, dry_run=False, require_standing=False)
    assert card.dispatch("config", request)["ok"]
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not card.dispatch("config", request)["ok"]
    _start_manual(card, "/nav/other")
    assert not card.dispatch("config", request)["ok"]
    assert card._dry_run and card._require_standing
    assert not any(any(v) for v in card._loco.published)


def test_bumi_confirmation_live_stream_needs_pause_and_fresh_frame(navi_stream):
    card, clock = navi_stream
    assert not card.dispatch("request_confirmation", {"config": {"require_standing": False}})["ok"]
    assert card.dispatch("pause", {})["state"] == "paused"
    assert _authorize(card, require_standing=False)["state"] == "paused"
    assert not card._require_standing and card._paused
    assert card.dispatch("resume", {})["state"] == "running"
    assert _deliver(card, [.1, 0, 0, 0, 0, 0])["verdict"] == "REJECTED"
    assert not any(any(v) for v in card._loco.published)
    clock[0] += 1
    _deliver(card, [.1, 0, 0, 0, 0, 0], seq=2)
    assert card._loco.published[-1][0] > 0


def test_bumi_confirmation_only_one_concurrent_commit_while_paused():
    card = _card(loco=FakeLoco(), dry_run=True)
    _start_manual(card)
    assert card.dispatch("pause", {})["state"] == "paused"
    request = _offer(card, dry_run=False)
    ready = threading.Barrier(2)
    commits = []

    def submit():
        ready.wait(timeout=1)
        commits.append(card.dispatch("config", request)["ok"])

    workers = [threading.Thread(target=submit) for _ in range(2)]
    for worker in workers:
        worker.start()
    for worker in workers:
        worker.join(1)
    assert sorted(commits) == [False, True]
    assert card._paused and not any(any(v) for v in card._loco.published)


def test_enabling_dry_run_stops_the_chassis_before_disabling_output():
    """The emergency switch must send zero while SDK output is still enabled."""
    loco = FakeLoco()
    card = _card(loco=loco, full_scale_vx_mps=0.5)
    _sink(card).submit(_command([0.1, 0, 0, 0, 0, 0]))

    card.dispatch("config", {"dry_run": True})

    assert card._dry_run is True
    assert card._target == (0.0, 0.0, 0.0)
    assert loco.published[-1] == (0.0, 0.0, 0.0)


def test_resume_refuses_while_explicit_loco_move_owns_the_chassis():
    loco = FakeLoco(moving=True)
    card = _card(loco=loco, dry_run=True)
    card._running = True
    assert card.pause_for_explicit_command("loco.move") is True
    assert card.set_explicit_velocity_owner(True) is True

    result = card.dispatch("resume", {})

    assert result["state"] == "paused"
    assert card._paused is True
    assert card._explicit_velocity_owner is True


def test_stop_cancels_a_start_blocked_while_opening():
    """A late open must not create a publisher after stop reports idle."""
    class Executor:
        def remove_node(self, node):
            node.removed = True

    class Node:
        removed = False
        destroyed = False

        def destroy_node(self):
            self.destroyed = True

    card = _card(loco=FakeLoco(), dry_run=True)
    card._executor = Executor()
    opened, release = threading.Event(), threading.Event()
    node = Node()

    def blocked_open(_topic):
        opened.set()
        assert release.wait(timeout=1)
        return node

    card._open = blocked_open
    result = []
    worker = threading.Thread(
        target=lambda: result.append(card.dispatch("start", {"input_topic": "/nav/cmd"})))
    worker.start()
    assert opened.wait(timeout=1)
    assert not card.dispatch("request_confirmation", {"config": {"dry_run": False}})["ok"]
    assert card.dispatch("stop", {}) == {"state": "idle"}
    release.set()
    worker.join(timeout=1)

    assert not worker.is_alive()
    assert card._running is False
    assert card._repeat_thread is None
    assert node.removed and node.destroyed
    assert result[0]["state"] == "idle"


def test_infinite_calibration_values_are_rejected():
    with pytest.raises(loco_servo.CalibrationError, match="finite"):
        loco_servo.Calibration({"full_scale_vx_mps": math.inf})
    with pytest.raises(loco_servo.CalibrationError, match="finite"):
        loco_servo.Calibration({"min_wz_rads": -math.inf})


def test_dry_run_logs_only_the_first_of_distinct_targets(capsys):
    card = _card(loco=FakeLoco(), dry_run=True)
    sink = _sink(card)
    capsys.readouterr()
    for sequence, vx in enumerate((0.1, 0.2, 0.3), start=1):
        sink.submit(_command([vx, 0, 0, 0, 0, 0], seq=sequence))

    assert capsys.readouterr().out.count("DRY RUN vx=") == 1

def test_config_only_touches_keys_that_were_sent():
    """A form rendering an unchecked box for a field nobody set would otherwise
    send `require_standing: false` and silently drop a posture check."""
    card = _card(require_standing=True, rotate_only=True)
    card.dispatch("config", {"dry_run": True})
    assert card._require_standing is True and card._rotate_only is True


def test_config_ignores_keys_that_are_not_toggles():
    """`config` and `start` share an argument dict, so an unfiltered assignment
    would turn a stray `input_topic` into an attribute."""
    card = _card(dry_run=True)
    card.dispatch("config", {"input_topic": "/x", "action": "config",
                             "dry_run": True})
    assert card._dry_run is True and card._input_topic == ""


def test_rotate_only_clamps_translation_instead_of_rejecting_the_command():
    """Pinning vx/vy in the descriptor would make the sink reject the *whole*
    command whenever the policy asked to move forward, taking the yaw with it.
    The point of this switch is that the robot still turns."""
    loco = FakeLoco()
    card = _card(loco=loco, rotate_only=True, full_scale_vx_mps=0.5,
                 full_scale_wz_rads=1.0)
    outcome = _sink(card).submit(_command([0.1, 0.0, 0.0, 0.0, 0.0, 0.4]))
    assert outcome.verdict is Verdict.APPLIED
    assert loco.published == [(0.0, 0.0, 0.4)]


# ── plumbing ─────────────────────────────────────────────────────────────────

def test_start_without_a_topic_says_what_to_wire():
    card = _card()
    assert "control/velocity" in card.dispatch("start", {})["message"]


def test_info_exposes_the_descriptor_the_dry_run_flag_and_the_calibration():
    """agent-core reads `control_interface` from here to hand it upstream. A
    card in dry run and a card with a dead chassis look identical from outside,
    and so do a measured calibration and a guessed one."""
    card = _card(dry_run=True)
    info = card.dispatch("info", {})
    assert info["control_interface"]["mode"] == "twist"
    assert info["control_interface"]["calibration"]["calibration_source"] == "estimate"
    assert info["dry_run"] is True
    assert info["state"] == "idle"


def test_the_card_declares_a_control_velocity_input():
    tool = _card().get_tool()
    assert tool["topic_in"][0]["format"] == "control/velocity"
    assert tool["inputSchema"]["x-resource"] == ["base"]
    assert tool["inputSchema"]["x-hooks"]["on_interrupt_motion"]["action"] == "pause"


def test_start_and_stop_are_not_offered_to_the_llm():
    """`start` needs an input topic the model does not have, so a model that
    stopped this card could not start it again."""
    schema = _card().get_tool()["inputSchema"]
    assert set(schema["x-action-params"]) == {"pause", "info"}
    assert {"start", "stop", "resume", "config"} <= set(schema["properties"]["action"]["enum"])


def test_explicit_pause_serializes_with_inflight_dds_command():
    """Pause cannot return before an admitted DDS command finishes."""
    import threading

    loco = FakeLoco()
    card = _card(loco=loco, full_scale_vx_mps=0.5)
    card._running = True

    real_sink = _sink(card)
    entered = threading.Event()
    release = threading.Event()
    errors = []
    pause_result = []

    class BlockingSink:
        def submit(self, command):
            entered.set()
            if not release.wait(timeout=2):
                raise TimeoutError("DDS callback was not released")
            return real_sink.submit(command)

    card._sink = BlockingSink()
    message = SimpleNamespace(
        data=json.dumps(_command([0.1, 0, 0, 0, 0, 0]))
    )

    def deliver():
        try:
            card._on_message(message)
        except Exception as exc:
            errors.append(exc)

    def pause():
        try:
            pause_result.append(
                card.pause_for_explicit_command("race test")
            )
        except Exception as exc:
            errors.append(exc)

    callback = threading.Thread(target=deliver)
    pauser = threading.Thread(target=pause)

    callback.start()
    try:
        assert entered.wait(timeout=2), "DDS callback did not enter submit"

        pauser.start()
        release.set()

        callback.join(timeout=2)
        pauser.join(timeout=2)

        assert not callback.is_alive()
        assert not pauser.is_alive()
        assert not errors
        assert pause_result == [True]
        assert card._paused is True
        assert card._target == (0.0, 0.0, 0.0)
        assert loco.published[-1] == (0.0, 0.0, 0.0)
    finally:
        release.set()
        callback.join(timeout=2)
        if pauser.ident is not None:
            pauser.join(timeout=2)


def test_repeat_publish_cannot_outlive_explicit_pause():
    """An in-flight repeat publish must finish before pause returns."""
    import threading

    entered = threading.Event()
    release = threading.Event()
    pause_done = threading.Event()

    class BlockingLoco(FakeLoco):
        def publish_velocity(self, x, y, z):
            if x != 0 and not entered.is_set():
                entered.set()
                if not release.wait(timeout=2):
                    raise TimeoutError("repeat publish not released")
            super().publish_velocity(x, y, z)

    loco = BlockingLoco()
    card = _card(loco=loco)
    card._running = True
    card._target = (0.4, 0.0, 0.0)

    card._start_repeat()
    pauser = None

    try:
        assert entered.wait(timeout=2)

        def pause():
            card.pause_for_explicit_command("repeat race test")
            pause_done.set()

        pauser = threading.Thread(target=pause)
        pauser.start()

        release.set()

        assert pause_done.wait(timeout=2)
        pauser.join(timeout=2)

        assert card._paused is True
        assert card._target == (0.0, 0.0, 0.0)

        after_pause = len(loco.published)
        time.sleep(0.08)

        assert all(
            cmd == (0.0, 0.0, 0.0)
            for cmd in loco.published[after_pause:]
        )
        assert loco.published[-1] == (0.0, 0.0, 0.0)

    finally:
        release.set()
        if pauser is not None:
            pauser.join(timeout=2)
        card._stop_repeat()


@pytest.fixture
def navi_stream(monkeypatch):
    """Use the production start, sink and callback with a manual 50 Hz clock."""
    card = _card(loco=FakeLoco(), dry_run=True)
    clock = [10000]
    monkeypatch.setattr(time, "time", lambda: clock[0] / 1000)
    monkeypatch.setattr(card, "_clock_ms", lambda: clock[0])
    card._executor = object()
    card._open = lambda _topic: object()
    card._start_repeat = lambda: None
    result = card.dispatch("start", {"input_topics": ["/nav/cmd"]})
    assert result["state"] == "running"
    assert _authorize(card, dry_run=False)["ok"]
    assert result["topic_in"] == card._info()["topic_in"] == [
        {"topic": "/nav/cmd", "format": "control/velocity"}]
    clock[0] += 10
    yield card, clock
    card.stop()


def _deliver(card, values, seq=1, **overrides):
    message = {**_command(values, seq), **overrides}
    card._on_message(SimpleNamespace(data=json.dumps(message)), card._sub_node)
    return card._last_command


@pytest.mark.parametrize("args", [
    {"input_topics": "/bad"},
    {"input_topics": ["", "/other"]},
    {"input_topics": ["/a", "/b"], "input_topic": "/a"},
    {"input_topics": ["/b"], "input_topic": "/a"},
    {"input_topic": 5},
])
def test_navi_bad_wiring_has_no_side_effects(args):
    card = _card(loco=FakeLoco(), dry_run=True)
    card._executor = object()
    card._open = lambda _topic: pytest.fail("unexpected subscription")
    assert card.dispatch("start", args)["state"] == "error"
    assert card._sink is None and not card._loco.published


def test_navi_geometry_si_limits_and_axis_zero(navi_stream):
    card, _ = navi_stream
    desc = card._info()["control_interface"]
    assert desc["footprint"]["half_length"] == .12
    assert desc["groups"] == [{"name": "base", "offset": 0, "count": 6, "resource": "base"}]
    assert desc["units"] == {"linear": "m/s", "angular": "rad/s", "time": "s"}
    twist = [.50, .20, 0, 0, 0, -.66]
    assert _deliver(card, twist)["verdict"] == "CLAMPED"
    assert card._target == pytest.approx((.25/.55, .15/.20, -.33/.83))
    _deliver(card, twist, 2)
    _deliver(card, [0, 0, 0, 0, 0, -.5], 3)
    assert card._target == pytest.approx((0, 0, -.5/.83))
    _deliver(card, [0]*6, 4)
    assert card._loco.published[-1] == card._target == (0, 0, 0)


@pytest.mark.parametrize("changes", [
    {"values": [2., 0, 0, 0, 0, 0]}, {"values": [0, 0, 0, 0, 0, -2.]},
    {"stamp_ms": 40000}, {"obs_stamp_ms": 40000}, {"obs_stamp_ms": None},
    {"obs_stamp_ms": 9510}, {"source": ""}, {"seq": True},
])
def test_navi_invalid_freshness_and_raw_limits_never_publish_motion(navi_stream, changes):
    card, _ = navi_stream
    message = {**_command([.4, 0, 0, 0, 0, 0]), **changes}
    card._on_message(SimpleNamespace(data=json.dumps(message)))
    assert card._last_command["verdict"] in {"REJECTED", "DROPPED"}
    assert not card._loco.published and card._applied == 0


@pytest.mark.parametrize("age,remaining", [(0, 200), (470, 30)])
def test_navi_expiry_rebases_without_forgetting_sequence(navi_stream, age, remaining):
    card, clock = navi_stream
    twist = [.5, 0, 0, 0, 0, .7]
    _deliver(card, twist, 1)
    _deliver(card, twist, 2, obs_stamp_ms=clock[0]-age)
    clock[0] += remaining - 1
    assert card._tick_watchdog(card._sink) is None and any(card._target)
    clock[0] += 1
    assert card._tick_watchdog(card._sink).verdict is Verdict.DROPPED
    assert card._loco.published[-1] == (0, 0, 0)
    assert "seq" in _deliver(card, twist, 2)["reason"]
    assert "outranked" in _deliver(card, twist, 3, source="other", priority=1)["reason"]
    assert _deliver(card, twist, 3)["verdict"] == "CLAMPED"
    assert card._target == pytest.approx((.25/.55, 0, .33/.83))


def test_navi_dry_run_config_and_resume_do_not_replay_queued_frames(navi_stream):
    card, clock = navi_stream
    twist = [.5, 0, 0, 0, 0, 0]
    assert card.dispatch("config", {"dry_run": True})["ok"]
    clock[0] += 10
    _deliver(card, twist)
    assert any(card._target) and not card._loco.published
    assert _authorize(card, dry_run=False)["ok"]
    assert not any(card._target)
    assert _deliver(card, twist, 2)["verdict"] == "REJECTED"
    clock[0] += 10
    _deliver(card, twist, 2)
    assert card._target[0] == pytest.approx(.25/.55)
    assert card.dispatch("pause", {})["state"] == "paused"
    assert card.dispatch("resume", {})["state"] == "running"
    assert _deliver(card, twist, 3)["verdict"] == "REJECTED"
    assert card._loco.published[-1] == (0, 0, 0)


def test_navi_no_late_callback_or_stop_output_during_explicit_ownership(navi_stream):
    card, clock = navi_stream
    old = card._sub_node
    card.stop()
    assert card.dispatch("start", {"input_topic": "/new"})["state"] == "running"
    count = len(card._loco.published)
    clock[0] += 10
    card._on_message(SimpleNamespace(data=json.dumps(_command([.4, 0, 0, 0, 0, 0]))), old)
    assert len(card._loco.published) == count
    assert card.pause_for_explicit_command()
    assert card.set_explicit_velocity_owner(True)
    count = len(card._loco.published)
    assert card.dispatch("resume", {})["state"] == "paused"
    card.dispatch("pause", {})
    card.stop()
    assert len(card._loco.published) == count


def test_navi_send_failure_is_latched_until_successful_stop(navi_stream, monkeypatch):
    card, clock = navi_stream
    assert card.dispatch("config", {"dry_run": True})["ok"]
    assert _authorize(card, dry_run=False, require_standing=False)["ok"]
    clock[0] += 10
    publish = card._loco.publish_velocity
    def fail(*args):
        raise RuntimeError("offline")
    monkeypatch.setattr(card._loco, "publish_velocity", fail)
    assert _deliver(card, [.3, 0, 0, 0, 0, 0])["verdict"] == "REJECTED"
    assert "offline" in card._info()["output_fault"]
    assert card._applied == 0 and not any(card._target)
    assert card.dispatch("stop", {})["state"] == "error"
    result = card.dispatch("config", {"dry_run": True, "require_standing": True, "rotate_only": True})
    assert result["ok"] and result["dry_run"] and result["require_standing"] and result["rotate_only"]
    assert "offline" in result["output_fault"] and result["state"] == "error"
    for key in ("dry_run", "require_standing", "rotate_only"):
        assert not card.dispatch("config", {key: False, "confirm": True})["ok"]
        assert not card.dispatch("config", {"config": {key: False}, "confirm": True})["ok"]
    assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "error"
    monkeypatch.setattr(card._loco, "publish_velocity", publish)
    assert card.dispatch("resume", {})["state"] == "error"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not card._info()["output_fault"]
    assert card._loco.published == [(0, 0, 0)]


@pytest.mark.parametrize("value", [None, "0", 0])
def test_ambiguous_boolean_never_enables_control(value):
    with pytest.raises(ValueError):
        _card(dry_run=value)
    card = _card(dry_run=True)
    assert not card.dispatch("config", {"dry_run": value, "confirm": True})["ok"]
    assert card._dry_run


def test_navi_expired_motion_is_braked_before_an_arriving_frame(navi_stream):
    card, clock = navi_stream
    twist = [.5, 0, 0, 0, 0, 0]
    _deliver(card, twist)
    clock[0] += 201
    _deliver(card, twist, 2)
    assert card._loco.published == [(.454545, 0, 0), (0, 0, 0), (.454545, 0, 0)]


def test_navi_expired_motion_stop_failure_blocks_incoming_motion(navi_stream, monkeypatch):
    card, clock = navi_stream
    twist = [.5, 0, 0, 0, 0, 0]
    _deliver(card, twist)
    clock[0] += 201
    sends = []
    def reject_zero(*args):
        sends.append(args)
        raise RuntimeError("lost zero")
    monkeypatch.setattr(card._loco, "publish_velocity", reject_zero)
    _deliver(card, twist, 2)
    assert "lost zero" in card._info()["output_fault"]
    assert sends == [(0, 0, 0)]
    assert card._applied == 1 and not any(card._target)


def test_navi_failed_preemption_cannot_transfer_or_forget_fault(navi_stream, monkeypatch):
    card, _ = navi_stream
    def rejected(*args):
        raise RuntimeError("no zero")
    monkeypatch.setattr(card._loco, "publish_velocity", rejected)
    assert not card.pause_for_explicit_command("loco.move")
    assert not card.set_explicit_velocity_owner(True)
    assert not card._explicit_velocity_owner
    assert card.dispatch("stop", {})["state"] == "error"
    assert "no zero" in card._info()["output_fault"]


def test_navi_failed_repeater_start_removes_subscription(monkeypatch):
    card = _card(loco=FakeLoco(), dry_run=True)
    destroyed = []
    card._executor = SimpleNamespace(remove_node=lambda n: destroyed.append("removed"))
    node = SimpleNamespace(destroy_node=lambda: destroyed.append("destroyed"))
    card._open = lambda topic: node
    def fail_start(_):
        raise RuntimeError("cannot start watchdog")
    monkeypatch.setattr(threading.Thread, "start", fail_start)
    result = card.dispatch("start", {"input_topic": "/nav/cmd"})
    assert result["state"] == "error" and "watchdog" in result["message"]
    assert not card._running and card._sink is card._sub_node is card._repeat_thread is None
    assert destroyed == ["removed", "destroyed"]
    card._on_message(SimpleNamespace(data=json.dumps(_command([.4, 0, 0, 0, 0, 0]))), node)
    assert not card._loco.published


def test_navi_rotate_only_rebases_each_suppressed_translation(navi_stream):
    card, clock = navi_stream
    twist = [.5, .20, 0, 0, 0, .20]
    assert card.dispatch("config", {"rotate_only": True})["ok"]
    clock[0] += 10
    for seq in (1, 2):
        # Both frames start at zero translation. Without rebase the second
        # frame reaches the translation goals and is incorrectly APPLIED.
        assert _deliver(card, twist, seq)["verdict"] == "CLAMPED"
        assert card._loco.published[-1] == pytest.approx((0, 0, .20/.83), abs=1e-6)
    assert card._info()["suppressed_translations"] == 2
    assert card.dispatch("config", {"rotate_only": False})["ok"]
    clock[0] += 10
    assert _deliver(card, twist, 3)["verdict"] == "CLAMPED"
    assert card._target == pytest.approx((.25/.55, .15/.20, .20/.83))


@pytest.mark.parametrize("key", ["stamp_ms", "obs_stamp_ms"])
def test_navi_rejects_and_reports_even_one_ms_lead(navi_stream, key, capsys):
    card, clock = navi_stream
    twist = [.2, 0, 0, 0, 0, 0]
    assert _deliver(card, twist, **{key: clock[0] + 1})["verdict"] == "REJECTED"
    assert not card._loco.published and not card._high_ctrl.mode_reads
    info = card._info()
    assert info["future_tolerance_ms"] == 0 and info["clock_rejections"] == 1
    assert info["last_clock_rejection"] == {"driver_ms": clock[0], "lead_ms": {key: 1}}
    assert info["activity"]["event"] == "clock_skew"
    assert key in capsys.readouterr().out
    assert _deliver(card, twist)["verdict"] == "APPLIED"
    assert card._info()["activity"]["state"] == "running"


def test_navi_raw_bounds_rejected_by_shared_sink_before_posture_read(navi_stream):
    card, _ = navi_stream
    assert _deliver(card, [2., 0, 0, 0, 0, 0])["verdict"] == "REJECTED"
    assert card._sink.counters["rejected"] == 1
    assert not card._high_ctrl.mode_reads and not card._loco.published


@pytest.mark.parametrize("cause,reads", [("expired", 0), ("posture", 1), ("slow_read", 1)])
def test_navi_repeat_brakes_once_before_an_unsafe_refresh(navi_stream, cause, reads, monkeypatch):
    card, clock = navi_stream
    _deliver(card, [.2, 0, 0, 0, 0, 0])
    ctrl = card._high_ctrl
    assert ctrl.mode_reads == 1
    if cause == "posture":
        ctrl.mode = 26
    elif cause == "expired":
        clock[0] += 200
    else:
        read = ctrl.get_mode
        def slow_read():
            clock[0] += 201
            return read()
        monkeypatch.setattr(ctrl, "get_mode", slow_read)
    monkeypatch.setattr(card._repeat_stop, "wait", lambda _: card._repeat_stop.set())
    card._repeat_loop(card._repeat_stop)
    assert card._loco.published[1:] == [(0, 0, 0)]
    assert card._info()["holds"] == 1
    assert ctrl.mode_reads == 1 + reads


def test_navi_failed_stop_releases_ros_and_running_worker(monkeypatch):
    card = _card(loco=FakeLoco(), dry_run=True)
    removed, destroyed, attempts = [], [], []
    def remove(node):
        removed.append(node)
        raise RuntimeError("executor already stopped")
    node = SimpleNamespace(destroy_node=lambda: destroyed.append(True))
    card._executor = SimpleNamespace(remove_node=remove)
    card._open = lambda topic: node
    assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "running"
    assert _authorize(card, dry_run=False)["ok"]
    thread = card._repeat_thread
    def fail(*target):
        if threading.current_thread() is not thread:
            attempts.append(target)
        raise RuntimeError("offline")
    try:
        assert thread.is_alive()
        monkeypatch.setattr(card._loco, "publish_velocity", fail)
        assert card.dispatch("stop", {})["state"] == "error"
        assert card._sink is card._sub_node is card._repeat_thread is None
        assert not thread.is_alive() and removed == [node] and destroyed == [True]
        assert attempts == [(0, 0, 0)]
        assert card._info()["topic_in"] == [] and card._info()["output_fault"]
        assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "error"
    finally:
        card._stop_repeat()


@pytest.mark.parametrize("fields", [
    {"source": "mcp__actucore__navi_head"},
    {"source": "navi_head"},
    {"frame": "map"},
    {"control_interface": {"frame": "map"}},
    {"control_interface": {"frame": "map"}, "frame": "base_link"},
])
def test_navi_head_or_wrong_frame_never_drives_chassis(navi_stream, fields):
    card, _ = navi_stream
    twist = [0, 0, 0, 0, 0, .2]
    assert _deliver(card, twist, **fields)["verdict"] == "REJECTED"
    assert not card._loco.published and not card._high_ctrl.mode_reads
    assert _deliver(card, twist, frame="base_link")["verdict"] == "APPLIED"
    assert _deliver(card, twist, 2, **fields)["verdict"] == "REJECTED"
    assert len(card._loco.published) == 2 and card._loco.published[-1] == (0, 0, 0)
    assert _deliver(card, twist, 2)["verdict"] == "APPLIED"


@pytest.mark.parametrize("field", [
    {"frame_id": "map"}, {"format": "control/head_velocity"}, {"mode": "position"},
    {"joint_names": ["wz"] * 6}, {"units": {"linear": "mm/s"}},
    {"units": {"angular": "degrees/s"}}, {"units": {"time": "ms"}},
    {"units": ["m/s"]}, {"units": None}, {"dof": 2}, {"schema": "motus.control/2"},
])
@pytest.mark.parametrize("echo", [False, True])
def test_bumi_rejects_conflicting_metadata_before_mode_read(navi_stream, field, echo):
    card, _ = navi_stream
    fields = {"control_interface": field} if echo else field
    twist = [0, 0, 0, 0, 0, .1]
    assert _deliver(card, twist, **fields)["verdict"] == "REJECTED"
    assert not card._loco.published and not card._high_ctrl.mode_reads
    desc = card._info()["control_interface"]
    result = _deliver(card, twist, control_interface=desc, units=desc["units"], frame_id="base_link")
    assert result["verdict"] == "APPLIED" and card._loco.published[-1][2] > 0


@pytest.mark.parametrize("source", ["other_head", "mcp__actucore__different_head", " navi_head "])
def test_bumi_head_channel_is_independent_of_policy_name(navi_stream, source):
    card, _ = navi_stream
    assert _deliver(card, [0, 0, 0, 0, 0, .1], source=source)["verdict"] == "REJECTED"
    assert not card._loco.published and not card._high_ctrl.mode_reads


def test_bumi_clock_skew_uses_timestamps_even_if_sink_reason_changes(navi_stream, monkeypatch, capsys):
    card, clock = navi_stream
    validate = card._sink.validate
    def reworded(*args, **kwargs):
        outcome = validate(*args, **kwargs)
        if outcome is not None:
            outcome.reason = "bad stamp"
        return outcome
    monkeypatch.setattr(card._sink, "validate", reworded)
    for seq in range(1, 21):
        twist = [.1, 0, 0, 0, 0, 0]
        assert _deliver(card, twist, seq, stamp_ms=clock[0] + 1)["verdict"] == "REJECTED"
        assert _deliver(card, twist, seq)["verdict"] == "APPLIED"
    info = card._info()
    assert info["clock_rejections"] == 20
    assert info["last_clock_rejection"] == {"driver_ms": clock[0], "lead_ms": {"stamp_ms": 1}}
    logs = capsys.readouterr().out
    assert "stamp_ms" in logs and len(logs.splitlines()) < 10


@pytest.mark.parametrize("reason", ["pause", "zero", "stop", "config", "explicit"])
@pytest.mark.parametrize("path", ["input", "repeat"])
def test_bumi_slow_posture_never_blocks_brake_or_replays_after_it(navi_stream, monkeypatch, path, reason):
    card, clock = navi_stream
    twist = [.2, 0, 0, 0, 0, 0]
    _deliver(card, twist)
    assert card._loco.published[-1][0] > 0
    reading, release, braked = (threading.Event() for _ in range(3))
    def slow_mode():
        reading.set()
        release.wait(3)
        return loco_servo.WALKING_MODE
    monkeypatch.setattr(card._high_ctrl, "get_mode", slow_mode)
    monkeypatch.setattr(card._repeat_stop, "wait", lambda _: card._repeat_stop.set())
    worker = threading.Thread(target=(lambda: _deliver(card, twist, 2)) if path == "input" else
                              (lambda: card._repeat_loop(card._repeat_stop)))
    def brake():
        if reason == "zero":
            _deliver(card, [0]*6, 3)
        elif reason == "explicit":
            card.pause_for_explicit_command("test")
        elif reason == "config":
            card.dispatch("config", {"rotate_only": True})
        else:
            card.dispatch(reason, {})
        braked.set()
    stopper = threading.Thread(target=brake)
    worker.start()
    try:
        assert reading.wait(1)
        stopper.start()
        assert braked.wait(.4), "stop path waited on controller.get_mode"
        assert card._loco.published[-1] == (0, 0, 0)
        if reason in ("pause", "explicit"):
            assert card.dispatch("resume", {})["state"] == "running"
            clock[0] += 10
    finally:
        release.set()
        worker.join(1)
        if stopper.ident is not None:
            stopper.join(1)
    assert not worker.is_alive() and not stopper.is_alive()
    assert card._loco.published[1:] == [(0, 0, 0)] and not any(card._target)


def test_bumi_rearm_same_ms_rollback_and_replay(navi_stream):
    card, clock = navi_stream
    twist = [.1, 0, 0, 0, 0, 0]
    assert _deliver(card, twist, 5)["verdict"] == "APPLIED"
    assert card.dispatch("pause", {})["state"] == "paused"
    assert card.dispatch("resume", {})["state"] == "running"
    assert _deliver(card, twist, 6)["verdict"] == "REJECTED"
    clock[0] -= 20
    assert card.dispatch("config", {"rotate_only": True})["ok"]
    clock[0] += 10
    assert _deliver(card, twist, 6)["verdict"] == "REJECTED"
    assert card._high_ctrl.mode_reads == 1
    clock[0] += 20
    assert "seq" in _deliver(card, twist, 5)["reason"]
    assert _deliver(card, [0, 0, 0, 0, 0, .1], 6)["verdict"] == "APPLIED"


def test_bumi_stop_retires_real_repeat_worker_during_blocked_mode_read(monkeypatch):
    card = _card(loco=FakeLoco(), dry_run=True)
    card._executor = object()
    card._open = lambda _: object()
    reading, release, stopped = (threading.Event() for _ in range(3))
    def slow_repeat_mode():
        if card._applied:
            reading.set()
            release.wait(3)
        return loco_servo.WALKING_MODE
    monkeypatch.setattr(card._high_ctrl, "get_mode", slow_repeat_mode)
    assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "running"
    assert _authorize(card, dry_run=False)["ok"]
    worker = card._repeat_thread
    reader = card._mode_thread
    result = []
    def stop():
        result.append(card.dispatch("stop", {}))
        stopped.set()
    stopper = threading.Thread(target=stop)
    try:
        time.sleep(.005)
        _deliver(card, [.1, 0, 0, 0, 0, 0])
        assert reading.wait(1)
        assert card._info()["last"]["verdict"] == "APPLIED"
        stopper.start()
        assert stopped.wait(.4) and result == [{"state": "idle"}]
        assert card._loco.published[-1] == (0, 0, 0) and not card._info()["topic_in"]
        count = len(card._loco.published)
        assert card.dispatch("config", {"dry_run": True})["ok"]
        assert card.dispatch("start", {"input_topic": "/other"})["state"] == "running"
        assert card._mode_thread is reader and reader.is_alive()
        assert card._info()["mode_refresh"]["busy_ms"] is not None
        release.set()
        worker.join(1)
        assert not worker.is_alive() and len(card._loco.published) == count
    finally:
        release.set()
        if stopper.ident is not None:
            stopper.join(1)
        card.stop()
    reader.join(1)
    assert not reader.is_alive() and card._mode_thread is None
    assert card._info()["mode_refresh"]["max_read_ms"] is None


def test_bumi_watchdog_brakes_during_hung_refresh_without_another_frame(monkeypatch):
    card = _card(loco=FakeLoco(), dry_run=True)
    card._executor = object()
    card._open = lambda _: object()
    reading, release, returned, braked = (threading.Event() for _ in range(4))
    nonzero = []
    publish = card._loco.publish_velocity
    def record(*target):
        publish(*target)
        if any(target):
            nonzero.append(time.monotonic())
        elif nonzero:
            braked.set()
    def mode():
        if nonzero:
            reading.set()
            release.wait(3)
            returned.set()
        return loco_servo.WALKING_MODE
    monkeypatch.setattr(card._high_ctrl, "get_mode", mode)
    monkeypatch.setattr(card._loco, "publish_velocity", record)
    assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "running"
    assert _authorize(card, dry_run=False)["ok"]
    try:
        time.sleep(.005)
        _deliver(card, [.1, 0, 0, 0, 0, 0], ttl_ms=200)
        assert reading.wait(1)
        # No new frame, stop, pause, tick or info call until the brake.
        assert braked.wait(.6), "watchdog is stranded inside get_mode()"
        assert not returned.is_set() and not any(card._target)
        assert card._info()["activity"]["event"] == "watchdog_hold"
        release.set()
        assert returned.wait(1)
        time.sleep(.07)
        assert len(nonzero) == 1 and card._loco.published[-1] == (0, 0, 0)
    finally:
        release.set()
        card.stop()


def test_bumi_serial_ros_callbacks_do_not_queue_zero_behind_slow_mode(monkeypatch):
    card = _card(loco=FakeLoco(), dry_run=True)
    card._executor = object()
    card._open = lambda _: object()
    reading, release, zero_done = (threading.Event() for _ in range(3))
    reads = []
    def mode():
        reads.append(threading.current_thread())
        reading.set()
        release.wait(3)
        return loco_servo.WALKING_MODE
    monkeypatch.setattr(card._high_ctrl, "get_mode", mode)
    def serial_callbacks():
        _deliver(card, [.1, 0, 0, 0, 0, 0])
        if not reading.wait(1):
            return
        for seq in range(2, 32):
            _deliver(card, [.1, 0, 0, 0, 0, 0], seq)
        _deliver(card, [0] * 6, 32)
        zero_done.set()
    assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "running"
    assert _authorize(card, dry_run=False)["ok"]
    time.sleep(.005)
    executor = threading.Thread(target=serial_callbacks)
    executor.start()
    try:
        assert reading.wait(1)
        assert zero_done.wait(.4), "the subscription callback waited on get_mode()"
        assert card._info()["last"]["seq"] == 32 and card._applied == 1
        assert len(reads) == 1 and reads[0] is not executor
        release.set()
        executor.join(1)
        time.sleep(.07)
        assert card._applied == 1 and not any(any(v) for v in card._loco.published)
        assert len(reads) == 1
    finally:
        release.set()
        executor.join(1)
        card.stop()
    reads[0].join(1)
    assert not reads[0].is_alive()


def test_bumi_watchdog_start_failure_does_not_orphan_mode_worker(monkeypatch):
    card = _card(loco=FakeLoco(), dry_run=True)
    card._executor = object()
    card._open = lambda _: object()
    start = threading.Thread.start
    readers = []
    def fail_second_worker(thread):
        if thread.name == "bumi_loco_servo":
            raise RuntimeError("watchdog unavailable")
        readers.append(thread)
        start(thread)
    monkeypatch.setattr(threading.Thread, "start", fail_second_worker)
    result = card.dispatch("start", {"input_topic": "/nav/cmd"})
    assert result["state"] == "error" and "watchdog unavailable" in result["message"]
    assert len(readers) == 1
    readers[0].join(1)
    assert not readers[0].is_alive() and card._mode_thread is None
    assert card._sink is card._sub_node is card._repeat_thread is None and not card._loco.published


@pytest.mark.parametrize("bad", ["stamp_ms", "obs_stamp_ms"])
@pytest.mark.parametrize("invalid", [
    "absent", None, "bad", True, float("nan"), pytest.param(10**400, id="overflow"),
])
def test_bumi_future_stamp_still_reported_when_peer_invalid(navi_stream, bad, invalid):
    card, clock = navi_stream
    other = "stamp_ms" if bad == "obs_stamp_ms" else "obs_stamp_ms"
    msg = _command([.2, 0, 0, 0, 0, 0])
    if invalid == "absent":
        del msg[bad]
    else:
        msg[bad] = invalid
    for lead in (0, 1):
        msg[other] = clock[0] + lead
        card._on_message(SimpleNamespace(data=json.dumps(msg)), card._sub_node)
        info = card._info()
        assert info["last"]["verdict"] == "REJECTED" and bad in info["last"]["reason"]
        assert info["clock_rejections"] == lead
        assert card._sink.counters["rejected"] == lead + 1
        assert not card._loco.published and not card._high_ctrl.mode_reads
    assert info["last_clock_rejection"] == {"driver_ms": clock[0], "lead_ms": {other: 1}}
    assert info["activity"]["event"] == "clock_skew"


@pytest.mark.parametrize("failed_stop", [False, True])
def test_bumi_pause_reports_latched_fault_even_when_zero_succeeds(navi_stream, monkeypatch, failed_stop):
    card, _ = navi_stream

    def fail(*target):
        raise RuntimeError("link lost")

    with monkeypatch.context() as mp:
        mp.setattr(card._loco, "publish_velocity", fail)
        assert _deliver(card, [.1, 0, 0, 0, 0, 0])["verdict"] == "REJECTED"
        if failed_stop:
            assert card.dispatch("stop", {})["state"] == "error"
    result = card.dispatch("pause", {})
    info = card.dispatch("info", {})
    assert result["state"] == info["state"] == "error"
    assert result["message"] == info["output_fault"] and "link lost" in result["message"]
    assert card._loco.published == ([] if failed_stop else [(0, 0, 0)])
    assert card.dispatch("resume", {})["state"] == "error"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not card._info()["output_fault"] and card._loco.published[-1] == (0, 0, 0)


def test_bumi_config_refusal_preserves_failed_brake_error(navi_stream, monkeypatch):
    card, _ = navi_stream
    assert _deliver(card, [.1, 0, 0, 0, 0, 0])["verdict"] == "APPLIED"

    def fail_brake(*target):
        assert not any(target)
        raise RuntimeError("brake refused")

    with monkeypatch.context() as mp:
        mp.setattr(card._loco, "publish_velocity", fail_brake)
        assert card.dispatch("pause", {})["state"] == "error"
        for args in ({"require_standing": False}, {"require_standing": False, "confirm": True}):
            result = card.dispatch("config", args)
            info = card.dispatch("info", {})
            assert not result["ok"] and result["state"] == info["state"] == "error"
            assert result["error"] == info["output_fault"] and "brake refused" in result["error"]
            assert info["require_standing"] and len(card._loco.published) == 1
    assert card.dispatch("stop", {})["state"] == "idle"


def _delay_mode_reader(card, monkeypatch):
    """Keep the production reader but drive periodic ticks manually."""
    started, release, sent = (threading.Event() for _ in range(3))
    read = card._high_ctrl.get_mode
    publish = card._loco.publish_velocity

    def delayed_mode():
        started.set()
        assert release.wait(2)
        return read()

    def observe(*target):
        publish(*target)
        sent.set()

    monkeypatch.setattr(card._loco, "publish_velocity", observe)
    monkeypatch.setattr(card._high_ctrl, "get_mode", delayed_mode)
    monkeypatch.setattr(card, "_repeat_loop", lambda stop: stop.wait(3))
    loco_servo.LocoServoPlugin._start_repeat(card)
    return started, release, sent


def test_bumi_busy_reader_reports_missed_ticks_without_cached_motion(navi_stream, monkeypatch):
    card, clock = navi_stream
    monkeypatch.setattr(loco_servo, "time", SimpleNamespace(
        time=time.time, monotonic=lambda: clock[0] / 1000))
    assert _deliver(card, [.1, 0, 0, 0, 0, 0])["verdict"] == "APPLIED"
    started, release, sent = _delay_mode_reader(card, monkeypatch)
    try:
        clock[0] += 20
        card._repeat_once(card._repeat_stop)
        assert started.wait(1)
        for _ in range(3):
            clock[0] += 20
            card._repeat_once(card._repeat_stop)
        assert not sent.is_set() and len(card._loco.published) == 1
        stats = card.dispatch("info", {})["mode_refresh"]
        assert stats["target_hz"] == 50 and stats["skipped_ticks"] == 3
        assert stats["busy_ms"] == 60 and stats["last_nonzero_gap_ms"] is None
        clock[0] += 10
        release.set()
        assert sent.wait(1) and len(card._loco.published) == 2
        stats = card.dispatch("info", {})["mode_refresh"]
        assert stats["last_read_ms"] == stats["max_read_ms"] == 70
        assert stats["last_nonzero_gap_ms"] == stats["max_nonzero_gap_ms"] == 90
        assert card._loco.published[1] == card._loco.published[0]
        clock[0] += 110
        card._repeat_once(card._repeat_stop)
        assert card._loco.published[-1] == (0, 0, 0)
        assert card._info()["activity"]["event"] == "watchdog_hold"
        assert card.dispatch("stop", {})["state"] == "idle"
        assert card.dispatch("start", {"input_topic": "/new"})["state"] == "running"
        stats = card.dispatch("info", {})["mode_refresh"]
        assert stats["skipped_ticks"] == 0 and stats["busy_ms"] is None
        assert stats["max_read_ms"] is None and stats["max_nonzero_gap_ms"] is None
    finally:
        release.set()
        card.stop()


def test_bumi_superseded_inputs_are_visible_even_before_first_motion(navi_stream, monkeypatch):
    card, _ = navi_stream
    reading, release, sent = _delay_mode_reader(card, monkeypatch)
    try:
        _deliver(card, [.1, 0, 0, 0, 0, 0], 1)
        assert reading.wait(1)
        _deliver(card, [.2, 0, 0, 0, 0, 0], 2)
        _deliver(card, [0, 0, 0, 0, 0, .1], 3)
        assert not card._loco.published
        assert card._info()["mode_refresh"]["superseded_inputs"] == 1
        release.set()
        assert sent.wait(1)
        info = card._info()
        assert info["mode_refresh"]["superseded_inputs"] == 2
        assert info["mode_refresh"]["skipped_ticks"] == 0
        assert info["applied"] == 1 and info["last"]["seq"] == 3
        assert card._high_ctrl.mode_reads == 2
        assert card._loco.published == [(0, 0, round(.1 / .83, 6))]
    finally:
        release.set()
        card.stop()


@pytest.mark.parametrize("repeat", [False, True])
def test_bumi_rate_limit_must_not_send_an_expired_frame(navi_stream, monkeypatch, repeat):
    import runpy

    card, clock = navi_stream
    loader = ROOT / "noetix/bumi/tests/test_loco_destination.py"
    device, _ = runpy.run_path(str(loader))["_load_device"](monkeypatch)
    sent = []
    ctrl = SimpleNamespace(publish_cmd=lambda *args: sent.append((clock[0], args[:3])))
    plugin = device.LocoPlugin({}, "robot", None, ctrl)
    monkeypatch.setattr(device, "_get_default_cmd", lambda: "walk")
    monkeypatch.setattr(device, "time", SimpleNamespace(
        monotonic=lambda: clock[0] / 1000, sleep=lambda _: clock.__setitem__(0, clock[0] + 2)))
    card._loco = plugin
    plugin.attach_servo(card)
    plugin._last_cmd_time = clock[0] / 1000
    start = clock[0]
    if repeat:
        assert _deliver(card, [.1, 0, 0, 0, 0, 0], ttl_ms=3)["verdict"] == "APPLIED"
        assert len(sent) == 1 and sent[0][1][0] > 0
        sent.clear()
        card._repeat_once(card._repeat_stop)
    else:
        _deliver(card, [.1, 0, 0, 0, 0, 0], ttl_ms=1)
    assert [v for _, v in sent] == [(0, 0, 0)] and sent[0][0] >= start + 2
    assert card._info()["last"]["verdict"] == "DROPPED"
    assert card._info()["applied"] == int(repeat)
    assert card._info()["state"] == "ready" and not card._info()["output_fault"]
    assert _deliver(card, [.1, 0, 0, 0, 0, 0], 2)["verdict"] == "APPLIED"
    assert sent[-1][1][0] > 0


def test_bumi_info_does_not_report_an_expired_target_as_running(navi_stream):
    card, clock = navi_stream
    assert _deliver(card, [.1, 0, 0, 0, 0, 0])["verdict"] == "APPLIED"
    assert card._info()["state"] == "running"
    clock[0] += 200
    info = card.dispatch("info", {})
    assert info["state"] == "ready" and "到期" in info["message"]
    assert info["activity"]["state"] == "holding"
    assert len(card._loco.published) == 1  # info must never write
    card._repeat_once(card._repeat_stop)
    assert card._loco.published[-1] == (0, 0, 0)
    assert card._info()["state"] == "ready"
    assert _deliver(card, [.1, 0, 0, 0, 0, 0], 2)["verdict"] == "APPLIED"
    assert card._info()["state"] == "running"


@pytest.mark.parametrize("conflict", [{"format": "control/head_velocity"}, {"units": {"time": "ms"}},
                                      {"frame_id": "odom"}, {"joint_names": ["wz"] * 6}])
@pytest.mark.parametrize("echo", [False, True])
def test_bumi_conflicting_optional_declarations_cannot_mask_each_other(navi_stream, conflict, echo):
    card, _ = navi_stream
    frame = {"format": "control/velocity", "frame_id": "base_link",
             "joint_names": loco_servo.AXIS_NAMES, "units": {"time": "s"}}
    top = {**frame, "control_interface": dict(frame)}
    (top["control_interface"] if echo else top).update(conflict)
    assert _deliver(card, [.1, 0, 0, 0, 0, 0], **top)["verdict"] == "REJECTED"
    assert not card._loco.published and not card._high_ctrl.mode_reads


def test_bumi_rejected_config_reports_brake_and_refusal(navi_stream, monkeypatch):
    card, _ = navi_stream
    assert _deliver(card, [.1, 0, 0, 0, 0, 0])["verdict"] == "APPLIED"

    def fail_zero(*values):
        assert not any(values)
        raise RuntimeError("zero failed")

    with monkeypatch.context() as mp:
        mp.setattr(card._loco, "publish_velocity", fail_zero)
        result = card.dispatch("config", {"require_standing": False})
        assert result["state"] == "error" and not result["ok"]
        assert "confirm" in result["error"] and "zero failed" in result["error"]
        assert card.dispatch("config", {"dry_run": True})["dry_run"]
        assert card.dispatch("stop", {})["state"] == "error"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert len(card._loco.published) == 2 and card._loco.published[-1] == (0, 0, 0)


def test_bumi_expiry_during_sdk_call_brakes_before_reporting(navi_stream, monkeypatch):
    card, clock = navi_stream
    publish = card._loco.publish_velocity

    def late_return(*values):
        publish(*values)
        if any(values):
            clock[0] += 200

    monkeypatch.setattr(card._loco, "publish_velocity", late_return)
    outcome = _deliver(card, [.1, 0, 0, 0, 0, 0])
    assert outcome["verdict"] == "DROPPED"
    assert len(card._loco.published) == 2 and card._loco.published[-1] == (0, 0, 0)
    assert card._info()["applied"] == 0 and card._info()["published"] == 2
    assert card._info()["state"] == "ready" and not card._info()["output_fault"]


def test_bumi_expired_waiter_does_not_start_another_read(navi_stream, monkeypatch):
    card, clock = navi_stream
    reading, release, sent = _delay_mode_reader(card, monkeypatch)
    ended = threading.Event()
    record = card._record_outcome

    def observed(outcome, command):
        record(outcome, command)
        ended.set()

    monkeypatch.setattr(card, "_record_outcome", observed)
    try:
        _deliver(card, [.1, 0, 0, 0, 0, 0])
        assert reading.wait(1)
        _deliver(card, [.2, 0, 0, 0, 0, 0], 2, ttl_ms=20)
        assert card._info()["state"] == "ready" and "工作模式" in card._info()["message"]
        clock[0] += 20
        release.set()
        assert ended.wait(1) and not sent.is_set()
        info = card._info()
        assert info["last"]["verdict"] == "DROPPED" and info["last"]["seq"] == 2
        assert info["state"] == "ready" and info["activity"]["event"] == "command_dropped"
        assert info["last"]["reason"] == info["message"] and "expired" in info["message"]
        assert card._high_ctrl.mode_reads == 1 and info["applied"] == 0
    finally:
        release.set()
        card.stop()

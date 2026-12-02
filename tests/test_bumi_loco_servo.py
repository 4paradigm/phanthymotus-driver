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

    def publish_velocity(self, x, y, z, *, workmode=None):
        self.published.append((round(x, 6), round(y, 6), round(z, 6)))


def _card(high_ctrl=None, loco=None, **config):
    config.setdefault("dry_run", False)
    return loco_servo.LocoServoPlugin(
        config, "bumi", executor=None,
        high_ctrl=high_ctrl if high_ctrl is not None else FakeHighCtrl(),
        loco_plugin=loco)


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


@pytest.mark.parametrize("mode, command", [(2, "DEFAULT"), (3, "RUN")])
def test_standalone_servo_velocity_and_zero_follow_observed_mode(monkeypatch, mode, command):
    controller = FakeHighCtrl(mode=mode)
    sent = []
    controller.publish_cmd = lambda *args: sent.append(args)
    monkeypatch.setitem(sys.modules, "highcontrol_py", SimpleNamespace(
        ControlCmd=SimpleNamespace(DEFAULT="DEFAULT", RUN="RUN")))
    card = _card(high_ctrl=controller)

    card._publish(0.9, 0, 0.4)
    card._publish_zero()
    assert sent == [(0.9, 0, 0.4, command, 0), (0, 0, 0, command, 0)]

    # Zero refresh must follow an external stop, even if feedback then fails.
    controller.mode = 30
    card._publish_zero()
    assert sent[-1] == (0, 0, 0, "DEFAULT", 0)
    controller._raises = True
    card._publish_zero()
    assert sent[-1] == (0, 0, 0, "DEFAULT", 0)
    assert card._sdk_errors == 0


@pytest.mark.parametrize("velocity", [0.4995, -0.4995])
def test_whole_body_explicit_zero_stops_each_axis_without_slew_residue(velocity):
    high_ctrl, loco = FakeHighCtrl(mode=3), FakeLoco()
    profile = {**loco_servo.DEFAULTS, "full_scale_vx_mps": 0.5,
               "min_vx_mps": 0.45, "full_scale_wz_rads": 1.24}
    card = _card(high_ctrl=high_ctrl, loco=loco, whole_body_calibration=profile)
    loco._walking_mode = SimpleNamespace(
        cancellation_epoch=lambda: 0,
        dispatch=lambda action, args, **_kwargs: {"state": "completed", "mode_verified": True})
    assert card.dispatch("walking_mode", {"walking_model": "whole_body"})["state"] == "completed"
    assert card._descriptor.zero_immediate is True
    sink = _sink(card)
    assert card._submit(sink, _command([velocity, 0, 0, 0, 0, 0.8], seq=1)).applied

    # Stop forward travel while preserving the requested turn, then stop all
    # axes. Neither zero may become a residual nonzero velocity at the SDK.
    outcome = card._submit(sink, _command([0, 0, 0, 0, 0, 0.8], seq=2))
    assert outcome.values[0] == 0 and outcome.values[5] == 0.8
    assert loco.published[-1][0] == 0
    assert card._submit(sink, _command([0]*6, seq=3)).applied
    assert loco.published[-1] == (0, 0, 0)

    # Nonzero acceleration remains limited; switching back restores the
    # existing lower-body descriptor instead of retaining whole-body options.
    outcome = card._submit(sink, _command([velocity, 0, 0, 0, 0, 0], seq=4))
    assert abs(outcome.values[0]) == pytest.approx(0.45)
    high_ctrl.mode = 2
    assert card.dispatch("walking_mode", {"walking_model": "lower_body"})["state"] == "completed"
    assert card._descriptor.zero_immediate is False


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


@pytest.mark.parametrize("model, full_scale, metric_vx, normalised_vx", [
    ("whole_body", 0.5, 0.45, 0.9),
    ("lower_body", 0.55, 0.25, 0.25 / 0.55),
])
def test_canvas_stop_stream_allows_mode_change_and_restart_with_new_calibration(
        monkeypatch, model, full_scale, metric_vx, normalised_vx):
    high_ctrl, loco = FakeHighCtrl(), FakeLoco()
    profile = {**loco_servo.DEFAULTS, "full_scale_vx_mps": 0.5,
               "min_vx_mps": 0.45, "full_scale_wz_rads": 1.24,
               "min_wz_rads": 0.5, "min_wz_moving_rads": 0.38}
    card = _card(high_ctrl=high_ctrl, loco=loco, whole_body_calibration=profile)

    def switch(_action, args, **_kwargs):
        high_ctrl.mode = 3 if args["walking_model"] == "whole_body" else 2
        return {"state": "completed", "mode_verified": True}

    loco._walking_mode = SimpleNamespace(dispatch=switch, cancellation_epoch=lambda: 0)
    card._executor = object()
    opened, destroyed = [], []

    def open_node(_topic):
        node = object()
        opened.append(node)
        return node

    monkeypatch.setattr(card, "_open", open_node)
    monkeypatch.setattr(card, "_destroy_node", destroyed.append)
    previous = "lower_body" if model == "whole_body" else "whole_body"
    try:
        card.dispatch("walking_mode", {"walking_model": previous})
        assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "running"
        old_sink, old_thread = card._sink, card._repeat_thread
        card._on_message(SimpleNamespace(data=json.dumps(
            _command([card._calibration["min_vx_mps"], 0, 0, 0, 0, 0]))))
        assert any(command[0] > 0 for command in loco.published)

        assert card.dispatch("stop_stream", {}) == {"state": "idle"}
        assert not old_thread.is_alive()
        assert card._sink is None and card._sub_node is None
        assert destroyed == [opened[0]]
        assert loco.published[-1] == (0, 0, 0)

        stopped_count = len(loco.published)
        card._on_message(SimpleNamespace(data=json.dumps(
            _command([metric_vx, 0, 0, 0, 0, 0], seq=2))))
        assert card.dispatch("resume", {})["state"] == "idle"
        assert len(loco.published) == stopped_count

        assert card.dispatch("walking_mode", {"walking_model": model})["state"] == "completed"
        info = card.dispatch("info", {})
        descriptor = info["control_interface"]
        assert info["walking_model"] == model
        assert info["calibration"]["full_scale_vx_mps"] == full_scale
        assert descriptor["calibration"]["profiles"][model]["full_scale_vx_mps"] == full_scale
        assert card._sink is None  # switching never resumes the old stream

        restarted = card.dispatch("start", {"input_topic": "/nav/cmd"})
        assert restarted["control_interface"] == descriptor
        assert card._sink is not old_sink and card._sink.descriptor is card._descriptor
        card._on_message(SimpleNamespace(data=json.dumps(
            _command([metric_vx, 0, 0, 0, 0, 0]))))
        assert card._info()["applied"] == 1
        assert loco.published[-1][0] == pytest.approx(normalised_vx, abs=1e-6)
    finally:
        card.dispatch("stop", {})
    assert destroyed == opened


def test_canvas_stop_stream_cancels_inflight_mode_change():
    high_ctrl, loco = FakeHighCtrl(), FakeLoco()
    card = _card(high_ctrl=high_ctrl, loco=loco,
                 whole_body_calibration=loco_servo.DEFAULTS)
    entered, cancelled = threading.Event(), threading.Event()

    def switch(_action, _args, **_kwargs):
        entered.set()
        assert cancelled.wait(2)
        return {"state": "error", "code": "cancelled", "mode_verified": False}

    loco._walking_mode = SimpleNamespace(dispatch=switch, cancellation_epoch=lambda: 0)
    loco._stop_move = cancelled.set
    results = []
    worker = threading.Thread(target=lambda: results.append(
        card.dispatch("walking_mode", {"walking_model": "whole_body"})))
    worker.start()
    try:
        assert entered.wait(2)
        assert card.dispatch("stop_stream", {}) == {"state": "idle"}
    finally:
        cancelled.set()
        worker.join(2)
    assert not worker.is_alive()
    assert results[0]["code"] == "cancelled"
    assert card._info()["walking_model"] == "lower_body"
    assert card._info()["state"] == "idle"


def _streaming_gait_card(monkeypatch):
    profile = {**loco_servo.DEFAULTS, "full_scale_vx_mps": 0.5,
               "min_vx_mps": 0.45, "full_scale_wz_rads": 1.24,
               "min_wz_rads": 0.5, "min_wz_moving_rads": 0.38}
    controller, loco = FakeHighCtrl(), FakeLoco()
    card = _card(high_ctrl=controller, loco=loco, whole_body_calibration=profile)
    opened, destroyed = [], []

    def switch(_action, args, **_kwargs):
        controller.mode = 3 if args["walking_model"] == "whole_body" else 2
        return {"state": "completed", "mode_verified": True}

    def open_node(_topic):
        node = object()
        opened.append(node)
        return node

    loco._walking_mode = SimpleNamespace(dispatch=switch, cancellation_epoch=lambda: 0)
    card._executor = object()
    monkeypatch.setattr(card, "_open", open_node)
    monkeypatch.setattr(card, "_destroy_node", destroyed.append)
    assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "running"
    return card, loco, opened, destroyed


@pytest.mark.parametrize("mode, model, full_scale", [
    (2, "lower_body", 0.55), (3, "whole_body", 0.5),
])
def test_start_restores_observed_gait_without_switching_robot(monkeypatch, mode, model, full_scale):
    card, loco, _, _ = _streaming_gait_card(monkeypatch)
    previous = "whole_body" if model == "lower_body" else "lower_body"
    card.dispatch("pause", {})
    assert card.dispatch("walking_mode", {"walking_model": previous})["state"] == "completed"
    card.dispatch("stop_stream", {})
    cached_interface = card._interface()
    card._high_ctrl.mode = mode
    loco._walking_mode.dispatch = lambda *_: pytest.fail("restoring calibration must not switch modes")
    # Isolate startup selection from the existing zero-repeat publisher.
    monkeypatch.setattr(card, "_start_repeat", lambda: None)
    loco.published.clear()
    try:
        assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "running"
        info = card.dispatch("info", {})
        assert info["walking_model"] == model
        assert info["calibration"]["full_scale_vx_mps"] == full_scale
        assert info["control_interface"] == cached_interface
        assert card._sink.descriptor is card._descriptor
        assert card._descriptor.zero_immediate is (mode == 3)
        assert card._target == (0, 0, 0) and loco.published == []
        for seq in (1, 2):
            card._on_message(SimpleNamespace(data=json.dumps(
                _command([0.45, 0, 0, 0, 0, 0], seq=seq))))
        assert card._last_command["verdict"] == "APPLIED"
        assert card._target[0] == pytest.approx(0.45 / full_scale)
        # External changes during streaming must still fail the per-frame gate.
        card._high_ctrl.mode = 2 if mode == 3 else 3
        card._on_message(SimpleNamespace(data=json.dumps(
            _command([0.45, 0, 0, 0, 0, 0], seq=3))))
        assert card._last_command["verdict"] == "REJECTED"
        assert card._walking_model == model and card._target == (0, 0, 0)
    finally:
        card.dispatch("stop", {})


@pytest.mark.parametrize("mode, unreadable", [(0, False), (26, False), (30, False), (2, True)])
def test_start_does_not_authorize_motion_with_invalid_or_missing_feedback(monkeypatch, mode, unreadable):
    card, loco, _, _ = _streaming_gait_card(monkeypatch)
    card.dispatch("stop_stream", {})
    card._high_ctrl.mode = mode
    card._high_ctrl._raises = unreadable
    loco._walking_mode.dispatch = lambda *_: pytest.fail("startup must only read feedback")
    monkeypatch.setattr(card, "_start_repeat", lambda: None)
    loco.published.clear()
    try:
        assert card.dispatch("start", {"input_topic": "/nav/cmd"})["state"] == "running"
        assert loco.published == []
        card._on_message(SimpleNamespace(data=json.dumps(_command([0.45, 0, 0, 0, 0, 0]))))
        assert card._last_command["verdict"] == "REJECTED"
        assert card._target == (0, 0, 0)
        assert all(command == (0, 0, 0) for command in loco.published)
    finally:
        card.dispatch("stop", {})


def test_shared_interface_has_usable_bounds_and_keeps_real_gait_calibrations(monkeypatch):
    card, loco, _, _ = _streaming_gait_card(monkeypatch)
    try:
        descriptor = card._interface()
        parse_descriptor(descriptor)
        limits = descriptor["limits"]
        assert limits["upper"][0] == 0.5 and limits["min_magnitude"][0] == 0.45
        assert limits["upper"][5] == 0.83 and limits["min_magnitude"][5] == 0.5
        assert limits["min_magnitude_moving"][5] == 0.38
        profiles = descriptor["calibration"]["profiles"]
        assert profiles["lower_body"]["full_scale_vx_mps"] == 0.55
        assert profiles["whole_body"]["full_scale_vx_mps"] == 0.5
        assert descriptor["footprint"]["source"] == "estimate"
        assert "updates_topic" not in descriptor
        assert "revision" not in descriptor
        # A frame beyond the common ceiling is refused even in lower-body mode.
        card._on_message(SimpleNamespace(data=json.dumps(_command([0.51, 0, 0, 0, 0, 0]))))
        assert card._last_command["verdict"] == "REJECTED"
        assert not any(any(value for value in command) for command in loco.published)
    finally:
        card.dispatch("stop", {})


def test_pause_switch_resume_works_with_one_cached_legacy_interface(monkeypatch):
    card, loco, opened, destroyed = _streaming_gait_card(monkeypatch)
    thread = card._repeat_thread
    # An old navi reads the interface only once and never echoes a revision.
    cached = json.loads(json.dumps(card._interface()))
    clock = [time.time()]
    monkeypatch.setattr(time, "time", lambda: clock[0])
    try:
        for seq, model, scale in ((10, "whole_body", 0.5), (20, "lower_body", 0.55)):
            assert card.dispatch("pause", {})["state"] == "paused"
            old_command = _command([0.45, 0, 0, 0, 0, 0], seq=seq)
            clock[0] += 0.01
            assert card.dispatch("walking_mode", {"walking_model": model})["state"] == "completed"
            assert card._info()["state"] == "paused"
            assert card._interface() == cached
            assert len(opened) == 1 and destroyed == []
            assert card._sub_node is opened[0] and card._repeat_thread is thread
            assert card._target == (0, 0, 0)
            assert card.dispatch("resume", {})["state"] == "running"
            card._on_message(SimpleNamespace(data=json.dumps(old_command)))
            assert card._last_command["verdict"] == "REJECTED"
            assert "predates" in card._last_command["reason"]
            assert card._target == (0, 0, 0)
            # Keep the same SI command and producer session; allow the original
            # gait-specific acceleration limiter to reach it in two frames.
            for offset in (1, 2):
                card._on_message(SimpleNamespace(data=json.dumps(
                    _command([0.45, 0, 0, 0, 0, 0], seq=seq + offset))))
                expected = "CLAMPED" if model == "lower_body" and offset == 1 else "APPLIED"
                assert card._last_command["verdict"] == expected
                if expected == "CLAMPED":
                    assert card._target[0] == pytest.approx(0.25 / scale)
            assert card._target[0] == pytest.approx(0.45 / scale)
            assert loco.published[-1][0] == pytest.approx(0.45 / scale, abs=1e-6)
            assert card._info()["walking_model"] == model
            assert card._info()["calibration"]["full_scale_vx_mps"] == scale
            assert card._descriptor.max_delta_per_step[0] <= cached["limits"]["max_delta_per_step"][0]
    finally:
        card.dispatch("stop", {})
    assert destroyed == opened and not thread.is_alive()


def test_disjoint_gait_velocity_ranges_are_rejected():
    with pytest.raises(loco_servo.CalibrationError, match="shared.*vx"):
        _card(full_scale_vx_mps=0.3, whole_body_calibration={
            **loco_servo.DEFAULTS, "full_scale_vx_mps": 0.5, "min_vx_mps": 0.45})


def test_stream_must_be_paused_before_changing_gait(monkeypatch):
    card, loco, _, _ = _streaming_gait_card(monkeypatch)
    loco._walking_mode.dispatch = lambda *_: pytest.fail("must pause before switching")
    try:
        result = card.dispatch("walking_mode", {"walking_model": "whole_body"})
        assert result["state"] == "error" and result["command_sent"] is False
        assert "pause" in result["error"]
    finally:
        card.dispatch("stop", {})


@pytest.mark.parametrize("cancel_action", ["pause", "stop", "stop_stream"])
def test_paused_mode_switch_blocks_resume_and_remains_cancellable(monkeypatch, cancel_action):
    card, loco, _, _ = _streaming_gait_card(monkeypatch)
    entered, cancelled = threading.Event(), threading.Event()
    original_sink = card._sink

    def switch(_action, _args, **_kwargs):
        entered.set()
        assert cancelled.wait(2)
        return {"state": "error", "code": "cancelled"}

    loco._walking_mode.dispatch = switch
    loco._stop_move = cancelled.set
    card.dispatch("pause", {})
    results = []
    worker = threading.Thread(target=lambda: results.append(
        card.dispatch("walking_mode", {"walking_model": "whole_body"})))
    worker.start()
    try:
        assert entered.wait(2)
        assert card.dispatch("resume", {})["state"] == "paused"
        card.dispatch(cancel_action, {})
        worker.join(2)
        assert not worker.is_alive() and results[0]["code"] == "cancelled"
        assert card._walking_model == "lower_body" and card._target == (0, 0, 0)
        if cancel_action == "pause":
            assert card._running and card._paused and card._sink is original_sink
        else:
            assert not card._running and card._sink is None
    finally:
        cancelled.set()
        worker.join(2)
        card.dispatch("stop", {})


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


@pytest.mark.parametrize("initial_mode, observed_mode", [
    (2, 3), (3, 2), (2, 26), (3, 30), (2, None),
])
def test_repeat_rechecks_gait_without_a_new_command(monkeypatch, initial_mode, observed_mode):
    controller, loco = FakeHighCtrl(mode=initial_mode), FakeLoco()
    card = _card(high_ctrl=controller, loco=loco,
                 whole_body_calibration={**loco_servo.DEFAULTS,
                                         "full_scale_vx_mps": 0.5, "min_vx_mps": 0.45})
    card._select_walking_model("whole_body" if initial_mode == 3 else "lower_body")
    card._running = True
    card._sink = _sink(card)
    card._on_message(SimpleNamespace(data=json.dumps(_command([0.45, 0, 0, 0, 0, 0]))))
    assert card._target[0] > 0
    before = len(loco.published)

    controller.mode = observed_mode
    controller._raises = observed_mode is None
    # Run one actual repeat iteration, without timing or another input frame.
    monkeypatch.setattr(card._repeat_stop, "wait", lambda _period: card._repeat_stop.set())
    card._repeat_loop()

    assert loco.published[before:] and set(loco.published[before:]) == {(0, 0, 0)}
    assert card._target == (0, 0, 0)
    assert card._last_command["verdict"] == "REJECTED"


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
    card = _card(high_ctrl=FakeHighCtrl(mode=30))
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


@pytest.mark.parametrize("mode", [2, 3])
@pytest.mark.parametrize("problem", ["protection", "other_gait", "unreadable"])
def test_posture_rejection_does_not_claim_source_or_sequence(mode, problem):
    from common.control import ControlSink

    controller, loco = FakeHighCtrl(mode=mode), FakeLoco()
    card = _card(high_ctrl=controller, loco=loco,
                 whole_body_calibration={**loco_servo.DEFAULTS,
                                         "full_scale_vx_mps": 0.5, "min_vx_mps": 0.45})
    card._select_walking_model("whole_body" if mode == 3 else "lower_body")
    wall = int(time.time() * 1000)
    sink = ControlSink(card._descriptor, card._apply,
                       clock=lambda: 1, wall_clock=lambda: wall)

    def submit(source, priority, seq):
        frame = _command([0.45, 0, 0, 0, 0, 0], seq=seq, stamp_ms=wall)
        frame.update(source=source, priority=priority)
        return card._submit(sink, frame)

    assert submit("backup", 10, 1).applied
    controller.mode = 26 if problem == "protection" else 5 - mode
    controller._raises = problem == "unreadable"
    assert submit("primary", 100, 42).verdict is Verdict.REJECTED
    assert card._target == (0, 0, 0) and loco.published[-1] == (0, 0, 0)

    controller.mode, controller._raises = mode, False
    # Neither the active backup lease nor the refused source's sequence changes.
    assert submit("backup", 10, 2).applied
    assert submit("primary", 100, 42).applied
    assert sink.counters.get("applied") == 3
    assert controller.mode_reads == 4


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
    _stream_submit(card, _command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], seq=2), sink)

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
    card = _card(loco=FakeLoco(moving=True))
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
    card = _card(loco=FakeLoco())
    assert card.pause_for_explicit_command("x") is False
    card._running = True
    assert card.pause_for_explicit_command("x") is True
    assert card.pause_for_explicit_command("x") is False   # already paused


# ── the operator's switches, settable at runtime ─────────────────────────────

def test_the_three_toggles_are_declared_in_the_config_schema():
    schema = _card().get_tool()["configSchema"]["properties"]
    assert set(schema) == {"dry_run", "rotate_only", "require_standing", "confirm"}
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

    result = card.dispatch("config", {"require_standing": False, "confirm": 1})
    assert result["ok"] is False
    assert card._require_standing is True

    result = card.dispatch("config", {
        "dry_run": False, "require_standing": False, "confirm": True,
    })
    assert result["ok"] is True
    assert card._dry_run is False
    assert card._require_standing is False


def test_clearing_dry_run_hands_a_live_stream_to_the_motors():
    """The direction to be careful about, honoured deliberately: nothing else
    stands between this flag and the chassis once a stream is subscribed, so the
    operator's act is the authorisation."""
    loco = FakeLoco()
    card = _card(loco=loco, dry_run=True)
    card.dispatch("config", {"dry_run": False, "confirm": True})
    _sink(card).submit(_command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert len(loco.published) == 1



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
    card = _card(loco=loco)
    card._running = True
    assert card.pause_for_explicit_command("loco.move") is True
    assert card.set_explicit_velocity_owner(True) is True

    result = card.dispatch("resume", {})

    assert result["state"] == "paused"
    assert card._paused is True
    assert card._explicit_velocity_owner is True


@pytest.mark.parametrize("action", ["stop", "stop_stream"])
def test_stop_cancels_a_start_blocked_while_opening(action):
    """A late open must not create a publisher after stop reports idle."""
    class Executor:
        def remove_node(self, node):
            node.removed = True

    class Node:
        removed = False
        destroyed = False

        def destroy_node(self):
            self.destroyed = True

    card = _card(loco=FakeLoco())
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
    assert card.dispatch(action, {}) == {"state": "idle"}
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
    card = _card()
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
    assert "stop_stream" in schema["properties"]["action"]["enum"]
    params = schema["x-action-params"]
    assert set(params) == {"pause", "resume"}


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
        def publish_velocity(self, x, y, z, *, workmode=None):
            if x != 0 and not entered.is_set():
                entered.set()
                if not release.wait(timeout=2):
                    raise TimeoutError("repeat publish not released")
            super().publish_velocity(x, y, z, workmode=workmode)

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

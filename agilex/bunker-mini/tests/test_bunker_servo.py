import json
import math
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from bunker_servo import BunkerServo, build_descriptor
from can_runtime import BunkerCAN
from common.control import parse_descriptor
from device import BunkerMiniDevice
import protocol


class CAN:
    def __init__(self):
        self.targets = []
        self.stops = 0
        self.modes = 0
    def request_control_mode(self, *args):
        self.modes += 1
    def validate_target(self, vx, wz):
        return vx, wz
    def target_status(self):
        return {"last_tx_error": "", "cancel_reason": None}
    def set_target(self, vx, wz, lease_s, *, servo_deadline_ms):
        assert servo_deadline_ms > time.time() * 1000
        self.targets.append((vx, wz, lease_s))
    def stop_motion(self):
        self.stops += 1
        return {"state": "stopped"}


def device():
    removed = []
    d = SimpleNamespace(config={}, _motion_lock=threading.Lock(),
        _motion_enabled=True, _active_move_id=None, _active_move_stop=None, _relative_faulted=False,
        _direct_until=0.0, can=CAN(), bridge=SimpleNamespace(
            bind_control=lambda topic, callback: (topic, callback),
            unbind_control=removed.append))
    d.servo = BunkerServo(d)
    d._run_move = lambda *args: None
    for name in ("_reserve_move", "_commit_move", "_release_move"):
        setattr(d, name, getattr(BunkerMiniDevice, name).__get__(d))
    d.removed = removed
    return d


def command(values=None, **overrides):
    now = int(time.time() * 1000)
    payload = {"schema": "motus.control/1", "mode": "twist", "dof": 6,
        "source": "mcp__actucore__navi", "seq": 1, "stamp_ms": now, "obs_stamp_ms": now,
        "ttl_ms": 300, "values": values or [0.3, 0, 0, 0, 0, 0.2]}
    payload.update(overrides)
    return SimpleNamespace(data=json.dumps(payload))


def start(d):
    # Ordinary flows send their first command on a later clock tick.
    with patch("time.time", return_value=time.time() - .002):
        return d.servo.dispatch("start", {"input_topic": "/navi/control"})


def resume(d):
    with patch("time.time", return_value=time.time() - .002):
        return d.servo.dispatch("resume", {})


def test_descriptor_and_card_match_navi_si_twist():
    assert build_descriptor({})["groups"] == [
        {"name": "base", "offset": 0, "count": 6, "resource": "base"}]
    descriptor = parse_descriptor(build_descriptor({}))
    assert descriptor.upper == (1, 0, 0, 0, 0, math.radians(60))
    d = device()
    assert d.servo.get_tool()["topic_in"][0]["format"] == "control/velocity"
    assert d.servo.dispatch("info", {})["control_interface"]["mode"] == "twist"


def test_same_millisecond_queue_cannot_cross_start_or_resume():
    d = device()
    with patch("time.time", return_value=1_790_000_000.0):
        queued = command()
        d.servo.dispatch("start", {"input_topic": "/navi/control"})
        d.servo.on_command(queued)
        assert not d.can.targets
    with patch("time.time", return_value=1_790_000_000.002):
        d.servo.on_command(command(seq=2))
        assert len(d.can.targets) == 1
        d.servo.dispatch("pause", {})
        queued = command(seq=3)
        d.servo.dispatch("resume", {})
        d.servo.on_command(queued)
        assert len(d.can.targets) == 1
    with patch("time.time", return_value=1_790_000_000.004):
        d.servo.on_command(command(seq=4))
        assert len(d.can.targets) == 2


def test_start_consume_pause_resume_stop():
    d = device()
    assert start(d)["state"] == "running"
    d.servo.on_command(command())
    assert d.can.targets == [(0.1, 0.2, 0.3)]
    d.servo.dispatch("pause", {})
    d.servo.on_command(command(seq=2))
    assert len(d.can.targets) == 1
    resume(d)
    d.servo.on_command(command(seq=3))
    assert len(d.can.targets) == 2
    assert d.servo.dispatch("stop", {}) == {"state": "idle"}
    assert len(d.removed) == 1
    d.servo.on_command(command(seq=4))
    assert len(d.can.targets) == 2


@pytest.mark.parametrize("message", [command(stamp_ms=1), command(dof=3),
    command([0.3, 0.1, 0, 0, 0, 0]), command([1.01, 0, 0, 0, 0, 0]),
    command(obs_stamp_ms=1), command([float("nan"), 0, 0, 0, 0, 0])])
def test_invalid_stale_or_unsupported_commands_never_reach_can(message):
    d = device()
    start(d)
    d.servo.on_command(message)
    assert d.can.targets == []


def test_watchdog_stops_and_can_target_has_independent_lease():
    d = device()
    start(d)
    now = [1000]
    d.servo.sink._clock = lambda: now[0]
    d.servo.on_command(command())
    stops = d.can.stops
    now[0] = 1301
    d.servo.tick()
    assert d.can.stops == stops + 1
    assert d.can.targets[-1][2] == 0.3
    d.servo.on_command(command(seq=2))
    assert d.servo.dispatch("info", {})["last_activity"]["event"] == "resumed"
    assert d.can.targets[-1][:2] == (0.1, 0.2)


def test_duplicate_sequence_is_dropped_and_steps_are_limited():
    d = device()
    start(d)
    d.servo.on_command(command([0.1, 0, 0, 0, 0, 0.1]))
    d.servo.on_command(command([0.5, 0, 0, 0, 0, 0.8]))
    assert len(d.can.targets) == 1
    d.servo.on_command(command([0.5, 0, 0, 0, 0, 0.8], seq=2))
    assert d.can.targets[-1] == pytest.approx((0.2, 0.3, 0.3))


def test_dropped_frame_has_separate_diagnostics_without_changing_target_or_latching():
    d = device()
    start(d)
    d.servo.on_command(command())
    original = list(d.can.targets)
    d.servo.on_command(command())
    info = d.servo.dispatch("info", {})
    assert info["last_error"] == ""
    assert info["last_drop"] and len(info["last_drop"]) <= 160
    assert info["state"] == "running" and not info["stop_failed"]
    assert info["last_fault"] is None and d.can.targets == original
    d.servo.on_command(command(seq=2, schema="invalid"))
    assert d.servo.dispatch("info", {})["last_error"]
    d.servo.on_command(command(seq=2))
    assert len(d.can.targets) == 2
    assert not d.servo.dispatch("info", {})["last_error"]
    assert d.servo.dispatch("info", {})["last_drop"] == info["last_drop"]


def test_malformed_json_or_can_failure_pauses_and_stops():
    d = device()
    start(d)
    d.servo.on_command(SimpleNamespace(data="invalid JSON"))
    assert d.servo.paused
    resume(d)
    d.can.set_target = lambda *args, **kwargs: (_ for _ in ()).throw(RuntimeError("fault"))
    d.servo.on_command(command())
    assert d.servo.paused
    assert d.servo.last_error == "RuntimeError"
    assert d.servo.dispatch("info", {})["last_fault"] == {"type": "RuntimeError", "reason": None}


def test_long_rejected_schema_does_not_become_a_status_payload():
    d = device()
    start(d)
    d.servo.on_command(command(schema="bad-input" * 2000))
    info = d.servo.dispatch("info", {})
    assert 0 < len(info["last_error"]) <= 160
    assert "bad-input" not in json.dumps(info)
    assert not d.can.targets
    d.servo.on_command(command())
    assert d.can.targets and not d.servo.last_error


def test_target_expiry_reason_survives_the_brake_receipt():
    d = device()
    start(d)
    with patch.object(d.can, "set_target", side_effect=RuntimeError(
            "Navi frame expired before CAN target update")):
        d.servo.on_command(command())
    info = d.servo.dispatch("info", {})
    assert info["state"] == "paused"
    assert not info["stop_failed"]
    assert info["last_fault"]["reason"] == "Navi frame expired before CAN target update"
    assert info["last_fault"]["type"] == "RuntimeError"
    resume(d)
    assert d.servo.dispatch("info", {})["last_fault"] is None


def test_direct_move_pauses_servo_and_stream_cannot_replace_or_stop_direct_move():
    d = device()
    start(d)
    with patch("device.threading.Thread"):
        BunkerMiniDevice.dispatch(d, "move", {"vx": 0.1, "duration_s": 1})
    assert d.servo.paused
    stops = d.can.stops
    d.servo.on_command(command())
    d.servo.dispatch("pause", {})
    assert d.can.stops == stops
    assert d.can.targets == []
    with pytest.raises(RuntimeError, match="base_drive"):
        d.servo.dispatch("resume", {})
    d.servo.dispatch("stop", {})
    assert d.can.stops == stops


def test_disabled_motion_and_missing_topic_have_no_can_side_effects():
    d = device()
    with pytest.raises(ValueError):
        d.servo.dispatch("start", {})
    assert d.can.modes == 0
    d._motion_enabled = False
    with pytest.raises(RuntimeError):
        start(d)
    assert d.can.modes == 0


def test_binding_failure_never_requests_can_mode_and_can_failure_unbinds():
    d = device()
    with patch.object(d.bridge, "bind_control", side_effect=ValueError("invalid topic")):
        with pytest.raises(ValueError):
            start(d)
    assert d.can.modes == 0
    with patch.object(d.can, "validate_target", side_effect=RuntimeError("stale state")) as validate:
        with pytest.raises(RuntimeError, match="stale state"):
            start(d)
        validate.assert_called_once_with(0., 0.)
    assert d.can.modes == 0
    assert len(d.removed) == 1
    assert not d.servo.running


@pytest.mark.parametrize("inputs", [
    {"input_topic": "/a", "input_topics": ["/a", "/b"]},
    {"input_topic": "/a", "input_topics": ["/b"]},
    {"input_topics": "/a"}, {"input_topics": [" "]}, {"input_topics": []},
    {"input_topic": "/actucore/navi/head_cmd"}, {"input_topics": ["/navi/HEAD_CMD"]},
])
def test_core_ambiguous_wires_are_rejected_before_subscription_or_can(inputs):
    d = device()
    with patch.object(d.bridge, "bind_control") as bind, pytest.raises(ValueError):
        d.servo.dispatch("start", inputs)
    bind.assert_not_called()
    assert d.can.modes == d.can.stops == 0


def test_one_wire_legacy_mount_explicit_disable_and_faulted_relative_move():
    from test_device import _bare_device

    d = _bare_device()
    assert "bunker_servo" in {t["name"] for t in d.get_tools()}
    d.config["bunker_servo_enabled"] = False
    d.servo = BunkerServo(d)
    assert "bunker_servo" not in {t["name"] for t in d.get_tools()}
    with pytest.raises(RuntimeError, match="disabled"):
        d.dispatch("start", {"_tool_name": "bunker_servo", "input_topic": "/navi"})
    d.config["bunker_servo_enabled"] = "false"
    with pytest.raises(ValueError):
        BunkerServo(d)
    d = device()
    d._relative_faulted = True
    with pytest.raises(RuntimeError, match="unconfirmed"):
        start(d)
    assert not d.can.modes
    d._relative_faulted = False
    assert d.servo.dispatch("start", {"input_topics": ["/navi"]})["input_topic"] == "/navi"


def test_resume_rejects_duplicate_sequence_until_explicit_reconnect():
    d = device()
    start(d)
    d.servo.on_command(command(seq=8))
    d.servo.dispatch("pause", {})
    resume(d)
    d.servo.on_command(command(seq=8))
    d.servo.on_command(command(seq=1))
    assert len(d.can.targets) == 1
    d.servo.on_command(command(seq=9))
    assert d.can.targets[-1][0] == pytest.approx(.1)
    assert len(d.can.targets) == 2
    d.servo.dispatch("stop", {})
    start(d)
    d.servo.on_command(command(seq=1))
    assert len(d.can.targets) == 3


def test_old_subscription_and_pre_resume_commands_cannot_drive():
    d = device()
    start(d)
    old = d.servo.subscription[1]
    d.servo.dispatch("stop", {})
    start(d)
    old(command())
    d.servo.dispatch("pause", {})
    stamp = int(time.time() * 1000) - 10
    resume(d)
    callback = d.servo.subscription[1]
    callback(command(stamp_ms=stamp))
    assert d.can.targets == []
    callback(command(seq=2))
    callback(command(seq=3, source="other", priority=-1))
    callback(command(seq=4, stamp_ms=stamp + 5000))
    callback(command(seq=5, obs_stamp_ms=stamp + 5000))
    callback(command([1.1, 0, 0, 0, 0, 0], seq=6))
    assert len(d.can.targets) == 1


@pytest.mark.parametrize("invalid", [
    {"frame": "map"}, {"source": "mcp__actucore__navi_head"}, {"gripper": .1},
    {"frame_id": "map"}, {"control_interface": {"frame_id": "odom"}},
    {"control_interface": {"frame": "map"}}, {"units": {"angular": "deg/s"}},
    {"control_interface": {"units": {"linear": "mm/s", "angular": "rad/s"}}},
])
def test_reject_incompatible_chassis_metadata(invalid):
    d = device()
    start(d)
    d.servo.on_command(command(**invalid))
    assert d.can.targets == []
    d.servo.on_command(command(source="mcp__actucore__navi", seq=2, control_interface=d.servo.descriptor))
    assert d.can.targets == [(0.1, 0.2, 0.3)]
    assert d.servo.dispatch("info", {})["topic_in"] == [
        {"format": "control/velocity", "topic": "/navi/control"}]


@pytest.mark.parametrize("echo", [False, True])
@pytest.mark.parametrize("conflict", [
    {"format": "control/head_velocity"}, {"resource": "head"},
    {"groups": [{"resource": "base"}, {"resource": "head"}]},
    {"groups": [{"resource": "base", "format": "control/head_velocity"}]},
    {"groups": ["head"]}, {"groups": None},
])
def test_primary_port_head_yaw_is_not_a_chassis_command(echo, conflict):
    d = device()
    start(d)
    yaw = [0., 0., 0., 0., 0., .2]
    base = {"format": "control/velocity", "resource": "base"}
    frame = dict(base, control_interface=dict(base))
    (frame["control_interface"] if echo else frame).update(conflict)
    d.servo.on_command(command(yaw, **frame))
    assert d.can.targets == []
    assert d.servo.last_error == "IncompatibleNaviFrame"
    d.servo.on_command(command(yaw, **base, control_interface=d.servo.descriptor))
    assert len(d.can.targets) == 1
    assert d.can.targets[-1][1] > 0


@pytest.mark.parametrize("bad", [{"mode": "position"}, {"dof": 2}])
def test_sink_counts_top_level_contract_errors(bad):
    d = device()
    start(d)
    d.servo.on_command(command(**bad))
    info = d.servo.dispatch("info", {})
    assert not d.can.targets and info["sink"]["counters"] == {"rejected": 1}
    assert next(iter(bad)) in info["last_error"]
    # ControlSink only validates the outer fields. Preserve the card's
    # independent check of the optional descriptor echoed by the publisher.
    d.servo.on_command(command(control_interface=bad))
    info = d.servo.dispatch("info", {})
    assert not d.can.targets and info["last_error"] == "IncompatibleNaviFrame"
    assert info["sink"]["counters"] == {"rejected": 1}
    d.servo.on_command(command(control_interface=d.servo.descriptor))
    assert len(d.can.targets) == 1 and d.servo.last_error == ""


def test_missing_observation_time_never_borrows_the_command_time():
    d = device()
    start(d)
    msg = command()
    payload = json.loads(msg.data)
    del payload["obs_stamp_ms"]
    msg.data = json.dumps(payload)
    d.servo.on_command(msg)
    assert d.can.targets == []
    d.servo.on_command(command(seq=2))
    assert len(d.can.targets) == 1


@pytest.mark.parametrize("relative", [False, True])
@pytest.mark.parametrize("failure", ["pause", "handoff"])
def test_failed_servo_zero_blocks_both_moves_before_worker_and_stays_latched(relative, failure):
    from test_loco_relative_move import make_device, move
    d = make_device(can=bus_device().can)
    start(d)
    d.servo.on_command(command())
    d.can._transmit_tick()
    assert bytes(d.can._bus.sent[0][0].data) != bytes(8)

    def request():
        if relative:
            return move(d, x=.1)
        return d.dispatch("move", {"vx":.1, "duration_s":.1})

    with patch.object(d.can._bus, "send", side_effect=OSError), \
            patch.object(d.can, "request_control_mode", wraps=d.can.request_control_mode) as mode, \
            patch("device.threading.Thread") as worker:
        if failure == "pause":
            with pytest.raises(RuntimeError, match="transmission failed"):
                d.servo.dispatch("pause", {})
            assert "error" in request()
            mode.assert_not_called()
        else:
            with pytest.raises(RuntimeError, match="transmission failed"):
                request()
            mode.assert_called_once()
        assert d.servo.dispatch("info", {})["stop_failed"]
        assert d._active_move_id is None and d._active_move_stop is None
        assert not d._response_events
        # A later successful unrelated TX must not silently clear the latch.
        d.can._last_tx_error = ""
        mode.reset_mock()
        assert "error" in request()
        mode.assert_not_called()
        worker.assert_not_called()
        d.dispatch("stop", {"_tool_name":"base_drive"})
        assert d.can._target is None and len(d.can._bus.sent) == 1


@pytest.mark.parametrize("bundled", [False, True])
def test_default_gate_accepts_only_the_actual_core_navi_source(bundled):
    from pathlib import Path
    import yaml

    d = device()
    if bundled:
        d.config.update(yaml.safe_load((Path(__file__).resolve().parents[1] / "config.yaml").read_text()))
    d.servo = BunkerServo(d)
    start(d)
    for unbound in ("navi", "mcp__actucore__navi_head", "other"):
        d.servo.on_command(command(source=unbound, priority=999))
        assert not d.can.targets
    assert d.servo.dispatch("info", {})["accepted_sources"] == ["mcp__actucore__navi"]
    d.servo.on_command(command(source="mcp__actucore__navi"))
    assert len(d.can.targets) == 1


def test_configured_competing_velocity_sources_are_arbitrated(capsys):
    d = device()
    d.config["bunker_servo_sources"] = ["navi", "pendant"]
    d.servo = BunkerServo(d)
    start(d)
    d.servo.on_command(command(source="navi"))
    d.servo.on_command(command(source="pendant", priority=10, values=[0.] * 6))
    assert d.can.targets[-1][:2] == (0, 0)
    for seq in (3, 4):
        d.servo.on_command(command(source="camera", seq=seq))
    assert len(d.can.targets) == 2
    assert capsys.readouterr().out.count("IncompatibleNaviFrame") == 1
    assert d.servo.dispatch("info", {})["accepted_sources"] == ["navi", "pendant"]


@pytest.mark.parametrize("sources", ["navi", [], [None], [" x "], ["navi_head"]])
def test_invalid_velocity_source_configuration(sources):
    d = device()
    d.config["bunker_servo_sources"] = sources
    with pytest.raises(ValueError, match="sources"):
        BunkerServo(d)


@pytest.mark.parametrize("action,state", [("pause", "paused"), ("stop", "idle")])
@pytest.mark.parametrize("sent", [False, True])
def test_stop_receipt_reflects_zero_transmission(action, state, sent):
    d = device()
    start(d)
    d.can.stop_motion = lambda: {"state": "stopped", "zero_command_required": sent,
                                 "zero_command_sent": sent}
    assert d.servo.dispatch(action, {}) == {
        "state": state, "zero_command_required": sent, "zero_command_sent": sent}


@pytest.mark.parametrize("relative", [True, False])
def test_cancel_precedes_pause_failure(relative):
    d = device()
    d._relative_worker = None
    d._active_move_stop = threading.Event()
    d._direct_until = time.monotonic() + 1
    with patch.object(d.servo, "pause_locked", side_effect=RuntimeError("pause failed")):
        with pytest.raises(RuntimeError, match="pause failed"):
            if relative:
                BunkerMiniDevice._stop_relative(d)
            else:
                BunkerMiniDevice.dispatch(d, "stop", {})
    assert d._active_move_stop.is_set()
    assert d._direct_until == 0


@pytest.mark.parametrize("lifecycle", [True, False])
@pytest.mark.parametrize("failure", ["stale", "tx"])
def test_active_move_failed_interruption_latches_even_without_servo(lifecycle, failure):
    d = bus_device()
    cancel, error = d._reserve_move("timed", "busy")
    assert error is None
    d.can.set_target(.2, 0., lease_s=1.)
    d.can._transmit_tick()
    joined = []
    d._relative_worker = SimpleNamespace(is_alive=lambda: not joined,
                                        join=lambda timeout: joined.append(timeout))
    if failure == "stale":
        d.can._system_state_at -= 10
    else:
        d.can._send_motion = lambda vx, wz: False
    with pytest.raises(RuntimeError, match="feedback stale|transmission failed"):
        BunkerMiniDevice._stop_relative(d, lifecycle=lifecycle)
    assert cancel.is_set() and d.servo.stop_failed
    assert bool(joined) == lifecycle
    d._release_move("timed")
    stop, reason = d._reserve_move("next", "busy")
    assert stop is None and "stop unconfirmed" in reason
    assert len(d.can._bus.sent) == 1


def test_relative_stop_reports_servo_zero_without_second_stop():
    d = bus_device()
    d._relative_worker = None
    start(d)
    d.servo.on_command(command())
    d.can._transmit_tick()
    with patch.object(d.can, "stop_motion", wraps=d.can.stop_motion) as stop:
        result = BunkerMiniDevice._stop_relative(d)
    assert result["zero_command_sent"] is True
    stop.assert_called_once()
    assert d.servo.paused


def test_stop_receipt_reports_current_failure_after_feedback_skip():
    d = device()
    start(d)
    d.can.stop_motion = lambda: {"zero_skipped": "feedback stale"}
    with pytest.raises(RuntimeError, match="feedback stale"):
        d.servo.dispatch("pause", {})
    assert d.servo.last_error == "StopSkipped: feedback stale"
    d.can.stop_motion = lambda: {"zero_command_required": True, "zero_command_sent": False}
    with pytest.raises(RuntimeError, match="transmission failed"):
        d.servo.dispatch("pause", {})
    assert d.servo.last_error == "StopFailed"
    assert d.servo.stop_failed


@pytest.mark.parametrize("again", ["stop", "pause"])
def test_idle_receipt_preserves_failed_stop_latch(again):
    d = bus_device()
    start(d)
    d.servo.on_command(command())
    d.can._transmit_tick()
    d.can._system_state_at -= 10
    with pytest.raises(RuntimeError, match="feedback stale"):
        d.servo.dispatch("stop", {})
    assert d.servo.dispatch(again, {}) == {
        "state": "idle", "stop_failed": True, "last_error": "StopSkipped: feedback stale"}
    with pytest.raises(RuntimeError, match="stop unconfirmed"):
        start(d)
    assert len(d.can._bus.sent) == 1


def test_skipped_stop_due_to_lost_feedback_has_a_distinct_reason_and_latches():
    d = bus_device()
    start(d)
    d.servo.on_command(command())
    d.can._transmit_tick()
    d.can._system_state_at -= 10
    with pytest.raises(RuntimeError, match="feedback stale"):
        d.servo.dispatch("pause", {})
    info = d.servo.dispatch("info", {})
    assert info["stop_failed"] and info["last_error"] == "StopSkipped: feedback stale"
    assert len(d.can._bus.sent) == 1


def bus_device():
    # Real BunkerCAN.start imports python-can before the first target. On a
    # cold volume importing it inside _transmit_tick can exceed the lease.
    import can  # noqa: F401
    from test_can_runtime import FakeBus
    d = device()
    d.can = BunkerCAN({}, "mock")
    d.can._system_state = {"vehicle_state": protocol.VEHICLE_NORMAL,
                           "control_mode": protocol.CONTROL_CAN, "error_flags": 0}
    d.can._system_state_at = time.monotonic()
    d.can._bus = FakeBus()
    return d


@pytest.mark.parametrize("vx,wz", [(0., 0.), (0., .6), (.4, 0.)])
def test_exact_axis_zero_reaches_encoded_can_and_other_axis_keeps_slew(vx, wz):
    d = bus_device()
    start(d)
    cb = d.servo.subscription[1]
    for i in range(1, 5):
        cb(command([i * .1, 0, 0, 0, 0, i * .2], seq=i))
        d.can._transmit_tick()
    assert bytes(d.can._bus.sent[-1][0].data) == protocol.encode_motion_command(.4, .8)
    cb(command([vx, 0, 0, 0, 0, .1 if wz else 0.], seq=5))
    d.can._transmit_tick()
    assert bytes(d.can._bus.sent[-1][0].data) == protocol.encode_motion_command(vx, wz)


@pytest.mark.parametrize("lost", ["stale", "control"])
def test_relative_worker_skipped_can_zero_survives_later_no_target_receipt(monkeypatch, lost):
    from test_loco_relative_move import SimCAN, make_device, move, run_to_end

    runtime = bus_device().can
    d = make_device(runtime)
    monkeypatch.setattr(runtime, "snapshot", SimCAN().snapshot)
    send = runtime.set_target

    def cancel_after_first_frame(vx, wz, lease_s):
        runtime._system_state_at = time.monotonic()
        send(vx, wz, lease_s=lease_s)
        if not (vx or wz):  # Controller settling before the first translation.
            return
        runtime._transmit_tick()
        if lost == "stale":
            runtime._system_state_at -= 10
        else:
            runtime._system_state["control_mode"] = protocol.CONTROL_RC
        d._active_move_stop.set()

    monkeypatch.setattr(runtime, "set_target", cancel_after_first_frame)
    with patch("device._acp_notify") as notify:
        started = move(d, x=.3)
        action_id, status, result = run_to_end(d, notify)
    assert action_id == started["action_id"] and status == "error"
    assert result["stop_failed"] and result["stop_confirmed_by_feedback"]
    assert result["stop_error"] == ("StopSkipped: feedback stale" if lost == "stale"
                                    else "StopSkipped: not in CAN mode")
    assert not runtime.target_status()["active"] and len(runtime._bus.sent) == 1
    assert bytes(runtime._bus.sent[0][0].data) != bytes(8)
    # A second explicit stop has no pending CAN target. It must not
    # erase the failed receipt or certify the original brake.
    again = d.dispatch("stop_move", {"_tool_name": "loco_relative_move"})
    assert not again["zero_command_sent"] and again["stop_failed"] and again["faulted"]
    assert again["stop_error"] == result["stop_error"]
    assert "stop unconfirmed" in move(d, x=.3)["error"]
    assert d.dispatch("info", {"_tool_name": "loco_relative_move"})["faulted"]
    assert len(runtime._bus.sent) == 1


def test_expiry_uses_remaining_observation_time_and_watchdog_rebases():
    d = bus_device()
    start(d)
    now = int(time.time() * 1000)
    d.servo.on_command(command(obs_stamp_ms=now - 420, ttl_ms=200))
    assert 0 < d.can._target_deadline - time.monotonic() <= .08
    d.can._transmit_tick()
    with patch.object(d.servo.sink, "_clock", return_value=d.servo.sink._clock() + 90):
        d.servo.tick()
    assert bytes(d.can._bus.sent[-1][0].data) == bytes(8)
    d.servo.on_command(command(seq=2))
    assert d.can._target == pytest.approx((.1, .2))


def test_wrong_control_mode_causes_no_mode_request_or_motion():
    d = bus_device()
    d.can._system_state["control_mode"] = protocol.CONTROL_RC
    with pytest.raises(RuntimeError, match="CAN"):
        start(d)
    assert not d.can._bus.sent
    assert len(d.removed) == 1


@pytest.mark.parametrize("action", ["start", "resume"])
@pytest.mark.parametrize("state, reason", [
    ({}, None),
    ({"vehicle_state": protocol.VEHICLE_ESTOP}, "急停"),
    ({"vehicle_state": protocol.VEHICLE_EXCEPTION}, "异常"),
    *[({"error_flags": bit}, "故障位") for bit in (0x01, 0x04, 0x10, 0x20, 0x80, 0xB5)],
    ({"control_mode": protocol.CONTROL_RC}, "CAN"),
    ({"control_mode": protocol.CONTROL_STANDBY}, "CAN"),
    (None, "stale"),
])
def test_servo_admission_validates_once_without_requesting_mode(action, state, reason):
    d = bus_device()
    if action == "resume":
        start(d)
        d.servo.dispatch("pause", {})
    previous = d.servo.subscription
    if state is None:
        d.can._system_state_at -= 10
    else:
        d.can._system_state.update(state)
    admit = start if action == "start" else resume
    with patch.object(d.can, "request_control_mode", wraps=d.can.request_control_mode) as mode, \
            patch.object(d.can, "validate_target", wraps=d.can.validate_target) as validate, \
            patch.object(d.can, "_fresh_system_state", wraps=d.can._fresh_system_state) as read:
        if reason:
            with pytest.raises(RuntimeError, match=reason):
                admit(d)
            assert d.servo.subscription is previous
            assert len(d.removed) == int(action == "start")
            assert not d.servo.running if action == "start" else d.servo.paused
        else:
            admit(d)
            assert d.servo.running and not d.servo.paused
        mode.assert_not_called()
        validate.assert_called_once_with(0., 0.)
        read.assert_called_once_with()
    assert d.can._target is None and not d.can._bus.sent


def test_explicit_mode_request_still_requires_stop_before_switch(monkeypatch):
    runtime = bus_device().can
    assert runtime.request_control_mode() == {"changed": False, "control_mode": protocol.CONTROL_CAN}
    assert not runtime._bus.sent
    runtime.set_target(.1, 0.)
    with patch.object(runtime, "_send_motion", return_value=False), \
            pytest.raises(RuntimeError, match="stop unconfirmed"):
        runtime.request_control_mode(protocol.CONTROL_STANDBY)
    assert not runtime._bus.sent

    runtime = bus_device().can
    runtime._system_state["control_mode"] = protocol.CONTROL_STANDBY
    send = runtime._bus.send

    def acknowledge(frame, timeout=None):
        send(frame, timeout=timeout)
        assert frame.arbitration_id == protocol.CONTROL_MODE_CONFIG_ID
        assert bytes(frame.data) == protocol.encode_control_mode(protocol.CONTROL_CAN)
        runtime._system_state["control_mode"] = protocol.CONTROL_CAN

    monkeypatch.setattr(runtime._bus, "send", acknowledge)
    assert runtime.request_control_mode(protocol.CONTROL_CAN) == {
        "changed": True, "control_mode": protocol.CONTROL_CAN}
    assert len(runtime._bus.sent) == 1


def test_can_safety_cancellation_latches_even_if_feedback_recovers():
    d = bus_device()
    start(d)
    d.servo.on_command(command())
    d.can._transmit_tick()
    d.can._system_state["vehicle_state"] = protocol.VEHICLE_ESTOP
    d.can._transmit_tick()
    d.can._system_state["vehicle_state"] = protocol.VEHICLE_NORMAL
    d.servo.on_command(command(seq=2))
    assert d.servo.paused and d.can._target is None
    assert bytes(d.can._bus.sent[-1][0].data) == bytes(8)


def test_failed_watchdog_zero_does_not_kill_telemetry_or_allow_resume():
    d = bus_device()
    start(d)
    d.servo.on_command(command())
    d.can._transmit_tick()
    with patch.object(d.can._bus, "send", side_effect=OSError), \
            patch.object(d.servo.sink, "_clock", return_value=d.servo.sink._clock() + 350):
        d.servo.tick()
    info = d.servo.dispatch("info", {})
    assert info["stop_failed"] and info["state"] == "paused"
    with pytest.raises(RuntimeError, match="unconfirmed"):
        d.servo.dispatch("resume", {})
    with pytest.raises(RuntimeError, match="transmission failed"):
        d.servo.dispatch("stop", {})
    assert len(d.removed) == 1
    with pytest.raises(RuntimeError, match="unconfirmed"):
        start(d)
    assert d.can._target is None

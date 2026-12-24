"""Default FR3 stream: real descriptor, ControlSink and lifecycle, offline endpoints."""

import json
import math
from types import SimpleNamespace

import pytest

import test_franka_servo as fixtures
from common.control import Verdict, parse_descriptor
from test_franka_servo import CARD, INPUT, IP, Q, target


hardware, ros = fixtures.hardware, fixtures.ros
SETTINGS = {
    "expected_hz": (15, 5, 100),
    "max_speed_rad_s": (.6, .05, 1.45),
    "max_obs_age_ms": (5000, 200, 15000),
    "watchdog_ms": (500, 100, 5000),
}


def command(h, seq=1, offset=0, closure=0, **fields):
    now = h.clock.wall_ms
    return dict(schema="motus.control/1", mode="joint_position", dof=8, source="vla",
                seq=seq, stamp_ms=now, obs_stamp_ms=now, ttl_ms=100,
                values=list(target(offset, closure))) | fields


@pytest.fixture
def stream(hardware):
    assert hardware.call("start", input_topics=[INPUT], confirm_motion=True)["state"] == "running"
    hardware.tick(10, arm={}, hand={})
    return hardware


def confirm_halt(h):
    h.arm.finish("cancelled")
    h.hand.finish("succeeded", stop_status="stopped")
    for _ in range(2):
        h.tick(67, arm={"robot_mode": 1}, hand={})


def test_default_descriptor_and_topics(stream):
    tool, = stream.plugin.get_tools()
    props = tool["configSchema"]["properties"]
    assert props["mode"]["default"] == "continuous"
    assert set(props["mode"]["enum"]) == {"continuous", "sync_chunk"}
    for name, expected in SETTINGS.items():
        assert tuple(props[name][k] for k in ("default", "minimum", "maximum")) == expected

    info = stream.call("info")
    assert (info["state"], info["paused"], info["mode"]) == ("running", False, "continuous")
    assert info["input"] == INPUT
    assert info["topic_in"] == [{"topic": INPUT, "format": "control/joint"}]
    state = f"/franka/{CARD}/state/joint"
    assert info["topic_out"] == [{"topic": state, "format": "state/joint"}]
    assert info["control_descriptor"] == info["control_interface"]
    d = parse_descriptor(info["control_interface"])
    assert d.mode == "joint_position" and d.dof == 8 and d.sync_chunk is None
    assert (d.max_hz, d.expected_hz, d.max_obs_age_ms, d.watchdog_ms) == (100, 15, 5000, 500)
    assert d.max_velocity == pytest.approx([.6] * 7 + [20])
    assert d.max_delta_per_step == pytest.approx([.25] * 7 + [1])
    assert set(stream.node.frames) == {state}
    assert stream.node.frames[state][-1]["values"] == [*Q, 0]
    assert not stream.arm.calls and not stream.hand.calls


@pytest.mark.parametrize("via", ["config", "start"])
def test_session_settings_drive_native_and_sink_and_freeze_until_stop(hardware, via):
    h = hardware
    options = dict(expected_hz=25, max_speed_rad_s=.4, max_obs_age_ms=800, watchdog_ms=300)
    if via == "config":
        assert h.call("config", **options)["state"] != "error"
    info = h.call("start", input_topics=[INPUT], confirm_motion=True, **(options if via == "start" else {}))
    d = parse_descriptor(info["control_interface"])
    assert (d.expected_hz, d.max_obs_age_ms, d.watchdog_ms) == (25, 800, 300)
    assert d.max_velocity == pytest.approx([.4] * 7 + [20])
    assert h.node.timers[0][0] == pytest.approx(1 / 25)
    assert h.call("config", max_speed_rad_s=.7)["state"] == "error"
    assert h.call("config", mode="sync_chunk")["state"] == "error"
    h.tick(10, arm={}, hand={})
    assert not h.submit(command(h, obs_stamp_ms=h.clock.wall_ms - 801)).applied
    assert not h.arm.calls
    assert h.submit(command(h, seq=2)).applied
    h.arm.finish("running")
    h.tick(40, arm={"robot_mode": 2}, hand={})
    result = h.submit(command(h, seq=3, offset=.2))
    assert result.verdict is Verdict.CLAMPED
    assert [kind for kind, *_ in h.arm.calls] == ["SERVO", "TARGET", "TARGET"]
    assert h.arm.calls[0][1][1:] == (.4, .3)
    assert h.arm.calls[-1][1][-1] == pytest.approx(target(.4 * .040)[:7])
    h.tick(299, arm={}, hand={})
    assert h.arm.calls[-1][0] == "TARGET"
    h.tick(1, arm={}, hand={})
    assert h.arm.calls[-1][0] == h.hand.calls[-1][0] == "STOP"
    assert not h.submit(command(h, seq=4)).applied
    confirm_halt(h)
    h.tick(67, arm={}, hand={})
    assert h.submit(command(h, seq=5)).applied
    assert [kind for kind, *_ in h.arm.calls[-2:]] == ["SERVO", "TARGET"]
    assert not h.ready and not h.receipts


@pytest.mark.parametrize("edge", [1, 2])
def test_configured_limits_are_inclusive(hardware, edge):
    options = {name: bounds[edge] for name, bounds in SETTINGS.items()}
    info = hardware.call("start", input_topic=INPUT, confirm_motion=True, **options)
    d = parse_descriptor(info["control_interface"])
    assert (d.expected_hz, d.max_velocity[0], d.max_obs_age_ms, d.watchdog_ms) == tuple(options.values())
    assert hardware.node.timers[0][0] <= min(1 / d.expected_hz, d.watchdog_ms / 1000)


def test_short_watchdog_requires_fresh_physical_feedback_before_starting(hardware):
    hardware.call("start", input_topic=INPUT, confirm_motion=True, watchdog_ms=100)
    hardware.tick(101, arm={})  # Only the Hand sample is stale.
    assert not hardware.submit(command(hardware)).applied
    assert not hardware.arm.calls and not hardware.hand.calls


@pytest.mark.parametrize("key,value", [
    (name, value) for name, (_, low, high) in SETTINGS.items()
    for value in ((.049, 1.451) if name == "max_speed_rad_s" else (low - 1, high + 1))
] + [("mode", "timed"), ("max_speed_rad_s", True), ("max_speed_rad_s", math.nan), ("expected_hz", math.inf)])
def test_invalid_settings_rejected_before_acquisition(hardware, key, value):
    assert hardware.call("config", **{key: value})["state"] == "error"
    assert hardware.call("start", input_topic=INPUT, confirm_motion=True, **{key: value})["state"] == "error"
    for manager in hardware.managers:
        manager.acquire.assert_not_called()


@pytest.mark.parametrize("field", ["stamp_ms", "obs_stamp_ms"])
@pytest.mark.parametrize("skew_ms, verdict", [(50, Verdict.APPLIED), (51, Verdict.REJECTED)])
def test_continuous_future_tolerance(stream, field, skew_ms, verdict):
    msg = command(stream, **{field: stream.clock.wall_ms + skew_ms})
    assert stream.submit(msg).verdict is verdict


def test_malformed_stale_or_sync_input_never_opens_continuous_stream(stream):
    msg = command(stream)
    now = stream.clock.wall_ms
    for fields in ({"execution_mode": "sync_chunk"}, {"stamp_ms": now - 101}, {"obs_stamp_ms": now - 5001},
                   {"obs_stamp_ms": None}, {"values": list(target(math.nan))}, {"values": [0] * 7}):
        assert not stream.submit(msg | fields).applied
    assert not stream.arm.calls and not stream.hand.calls
    receive = stream.node.subscriptions[INPUT]
    msg.update(execution_mode="continuous", obs_stamp_ms=now - 4000)
    receive(SimpleNamespace(data=json.dumps(msg)))
    receive(SimpleNamespace(data=json.dumps(msg)))
    assert [kind for kind, *_ in stream.arm.calls] == ["SERVO", "TARGET"]
    assert stream.arm.calls[0][1][1:] == (.6, .5)
    assert stream.arm.calls[-1][1][-1] == Q


def test_native_start_consuming_lease_never_dispatches_expired_goal(stream, monkeypatch):
    start = stream.arm.start_servo

    def slow_start(*args, **kwargs):
        command_id = start(*args, **kwargs)
        stream.clock.advance(100)
        return command_id

    monkeypatch.setattr(stream.arm, "start_servo", slow_start)
    assert not stream.submit(command(stream, closure=1)).applied
    assert [kind for kind, *_ in stream.arm.calls] == ["SERVO", "STOP"]
    assert [kind for kind, *_ in stream.hand.calls] == ["STOP"]
    assert stream.call("info")["paused"] and not stream.receipts


@pytest.mark.parametrize("period,closures", [(67, [0, 1, 0]), (50, [0, 1, 0]), (67, [.34, .35, .16, .15])])
def test_arm_slew_does_not_scale_hand_or_defeat_hysteresis(stream, period, closures):
    hand = stream.plugin._cards[CARD].run.continuous_hand
    for i, closure in enumerate(closures):
        if i:
            stream.tick(period, arm={"robot_mode": 2}, hand={})
        outcome = stream.submit(command(stream, seq=i + 1, offset=.2 if i else 0, closure=closure))
        assert outcome.applied and outcome.values[7] == closure
        if i == 0:
            stream.arm.finish("running")
        if i in (1, len(closures) - 1):
            hand._write.result(timeout=1)  # Native write completion is separate from motion success.
            stream.hand.finish()
            stream.hand.capture(width=.038 if i == 1 else .08, is_grasped=i == 1)
        else:
            assert hand._write is None  # In the deadband, keep the prior state.
    actions = [(kind, kwargs["width_m"]) for kind, _, kwargs in stream.hand.calls]
    assert actions == [("grasp", 0), ("set_position", .08)]
    assert [kind for kind, *_ in stream.arm.calls] == ["SERVO"] + ["TARGET"] * len(closures)


def test_queued_open_expires_before_watchdog_and_needs_fresh_intent(stream):
    hand = stream.plugin._cards[CARD].run.continuous_hand
    assert stream.submit(command(stream, closure=1)).applied
    hand._write.result(timeout=1)
    stream.arm_running()
    assert stream.submit(command(stream, seq=2, closure=0)).applied
    stream.hand.finish()
    stream.tick(170, arm={}, hand={"width": .038, "is_grasped": True})
    assert hand._write is None
    assert [kind for kind, *_ in stream.hand.calls] == ["grasp"]
    assert stream.submit(command(stream, seq=3, closure=0)).applied
    hand._write.result(timeout=1)
    assert [kind for kind, *_ in stream.hand.calls] == ["grasp", "set_position"]


@pytest.mark.parametrize("side,sign,closure", [("upper", 1, 1.15), ("lower", -1, -.15)])
def test_soft_limits_are_inclusive_and_warn_once_per_burst(stream, caplog, side, sign, closure):
    limit = stream.call("info")["control_interface"]["limits"][side][0]
    near = (limit - sign * .001, *Q[1:])
    for seq in (1, 2):
        stream.tick(67, arm={"q": near, "q_d": near}, hand={})
        msg = command(stream, seq=seq, values=[limit + sign * .12, *Q[1:], closure])
        result = stream.submit(msg)
        assert result.verdict is Verdict.CLAMPED and result.values[7] == (1 if sign == 1 else 0)
        assert stream.arm.calls[-1][1][-1] == (limit, *Q[1:])
        stream.arm.finish("running")
    assert len([record for record in caplog.records if record.levelname == "WARNING"]) == 1


@pytest.mark.parametrize("index,side,excess", [(0, "lower", -.1201), (0, "upper", .1201),
                                              (7, "lower", -.1501), (7, "upper", .1501)])
def test_reject_excess_before_slew_can_hide_it(stream, index, side, excess):
    msg = command(stream)
    msg["values"][index] = stream.call("info")["control_interface"]["limits"][side][index] + excess
    assert not stream.submit(msg).applied
    assert not stream.arm.calls and not stream.hand.calls


def test_pause_resume_restarts_from_measured_pose_and_stop_allows_mode_change(stream):
    assert stream.submit(command(stream, offset=1)).verdict is Verdict.CLAMPED
    assert stream.arm.calls[-1][1][-1] == pytest.approx(target(.25)[:7])
    stream.arm_running()
    stream.call("pause")
    assert stream.arm.calls[-1][0] == stream.hand.calls[-1][0] == "STOP"
    assert stream.call("resume")["state"] == "error"
    confirm_halt(stream)
    paused = stream.call("info")
    assert paused["state"] == "paused" and paused["paused"] is True and paused["input"] == INPUT
    assert paused["error"] is None
    before_resume = command(stream, seq=2)
    assert not stream.submit(before_resume).applied
    assert stream.call("resume")["state"] == "running"
    measured = target(.8)[:7]
    stream.tick(67, arm={"q": measured, "q_d": measured}, hand={})
    assert not stream.submit(before_resume).applied
    assert stream.submit(command(stream, seq=3, offset=.8)).applied
    assert stream.arm.calls[-1][1][-1] == measured
    assert [kind for kind, *_ in stream.arm.calls] == ["SERVO", "TARGET", "STOP", "SERVO", "TARGET"]
    assert stream.call("stop")["state"] == "stopping"
    confirm_halt(stream)
    idle = stream.call("info")
    assert idle["state"] == "idle" and idle["paused"] is False and not idle["input"]
    assert not stream.node.subscriptions and not stream.receipts
    assert stream.call("config", mode="sync_chunk")["state"] != "error"
    stream.call("start", input_topic=INPUT, confirm_motion=True)
    stream.tick(67, arm={}, hand={})
    assert stream.ready[-1]["ready"]


@pytest.mark.parametrize("failure", ["arm", "hand", "native"])
def test_control_loss_stops_without_receipt(stream, failure):
    assert stream.submit(command(stream)).applied
    stream.arm_running()
    if failure == "native":
        stream.arm.finish("failed", error="native servo fault")
    stream.tick(67, arm={"control_ready": failure != "arm"}, hand={"control_ready": failure != "hand"})
    assert stream.call("info")["error"]
    assert stream.hand.calls[-1][0] == "STOP"
    if failure != "native":
        assert stream.arm.calls[-1][0] == "STOP"
    assert not stream.submit(command(stream, seq=2)).applied
    assert not stream.receipts


@pytest.mark.parametrize("hardware", ["owned"], indirect=True)
def test_unconfirmed_stop_retains_exclusivity_for_bounded_grace(hardware):
    h = hardware
    readers = fixtures.open_owned(h, mode="continuous")
    h.arm, h.hand = readers
    h.tick(10, arm={}, hand={})
    assert h.submit(command(h)).applied
    h.arm_running()
    h.call("stop")
    h.tick(3499)
    for manager in h.managers:
        with pytest.raises(RuntimeError, match="reserved for servo control"):
            manager.acquire(IP, "competing-card")
    h.call("stop")
    h.tick(2)
    assert h.call("info")["state"] == "error"
    assert not h.node.subscriptions and not h.receipts
    fixtures.assert_reacquired(h.managers, IP, readers)

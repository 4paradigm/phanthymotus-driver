"""No DDS, no hardware: run the real sink, lifecycle and VMR loop with local fakes."""

import json
import math
import tempfile
import threading
import time
import weakref
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from common.control import parse_descriptor
from common.vendor_runtime import DriverBundle
from rokae.helios import base_servo as servo
from rokae.helios import base_servo_worker as worker
from rokae.helios.relative_move import HeliosRelativeMove

CONFIRM = {"confirm_motion": True, "confirm_controlled_shutdown": True}
LIVE_START = dict(CONFIRM, dry_run=False)
DRIVER = Path(__file__).resolve().parents[1] / "rokae/helios"
LIVE = {"servo_motion_enabled": True, "servo_max_linear_m_s": 0.1, "servo_max_angular_rad_s": 0.25,
        "servo_max_obs_age_ms": 500, "servo_call_timeout_ms": 80, "servo_stop_grace_s": 65}


@pytest.fixture(autouse=True)
def isolate_servo_config(monkeypatch):
    monkeypatch.delenv("HELIOS_SERVO_NAVI_TOPIC", raising=False)
    for key in LIVE:
        monkeypatch.delenv("HELIOS_" + key.upper(), raising=False)


def make(config=None, *, state_dir=None):
    relative = HeliosRelativeMove({})
    config = {"odometry_sdk_host": "simulated.invalid", **(config or {})}
    folder = tempfile.TemporaryDirectory() if state_dir is None else None
    card = servo.HeliosBaseServo(config, "test", None, relative, SimpleNamespace(payload=sample),
                                 state_dir=Path(folder.name) if folder else state_dir)
    # Unit tests also construct idle cards outside DriverBundle.stop_all().
    if folder:
        weakref.finalize(card, folder.cleanup)
    if card.marker:
        weakref.finalize(card, card.marker.close)
    card._subscribe = lambda session: None
    card._notify = lambda *_: None
    return card


def sample():
    stamp = time.time() * 1000
    return {"available": True, "velocity": [0., 0., None], "yaw_speed": 0.,
            "position": [0., 0., None], "rpy": [None, None, 0.],
            "sample_timestamps_ms": {"speed": stamp, "pose": stamp}}


def frame(seq=1, values=None, **kwargs):
    now = int(time.time() * 1000)
    return json.dumps(dict({"schema": "motus.control/1", "source": "mcp__actucore__navi",
                            "mode": "twist", "dof": 6, "seq": seq, "priority": 50,
                            "stamp_ms": now, "obs_stamp_ms": now, "ttl_ms": 200,
                            "values": [0.08, 0, 0, 0, 0, -0.1] if values is None else values}, **kwargs))


@pytest.fixture
def clock(monkeypatch):
    now = [12000.]
    monkeypatch.setattr(time, "time", lambda: now[0] + 1700000000)
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    monkeypatch.setattr(time, "sleep", lambda t: now.__setitem__(0, now[0] + t))
    return now


def active():
    card = make()
    card._reset()
    card.state = "ready"
    time.sleep(.01)
    return card


def test_cold_descriptor_and_image():
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    card = make(config)
    bundle = DriverBundle([card])
    bundle.start_all()
    info = bundle.dispatch("base_servo", {"action": "info"})
    assert info["state"] == "idle" and info["dry_run"] and not info["motion_enabled"]
    assert info["stop_confirmed"] is None and card.thread is None
    desc = parse_descriptor(info["control_interface"])
    assert desc.mode == "twist" and desc.joint_names == ("vx", "vy", "vz", "wx", "wy", "wz")
    assert desc.lower[:5] == (0.,) * 5 and desc.upper[1:5] == (0.,) * 4
    tool, = bundle.get_all_tools()
    assert tool["type"] == "actuator" and tool["topic_in"][0]["format"] == "control/velocity"
    assert tool["inputSchema"]["x-hooks"]["on_interrupt_motion"]["action"] == "pause"
    assert tool["inputSchema"]["x-completion"]["actions"] == ["pause", "stop"]
    assert {"name": card.PREFIX, "type": "actuator"} in yaml.safe_load((DRIVER / "driver.yaml").read_text())["cards"]
    docker = (DRIVER / "Dockerfile").read_text()
    assert all(file in docker for file in ("common/control/", "base_servo.py", "base_servo_worker.py"))


def test_model_actions_cannot_arm_resume_or_attest_for_operator():
    card = make(LIVE)
    bundle = DriverBundle([card])
    schema = card.get_tool()["inputSchema"]
    assert {"start", "stop", "resume", "retry_stop", "recover"} <= set(schema["properties"]["action"]["enum"])
    for name in ("dry_run", "confirm_motion", "confirm_controlled_shutdown", "confirm_exclusive", "confirm_control_free"):
        assert schema["properties"][name]["type"] == "boolean"
    assert set(schema["x-action-params"]) == {"pause", "info"}
    assert schema["x-action-params"]["info"]["readOnly"] is True
    assert all(not spec["params"] for spec in schema["x-action-params"].values())
    assert all(hook["action"] == "pause" for hook in schema["x-hooks"].values())
    # Canvas calls dispatch directly, independently of the model's split actions.
    assert bundle.dispatch("base_servo", {"action": "start"})["dry_run"]
    try:
        assert bundle.dispatch("base_servo", {"action": "info"})["state"] == "ready"
        reply = bundle.dispatch("base_servo", {"action": "stop"})
        bundle.action_response_sent(reply["action_id"])
        card.thread.join(1)
        assert card.state == "idle"
    finally:
        card.stop()


@pytest.mark.parametrize("bad", [
    {"schema": "wrong"}, {"source": "other"}, {"dof": 3}, {"seq": True}, {"ttl_ms": 0},
    {"ttl_ms": 5000}, {"obs_stamp_ms": None}, {"mode": "joint_position"}, {"values": [0, 0]},
    {"values": [math.nan] * 6}, {"values": [True] * 6}, {"values": [0, 0.01, 0, 0, 0, 0]},
    {"values": [-0.01, 0, 0, 0, 0, 0]}, {"values": [10, 0, 0, 0, 0, 0]},
    {"values": [0, 0, 0, 0, 0, math.inf]}, {"priority": "high"}, {"stamp_ms": 0},
])
def test_rejected_frames_never_drive(clock, bad):
    card = active()
    card._receive(frame(**bad), card.cancel)
    assert card.rejected == 1 and card.output == servo.ZERO


@pytest.mark.parametrize("key, label", [("gripper", "gripper"), ("chunk", "chunk"),
                                        ("unsafe\nkey", "<invalid>"), ("k" * 200, "<invalid>")])
def test_extension_reports_only_a_bounded_field_name(clock, key, label):
    card = active()
    card._receive(frame(**{key: "private value"}), card.cancel)
    info = card.dispatch("info", {})
    assert info["first_rejection"]["reason"] == f"unsupported Navi field: {label}"
    assert info["accepted"] == 0 and info["output"] == list(servo.ZERO)


def test_drops_cannot_hide_first_contract_error(clock):
    card = active()
    card._receive(frame(obs_stamp_ms=int(time.time() * 1000) - 450), card.cancel)
    card._receive(frame(2, servo.ZERO), card.cancel)
    card._receive(frame(2, servo.ZERO), card.cancel)
    time.sleep(.11)
    card._receive(frame(3, stamp_ms=int(time.time() * 1000) - 100, ttl_ms=50), card.cancel)
    info = card.dispatch("info", {})
    assert info["first_rejection"] is None and info["rejected"] == 0
    assert info["dropped"] == 3 and info["obs_drops"] == 1
    card._receive(frame(4, mode="joint_position"), card.cancel)
    first = card.dispatch("info", {})["first_rejection"]
    assert first["verdict"] == "rejected" and "mode" in first["reason"]
    card._receive(frame(5, values=[.5, 0, 0, 0, 0, 0]), card.cancel)
    card._receive(frame(6), card.cancel)
    assert card.first_rejection == first and card.rejected == 2 and card.dropped == 3
    assert card.last_seq == 6 and card.output[0] > 0


def test_navi_ttl_is_the_command_ceiling(clock):
    card = active()
    desc = card.sink.descriptor
    assert desc.watchdog_ms == desc.max_command_ttl_ms == 200
    card._receive(frame(ttl_ms=201), card.cancel)
    assert card.rejected == 1 and card.output == servo.ZERO
    card._receive(frame(2, ttl_ms=200), card.cancel)
    assert card.last_seq == 2 and card.output[0] > 0
    clock[0] = card.deadline
    card._tick()
    assert card.output == servo.ZERO


def test_sequence_expiry_and_large_wall_clock(clock):
    card = active()
    now = time.time() * 1000
    for bad in (frame(stamp_ms=now + 200), frame(obs_stamp_ms=now - 500), "{", "[]"):
        card._receive(bad, card.cancel)
    card._receive(frame(4), card.cancel)
    assert card.accepted == 1 and 0 < card.output[0] < 0.08 and card.output[5] < 0
    assert card.rejected == 3 and card.dropped == 1
    time.sleep(.11)
    for seq in (4, 3):
        card._receive(frame(seq), card.cancel)
    assert card.rejected == 3 and card.dropped == 3
    time.sleep(.091)
    card._tick()
    assert card.output == servo.ZERO and card.last["verdict"] == "hold"


def test_burst_zero_discards_pending_and_observation_expires_first(clock):
    card = active()
    card._receive(frame(), card.cancel)
    card._receive(frame(2), card.cancel)
    assert card.pending
    card._receive(frame(3, servo.ZERO), card.cancel)
    assert not card.pending and card.output == servo.ZERO
    time.sleep(.11)
    card._receive(frame(4, obs_stamp_ms=time.time() * 1000 - 350), card.cancel)
    assert card.output[0] > 0
    time.sleep(.151)
    card._tick()
    assert card.output == servo.ZERO


@pytest.mark.parametrize("dry", [True, False])
@pytest.mark.parametrize("age", [400, 450, 500, 750])
def test_old_observation_never_starts_a_short_motion_pulse(clock, dry, age):
    card = active()
    card.dry = dry
    card._receive(frame(obs_stamp_ms=int(time.time() * 1000) - age), card.cancel)
    info = card.dispatch("info", {})
    assert info["obs_drops"] == info["dropped"] == 1 and not info["accepted"]
    assert info["peak_obs_age_ms"] == age and card.output == servo.ZERO
    assert "observation age" in info["last"]["reason"]
    assert info["first_rejection"] is None and not info["rejected"]
    time.sleep(.1)
    card._receive(frame(2), card.cancel)
    assert card.output[0] > 0 and card.last_seq == 2
    assert card.dispatch("info", {})["first_rejection"] == info["first_rejection"]
    card._receive(frame(3, servo.ZERO, obs_stamp_ms=int(time.time() * 1000) - 450), card.cancel)
    assert card.output == servo.ZERO and card.last_seq == 3 and card.obs_drops == 1


def test_queued_observation_rechecked_without_extending_previous_lease(clock):
    card = active()
    card.dry = False
    card._receive(frame(), card.cancel)
    deadline = card.deadline
    card._receive(frame(2, obs_stamp_ms=int(time.time() * 1000) - 350), card.cancel)
    assert card.pending
    time.sleep(.11)
    card._tick()
    assert not card.pending and card.obs_drops == 1 and card.deadline == deadline
    time.sleep(.10)
    card._tick()
    assert card.cancel.is_set() and card.fault == "command_expired" and card.output == servo.ZERO


def test_late_newer_observation_cannot_resurrect_pending_motion(clock):
    card = active()
    card._receive(frame(1, servo.ZERO), card.cancel)
    card._receive(frame(2), card.cancel)
    time.sleep(.11)
    card._receive(frame(3, obs_stamp_ms=int(time.time() * 1000) - 450), card.cancel)
    card._tick()
    assert card.last_seq == 1 and card.pending is None and card.output == servo.ZERO


def test_deployment_age_limit_applies_before_motion_and_survives_descriptor_echo(clock):
    card = make(dict(LIVE, servo_max_obs_age_ms=350))
    card._reset()
    card.state = "ready"
    time.sleep(.01)
    now = int(time.time() * 1000)
    assert card.raw["rate"]["max_obs_age_ms"] == 350
    card._receive(frame(obs_stamp_ms=now - 250, control_interface=card.raw), card.cancel)
    assert card.obs_drops == 1 and card.output == servo.ZERO
    card._receive(frame(2, obs_stamp_ms=now - 249, control_interface=card.raw), card.cancel)
    assert card.accepted == 1 and card.output[0] > 0
    assert card.deadline - time.monotonic() == pytest.approx(.101, abs=.001)


def test_dry_run_lifecycle_no_sdk_and_no_old_frames(monkeypatch):
    card = make()
    monkeypatch.setattr(card, "_live", lambda: pytest.fail("unexpected SDK"))
    assert card.dispatch("start", {"input_topic": servo.TOPIC})["state"] == "ready"
    old = card.cancel
    assert not card.relative.busy()
    card.response_sent(card.dispatch("pause", {})["action_id"])
    card.thread.join(1)
    msg = frame()
    assert card.dispatch("resume", {})["state"] == "ready"
    card._receive(msg, card.cancel)
    card._receive(frame(2), old)
    assert card.received == 1 and card.rejected == 1 and card.output == servo.ZERO
    card.stop()
    assert card.dispatch("stop", {})["state"] == "idle"


@pytest.mark.parametrize("action", ["start", "resume"])
@pytest.mark.parametrize("key", ["confirm_motion", "confirm_controlled_shutdown"])
def test_live_session_needs_both_operator_confirmations(monkeypatch, action, key):
    card = make(LIVE)
    if action == "resume":
        card.state, card.dry = "paused", False
    monkeypatch.setattr(card, "_begin", lambda *_: pytest.fail("admitted without both confirmations"))
    for value in (None, False, 1, "true"):
        args = dict(LIVE_START if action == "start" else CONFIRM)
        if value is None:
            del args[key]
        else:
            args[key] = value
        assert key in card.dispatch(action, args)["error"]
        assert not card.relative.busy() and not card.thread


@pytest.mark.parametrize("config, args", [
    ({}, LIVE_START), (LIVE, {"dry_run": False}),
    (LIVE, dict(LIVE_START, confirm_motion="true")), (LIVE, {"dry_run": "false"}),
    (LIVE, {"input_topic": "relative"}), (LIVE, {"input_topic": "/cmd//bad"}),
])
def test_invalid_starts_do_not_subscribe(config, args):
    card = make(config)
    card._subscribe = lambda _: pytest.fail("subscription started")
    assert card.dispatch("start", args)["state"] == "error"
    assert not card.relative.busy()
    assert card.dry and card.topic == servo.TOPIC


@pytest.mark.parametrize("args", [{}, {"x_m": 0, "y_m": 0, "yaw_deg": 0}, {"yaw_deg": 999}, {"x_m": True}])
def test_invalid_move_preserves_servo(args):
    card = make(LIVE)
    card.relative.reserve_servo(card.cancel)
    with pytest.raises(ValueError):
        card.relative.dispatch("move", args)
    assert not card.cancel.is_set()


@pytest.mark.parametrize("attr", ["_stopping", "_stops_pending", "_proc", "_stop_fault"])
@pytest.mark.parametrize("peer", [False, True])
def test_refused_move_does_not_signal_servo(attr, peer):
    card = make(LIVE)
    drive = timed_peer(card)
    card.relative.reserve_servo(card.cancel)
    # Inject a refusal independently of the normal single-owner invariant.
    setattr(card.relative if peer else drive, attr, True)
    assert "error" in drive.dispatch("move", {"vx": .1, "duration_s": 1})
    assert not card.cancel.is_set() and not drive._responses
    # Unlike invalid moves, explicit stops still signal cancellation.
    drive._notify = lambda *_: None
    reply = drive.dispatch("stop_move", {})
    assert card.cancel.is_set()
    if "action_id" in reply:
        drive.response_sent(reply["action_id"])
    card.relative.finish_servo(card.cancel)
    wait_for(lambda: not drive.base.waiters)


def test_explicit_motion_interrupts_servo_and_unconfirmed_stop_blocks():
    card = make(LIVE)
    card.relative.reserve_servo(card.cancel)
    assert "error" in card.relative.dispatch("move", {"x_m": .1})
    assert card.cancel.is_set()
    card.relative._notify = lambda *_: None
    reply = card.relative.dispatch("stop_move", {})
    assert reply["stopped"] is False
    card.relative.response_sent(reply["action_id"])
    with pytest.raises(ValueError):
        card.relative.reserve_servo(threading.Event())
    card.relative.finish_servo(card.cancel)
    for attr in ("_stopping", "_proc", "_stop_fault", "_stops_pending"):
        relative = HeliosRelativeMove({})
        setattr(relative, attr, True)
        with pytest.raises(ValueError):
            relative.reserve_servo(threading.Event())


def test_stop_needs_new_speed_and_pose_samples(clock):
    assert servo.stationary(sample)
    frozen = sample()
    assert not servo.stationary(lambda: frozen)
    assert not servo.stationary(lambda: dict(sample(), yaw_speed=None))
    assert not servo.stationary(lambda: dict(sample(), velocity=[.01, 0, None]))
    assert not servo.stationary(lambda: dict(sample(), position=[time.monotonic(), 0, None]))


@pytest.mark.parametrize("metres, degrees, expected", [
    (.005, .5, True), (.0051, 0., False), (0., .51, False),
])
def test_stationary_window_requires_both_pose_bounds_and_elapsed_time(clock, metres, degrees, expected):
    # Alternating fresh samples exercise the boundary, not sensor calibration.
    from itertools import cycle

    offsets = cycle((0, 1))

    def feedback():
        step = next(offsets)
        return dict(sample(), position=[step * metres, 0, None], rpy=[None, None, step * math.radians(degrees)])

    start = time.monotonic()
    assert servo.stationary(feedback) is expected
    assert time.monotonic() - start >= 1.


class Nav:
    Twist = Vector3 = SimpleNamespace

    def __init__(self):
        self.calls = []

    def set_third_speed_ctrl(self):
        self.calls.append("acquire")
        return True

    def send_third_expected_speed(self, cmd):
        self.calls.append((cmd.linear.x, cmd.angular.z))
        return True

    def close_third_speed_ctrl(self):
        self.calls.append("release")
        return True


def test_irregular_parent_exit_stops_and_releases(monkeypatch):
    nav = Nav()
    packets = iter([True, [.06, -.1, time.monotonic() + 1, False]])
    def receive(*_):
        packet = next(packets, None)
        if packet is None:
            raise ConnectionResetError
        return packet

    monkeypatch.setattr(worker, "request", receive)
    reason, zero, release = worker.run(nav, None, threading.Event(), lambda: True, .1, .25)
    assert reason == "ConnectionResetError" and zero and release
    assert nav.calls == ["acquire", (.06, -.1), (0., 0.), "release"]


@pytest.mark.parametrize("duration,remaining,expected", [(.001, .0005, "command_expired"), (.09, .18, "write_timeout")])
def test_write_crossing_lease_is_distinct_from_sdk_timeout(clock, monkeypatch, duration, remaining, expected):
    nav = Nav()
    send = nav.send_third_expected_speed

    def delayed(cmd):
        if cmd.linear.x:
            time.sleep(duration)
        return send(cmd)

    nav.send_third_expected_speed = delayed
    packets = iter([True, [.04, 0., time.monotonic() + remaining, False]])
    monkeypatch.setattr(worker, "request", lambda *_: next(packets))
    stats = {}
    result = worker.run(nav, None, threading.Event(), lambda: "ready", .1, .25, stats=stats, timeout_ms=80)
    assert result == (expected, True, True)
    assert stats["writes"] == 1 and stats["write"] == pytest.approx(duration * 1000)
    assert nav.calls == ["acquire", (.04, 0.), (0., 0.), "release"]


def test_no_replay_after_expiry_or_cancel_during_acquire(monkeypatch):
    monkeypatch.setattr(worker, "request", lambda _, k: True if k == "admit" else [.1, .2, 0., False])
    for cancelled in (True, False):
        nav, event = Nav(), threading.Event()
        if cancelled:
            nav.set_third_speed_ctrl = lambda event=event: event.set() or True
        reason, zero, release = worker.run(nav, None, event, lambda: True, .1, .25)
        assert (reason, zero, release) == ("stopped" if cancelled else "command_expired", True, True)
        assert nav.calls[-2:] == [(0., 0.), "release"] and (.1, .2) not in nav.calls


def test_refusal_never_brakes_another_owner(monkeypatch):
    nav = Nav()
    nav.set_third_speed_ctrl = lambda: False
    monkeypatch.setattr(worker, "request", lambda *_: True)
    assert worker.run(nav, None, threading.Event(), lambda: True, .1, .25)[0] == "control_refused"
    assert not nav.calls


@pytest.mark.parametrize("level,codes,expected", [
    (0, [], "ready"), (1, [(2, 2)], "waking"), (1, [(2, 1), (116, 1)], "waking"),
    (1, [], None), (1, [(116, 1)], None), (1, [(2, 2), (99, 1)], None), (2, [(2, 2)], None),
])
def test_wake_requires_explicit_fresh_motor_notice(clock, level, codes, expected):
    health = worker.Health()
    assert health() is None
    notices = [SimpleNamespace(exception_moudle=m, exception_code=c) for m, c in codes]
    health.observe(SimpleNamespace(robot_exception=level, exceptions=notices))
    assert health() == expected
    time.sleep(.31)
    assert health() is None


@pytest.mark.parametrize("moving", [True, False])
def test_wake_window_expires_and_is_not_reset_by_zero_frames(clock, moving, monkeypatch):
    nav = Nav()
    start = time.monotonic()
    duration = worker.motion.WAKE_S if moving else worker.motion.WAKE_MAX_S

    def receive(_, name):
        if name == "admit":
            return True
        time.sleep(duration / 2)
        assert time.monotonic() <= start + duration
        return [0., 0., time.monotonic() + .1, moving and name == "tick"]

    monkeypatch.setattr(worker, "request", receive)
    outcome = worker.run(nav, None, threading.Event(), lambda: "waking", .1, .25)
    assert outcome == ("chassis_fault", True, True)
    assert nav.calls == ["acquire", (0., 0.), (0., 0.), "release"]


@pytest.mark.parametrize("error", [TimeoutError, RuntimeError, OSError, ValueError])
@pytest.mark.parametrize("state", ["waking", "ready"])
def test_uncertain_acquire_only_attempts_zero_and_release(monkeypatch, error, state):
    nav = Nav()

    def fail():
        nav.calls.append("acquire")
        raise error

    nav.set_third_speed_ctrl = fail
    monkeypatch.setattr(worker, "request", lambda _, name: name == "admit")
    result = worker.run(nav, None, threading.Event(), lambda: state, .1, .25)
    assert result == ("acquire_error", True, True)
    assert nav.calls == ["acquire", (0., 0.), "release"]


def test_timeout_before_acquire_never_touches_chassis(monkeypatch):
    def timeout(*args):
        raise TimeoutError

    nav = Nav()
    monkeypatch.setattr(worker, "request", timeout)
    assert worker.run(nav, None, threading.Event(), lambda: "ready", .1, .25)[0] == "not_admitted"
    assert not nav.calls


@pytest.mark.parametrize("reply", [None, 1, -1, "false"])
def test_ambiguous_reply_attempts_release_even_if_zero_raises(monkeypatch, reply):
    nav = Nav()
    nav.set_third_speed_ctrl = lambda: reply

    def fail(cmd):
        assert cmd.linear.x == cmd.angular.z == 0.
        nav.calls.append("zero")
        raise RuntimeError("zero RPC failed")

    nav.send_third_expected_speed = fail
    monkeypatch.setattr(worker, "request", lambda *_: True)
    assert worker.run(nav, None, threading.Event(), lambda: "ready", .1, .25) == ("acquire_error", None, True)
    assert nav.calls == ["zero", "release"]


def test_handoff_needs_fresh_motor_wake_and_yields_to_new_level_zero(clock):
    health = worker.Health([(311, 1)])

    def observe(level, codes):
        notices = [SimpleNamespace(exception_moudle=m, exception_code=c) for m, c in codes]
        health.observe(SimpleNamespace(robot_exception=level, exceptions=notices))
        return health()

    assert health() is None
    assert observe(1, [(311, 1), (116, 1)]) is None
    assert observe(1, [(2, 2), (311, 1)]) == "waking"
    time.sleep(.31)
    assert health() is None
    assert observe(1, [(2, 2), (311, 1), (122, 2)]) is None
    assert observe(2, [(2, 2), (311, 1)]) is None
    assert observe(0, []) == "ready"
    assert observe(1, [(2, 2), (311, 1)]) is None


@pytest.mark.parametrize("exit_code,reason", [(None, "worker_startup_timeout"), (1, "worker_startup_failed")])
def test_first_message_failure_is_distinct_from_unconfirmed_release(clock, exit_code, reason):
    card = make(LIVE)

    def receive(_):
        time.sleep(.5)
        raise TimeoutError

    channel = SimpleNamespace(recv=receive, settimeout=lambda _: None)
    assert card._exchange(channel, SimpleNamespace(poll=lambda: exit_code)) == (
        reason, None, None)
    assert card.confirmed is None


def wait_for(predicate):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.005)
    pytest.fail("timed out waiting for servo state")


def retry_stop(card):
    bundle = DriverBundle([card])
    previous = bundle.dispatch("base_servo", {"action": "info"})["retry_id"]
    reply = bundle.dispatch("base_servo", {"action": "retry_stop", "confirm_exclusive": True})
    assert reply["state"] == "stopping" and reply["retry_id"] and reply["retry_id"] != previous
    assert "action_id" not in reply
    card.thread.join(5)
    result = bundle.dispatch("base_servo", {"action": "info"})
    assert not card.thread.is_alive() and result["retry_id"] == reply["retry_id"]
    assert result["state"] in ("idle", "error")
    return result


@pytest.mark.parametrize("failure", ["none", "release", "stream", "feedback", "no_ack", "int_ack",
                                     "arrived", "unsettled", "denied", "late_reply", "late_no_ack",
                                     "wake", "cancel_wake", "drift_wake", "stale_wake", "timed_wake", "relative_wake",
                                     "acquire_error", "acquire_timeout", "acquire_no_zero", "acquire_no_release",
                                     "slow_grant", "cancel_grant", "drift_grant", "slow_close", "slow_write",
                                     "read_error", "cancel_read"])
def test_sdk_process_with_fake_vendor_modules(tmp_path, monkeypatch, failure):
    """Exercise the shipped worker script, fd passing, stop and ownership, without a network."""
    import subprocess
    import sys

    sdk = Path("/opt/sdk-python/bin/python3.12")
    python = str(sdk) if sdk.is_file() else sys.executable
    if not sdk.is_file() and sys.version_info < (3, 11):
        pytest.skip("worker requires Python -P")
    log = tmp_path / "commands"
    (tmp_path / "localization.py").touch()
    (tmp_path / "odometry.py").write_text(f"""
import threading, time
from types import SimpleNamespace
def has_odom_dev(): return {failure == 'release'}
def odom_state(cb):
    def report():
        while True:
            cb(SimpleNamespace(x=0., y=0., theta=0., timestamp_ns=time.monotonic_ns()))
            time.sleep(.02)
    threading.Thread(target=report, daemon=True).start()
""")
    (tmp_path / "py_client_common.py").write_text("""
class ClientConfig: pass
def init_client(config):
    import sys
    assert config.connect_timeout_ms == 3000
    assert config.call_timeout_ms == (3000 if sys.argv[1] == "stop_only" else 80)
    return True
""")
    waking = failure.endswith("wake")
    (tmp_path / "exception.py").write_text(f"""
import threading, time
from types import SimpleNamespace
def has_exception_dev(): return True
def exception_state(cb):
    def report():
        while True:
            codes = [SimpleNamespace(exception_moudle=2, exception_code=2)] if {waking} else []
            if {failure in ('relative_wake', 'timed_wake')}:
                codes.append(SimpleNamespace(exception_moudle=311, exception_code=1))
            cb(SimpleNamespace(robot_exception=int(bool(codes)), exceptions=codes))
            time.sleep(.01)
    threading.Thread(target=report,daemon=True).start()
""")
    (tmp_path / "nav.py").write_text(f"""
import time
from types import SimpleNamespace
Vector3 = Twist = SimpleNamespace
def record(event):
    with open({str(log)!r}, "a") as out: print(event, file=out)
def has_nav_dev(): return True
attempts = 0
def set_third_speed_ctrl():
    global attempts
    attempts += 1
    record("acquire")
    if {failure.endswith('_grant')}: time.sleep(1.9 if {failure == 'slow_grant'} else .25)
    if {failure == 'acquire_timeout'}: raise TimeoutError
    if {failure.startswith('acquire_')}: raise RuntimeError
    return {failure != 'denied'} and attempts > {int(waking)}
def send_third_expected_speed(cmd):
    record("drive" if cmd.linear.x or cmd.angular.z else "zero")
    if {failure == 'slow_write'} and cmd.linear.x: time.sleep(.15)
    return {failure != 'acquire_no_zero'}
def close_third_speed_ctrl():
    record("release")
    if {failure == 'int_ack'}: return 1
    if {failure == 'slow_close'}: time.sleep(1.9)
    if not attempts and {failure == 'no_ack'}: return True
    if {failure in ('no_ack', 'late_no_ack')}: raise RuntimeError("lost reply")
    return {failure not in ('release', 'acquire_no_release')}
""")
    original = subprocess.Popen
    processes = []

    def spawn(argv, *, env, **kwargs):
        assert argv[0] == "/opt/sdk-python/bin/python3.12"
        assert argv[4] == "simulated.invalid"
        env = dict(env, PYTHONPATH=str(tmp_path) + ":" + str(DRIVER.parents[1]))
        proc = original([python, *argv[1:]], env=env, **kwargs)
        processes.append(proc)
        return proc

    monkeypatch.setattr(subprocess, "Popen", spawn)
    if failure not in ("arrived", "unsettled"):
        monkeypatch.setattr(servo, "stationary", lambda read, **kw: True)
    card = make(LIVE)
    drive = timed_peer(card)
    monkeypatch.setenv(worker.motion.RESTING_ENV, "[[122, 2]]")
    if failure in ("timed_wake", "relative_wake"):
        report_move(drive if failure == "timed_wake" else card.relative, [[311, 1]])
    start = card.dispatch("start", LIVE_START)
    assert start["state"] == "loading"
    try:
        if failure.endswith("_grant"):
            wait_for(lambda: log.exists() and "acquire" in log.read_text())
            if failure == "cancel_grant":
                card.response_sent(card.dispatch("stop", {})["action_id"])
            elif failure == "drift_grant":
                card.read = lambda: dict(sample(), position=[.02, 0, None])
            else:
                card._receive(frame(), card.cancel)
            if failure != "slow_grant":
                wait_for(lambda: not card.thread.is_alive())
                assert log.read_text().splitlines() == ["acquire", "zero", "release"]
                assert card.confirmed and not card.relative.busy()
                assert card.fault == ("stationary_feedback_required" if failure == "drift_grant" else None)
                return
        if waking:
            wait_for(lambda: log.exists() and "acquire" in log.read_text())
            card._receive(frame(100), card.cancel)
            if failure == "cancel_wake":
                card.response_sent(card.dispatch("stop", {})["action_id"])
            if failure == "drift_wake":
                card.read = lambda: dict(sample(), position=[.02, 0, None])
            if failure == "stale_wake":
                card.read = lambda: dict(sample(), available=False)
        wait_for(lambda: card.state != "loading")
        if failure.startswith("acquire_"):
            wait_for(lambda: not card.thread.is_alive())
            info = card.dispatch("info", {})
            assert log.read_text().splitlines() == ["acquire", "zero", "release"]
            assert info["state"] == "error" and not info["acknowledged_writes"]
            assert info["zero_accepted"] == (failure != "acquire_no_zero")
            assert info["released"] == (failure != "acquire_no_release")
            if failure.startswith("acquire_no_"):
                assert info["error"] == "stop_unconfirmed" and card.relative.busy()
                assert card.dispatch("recover", {"confirm_control_free": True})["state"] == "error"
            else:
                assert info["error"] == "acquire_error" and info["stop_confirmed"]
                assert not card.relative.busy()
            return
        if failure in ("denied", "cancel_wake", "drift_wake", "stale_wake"):
            wait_for(lambda: not card.thread.is_alive())
            assert log.read_text().splitlines() == ["acquire"]
            expected = {"drift_wake": "stationary_feedback_required", "stale_wake": "stale_feedback"}
            info = card.dispatch("info", {})
            assert info["error"] == expected.get(failure, "control_refused")
            assert info["stop_basis"] == "refused" and info["stop_confirmed"] is False
            assert card.dispatch("retry_stop", {"confirm_exclusive": True})["state"] == "error"
            assert "error" in drive.dispatch("move", {"vx": .1, "duration_s": 1})
            assert card.dispatch("stop", {})["state"] == "error"
            assert card.dispatch("recover", {"confirm_control_free": "true"})["state"] == "error"
            confirmed = {"confirm_control_free": True}
            monkeypatch.setattr(servo, "stationary", lambda read: False)
            assert card.dispatch("recover", confirmed)["state"] == "error" and card.relative.busy()
            assert card.fault == info["error"] and card.stop_basis == "refused"
            card.read = sample
            monkeypatch.setattr(servo, "stationary", lambda read: servo.fresh(read(), time.time() * 1000))
            result = card.dispatch("recover", confirmed)
            assert result["state"] == "idle" and not card.relative.busy()
            assert not card.cancel.is_set()
            assert all(result[key] is None for key in ("zero_accepted", "released", "stop_confirmed"))
            assert log.read_text().splitlines() == ["acquire"]
            return
        assert card.state == "ready", (card.fault, log.read_text() if log.exists() else "")
        if waking:
            assert log.read_text().splitlines()[:2] == ["acquire", "acquire"]
            assert card.received == 0 and "drive" not in log.read_text()
        time.sleep(.005)
        card._receive(frame(), card.cancel)
        wait_for(lambda: log.exists() and "drive" in log.read_text())
        if failure == "slow_write":
            wait_for(lambda: not card.thread.is_alive())
            info = card.dispatch("info", {})
            events = log.read_text().splitlines()
            assert events.count("drive") == 1 and events[-2:] == ["zero", "release"]
            assert info["error"] == "write_timeout" and info["stop_confirmed"]
            assert info["acknowledged_writes"] == len(events) - 3
            assert info["sdk_peak_ms"]["write"] >= 140
            return
        if failure == "read_error":
            def fail_once():
                card.read = sample
                raise RuntimeError("feedback unavailable")

            card.read = fail_once
        elif failure == "cancel_read":
            entered, resume = threading.Event(), threading.Event()

            def blocked():
                card.read = sample
                entered.set()
                resume.wait(1)
                return sample()

            card.read = blocked
            assert entered.wait(1)
            try:
                reply = card.dispatch("pause", {})
                assert reply["state"] == "stopping"
                card.response_sent(reply["action_id"])
                assert card.cancel.is_set()
            finally:
                resume.set()
        elif failure == "feedback":
            card.read = lambda: dict(sample(), available=False)
        elif failure in ("late_reply", "late_no_ack"):
            def slow_once():
                card.read = sample
                # Force peer exit before the late send, independent of scheduler jitter.
                processes[0].wait(timeout=2)
                return sample()

            card.read = slow_once
        elif failure in ("arrived", "unsettled"):
            if failure == "unsettled":
                card.read = lambda: dict(sample(), velocity=[.01, 0, None])
            card._receive(frame(2, servo.ZERO), card.cancel)
            assert card.output == servo.ZERO
            wait_for(lambda: "release" in log.read_text())
            assert card.relative.busy() and card.confirmed is False
            assert "error" in drive.dispatch("move", {"vx": .1, "duration_s": 1})
            # The SDK has released. ACP must still wait for fresh rest feedback.
            notices = []
            drive._notify = lambda *event: notices.append(event)
            stop = drive.dispatch("stop_move", {})
            drive.response_sent(stop["action_id"])
            wait_for(lambda: notices)
            (stop_id, status, result), = notices
            assert stop_id == stop["action_id"] and result["stopped"] is (failure == "arrived")
            assert status == ("completed" if failure == "arrived" else "error")
        elif failure != "stream":
            assert card.relative.dispatch("move", {"x_m": .1})["state"] == "error"
        wait_for(lambda: not card.thread.is_alive())
        assert log.read_text().splitlines()[-2:] == ["zero", "release"]
        info = card.dispatch("info", {})
        if failure in ("slow_close", "slow_grant"):
            assert info["stop_confirmed"] and not card.relative.busy()
            assert info["sdk_peak_ms"]["release" if failure == "slow_close" else "acquire"] >= 1800
        if failure in ("release", "no_ack", "late_no_ack", "unsettled", "int_ack"):
            if failure == "late_no_ack":
                assert info["zero_accepted"] is True and info["released"] is None
            if failure == "unsettled":
                assert info["released"] and info["zero_accepted"] and info["error"] == "stop_unconfirmed"
            assert info["stop_confirmed"] is False
            assert info["state"] == "error" and card.relative.busy()
            assert card.dispatch("resume", CONFIRM)["state"] == "error"
            assert card.dispatch("recover", {"confirm_control_free": True})["state"] == "error"
            assert "error" in card.relative.dispatch("move", {"x_m": .1})
            token = card.cancel
            before = log.read_text()
            card.read = sample
            result = retry_stop(card)
            events = log.read_text()[len(before):].splitlines()
            if failure == "unsettled":
                assert not events and len(processes) == 1  # Only feedback was missing.
            else:
                assert events[-1] == "release" and set(events[:-1]) == {"zero"}
                assert len(processes) == 2
            if failure in ("late_no_ack", "int_ack"):
                assert result["state"] == "error" and card.relative.busy()
                assert card.dispatch("recover", {"confirm_control_free": True})["state"] == "error"
                return
            if failure == "release":
                assert result["state"] == "error" and result["stop_basis"] == "at_rest"
                assert result["stop_confirmed"] is False and card.relative.busy()
                assert card.dispatch("recover", {})["state"] == "error"
                result = card.dispatch("recover", {"confirm_control_free": True})
                assert result["released"] is result["zero_accepted"] is None
                assert result["stop_basis"] == "verified_free" and result["stop_confirmed"] is None
                assert card.dispatch("info", {})["stop_confirmed"] is None
            else:
                assert result["released"] and result["zero_accepted"]
                assert result["stop_basis"] == "released" and result["stop_confirmed"] is True
            assert result["state"] == "idle" and not card.relative.busy()
            assert token is not card.cancel and not card.cancel.is_set()
            assert card.dispatch("resume", CONFIRM)["state"] == "error"
            assert log.read_text() == before + "".join(e + "\n" for e in events)
        else:
            assert info["stop_confirmed"] and info["released"] and info["zero_accepted"], info
            assert not card.relative.busy()
            if failure == "stream":
                assert info["state"] == "error" and info["error"] == "command_expired"
                assert info["stop_basis"] == "released" and info["stop_confirmed"] is True
                assert card.dispatch("resume", CONFIRM)["state"] == "error"
                assert card.dispatch("stop", {})["stop_confirmed"] is True
            elif failure in ("feedback", "read_error"):
                assert info["error"] == "stale_feedback"
            elif failure == "late_reply":
                assert info["error"] == "TimeoutError" and info["state"] == "error"
                assert log.read_text().splitlines().count("acquire") == 1
            else:
                assert info["state"] == "paused" and info["error"] is None
                assert card.dispatch("resume", {})["state"] == "error"
                next_session = threading.Event()
                assert card.relative.reserve_servo(next_session) == (None if waking else [])
                card.relative.finish_servo(next_session)
    finally:
        if card.confirmed is False and card.state == "error":
            with pytest.raises(RuntimeError, match="unconfirmed"):
                card.stop()
        else:
            card.stop()


@pytest.mark.parametrize("confirmed", [None, True, False])
def test_pause_cannot_acknowledge_fault_or_unlock_stop(confirmed):
    card = locked_servo()
    card.confirmed = confirmed
    if confirmed is not False:
        card.relative.finish_servo(card.cancel)
        card.fault = "command_expired" if confirmed else "preflight_refused"
    paused = card.dispatch("pause", {})
    assert paused["state"] == "error" and paused["error"] == card.fault
    stopped = card.dispatch("stop", {})
    if confirmed is False:
        assert stopped["state"] == "error" and stopped["error"] == "stop_unconfirmed"
        assert card.relative.busy()
    else:
        assert stopped["state"] == "idle" and stopped["error"] is None
        assert stopped["stop_confirmed"] is confirmed


def test_fault_arriving_during_stop_requires_acknowledgement(monkeypatch):
    card = make(LIVE)
    card._reset()
    card.dry = False
    card.state = "ready"
    card.dispatch("stop", {})

    def fail():
        raise OSError

    monkeypatch.setattr(card, "_live", fail)
    card._run()
    assert card.state == "error" and card.fault == "OSError"
    assert card.dispatch("stop", {})["error"] is None


def test_report_visible_as_one_snapshot_before_rest_check(monkeypatch):
    card = make(LIVE)
    card._reset()
    card.state = "ready"
    card.dry = card.confirmed = False
    card.relative.reserve_servo(card.cancel)
    snapshots = []

    class SnapshotLock:
        # Observe every publication boundary without relying on thread timing.
        def __enter__(self):
            return self

        def __exit__(self, *_):
            snapshots.append(card._info())

    card.lock = SnapshotLock()
    card._spawn = lambda *args: SimpleNamespace(wait=lambda **kw: 0)
    card._exchange = lambda *args: ("stopped", True, True)

    def stationary(read, **kwargs):
        if card.state == "ready":
            return True
        assert card.cancel.is_set() and kwargs.get("cancel") is None
        assert card.relative.busy() and card.confirmed is False
        reply = card.dispatch("stop", {})
        assert reply["state"] == "stopping"
        card.response_sent(reply["action_id"])
        return True

    monkeypatch.setattr(servo, "stationary", stationary)
    card._run()
    report = next(s for s in snapshots if s["state"] == "stopping")
    assert report["zero_accepted"] is report["released"] is True
    assert report["stop_basis"] == "released" and report["stop_confirmed"] is False
    assert card.state == "idle" and card.confirmed and not card.relative.busy()


@pytest.mark.parametrize("failure", ["killed", "abnormal", "missing", "truncated"])
def test_lost_live_report_never_clears_interlock(monkeypatch, failure):
    import os
    import subprocess

    card = locked_servo()
    card.cancel.clear()
    card._reset()
    card.state = "loading"
    killed = []

    def spawn(child, fd):
        def wait(timeout=None):
            if failure == "killed" and timeout is not None:
                assert timeout == servo.CLEANUP_WAIT_S
                raise subprocess.TimeoutExpired("worker", timeout)
            return {"killed": -9, "abnormal": 1}.get(failure, 0)

        report = json.dumps(["stopped", True, True, None, {}]).encode()
        os.write(fd, {"missing": b"", "truncated": b"["}.get(failure, report))
        return SimpleNamespace(wait=wait, kill=lambda: killed.append(True))

    monkeypatch.setattr(servo, "stationary", lambda *a, **kw: True)
    card._spawn = spawn
    card._exchange = lambda *_: ("stop_unconfirmed", None, None)
    card._run()
    assert bool(killed) == (failure == "killed")
    assert card.fault == "stop_unconfirmed" and card.confirmed is False and card.relative.busy()
    assert card.zeroed is card.released is None
    assert card.dispatch("recover", {"confirm_control_free": True})["state"] == "error"


def test_stop_during_start_never_acquires(monkeypatch):
    entered, finish = threading.Event(), threading.Event()

    def preflight(read, **kw):
        entered.set()
        return finish.wait(1)

    monkeypatch.setattr(servo, "stationary", preflight)
    monkeypatch.setattr(servo.subprocess, "Popen", lambda *_a, **_kw: pytest.fail("launched after cancel"))
    card = make(LIVE)
    card.dispatch("start", LIVE_START)
    assert entered.wait(1)
    reply = card.dispatch("stop", {})
    assert reply["state"] == "stopping"
    card.response_sent(reply["action_id"])
    finish.set()
    card.thread.join(1)
    assert card.state == "idle" and not card.relative.busy()


def test_mock_ros_wiring_and_silent_watchdog(monkeypatch, tmp_path):
    import sys

    calls = []

    class Node:
        def __init__(self, name, namespace, context):
            assert name == "helios_base_servo" and namespace == "offline"

        def create_subscription(self, msg_type, topic, callback, qos):
            self.callback = callback
            calls.append(topic)
            return object()

        def destroy_node(self):
            calls.append("destroy")

    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(Node=Node))
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(qos_profile_sensor_data=None))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=str))
    executor = SimpleNamespace(add_node=lambda _: calls.append("add"), remove_node=lambda _: calls.append("remove"))
    ros = SimpleNamespace(executor_core=executor, ctx_core=None)
    card = servo.HeliosBaseServo({}, "offline", ros, HeliosRelativeMove({}), SimpleNamespace(payload=sample),
                                 state_dir=tmp_path)
    assert card.dispatch("start", {"input_topic": servo.TOPIC})["state"] == "ready"
    try:
        time.sleep(.005)
        card.node.callback(SimpleNamespace(data=frame(ttl_ms=100)))
        assert card.output[0] > 0.
        wait_for(lambda: card.output == servo.ZERO)
        assert card.last["verdict"] == "hold" and card.writes == 0
    finally:
        card.stop()
    assert calls == ["add", servo.TOPIC, "remove", "destroy"]


def test_failed_subscription_releases_reservation():
    card = make(LIVE)

    def raise_error(session):
        raise RuntimeError("subscription failed")

    card._subscribe = raise_error
    assert card.dispatch("start", LIVE_START)["state"] == "error"
    assert not card.relative.busy() and card.thread is None
    assert card.dry and card.topic == servo.TOPIC


def timed_peer(card):
    from rokae.helios.chassis_move import HeliosChassisMove

    drive = HeliosChassisMove({"chassis_motion_enabled": True})
    drive._enabled = True  # Ignore deployment environment in this local fake.
    drive._launch = lambda *a, **kw: pytest.fail("unexpected hardware worker")
    HeliosRelativeMove.share_base(card.relative, drive)
    return drive


def report_move(owner, notices, confirmed=True):
    import io

    class Finished:
        def wait(self, timeout):
            return 0

    proc = Finished()
    owner._proc = proc
    owner._outcomes[proc] = threading.Event(), [None, None]
    report = {"status": "completed" if confirmed else "error", "resting_codes": notices,
              "result": {"stop_confirmed": confirmed}}
    owner._wait(proc, io.StringIO(json.dumps(report)), None, 1)


@pytest.mark.parametrize("latest", [None, [], [[4, 1]]])
def test_servo_only_uses_latest_base_notices(latest):
    card = make(LIVE)
    drive = timed_peer(card)
    report_move(card.relative, [[311, 1]])
    report_move(drive, latest)
    assert card.relative.reserve_servo(card.cancel) == latest
    card.relative.finish_servo(card.cancel)
    assert card.relative.reserve_servo(threading.Event()) is None


def test_failed_stop_never_supplies_wake_exceptions():
    card = make(LIVE)
    drive = timed_peer(card)
    report_move(card.relative, [[311, 1]])
    report_move(drive, [[4, 1]], confirmed=False)
    with pytest.raises(ValueError):
        card.relative.reserve_servo(card.cancel)
    report_move(drive, None)
    assert card.relative.reserve_servo(card.cancel) is None


@pytest.mark.parametrize("block", ["_proc", "_stopping", "_stops_pending", "_stop_fault"])
def test_timed_motion_or_unconfirmed_stop_refuses_servo(block):
    card = make(LIVE)
    drive = timed_peer(card)
    setattr(drive, block, True)
    result = card.dispatch("start", LIVE_START)
    assert result["state"] == "error" and not card.relative.busy() and not card.thread
    assert card.dry


@pytest.mark.parametrize("action", ["move", "stop_move"])
def test_timed_request_interrupts_servo_without_queuing_or_false_stop(action):
    card = make(LIVE)
    drive = timed_peer(card)
    token = threading.Event()
    card.relative.reserve_servo(token)
    drive._notify = lambda *_: None
    reply = drive.dispatch(action, {"vx": .1, "duration_s": 1})
    assert token.is_set() and reply["state"] == ("error" if action == "move" else "stopping")
    assert not reply.get("stopped")
    if action == "stop_move":
        drive.response_sent(reply["action_id"])
    card.relative.finish_servo(threading.Event())
    assert card.relative.busy()
    card.relative.finish_servo(token)
    wait_for(lambda: not drive.base.waiters)
    assert not card.relative.busy() and not drive.busy()


@pytest.mark.parametrize("confirmed", [True, False, None])
def test_all_stop_entries_wait_for_same_session_and_response(confirmed):
    card = make(LIVE)
    drive = timed_peer(card)
    bundle = DriverBundle([card.relative, drive, card])
    entered, finish = threading.Event(), threading.Event()
    results = {}

    def live():
        entered.set()
        assert finish.wait(4)
        card.zeroed = card.released = card.confirmed = confirmed

    card._live = live
    assert card.dispatch("start", LIVE_START)["state"] == "loading"
    assert entered.wait(2)
    requests = {}
    try:
        for source, action in ((card, "pause"), (drive, "stop_move"), (card.relative, "stop_move"), (card, "stop")):
            source._notify = lambda aid, status, result, name=source.PREFIX: results.setdefault(
                aid, []).append((name, status, result))
            reply = bundle.dispatch(source.PREFIX, {"action": action})
            assert reply["state"] == "stopping" and reply["action_id"].response_mark
            requests[reply["action_id"]] = source.PREFIX
        assert len(requests) == 4 and card.cancel.is_set()
        for source, action in ((card, "pause"), (drive, "stop_move"), (card.relative, "stop_move")):
            assert "error" in source.dispatch(action, {})
    finally:
        finish.set()
        card.thread.join(2)
    assert not results and not card.thread.is_alive()
    for aid in reversed(requests):
        bundle.action_response_sent(aid)
    wait_for(lambda: len(results) == 4)
    for aid, tool in requests.items():
        (source, status, result), = results[aid]
        assert source == tool and result["stopped"] is (confirmed is True)
        assert status == ("completed" if confirmed else "error")
    assert card.relative.busy() is (confirmed is False)
    if confirmed is False:
        reply = drive.dispatch("stop_move", {})
        assert "error" in reply and "action_id" not in reply and card.relative.busy()
    wait_for(lambda: not card.base.waiters)


def test_shutdown_resolves_all_outstanding_stops_on_worker_timeout():
    card = make(LIVE)
    card.relative.reserve_servo(card.cancel)
    card.dry = card.confirmed = False
    card.state = "ready"
    card.thread = SimpleNamespace(join=lambda timeout: None, is_alive=lambda: True)
    results = []
    card._notify = card.relative._notify = lambda *args: results.append(args)
    bundle = DriverBundle([card.relative, card])
    ids = []
    for tool, action in (("loco_relative_move", "stop_move"), ("base_servo", "pause")):
        aid = bundle.dispatch(tool, {"action": action})["action_id"]
        bundle.action_response_sent(aid)
        ids.append(aid)
    with pytest.raises(RuntimeError, match="in progress"):
        card.stop()
    assert {r[0] for r in results} == set(ids)
    assert all(status == "error" and not reply["stopped"] for _, status, reply in results)
    assert card.relative.busy() and not card.shutdown_ok
    assert "error" in card.relative.dispatch("stop_move", {})
    card.relative.finish_servo(card.cancel, confirmed=True)
    assert len(results) == 2


def test_callback_stall_cannot_hold_process_exit(monkeypatch):
    card = make()
    entered, release = threading.Event(), threading.Event()
    daemon = []

    def blocked_notify(*args):
        daemon.append(threading.current_thread().daemon)
        entered.set()
        release.wait(3)

    card._notify = blocked_notify
    card.dispatch("start", {})
    card.response_sent(card.dispatch("pause", {})["action_id"])
    try:
        assert entered.wait(1) and daemon == [True]
        card.thread.join(1)
        monkeypatch.setattr(servo, "SERVO_STOP_WAIT_S", 0)
        with pytest.raises(RuntimeError, match="callbacks still in progress"):
            card.stop()
        assert not card.shutdown_ok
    finally:
        release.set()
    wait_for(lambda: not card.base.waiters)


def test_shutdown_without_response_hook_still_posts_once(monkeypatch):
    from rokae.helios import relative_move
    monkeypatch.setattr(relative_move, "RESPONSE_WAIT_S", 0)
    notices = []
    monkeypatch.setattr(servo, "acp_notify", lambda aid, status, result, tool: notices.append(
        (aid, status, result["state"], tool)))
    # Exercise the actual notification binding with a local transport.
    with tempfile.TemporaryDirectory() as folder:
        card = servo.HeliosBaseServo({}, "test", None, HeliosRelativeMove({}), SimpleNamespace(payload=sample),
                                     state_dir=Path(folder))
        card._subscribe = lambda session: None
        card.dispatch("start", {})
        aid = card.dispatch("stop", {})["action_id"]
        card.stop()
        card.response_sent(aid)
        assert notices == [(aid, "completed", "idle", "base_servo")]
        assert not card.base.waiters and card.shutdown_ok


def test_dry_pause_completion_has_no_physical_stop_evidence():
    card = make()
    results = []
    card._notify = lambda *args: results.append(args)
    card.dispatch("start", {})
    reply = card.dispatch("pause", {})
    card.response_sent(reply["action_id"])
    wait_for(lambda: results)
    (aid, status, result), = results
    assert aid == reply["action_id"] and status == "completed"
    assert result["state"] == "paused" and result["stop_confirmed"] is None and not result["stopped"]
    card.stop()


def test_servo_stop_wait_timeout_does_not_release_or_complete_twice(monkeypatch):
    from rokae.helios import relative_move
    monkeypatch.setattr(relative_move, "SERVO_STOP_WAIT_S", 0)
    card = make(LIVE)
    move = card.relative
    move.reserve_servo(card.cancel)
    notices = []
    move._notify = lambda *event: notices.append(event)
    reply = move.dispatch("stop_move", {})
    move.response_sent(reply["action_id"])
    wait_for(lambda: notices)
    assert notices[0][1] == "error" and not notices[0][2]["stopped"] and move.busy()
    move.finish_servo(card.cancel, confirmed=True)
    wait_for(lambda: not move.base.waiters)
    assert not move.busy() and len(notices) == 1 and not move._responses


def test_servo_stop_waiter_start_failure_still_cancels(monkeypatch):
    card = make(LIVE)
    move = card.relative
    move.reserve_servo(card.cancel)

    def fail(_):
        raise RuntimeError("cannot start waiter")

    monkeypatch.setattr(threading.Thread, "start", fail)
    reply = move.dispatch("stop_move", {})
    assert "error" in reply and "action_id" not in reply and card.cancel.is_set()
    assert move.busy() and not move._responses and not move._stops_pending and not move.base.waiters


def test_reservations_are_scoped_to_base_owner_and_session():
    card, other = make(LIVE), make(LIVE)
    drive = timed_peer(card)
    token, next_token = threading.Event(), threading.Event()
    card.relative.reserve_servo(token)
    other.relative.reserve_servo(next_token)
    drive.finish_servo(token)
    with pytest.raises(ValueError, match="busy"):
        drive.reserve_servo(next_token)
    card.relative.finish_servo(token)
    card.relative.reserve_servo(next_token)
    card.relative.finish_servo(token)
    assert card.relative.busy() and other.relative.busy()
    card.relative.finish_servo(next_token)
    assert not card.relative.busy() and other.relative.busy()
    other.relative.finish_servo(next_token)


def test_servo_occupancy_is_visible_to_timed_peer():
    card = make(LIVE)
    drive = timed_peer(card)
    card.relative.reserve_servo(card.cancel)
    assert drive.busy() and drive.dispatch("info", {})["state"] == "reserved"
    card.relative.finish_servo(card.cancel)
    assert drive.dispatch("info", {})["state"] == "ready"


def test_restart_blocks_all_moves_until_independent_verification(tmp_path, monkeypatch):
    card = make(LIVE, state_dir=tmp_path)
    monkeypatch.setattr(servo, "stationary", lambda *a, **kw: True)

    def lost_worker(*args):
        # The parent can die immediately after launching the SDK process.
        assert (tmp_path / "navi.pending").stat().st_size
        card.confirmed = False
        raise OSError("lost worker")

    card._spawn = lost_worker
    assert card.dispatch("start", LIVE_START)["state"] == "loading"
    card.thread.join(2)
    assert card.fault == "stop_unconfirmed"
    with pytest.raises(RuntimeError, match="unconfirmed"):
        card.stop()
    for config in (LIVE, {}):
        restored = make(config, state_dir=tmp_path)
        drive = timed_peer(restored)
        restored.relative._launch = lambda *_: pytest.fail("unexpected relative move")
        info = restored.dispatch("info", {})
        assert info["stop_basis"] == "restart" and info["stop_confirmed"] is False
        assert drive.dispatch("info", {})["state"] == "reserved"
        for move in (drive, restored.relative):
            reply = move.dispatch("stop_move", {})
            assert reply["state"] == "error" and "action_id" not in reply and not move._responses
        assert restored.dispatch("start", LIVE_START)["state"] == "error"
        assert "error" in drive.dispatch("move", {"vx": .1, "duration_s": 1})
        assert "error" in restored.relative.dispatch("move", {"x_m": .1})
        assert restored.dispatch("stop", {})["state"] == "error"
        assert restored.dispatch("recover", {})["state"] == "error"
        monkeypatch.setattr(servo, "stationary", lambda *_: False)
        args = {"confirm_control_free": True}
        assert restored.dispatch("recover", args)["state"] == "error"
        assert restored.relative.busy()
        if config:
            with pytest.raises(RuntimeError, match="unconfirmed"):
                restored.stop()
    monkeypatch.setattr(servo, "stationary", lambda *_: True)
    info = restored.dispatch("recover", args)
    assert info["state"] == "idle" and info["stop_basis"] == "verified_free"
    assert info["released"] is info["zero_accepted"] is info["stop_confirmed"] is None
    assert restored.dispatch("info", {})["stop_confirmed"] is None
    assert not drive.busy()
    restored.stop()
    clean = make(LIVE, state_dir=tmp_path)
    assert clean.dispatch("info", {})["state"] == "idle"
    clean.stop()


def test_interlock_does_not_truncate_other_data(tmp_path):
    target = tmp_path / "other"
    target.write_bytes(b"unrelated")
    marker = tmp_path / "navi.pending"
    marker.symlink_to(target)
    card = make(LIVE, state_dir=tmp_path)
    assert card.dispatch("info", {})["stop_basis"] == "storage_error"
    assert card.relative.busy() and target.read_bytes() == b"unrelated"


def test_interlock_storage_unavailable_or_already_owned(tmp_path):
    first = make(LIVE, state_dir=tmp_path)
    for directory in (tmp_path, tmp_path / "missing"):
        blocked = make(LIVE, state_dir=directory)
        assert blocked.dispatch("info", {})["stop_basis"] == "storage_error"
        assert blocked.relative.busy()
        assert blocked.dispatch("start", LIVE_START)["state"] == "error"
        assert blocked.dispatch("recover", {"confirm_control_free": True})["state"] == "error"
    first.stop()


@pytest.mark.parametrize("failure", ["arm", "clear"])
def test_interlock_io_error_keeps_base_reserved(tmp_path, monkeypatch, failure):
    card = make(LIVE, state_dir=tmp_path)
    monkeypatch.setattr(servo, "stationary", lambda *a, **kw: True)
    synced = []

    def sync(fd):
        synced.append(fd)
        if failure == "arm" or len(synced) == 2:
            raise OSError("storage unavailable")

    monkeypatch.setattr(servo.os, "fsync", sync)
    launches = []

    def refused(*args):
        launches.append(True)
        raise OSError("simulated spawn failure")

    card._spawn = refused
    card.dispatch("start", LIVE_START)
    card.thread.join(2)
    assert len(launches) == (0 if failure == "arm" else 1)
    assert card.dispatch("info", {})["stop_basis"] == "storage_error"
    assert card.relative.busy() and not card.enabled
    assert card.dispatch("recover", {"confirm_control_free": True})["state"] == "error"
    with pytest.raises(RuntimeError, match="unconfirmed"):
        card.stop()


def test_closed_interlock_during_recovery_keeps_base_reserved(monkeypatch):
    card = locked_servo()
    card.stop_basis = "at_rest"
    monkeypatch.setattr(servo, "stationary", lambda *_: True)
    card.marker.close()
    result = card.dispatch("recover", {"confirm_control_free": True})
    assert result["state"] == "error" and result["stop_basis"] == "storage_error"
    assert result["stop_confirmed"] is False and card.relative.busy() and not card.enabled


def test_race_only_one_of_three_cards_can_acquire():
    from concurrent.futures import ThreadPoolExecutor

    with ThreadPoolExecutor(max_workers=3) as pool:
        for _ in range(30):
            card = make(LIVE)
            drive = timed_peer(card)
            barrier = threading.Barrier(3, timeout=3)

            def compete(owner, gate=barrier, relative=card.relative):
                gate.wait()
                if owner is None:
                    try:
                        relative.reserve_servo(threading.Event())
                        return True
                    except ValueError:
                        return False
                return owner._start(lambda _: setattr(owner, "_proc", object())).get("state") == "running"

            results = list(pool.map(compete, [card.relative, drive, None], timeout=5))
            assert sum(results) == 1


@pytest.mark.parametrize("bad", [
    {"seq": -1}, {"frame": "map"}, {"frame_id": "head"}, {"resource": "head"},
    {"control_interface": {"groups": [{"name": "head"}]}}, {"format": "control/head_velocity"},
    {"control_interface": {"physical_output": False}}, {"dry_run": True},
    {"control_interface": {"joint_names": ["wz", "vy", "vz", "wx", "wy", "vx"]}},
    {"units": {"angular": "deg/s"}}, {"source": "mcp__actucore__navi_head"},
])
def test_misdirected_or_preview_frames_never_drive(clock, bad):
    card = active()
    card._receive(frame(**bad), card.cancel)
    assert card.output == servo.ZERO and card.rejected == 1


@pytest.mark.parametrize("enabled", [False, True])
@pytest.mark.parametrize("grace", [5, 29, 30, 64, 65])
def test_arm_shutdown_warning_is_independent_of_servo_enable(monkeypatch, capsys, enabled, grace):
    monkeypatch.setenv("HELIOS_SERVO_STOP_GRACE_S", str(grace))
    card = make(dict(LIVE, servo_motion_enabled=enabled))
    info = card.dispatch("info", {})
    assert info["servo_stop_grace_s"] == grace
    assert info["motion_enabled"] is (enabled and grace >= 65)
    output = capsys.readouterr().out
    if grace < 30:
        assert output.count("WARNING") == 1
        assert f"budget {grace}s" in output and "HELIOS_SERVO_STOP_GRACE_S" in output
        assert "Arm shutdown" in output and "30s" in output
    else:
        assert "WARNING" not in output


@pytest.mark.parametrize("grace", [0, -1, "invalid", True])
def test_invalid_arm_shutdown_budget_warns_and_stays_unknown(capsys, grace):
    card = make({"servo_stop_grace_s": grace})
    assert card.dispatch("info", {})["servo_stop_grace_s"] is None
    assert "WARNING" in capsys.readouterr().out


def test_disarmed_limits_and_shutdown_budget_are_independent(monkeypatch):
    config = dict(LIVE, servo_motion_enabled=False, servo_max_obs_age_ms=375)
    info = make(config).dispatch("info", {})
    assert info["servo_stop_grace_s"] == 65 and info["limits_profile"] == "configured"
    assert info["dry_run"] and not info["motion_enabled"]
    assert info["control_interface"]["rate"]["max_obs_age_ms"] == 375
    monkeypatch.setenv("HELIOS_SERVO_STOP_GRACE_S", "30")
    info = make(LIVE).dispatch("info", {})
    assert info["servo_stop_grace_s"] == 30 and info["limits_profile"] == "configured"
    assert info["config_error"] and not info["motion_enabled"]
    del config["servo_max_linear_m_s"]
    assert make(config).dispatch("info", {})["limits_profile"] == "dry_run"


def test_standard_periodic_echo_and_dry_limits(clock):
    card = active()
    info = card.dispatch("info", {})
    assert info["limits_profile"] == "dry_run"
    assert make(LIVE).dispatch("info", {})["limits_profile"] == "configured"
    echo = info["control_interface"]
    assert "x-navi" not in echo
    for seq in range(1, 53):
        kwargs = {"control_interface": echo} if seq % 50 == 1 else {}
        card._receive(frame(seq, **kwargs), card.cancel)
        time.sleep(.1)
    assert card.accepted == 52 and not card.rejected


def test_periodic_echo_mismatch_cannot_extend_lease(clock):
    card = active()
    card._receive(frame(50), card.cancel)
    deadline = card.deadline
    changed = dict(card.raw, rate=dict(card.raw["rate"], watchdog_ms=300))
    time.sleep(.10)
    card._receive(frame(51, control_interface=changed), card.cancel)
    assert card.rejected == 1 and card.last_seq == 50 and card.deadline == deadline
    time.sleep(.11)
    card._tick()
    assert card.output == servo.ZERO


@pytest.mark.parametrize("gap_ms", [199, 200, 201])
def test_one_dropped_frame_never_extends_or_restarts_motion(clock, gap_ms):
    card = active()
    card.dry = False
    card._receive(frame(), card.cancel)
    deadline = card.deadline
    time.sleep(.1)
    card._receive(frame(2, obs_stamp_ms=int(time.time() * 1000) - 450), card.cancel)
    assert card.deadline == deadline and card.obs_drops == 1
    clock[0] = deadline + (gap_ms - 200) / 1000
    card._receive(frame(3), card.cancel)
    if gap_ms < 200:
        assert not card.cancel.is_set() and card.last_seq == 3
    else:
        assert card.cancel.is_set() and card.output == servo.ZERO and card.fault == "command_expired"
        assert card.last_seq == 1


def test_negotiated_echo_and_resume_sequence_floor(clock):
    card = active()
    card._receive(frame(10, control_interface=card.raw), card.cancel)
    assert card.accepted == 1
    time.sleep(.11)
    card._receive(frame(10), card.cancel)
    assert card.last["verdict"] == "dropped" and card.dropped == 1
    card._reset()
    time.sleep(.01)
    card._receive(frame(10), card.cancel)
    assert card.dropped == 2 and not card.rejected and card.output == servo.ZERO


def test_due_nonzero_cannot_replace_newer_pending_seq(clock):
    card = active()
    card._receive(frame(1), card.cancel)
    card._receive(frame(4), card.cancel)
    time.sleep(.11)
    card._receive(frame(3), card.cancel)
    card._tick()
    assert card.dropped == 1 and card.first_rejection is None and card.last_seq == 4


def test_deployment_and_per_session_limits_only_tighten():
    card = make(dict(LIVE, chassis_max_linear_m_s=.05, chassis_max_angular_deg_s=4))
    caps = card.raw["limits"]["upper"]
    assert caps[0] == .05 and caps[-1] == pytest.approx(math.radians(4))
    assert card.dispatch("info", {})["limits_clamped"] is True


def test_report_effective_speed_caps_after_environment_override(monkeypatch):
    monkeypatch.setenv("HELIOS_SERVO_MAX_LINEAR_M_S", ".5")
    info = make(LIVE).dispatch("info", {})
    assert info["limits_clamped"] is True
    assert info["control_interface"]["limits"]["upper"][0] == .3
    assert "limits_clamped" not in info["control_interface"]
    monkeypatch.setenv("HELIOS_SERVO_MAX_LINEAR_M_S", ".3")
    assert make(LIVE).dispatch("info", {})["limits_clamped"] is False
    assert make(dict(LIVE, relative_max_angular_deg_s=5)).dispatch("info", {})["limits_clamped"] is True


def test_canvas_topic_is_only_changed_after_admission():
    card = make()
    assert "error" in card.dispatch("start", {"input_topic": "/other", "dry_run": False})
    assert card.topic == servo.TOPIC and card.dry
    assert card.dispatch("start", {"input_topics": [servo.TOPIC]})["input_topic"] == servo.TOPIC
    card.stop()


@pytest.mark.parametrize("args", [{"input_topics": ["/a", "/b"]}, {"input_topics": "/a"},
                                  {"input_topics": ["/b"], "input_topic": "/a"}])
def test_ambiguous_wiring_rejected(args):
    card = make()
    assert card.dispatch("start", args)["state"] == "error" and card.thread is None


def test_resume_keeps_sequence_and_requires_a_new_command(clock):
    card = active()
    card._receive(frame(8), card.cancel)
    card._reset()
    time.sleep(.02)
    card._receive(frame(8), card.cancel)
    assert card.output == servo.ZERO and card.dropped == 1 and not card.rejected
    card._receive(frame(9), card.cancel)
    assert card.output[0] > 0


def test_no_first_command_cancels_live_session(clock):
    card = active()
    card.dry = False
    time.sleep(3.01)
    card._tick()
    assert card.cancel.is_set() and card.fault == "no_command"


@pytest.mark.parametrize("value", [None, math.nan, math.inf, True])
def test_unusable_feedback_cannot_prove_stop(clock, value):
    assert not servo.stationary(lambda: dict(sample(), position=[value, 0., None]))


@pytest.mark.parametrize("feedback", [{"velocity": [1e-8, 0., None]}, {"velocity": [0., -1e-8, None]},
                                      {"yaw_speed": 1e-8}])
def test_nonzero_feedback_is_not_a_confirmed_stop(clock, feedback):
    assert not servo.stationary(lambda: dict(sample(), **feedback))


def test_navi_uses_effective_caps_and_leaves_step_and_expiry_to_sink(clock):
    card = make(dict(LIVE, chassis_max_linear_m_s=.06, servo_max_obs_age_ms=350))
    card._reset()
    card.state = "ready"
    time.sleep(.01)
    now = int(time.time() * 1000)
    # The raw request fits the site limit but exceeds the negotiated chassis limit.
    card._receive(frame(values=[.07, 0, 0, 0, 0, 0]), card.cancel)
    assert card.rejected == 1 and not card.accepted
    # A full-period margin is required even though this observation has not expired.
    values = [.06, 0, 0, 0, 0, 0]
    card._receive(frame(values=values, obs_stamp_ms=now - 250), card.cancel)
    assert card.obs_drops == 1 and not card.accepted
    card._receive(frame(values=values, obs_stamp_ms=now - 249), card.cancel)
    assert card.accepted == 1 and card.output[0] == card.raw["limits"]["max_delta_per_step"][0]
    assert card.deadline - time.monotonic() == pytest.approx(.101, abs=.001)


def test_reject_raw_overspeed_before_slew_limiting_or_consuming_sequence(clock):
    card = active()
    card._receive(frame(1, [5., 0, 0, 0, 0, 0]), card.cancel)
    assert card.rejected == 1 and card.output == servo.ZERO and card.pending is None
    card._receive(frame(1), card.cancel)
    assert card.accepted == 1 and card.output[0] > 0


def test_limit_rejection_does_not_extend_a_live_command(clock):
    card = active()
    card.dry = False
    card._receive(frame(1), card.cancel)
    time.sleep(.1)
    card._receive(frame(2, values=[1., 0, 0, 0, 0, 0]), card.cancel)
    time.sleep(.11)
    card._tick()
    assert card.cancel.is_set() and card.output == servo.ZERO and card.fault == "command_expired"


def test_due_burst_cannot_preempt_zero_or_replace_a_newer_sample(clock):
    card = active()
    card._receive(frame(1), card.cancel)
    card._receive(frame(4), card.cancel)
    card._receive(frame(2), card.cancel)
    assert card.pending["seq"] == 4 and card.dropped == 1 and not card.rejected
    time.sleep(.11)
    card._receive(frame(5, servo.ZERO), card.cancel)
    assert card.output == servo.ZERO and card.pending is None and card.accepted == 2


def test_exception_during_admission_does_not_take_control(monkeypatch):
    nav = Nav()
    health = iter([True, False])
    monkeypatch.setattr(worker, "request", lambda *_: True)
    assert worker.run(nav, None, threading.Event(), lambda: next(health), .1, .25)[0] == "not_admitted"
    assert not nav.calls


@pytest.mark.parametrize("failure", ["write", "zero", "health", "blocked"])
def test_worker_never_reports_failed_braking_as_accepted(monkeypatch, failure):
    nav = Nav()
    sends = nav.send_third_expected_speed

    def write(cmd):
        sends(cmd)
        moving = bool(cmd.linear.x)
        if moving and failure == "blocked":
            raise TimeoutError
        return failure != ("write" if moving else "zero")

    nav.send_third_expected_speed = write
    health = iter([True, True, failure != "health"])
    packets = iter([True, [.04, .1, time.monotonic() + 1, False], None])
    monkeypatch.setattr(worker, "request", lambda *_: next(packets))
    reason, zero, release = worker.run(nav, None, threading.Event(), lambda: next(health), .1, .25)
    assert release and zero == (failure != "zero")
    assert nav.calls[-2:] == [(0., 0.), "release"]
    assert reason == {"write": "write_refused", "zero": "stopped", "health": "chassis_fault",
                      "blocked": "TimeoutError"}[failure]


def test_stop_unconfirmed_locks_timed_motion_until_feedback(monkeypatch):
    card = make(LIVE)
    drive = timed_peer(card)
    token = card.cancel
    card.relative.reserve_servo(token)
    card.dry = False
    card.state = "ready"
    card._reset()
    card.confirmed = False
    monkeypatch.setattr(card, "_live", lambda: None)
    card._run()
    assert card.state == "error" and card.relative.busy()
    assert "error" in drive.dispatch("move", {"vx": .1, "duration_s": 1})
    assert not drive._responses and card.dispatch("stop", {})["stop_confirmed"] is False


@pytest.mark.parametrize("values", [servo.ZERO, None])
def test_watchdog_preserves_prior_fault(clock, values):
    card = active()
    card.dry = False
    card._receive(frame(values=values), card.cancel)
    card.fault = "stale_feedback"
    time.sleep(.4)
    card._tick()
    assert card.cancel.is_set() and card.fault == "stale_feedback"


def locked_servo():
    card = make(LIVE)
    card.relative.reserve_servo(card.cancel, interlocked=True)
    card.dry = card.confirmed = False
    card.state, card.fault = "error", "stop_unconfirmed"
    card.cancel.set()
    return card


def test_recovery_requires_actual_refusal_and_no_writes():
    card = locked_servo()
    card.fault = "control_refused"
    args = {"confirm_control_free": True}
    assert card.dispatch("recover", args)["state"] == "error"
    card.stop_basis, card.writes = "refused", 1
    assert card.dispatch("recover", args)["state"] == "error" and card.relative.busy()


@pytest.mark.parametrize("fault", [None, "command_expired", "stop_unconfirmed"])
def test_driver_exit_reflects_servo_shutdown_after_cleanup(monkeypatch, fault):
    import sys
    from unittest.mock import MagicMock

    from common import logsafe

    monkeypatch.setattr(logsafe, "install", lambda: None)
    from rokae.helios import main as driver

    # Run the entry point with the real bundle and servo but no sockets, ROS or hardware.
    ros = MagicMock()
    for name in ("rclpy", "rclpy.context", "rclpy.executors"):
        monkeypatch.setitem(sys.modules, name, ros)
    for name in ("ThreadingHTTPServer", "start_registration", "CameraSources", "chassis_feedback",
                 "HeliosOdometry", "HeliosEstop", "HeliosJoints", "HeliosBattery", "HeliosCamera",
                 "VisionCapture", "create_depth_card", "HeliosImu", "HeliosJointMove", "HeliosWaist",
                 "ArmTeach", "TrajectoryTeach", "HeliosMic", "HeliosSpeaker"):
        monkeypatch.setattr(driver, name, MagicMock())
    monkeypatch.setattr(driver, "signal", MagicMock())
    monkeypatch.setenv("HELIOS_JOINT_MOVE_ENABLED", "0")
    card = locked_servo() if fault == "stop_unconfirmed" else make(LIVE)
    if fault == "command_expired":
        card.state, card.fault, card.confirmed = "error", fault, True
        card.dry, card.zeroed, card.released = False, True, True
    monkeypatch.setattr(driver, "HeliosBaseServo", lambda *args: card)
    stopped = []
    driver.HeliosJointMove.return_value.stop.side_effect = lambda: stopped.append(
        card.closing and card.cancel.is_set())
    assert driver.main() == (1 if fault == "stop_unconfirmed" else 0)
    assert stopped == [True] and card.relative.busy() == (fault == "stop_unconfirmed")
    driver.create_depth_card.return_value.join.assert_called_once()
    driver.ThreadingHTTPServer.return_value.server_close.assert_called_once()
    ros.shutdown.assert_called_once()


def test_driver_shutdown_reserves_arm_and_servo_time_and_rejects_new_work(monkeypatch):
    service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["rokae-helios"]
    card = locked_servo()
    waits = []
    card.thread = SimpleNamespace(join=lambda timeout: waits.append(timeout), is_alive=lambda: True)
    card.retry_id = "in_flight"
    with pytest.raises(RuntimeError, match="unconfirmed"):
        card.stop()
    assert not card.shutdown_ok
    assert servo.RETRY_TIMEOUT_S + 2.5 < waits[0] <= 30
    assert waits[0] + 30 + 5 <= servo.MIN_STOP_GRACE_S
    assert any(volume.endswith(":/var/lib/helios-teach") for volume in service["volumes"])
    assert service["stop_grace_period"] == "${HELIOS_SERVO_STOP_GRACE_S:-30}s"
    assert "HELIOS_SERVO_STOP_GRACE_S=${HELIOS_SERVO_STOP_GRACE_S:-30}" in service["environment"]
    assert card.relative.busy()
    card.thread = card.retry_id = None
    monkeypatch.setattr(card, "_stop_only", lambda: pytest.fail("new worker during shutdown"))
    assert card.dispatch("retry_stop", {"confirm_exclusive": True})["state"] == "error"
    assert card.dispatch("info", {})["error"] == "stop_unconfirmed"
    idle = make()
    idle.stop()
    assert idle.dispatch("start", {})["state"] == "error" and idle.thread is None


@pytest.mark.parametrize("quiet", [True, False])
def test_shutdown_drains_read_only_recovery(monkeypatch, quiet):
    card = locked_servo()
    card.stop_basis = "at_rest"
    entered, finish = threading.Event(), threading.Event()

    def feedback(read):
        entered.set()
        assert finish.wait(5)
        return quiet

    monkeypatch.setattr(servo, "stationary", feedback)
    with ThreadPoolExecutor(max_workers=2) as pool:
        recovery = pool.submit(card.dispatch, "recover", {"confirm_control_free": True})
        assert entered.wait(2)
        shutdown = pool.submit(card.stop)
        try:
            wait_for(lambda: card.closing)
            assert not shutdown.done() and not card.marker.closed and card.relative.busy()
        finally:
            finish.set()
        if quiet:
            shutdown.result(timeout=2)
            assert recovery.result()["state"] == "idle" and card.confirmed is None
        else:
            with pytest.raises(RuntimeError, match="verify physical stop"):
                shutdown.result(timeout=2)
            assert recovery.result()["recovery_error"] == "stationary_feedback_required"
        assert card.shutdown_ok is quiet and card.relative.busy() is not quiet
        assert card.marker.closed


def test_shutdown_timeout_keeps_recovery_interlock_open(monkeypatch):
    card = locked_servo()
    card.state = "stopping"
    budget = servo.ADMIT_WAIT_S + servo.CLEANUP_WAIT_S + 4
    card.thread = SimpleNamespace(join=lambda timeout: None, is_alive=lambda: False)
    times = iter((0, budget, budget))
    monkeypatch.setattr(servo, "time", SimpleNamespace(monotonic=lambda: next(times)))
    with pytest.raises(RuntimeError, match="operation still in progress"):
        card.stop()
    assert not card.shutdown_ok and not card.marker.closed and card.relative.busy()


def test_shutdown_drains_inflight_retry_and_preserves_operator_result(monkeypatch):
    card = locked_servo()
    events = []
    joining = threading.Event()

    def release():
        assert joining.wait(2)
        events.append("release")
        return "released"

    monkeypatch.setattr(card, "_stop_only", release)
    reply = card.dispatch("retry_stop", {"confirm_exclusive": True})
    assert card.dispatch("info", {})["retry_id"] == reply["retry_id"]
    join = card.thread.join

    def drain(timeout):
        joining.set()
        join(min(timeout, 4))

    monkeypatch.setattr(card.thread, "join", drain)
    card.stop()
    assert card.shutdown_ok
    assert events == ["release"] and card.dispatch("info", {})["retry_id"] == reply["retry_id"]
    assert card.confirmed and card.released and card.zeroed and not card.relative.busy()
    assert not card.thread.is_alive()


def test_refused_recovery_needs_new_rest_evidence_even_after_stale_wake(clock):
    card = locked_servo()
    card.fault, card.stop_basis = "stale_feedback", "refused"
    check = {"confirm_control_free": True}
    frozen = sample()
    card.read = lambda: frozen
    assert card.dispatch("recover", check)["recovery_error"] == "stationary_feedback_required"
    assert card.fault == "stale_feedback" and card.relative.busy()
    fresh_after = time.monotonic() + 1.2
    card.read = lambda: sample() if time.monotonic() >= fresh_after else frozen
    assert card.dispatch("recover", check)["state"] == "idle"
    assert time.monotonic() >= fresh_after + 1 and not card.relative.busy()
    assert card.confirmed is card.zeroed is card.released is None


@pytest.mark.parametrize("failure", ["spawn", "crash", "timeout", "empty", "malformed", "refused",
                                     "unknown_basis", "wrong_status", "wrong_reason", "wrong_type"])
def test_failed_retry_keeps_lock_and_allows_another_attempt(monkeypatch, failure):
    import os
    import subprocess

    card = locked_servo()
    token = card.cancel
    killed = []

    def spawn(child, fd):
        assert child is None
        if failure == "spawn":
            raise OSError
        result = {"stop_confirmed": True, "stop_reason": "stopped", "stop_basis": "released"}
        report = {"status": "cancelled", "result": result}
        if failure == "wrong_status":
            report["status"] = "error"
        elif failure == "wrong_reason":
            result["stop_reason"] = "worker_timeout"
        elif failure == "unknown_basis":
            result["stop_basis"] = "other"
        elif failure in ("refused", "wrong_type"):
            result["stop_confirmed"] = False if failure == "refused" else 1
        os.write(fd, {"empty": b"", "malformed": b"{"}.get(failure, json.dumps(report).encode()))

        def wait(timeout=None):
            if failure == "timeout" and timeout:
                raise subprocess.TimeoutExpired("stop_only", timeout)
            if failure == "timeout":
                killed.append("reaped")
            return int(failure == "crash")

        return SimpleNamespace(wait=wait, kill=lambda: killed.append("kill"))

    monkeypatch.setattr(card, "_spawn", spawn)
    monkeypatch.setattr(servo, "stationary", lambda *a, **kw: True)
    result = retry_stop(card)
    assert result["state"] == "error" and result["recovery_error"] and result["stop_confirmed"] is False
    assert card.cancel is token and card.relative.busy()
    assert card.dispatch("recover", {"confirm_control_free": True})["state"] == "error"
    if failure == "timeout":
        assert killed == ["kill", "reaped"]
    monkeypatch.setattr(card, "_stop_only", lambda: "released")
    assert retry_stop(card)["state"] == "idle" and not card.relative.busy()


def test_failed_retry_cannot_reuse_previous_rest_observation(monkeypatch):
    card = locked_servo()
    monkeypatch.setattr(servo, "stationary", lambda read: True)
    monkeypatch.setattr(card, "_stop_only", lambda: "at_rest")
    assert retry_stop(card)["stop_basis"] == "at_rest"
    monkeypatch.setattr(card, "_stop_only", lambda: None)
    result = retry_stop(card)
    assert result["stop_basis"] is None and result["recovery_error"] == "stop_only_failed"
    assert card.dispatch("recover", {"confirm_control_free": True})["state"] == "error"
    assert card.relative.busy() and card.confirmed is False


def test_retry_serializes_motion_and_checks_feedback_again(monkeypatch):
    card = locked_servo()
    drive = timed_peer(card)
    start, finish = threading.Event(), threading.Event()

    def stop_only():
        start.set()
        assert finish.wait(3)
        return "released"

    monkeypatch.setattr(card, "_stop_only", stop_only)
    card.read = lambda: 1 / 0
    for flag in (None, False, 1, "true"):
        assert card.dispatch("retry_stop", {"confirm_exclusive": flag})["state"] == "error"
    args = {"confirm_exclusive": True}
    reply = card.dispatch("retry_stop", args)
    assert start.wait(2)
    try:
        stopping = card.dispatch("stop", {})
        assert stopping["state"] == "error" and stopping["retry_id"] == reply["retry_id"]
        assert "action_id" not in stopping
        for action in ("start", "resume", "retry_stop", "recover"):
            assert card.dispatch(action, args)["state"] == "error"
        assert "error" in drive.dispatch("move", {"vx": .1, "duration_s": 1})
        assert "error" in card.relative.dispatch("move", {"x_m": .1})
    finally:
        finish.set()
    wait_for(lambda: card.state == "error")
    card.thread.join(2)
    assert card.relative.busy() and card.confirmed is False
    assert card.dispatch("info", {})["retry_id"] == reply["retry_id"]
    assert card.recovery_error == "ZeroDivisionError" and card.stop_basis == "released"
    monkeypatch.setattr(card, "_stop_only", lambda: pytest.fail("duplicate release"))
    monkeypatch.setattr(servo, "stationary", lambda *a, **kw: False)
    assert retry_stop(card)["state"] == "error" and card.relative.busy()
    monkeypatch.setattr(servo, "stationary", lambda *a, **kw: True)
    assert retry_stop(card)["state"] == "idle" and not card.relative.busy()


def test_retry_thread_start_failure_preserves_interlock(monkeypatch):
    card = locked_servo()

    def fail(_):
        raise RuntimeError

    monkeypatch.setattr(threading.Thread, "start", fail)
    assert card.dispatch("retry_stop", {"confirm_exclusive": True})["state"] == "error"
    assert card.thread is card.retry_id is None and card.relative.busy()
    with pytest.raises(RuntimeError, match="unconfirmed"):
        card.stop()


@pytest.mark.parametrize("bad", [None, True, 0, -1, 1.5, 101, 3000])
def test_sdk_timeout_is_explicit_and_bounded_by_navi_period(bad):
    config = dict(LIVE, servo_call_timeout_ms=bad)
    if bad is None:
        del config["servo_call_timeout_ms"]
    card = make(config)
    assert not card.enabled and "servo_call_timeout_ms" in card.config_error
    assert card.dispatch("start", LIVE_START)["state"] == "error"


@pytest.mark.parametrize("raw", ["0", "80.5", "3000", "nan"])
def test_bad_call_timeout_override_cannot_arm(monkeypatch, raw):
    monkeypatch.setenv("HELIOS_SERVO_CALL_TIMEOUT_MS", raw)
    assert not make(LIVE).enabled


@pytest.mark.parametrize("startup_failure", [True, False])
def test_ros_teardown_never_waits_for_callback_under_session_lock(startup_failure):
    card = make()
    detached = []

    def remove(node):
        callback = threading.Thread(target=card._receive, args=(frame(), card.cancel))
        callback.start()
        callback.join(.5)
        detached.append(not callback.is_alive())

    def subscribe(session):
        card.node = SimpleNamespace(destroy_node=lambda: detached.append("destroyed"))
        if startup_failure:
            raise RuntimeError("failed to subscribe")

    card.ros2 = SimpleNamespace(executor_core=SimpleNamespace(remove_node=remove))
    card._subscribe = subscribe
    reply = card.dispatch("start", {})
    if startup_failure:
        assert reply["state"] == "error"
    card.stop()
    assert detached == [True, "destroyed"] and card.node is None and not card.received


@pytest.mark.parametrize("grace", [None, "30", "64", "65.0", "fast"])
def test_short_or_missing_service_grace_blocks_admission(monkeypatch, grace):
    if grace is not None:
        monkeypatch.setenv("HELIOS_SERVO_STOP_GRACE_S", grace)
    config = dict(LIVE)
    del config["servo_stop_grace_s"]
    card = make(config)
    assert not card.enabled and "servo_stop_grace_s" in card.config_error
    assert card.dispatch("info", {})["servo_stop_grace_s"] == (int(grace) if grace in ("30", "64") else None)
    assert card.dispatch("start", LIVE_START)["state"] == "error"
    assert not card.relative.busy() and not card.thread


@pytest.mark.parametrize("topic", ["/actucore/vla/cmd", "/actucore/navi/head_cmd", "/other"])
@pytest.mark.parametrize("dry", [True, False])
def test_wrong_command_topic_refused_before_subscription_or_control(topic, dry):
    card = make(LIVE)
    card._subscribe = lambda _: pytest.fail("unexpected subscription")
    reply = card.dispatch("start", dict(CONFIRM, input_topic=topic, dry_run=dry))
    assert reply["state"] == "error" and "Navi" in reply["error"]
    assert not card.relative.busy() and not card.thread


def test_configured_navi_input_matches_advertisement_and_checks_sender(monkeypatch):
    topic = "/vision/navigation"
    monkeypatch.setenv("HELIOS_SERVO_NAVI_TOPIC", topic)
    card = make()
    tool = card.get_tool()
    assert tool["topic_in"][0]["default_topic"] == topic
    assert tool["inputSchema"]["properties"]["input_topic"]["enum"] == [topic]
    assert "x-navi" not in tool["control_interface"]
    assert card.dispatch("start", {"input_topics": [topic]})["state"] == "ready"
    try:
        card._receive(frame(source="mcp__actucore__vla", chunk={"index": 0, "size": 1}), card.cancel)
        info = card.dispatch("info", {})
        assert info["rejected"] == 1 and info["accepted"] == 0
        assert "source" in info["first_rejection"]["reason"]
    finally:
        card.stop()


@pytest.mark.parametrize("flag", [None, "", "0", "1", "true"])
def test_motion_flag_precedence(monkeypatch, flag):
    if flag is not None:
        monkeypatch.setenv("HELIOS_SERVO_MOTION_ENABLED", flag)
    for configured in (False, True):
        card = make(dict(LIVE, servo_motion_enabled=configured))
        assert card.enabled is (configured if not flag else flag == "1")
        assert card.dispatch("start", {"dry_run": False})["state"] == "error"
        assert card.dry and card.thread is None and not card.relative.busy()


def test_service_opt_in_requires_independent_session_confirmation(monkeypatch):
    service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["rokae-helios"]
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    assert "HELIOS_SERVO_MOTION_ENABLED=${HELIOS_SERVO_MOTION_ENABLED:-}" in service["environment"]
    monkeypatch.setenv("HELIOS_SERVO_STOP_GRACE_S", "65")
    monkeypatch.setenv("HELIOS_SERVO_MOTION_ENABLED", "1")
    for key, value in (("MAX_LINEAR_M_S", ".04"), ("MAX_ANGULAR_RAD_S", ".12"),
                       ("MAX_OBS_AGE_MS", "420"), ("CALL_TIMEOUT_MS", "80")):
        name = "HELIOS_SERVO_" + key
        assert name + "=${" + name + ":-}" in service["environment"]
        monkeypatch.setenv(name, value)
    card = make(config)
    info = card.dispatch("info", {})
    assert info["motion_enabled"] and info["dry_run"] and not info["config_error"]
    assert info["servo_call_timeout_ms"] == 80 and info["servo_stop_grace_s"] == 65
    assert info["control_interface"]["rate"]["max_obs_age_ms"] == 420
    assert info["control_interface"]["limits"]["upper"] == [.04, 0, 0, 0, 0, .12]
    assert "error" in card.dispatch("start", {"dry_run": False})
    assert card.thread is None and not card.relative.busy()
    monkeypatch.setenv("HELIOS_SERVO_MOTION_ENABLED", "0")
    assert not make(LIVE).enabled


@pytest.mark.parametrize("bad", ["", "nan", "inf", "-1", "0", "fast"])
def test_partial_or_invalid_deployment_remains_disarmed(monkeypatch, bad):
    monkeypatch.setenv("HELIOS_SERVO_MOTION_ENABLED", "1")
    monkeypatch.setenv("HELIOS_SERVO_STOP_GRACE_S", "65")
    monkeypatch.setenv("HELIOS_SERVO_MAX_LINEAR_M_S", bad)
    monkeypatch.setenv("HELIOS_SERVO_MAX_ANGULAR_RAD_S", ".12")
    monkeypatch.setenv("HELIOS_SERVO_MAX_OBS_AGE_MS", "420")
    monkeypatch.setenv("HELIOS_SERVO_CALL_TIMEOUT_MS", "80")
    card = make()
    assert not card.enabled and card.dispatch("info", {})["config_error"]
    assert "error" in card.dispatch("start", LIVE_START)
    assert not card.relative.busy() and card.thread is None


@pytest.mark.parametrize("limit", [None, 0, 100, 501, 1000, 123.5, True, "500", math.inf, math.nan])
def test_motion_requires_explicit_bounded_observation_limit(limit):
    config = dict(LIVE, servo_max_obs_age_ms=limit)
    if limit is None:
        del config["servo_max_obs_age_ms"]
    card = make(config)
    assert not card.enabled and "servo_max_obs_age_ms" in card.config_error
    assert "error" in card.dispatch("start", LIVE_START)
    assert not card.relative.busy() and card.thread is None
    assert card.dispatch("start", {})["dry_run"]
    card.stop()


@pytest.mark.parametrize("bad", ["0", "100", "500.5", "1000", "nan"])
def test_invalid_observation_env_disarms_even_with_valid_yaml(monkeypatch, bad):
    monkeypatch.setenv("HELIOS_SERVO_MAX_OBS_AGE_MS", bad)
    assert not make(LIVE).enabled


@pytest.mark.parametrize("bad", [0, -0.1, "0.1", True, None, math.inf, math.nan])
def test_invalid_yaml_limit_does_not_break_bootstrap(bad):
    card = make(dict(LIVE, servo_max_linear_m_s=bad))
    bundle = DriverBundle([card])
    bundle.start_all()
    info = bundle.dispatch("base_servo", {"action": "info"})
    assert info["config_error"] and not info["motion_enabled"]
    assert "error" in card.dispatch("start", LIVE_START)
    assert card.thread is None


@pytest.mark.parametrize("early_ms", [78, 84, 85])
def test_exchange_services_due_frame_between_worker_pulls(clock, early_ms):
    card = active()
    card.dry = False
    origin = time.monotonic()
    # First two arrivals bunch up. Subsequent ones are exactly 100 ms apart.
    events = [(origin + (100 * i - early_ms) / 1000, i + 1) for i in range(1, 30)]
    events.extend((origin + .023 * i, 0) for i in range(1, 131))
    events.sort(reverse=True)
    sent = []
    channel = SimpleNamespace(send=sent.append)
    channel.settimeout = lambda wait: setattr(channel, "timeout", wait)

    def receive(_):
        until = time.monotonic() + channel.timeout
        while events:
            when, seq = events[-1]
            if when > until:
                clock[0] = until
                raise TimeoutError
            events.pop()
            clock[0] = when
            if not seq:
                return b"tick"
            card._receive(frame(seq), card.cancel)
        return b""

    channel.recv = receive
    card._receive(frame(), card.cancel)
    card._exchange(channel, SimpleNamespace(poll=lambda: None))
    assert not card.cancel.is_set() and card.last_seq == 30
    assert len(sent) == 130 and all(json.loads(x) is not None for x in sent)
    time.sleep(.21)
    card._tick()
    assert card.cancel.is_set() and card.fault == "command_expired"


def test_sdk_poll_jitter_does_not_accumulate_into_false_command_expiry(clock):
    card = active()
    card.dry = False
    start = time.monotonic()
    # Nominal 10 Hz producer, one 5 ms early delivery, SDK refresh every 23 ms.
    events = [(i * .1 - (.005 if i == 1 else 0), i + 1) for i in range(100)]
    events.extend((i * .023, 0) for i in range(431))
    for delay, seq in sorted(events):
        clock[0] = start + delay
        if seq:
            card._receive(frame(seq), card.cancel)
        else:
            card._tick()
        assert not card.cancel.is_set(), (delay, card.last_seq, card.fault)
    assert card.last_seq >= 99
    time.sleep(.21)
    card._tick()
    assert card.cancel.is_set() and card.output == servo.ZERO

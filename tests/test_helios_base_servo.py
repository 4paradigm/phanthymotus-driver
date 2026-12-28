"""No DDS, no hardware: run the real sink, lifecycle and VMR loop with local fakes."""

import json
import math
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from common.control import parse_descriptor
from common.vendor_runtime import DriverBundle
from rokae.helios import base_servo as servo
from rokae.helios import base_servo_worker as worker
from rokae.helios.relative_move import HeliosRelativeMove

DRIVER = Path(__file__).resolve().parents[1] / "rokae/helios"
LIVE = {"servo_motion_enabled": True, "servo_max_linear_m_s": 0.1, "servo_max_angular_rad_s": 0.25}


@pytest.fixture(autouse=True)
def isolate_servo_config(monkeypatch):
    for key in LIVE:
        monkeypatch.delenv("HELIOS_" + key.upper(), raising=False)


def make(config=None):
    relative = HeliosRelativeMove({})
    config = {"odometry_sdk_host": "simulated.invalid", **(config or {})}
    card = servo.HeliosBaseServo(config, "test", None, relative, SimpleNamespace(payload=sample))
    card._subscribe = lambda session: None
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
    assert {"name": card.PREFIX, "type": "actuator"} in yaml.safe_load((DRIVER / "driver.yaml").read_text())["cards"]
    docker = (DRIVER / "Dockerfile").read_text()
    assert all(file in docker for file in ("common/control/", "base_servo.py", "base_servo_worker.py"))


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


def test_sequence_expiry_and_large_wall_clock(clock):
    card = active()
    now = time.time() * 1000
    for bad in (frame(stamp_ms=now + 200), frame(obs_stamp_ms=now - 500), "{", "[]"):
        card._receive(bad, card.cancel)
    card._receive(frame(4), card.cancel)
    assert card.accepted == 1 and 0 < card.output[0] < 0.08 and card.output[5] < 0
    assert card.rejected == 4
    time.sleep(.11)
    for seq in (4, 3):
        card._receive(frame(seq), card.cancel)
    assert card.rejected == 6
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
    card._receive(frame(4, obs_stamp_ms=time.time() * 1000 - 450), card.cancel)
    assert card.output[0] > 0
    time.sleep(.051)
    card._tick()
    assert card.output == servo.ZERO


def test_dry_run_lifecycle_no_sdk_and_no_old_frames(monkeypatch):
    card = make()
    monkeypatch.setattr(card, "_live", lambda: pytest.fail("unexpected SDK"))
    assert card.dispatch("start", {"input_topic": "/test/cmd"})["state"] == "ready"
    old = card.cancel
    assert card.relative._servo_cancel is None
    card.dispatch("pause", {})
    card.thread.join(1)
    msg = frame()
    assert card.dispatch("resume", {})["state"] == "ready"
    card._receive(msg, card.cancel)
    card._receive(frame(2), old)
    assert card.received == 1 and card.rejected == 1 and card.output == servo.ZERO
    card.stop()
    assert card.dispatch("stop", {})["state"] == "idle"


@pytest.mark.parametrize("config, args", [
    ({}, {"dry_run": False, "confirm_motion": True}), (LIVE, {"dry_run": False}),
    (LIVE, {"dry_run": False, "confirm_motion": "true"}), (LIVE, {"dry_run": "false"}),
    (LIVE, {"input_topic": "relative"}), (LIVE, {"input_topic": "/cmd//bad"}),
])
def test_invalid_starts_do_not_subscribe(config, args):
    card = make(config)
    card._subscribe = lambda _: pytest.fail("subscription started")
    assert card.dispatch("start", args)["state"] == "error"
    assert card.relative._servo_cancel is None
    assert card.dry and card.topic == servo.TOPIC


def test_explicit_motion_interrupts_servo_and_unconfirmed_stop_blocks():
    card = make(LIVE)
    card.relative.reserve_servo(card.cancel)
    assert "error" in card.relative.dispatch("move", {"x_m": .1})
    assert card.cancel.is_set()
    assert card.relative.dispatch("stop_move", {})["stopped"] is False
    with pytest.raises(ValueError):
        card.relative.reserve_servo(threading.Event())
    card.relative.release_servo(card.cancel)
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


def test_no_replay_after_expiry_or_cancel_during_acquire(monkeypatch):
    monkeypatch.setattr(worker, "request", lambda _, k: True if k == "admit" else [.1, .2, 0., False])
    for cancelled in (True, False):
        nav, event = Nav(), threading.Event()
        if cancelled:
            nav.set_third_speed_ctrl = lambda event=event: event.set() or True
        reason, zero, release = worker.run(nav, None, event, lambda: True, .1, .25)
        assert (reason, zero, release) == ("stopped" if cancelled else "expired", True, True)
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


def test_timeout_during_wake_never_retries_or_writes(monkeypatch):
    nav = Nav()

    def timeout():
        nav.calls.append("timeout")
        raise TimeoutError

    nav.set_third_speed_ctrl = timeout
    monkeypatch.setattr(worker, "request", lambda *_: True)
    assert worker.run(nav, None, threading.Event(), lambda: "waking", .1, .25)[0] == "control_refused"
    assert nav.calls == ["timeout"]


@pytest.mark.parametrize("exit_code,reason", [(None, "worker_startup_timeout"), (1, "worker_startup_failed")])
def test_first_message_failure_is_distinct_from_unconfirmed_release(clock, exit_code, reason):
    card = make(LIVE)

    def receive(_):
        time.sleep(.5)
        raise TimeoutError

    assert card._exchange(SimpleNamespace(recv=receive), SimpleNamespace(poll=lambda: exit_code)) == (
        reason, None, None)
    assert card.confirmed is None


def wait_for(predicate):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.005)
    pytest.fail("timed out waiting for servo state")


@pytest.mark.parametrize("failure", ["none", "release", "stream", "feedback", "no_ack",
                                     "arrived", "unsettled", "denied", "late_reply", "late_no_ack",
                                     "wake", "cancel_wake", "drift_wake"])
def test_sdk_process_with_fake_vendor_modules(tmp_path, monkeypatch, failure):
    """Exercise the shipped worker script, fd passing, stop and ownership, without a network."""
    import subprocess
    import sys

    sdk = Path("/opt/sdk-python/bin/python3.12")
    python = str(sdk) if sdk.is_file() else sys.executable
    if not sdk.is_file() and sys.version_info < (3, 11):
        pytest.skip("worker requires Python -P")
    log = tmp_path / "commands"
    (tmp_path / "py_client_common.py").write_text("""
class ClientConfig: pass
def init_client(config): return True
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
            cb(SimpleNamespace(robot_exception=int(bool(codes)), exceptions=codes))
            time.sleep(.01)
    threading.Thread(target=report,daemon=True).start()
""")
    (tmp_path / "nav.py").write_text(f"""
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
    return {failure != 'denied'} and attempts > {int(waking)}
def send_third_expected_speed(cmd):
    record("drive" if cmd.linear.x or cmd.angular.z else "zero")
    return True
def close_third_speed_ctrl():
    record("release")
    if {failure in ('no_ack', 'late_no_ack')}: raise RuntimeError("lost reply")
    return {failure != 'release'}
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
    start = card.dispatch("start", {"dry_run": False, "confirm_motion": True})
    assert start["state"] == "loading"
    try:
        if waking:
            wait_for(lambda: log.exists() and "acquire" in log.read_text())
            card._receive(frame(100), card.cancel)
            if failure == "cancel_wake":
                card.dispatch("stop", {})
            if failure == "drift_wake":
                card.read = lambda: dict(sample(), position=[.02, 0, None])
        wait_for(lambda: card.state != "loading")
        if failure in ("denied", "cancel_wake", "drift_wake"):
            wait_for(lambda: not card.thread.is_alive())
            assert log.read_text().splitlines() == ["acquire"]
            assert card.fault == "control_refused" and card.confirmed is False
            assert "error" in drive.dispatch("move", {"vx": .1, "duration_s": 1})
            assert card.dispatch("stop", {})["state"] == "error"
            assert card.dispatch("recover", {"confirm_control_free": "true"})["state"] == "error"
            confirmed = {"confirm_control_free": True}
            monkeypatch.setattr(servo, "stationary", lambda read, timeout: False)
            assert card.dispatch("recover", confirmed)["state"] == "error" and card.relative.busy()
            monkeypatch.setattr(servo, "stationary", lambda read, timeout: timeout == 2.)
            result = card.dispatch("recover", confirmed)
            assert result["state"] == "idle" and not card.relative.busy()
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
        if failure == "feedback":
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
        elif failure != "stream":
            assert card.relative.dispatch("move", {"x_m": .1})["state"] == "error"
        wait_for(lambda: not card.thread.is_alive())
        assert log.read_text().splitlines()[-2:] == ["zero", "release"]
        info = card.dispatch("info", {})
        if failure in ("release", "no_ack", "late_no_ack", "unsettled"):
            if failure == "late_no_ack":
                assert info["zero_accepted"] is None and info["released"] is None
            if failure == "unsettled":
                assert info["released"] and info["zero_accepted"] and info["error"] == "stop_unconfirmed"
            assert info["stop_confirmed"] is False
            assert info["state"] == "error" and card.relative._servo_cancel is not None
            assert card.dispatch("resume", {"confirm_motion": True})["state"] == "error"
            assert card.dispatch("recover", {"confirm_control_free": True})["state"] == "error"
            assert "error" in card.relative.dispatch("move", {"x_m": .1})
        else:
            assert info["stop_confirmed"] and info["released"] and info["zero_accepted"], info
            assert card.relative._servo_cancel is None
            if failure == "stream":
                assert info["error"] == "command_expired"
            elif failure == "feedback":
                assert info["error"] == "stale_feedback"
            elif failure == "late_reply":
                assert info["error"] == "TimeoutError" and info["state"] == "error"
                assert log.read_text().splitlines().count("acquire") == 1
            else:
                assert info["state"] == "paused"
                assert card.dispatch("resume", {})["state"] == "error"
    finally:
        if card.confirmed is False and card.state == "error":
            with pytest.raises(RuntimeError, match="unconfirmed"):
                card.stop()
        else:
            card.stop()


def test_stop_during_start_never_acquires(monkeypatch):
    entered, finish = threading.Event(), threading.Event()

    def preflight(read, **kw):
        entered.set()
        return finish.wait(1)

    monkeypatch.setattr(servo, "stationary", preflight)
    monkeypatch.setattr(servo.subprocess, "Popen", lambda *_a, **_kw: pytest.fail("launched after cancel"))
    card = make(LIVE)
    card.dispatch("start", {"dry_run": False, "confirm_motion": True})
    assert entered.wait(1)
    assert card.dispatch("stop", {})["state"] == "stopping"
    finish.set()
    card.thread.join(1)
    assert card.state == "idle" and card.relative._servo_cancel is None


def test_mock_ros_wiring_and_silent_watchdog(monkeypatch):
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
    card = servo.HeliosBaseServo({}, "offline", ros, HeliosRelativeMove({}), SimpleNamespace(payload=sample))
    assert card.dispatch("start", {"input_topic": "/connected/navi"})["state"] == "ready"
    try:
        time.sleep(.005)
        card.node.callback(SimpleNamespace(data=frame(ttl_ms=100)))
        assert card.output[0] > 0.
        wait_for(lambda: card.output == servo.ZERO)
        assert card.last["verdict"] == "hold" and card.writes == 0
    finally:
        card.stop()
    assert calls == ["add", "/connected/navi", "remove", "destroy"]


def test_failed_subscription_releases_reservation():
    card = make(LIVE)

    def raise_error(session):
        raise RuntimeError("subscription failed")

    card._subscribe = raise_error
    assert card.dispatch("start", {"dry_run": False, "confirm_motion": True})["state"] == "error"
    assert card.relative._servo_cancel is None and card.thread is None
    assert card.dry and card.topic == servo.TOPIC


def timed_peer(card):
    from rokae.helios.chassis_move import HeliosChassisMove

    drive = HeliosChassisMove({"chassis_motion_enabled": True})
    drive._enabled = True  # Ignore deployment environment in this local fake.
    drive._launch = lambda *a, **kw: pytest.fail("unexpected hardware worker")
    HeliosRelativeMove.share_base(card.relative, drive)
    return drive


@pytest.mark.parametrize("block", ["_proc", "_stopping", "_stops_pending", "_stop_fault"])
def test_timed_motion_or_unconfirmed_stop_refuses_servo(block):
    card = make(LIVE)
    drive = timed_peer(card)
    setattr(drive, block, True)
    result = card.dispatch("start", {"dry_run": False, "confirm_motion": True})
    assert result["state"] == "error" and not card.relative.busy() and not card.thread
    assert card.dry


@pytest.mark.parametrize("action", ["move", "stop_move"])
def test_timed_request_interrupts_servo_without_queuing_or_false_stop(action):
    card = make(LIVE)
    drive = timed_peer(card)
    token = threading.Event()
    card.relative.reserve_servo(token)
    reply = drive.dispatch(action, {"vx": .1, "duration_s": 1})
    assert token.is_set() and reply["state"] == ("error" if action == "move" else "stopping")
    assert not reply.get("stopped") and not drive._responses
    card.relative.release_servo(threading.Event())
    assert card.relative.busy()
    card.relative.release_servo(token)
    assert not card.relative.busy() and not drive.busy()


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


def test_negotiated_echo_and_resume_sequence_floor(clock):
    card = active()
    card._receive(frame(10, control_interface=card.raw), card.cancel)
    assert card.accepted == 1
    time.sleep(.11)
    card._receive(frame(10), card.cancel)
    assert card.last["verdict"] == "dropped" and card.rejected == 1
    card._reset()
    time.sleep(.01)
    card._receive(frame(10), card.cancel)
    assert card.rejected == 2 and card.output == servo.ZERO


def test_due_nonzero_cannot_replace_newer_pending_seq(clock):
    card = active()
    card._receive(frame(1), card.cancel)
    card._receive(frame(4), card.cancel)
    time.sleep(.11)
    card._receive(frame(3), card.cancel)
    card._tick()
    assert card.rejected == 1 and card.last_seq == 4


def test_deployment_and_per_session_limits_only_tighten():
    card = make(dict(LIVE, chassis_max_linear_m_s=.05, chassis_max_angular_deg_s=4))
    caps = card.raw["limits"]["upper"]
    assert caps[0] == .05 and caps[-1] == pytest.approx(math.radians(4))


def test_canvas_topic_is_only_changed_after_admission():
    card = make()
    assert "error" in card.dispatch("start", {"input_topic": "/other", "dry_run": False})
    assert card.topic == servo.TOPIC and card.dry
    assert card.dispatch("start", {"input_topics": ["/cmd"]})["input_topic"] == "/cmd"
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
    assert card.output == servo.ZERO and card.rejected == 1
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
    assert card.pending["seq"] == 4 and card.rejected == 1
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


def test_service_opt_in_requires_independent_session_confirmation(monkeypatch):
    service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["rokae-helios"]
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    for key, value in (("MOTION_ENABLED", "1"), ("MAX_LINEAR_M_S", ".04"), ("MAX_ANGULAR_RAD_S", ".12")):
        name = "HELIOS_SERVO_" + key
        assert name + "=${" + name + ":-}" in service["environment"]
        monkeypatch.setenv(name, value)
    card = make(config)
    info = card.dispatch("info", {})
    assert info["motion_enabled"] and info["dry_run"] and not info["config_error"]
    assert info["control_interface"]["limits"]["upper"] == [.04, 0, 0, 0, 0, .12]
    assert "error" in card.dispatch("start", {"dry_run": False})
    assert card.thread is None and not card.relative.busy()
    monkeypatch.setenv("HELIOS_SERVO_MOTION_ENABLED", "0")
    assert not make(LIVE).enabled


@pytest.mark.parametrize("bad", ["", "nan", "inf", "-1", "0", "fast"])
def test_partial_or_invalid_deployment_remains_disarmed(monkeypatch, bad):
    monkeypatch.setenv("HELIOS_SERVO_MOTION_ENABLED", "1")
    monkeypatch.setenv("HELIOS_SERVO_MAX_LINEAR_M_S", bad)
    monkeypatch.setenv("HELIOS_SERVO_MAX_ANGULAR_RAD_S", ".12")
    card = make()
    assert not card.enabled and card.dispatch("info", {})["config_error"]
    assert "error" in card.dispatch("start", {"dry_run": False, "confirm_motion": True})
    assert not card.relative.busy() and card.thread is None


@pytest.mark.parametrize("bad", [0, -0.1, "0.1", True, None, math.inf, math.nan])
def test_invalid_yaml_limit_does_not_break_bootstrap(bad):
    card = make(dict(LIVE, servo_max_linear_m_s=bad))
    bundle = DriverBundle([card])
    bundle.start_all()
    info = bundle.dispatch("base_servo", {"action": "info"})
    assert info["config_error"] and not info["motion_enabled"]
    assert "error" in card.dispatch("start", {"dry_run": False, "confirm_motion": True})
    assert card.thread is None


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

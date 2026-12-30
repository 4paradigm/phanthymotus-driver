"""Offline driver contract tests. Neither a real SDK nor a network client is started."""

import asyncio
from contextlib import asynccontextmanager
import json
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from common.vendor_runtime import DriverBundle
from rokae.helios import arm_servo
from rokae.helios.device import HeliosJoints
from rokae.helios.feedback import JOINT_NAMES
from rokae.helios.joint_controller import InexJointController
from test_helios_arm_servo_ik import loopback_ros
from test_helios_servo_model import synthetic_urdf


TOPIC = "/test/ik/cmd"
URL = "ws://fixture.invalid"


def wait_for(predicate):
    until = time.monotonic() + 2
    while not predicate():
        assert time.monotonic() < until, "worker did not reach expected state"
        time.sleep(.003)


def packet(**overrides):
    stamp = time.time_ns() // 1_000_000
    return {**dict(schema="motus.control/1", source="actucore:ik", mode="joint_position",
                   seq=1, dof=7, values=[.2] * 7, stamp_ms=stamp, obs_stamp_ms=stamp, ttl_ms=150),
            **overrides}


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.delenv("HELIOS_ARM_SERVO_ENABLED", raising=False)
    monkeypatch.setenv("HELIOS_INEX_NATIVE_MOTION", "1")
    ros = loopback_ros(monkeypatch)
    client = Mock(url=URL)
    sample = dict(available=True, age_ms=0, frames_received=1, received_at_ms=time.time_ns() // 1_000_000,
                  joints=[dict(name=name, q=.1) for name in JOINT_NAMES])
    client.snapshot.return_value = sample
    model = Mock(return_value=synthetic_urdf())
    monkeypatch.setattr("rokae.helios.device.fetch_model", model)
    joints = HeliosJoints({}, "test", ros, client, Mock())
    ctrl = InexJointController(URL)
    gate = threading.Lock()
    monkeypatch.setattr(ctrl, "motion_artifacts", lambda: [])
    fake = SimpleNamespace(entered=threading.Event(), proceed=threading.Event(), sent=[], uncertain=None)
    fake.proceed.set()

    @asynccontextmanager
    async def session(url, side, limits, status, *, cancelled):
        assert (url, side) == (URL, "left")
        assert ctrl._side == "arm_servo" and gate.locked()
        status(lease_owned=True, release_confirmed=False)
        fake.entered.set()

        async def send(values, deadline_ns, *, cancelled):
            assert deadline_ns > time.monotonic_ns() and not cancelled.is_set()
            status(stop_confirmed=False, mode_exit_confirmed=False)
            fake.sent.append(values)
            return values

        try:
            while not fake.proceed.is_set() and not cancelled.is_set():
                await asyncio.sleep(.002)
            yield SimpleNamespace(measured=lambda: [.12] * 7, send=send)
        finally:
            status(lease_owned=False, stop_confirmed=fake.uncertain != "stop",
                   mode_exit_confirmed=fake.uncertain != "mode", release_confirmed=fake.uncertain != "release")

    monkeypatch.setattr(arm_servo, "servo_session", session)
    card = arm_servo.HeliosArmServo({}, "test", ros, joints=joints, motion_gate=gate, controller=ctrl)
    bundle = DriverBundle([card])
    card.start()

    def call(action, **args):
        return bundle.dispatch("arm_servo", dict(action=action, **args))

    def begin(hardware=False):
        if hardware:
            card.enabled = True
            call("config", dry_run=False)
        call("info")
        return call("start", input_topic=TOPIC)

    def send(**kwargs):
        ros.callbacks[TOPIC](SimpleNamespace(data=json.dumps(packet(**kwargs))))
        return call("info")

    def until(state):
        wait_for(lambda: call("info")["state"] == state)
        return call("info")

    try:
        yield SimpleNamespace(card=card, fake=fake, ros=ros, gate=gate, ctrl=ctrl, call=call, start=begin,
                              send=send, until=until, sample=sample, joints=joints, model=model)
    finally:
        if card.fault:
            with pytest.raises(RuntimeError, match="not confirmed"):
                card.stop()
        else:
            card.stop()
        client.start.assert_not_called()


def test_manifest_and_cold_tool_discovery(rig):
    root = Path(arm_servo.__file__).parent
    manifest = yaml.safe_load((root / "driver.yaml").read_text(encoding="utf-8"))
    assert {"name": "arm_servo", "type": "actuator"} in manifest["cards"]
    assert yaml.safe_load((root / "config.yaml").read_text(encoding="utf-8"))["arm_servo"]["dry_run"] is True
    docker = (root / "Dockerfile").read_text(encoding="utf-8")
    assert "common/control/sink.py" in docker and "servo_session.py" in docker
    definition = rig.card.get_tool()
    assert definition["topic_in"][0]["format"] == "control/joint"
    assert definition["topic_out"][0]["format"] == "state/joint"
    assert definition["inputSchema"]["x-hooks"]["on_interrupt_motion"]["action"] == "pause"
    rig.model.assert_not_called()
    info = rig.call("info")
    assert info["dry_run"] and not info["hardware_enabled"] and URL not in str(info)
    assert rig.ros.latest[info["control_interface"]["urdf_topic"]].data == synthetic_urdf()
    rig.call("config", side="right")
    with pytest.raises(RuntimeError, match="configuration changed"):
        rig.call("start", input_topic=TOPIC)
    assert rig.start()["control_interface"]["joint_names"][0] == "right_joint_1"
    rig.model.assert_called_once()


def test_one_input_and_stable_configuration(rig):
    for args in ({}, {"input_topic": "relative"}, {"input_topic": rig.card.topic},
                 {"input_topic": TOPIC, "input_topics": [TOPIC, "/other"]}):
        with pytest.raises(ValueError):
            rig.call("start", **args)
    with pytest.raises(ValueError):
        rig.call("config", dry_run="false")
    rig.start()
    rig.call("config", side="left", dry_run=True, source="actucore:ik")
    assert rig.call("start", input_topic=TOPIC)["state"] == "waiting"
    with pytest.raises(RuntimeError):
        rig.call("config", side="right")
    with pytest.raises(RuntimeError):
        rig.call("start", input_topic="/other")
    with pytest.raises(ValueError):
        rig.call("start", input_topic=TOPIC, side="right")
    with pytest.raises(RuntimeError):
        rig.joints.dispatch("config", {"_tool_name": "joints", "state_url": "ws://other.invalid"})
    assert not rig.fake.entered.is_set()


@pytest.mark.parametrize("invalid", [
    {"schema": "old"}, {"mode": "eef_pose"}, {"dof": 6}, {"seq": True}, {"source": "someone"},
    {"side": "right"}, {"arm": "arm_r"}, {"frame": "other"}, {"units": {"angle": "deg"}},
    {"angle_unit": "deg"}, {"unit": "degrees"}, {"gripper": .2}, {"joint_names": ["wrong"] * 7},
    {"values": [0] * 6}, {"values": [True] * 7}, {"values": [float("nan")] * 7},
    {"values": [float("inf")] * 7}, {"values": [0] * 6 + [2.61]}, {"values": [-2.61] * 7},
    {"ttl_ms": 151}, {"ttl_ms": 0}, {"obs_stamp_ms": None}, {"obs_stamp_ms": 1},
    {"stamp_ms": 1}, {"stamp_ms": 10**15}, {"obs_stamp_ms": 10**15},
])
def test_bad_first_frame_does_not_open_a_session(rig, invalid):
    rig.start(hardware=True)
    state = rig.send(**invalid)
    assert state["discarded"] == 1 and not state["accepted"] and state["state"] == "waiting"
    assert not rig.fake.entered.is_set() and not rig.gate.locked()


def test_limits_saturate_per_tick_and_never_catch_up():
    limits = dict(max_velocity=[.25] * 6 + [.05], max_delta_per_step=[.001] + [.01] * 6)
    assert arm_servo._step([0] * 7, [-1] * 7, limits, 5.) == pytest.approx([-.001] + [-.0025] * 5 + [-.0005])
    assert arm_servo._step([0] * 7, [1] * 7, limits, 0) == [0] * 7


def test_zero_is_a_live_target_expiry_latches_and_resume_rebases(rig):
    rig.start()
    old = packet(values=[0.] * 7, ttl_ms=85)
    assert rig.send(**old)["accepted"] == 1
    assert rig.send(**old)["discarded"] == 1
    state = rig.until("paused")
    assert .09 < state["preview_rad"][0] < .1 and state["sent"] == 0
    assert not rig.fake.entered.is_set() and rig.ctrl._side is None
    assert rig.send(seq=2)["accepted"] == 1
    with pytest.raises(RuntimeError):
        rig.call("start", input_topic=TOPIC)
    for joint in rig.sample["joints"]:
        joint["q"] = .3
    rig.sample["frames_received"] += 1
    rig.call("resume")
    assert rig.send(**old)["discarded"] == 1
    rig.send(seq=3)
    assert rig.until("running")["preview_rad"][0] > .29
    rig.call("pause")
    rig.until("paused")
    old_callback = rig.ros.callbacks[TOPIC]
    assert rig.call("stop")["state"] == "idle"
    assert TOPIC not in rig.ros.callbacks and not rig.joints._state_url_pinned
    rig.start()
    old_callback(SimpleNamespace(data=json.dumps(packet())))
    assert rig.call("info")["accepted"] == 0


def test_bad_feedback_never_arms_then_stale_during_motion_fails_closed(rig):
    rig.sample["age_ms"] = 301
    rig.start()
    assert rig.send()["discarded"] == 1
    rig.sample["age_ms"] = 0
    rig.send(seq=2)
    rig.until("running")
    rig.sample["available"] = False
    state = rig.until("error")
    assert "stale" in state["reason"] and state["measured_rad"] is None
    with pytest.raises(RuntimeError):
        rig.call("resume")


def test_hardware_gate_and_controller_identity(rig):
    rig.call("config", dry_run=False)
    with pytest.raises(RuntimeError, match="disabled"):
        rig.call("start", input_topic=TOPIC)
    rig.card.enabled = True
    with pytest.raises(RuntimeError, match="info"):
        rig.call("start", input_topic=TOPIC)
    rig.call("info")
    rig.ctrl.url = "ws://other.invalid"
    with pytest.raises(RuntimeError, match="endpoints"):
        rig.call("start", input_topic=TOPIC)
    assert not rig.fake.entered.is_set() and not rig.joints._state_url_pinned


@pytest.mark.parametrize("holder", ["right", "body", "teach"])
def test_preexisting_motion_blocks_servo(rig, holder):
    if holder == "teach":
        rig.gate.acquire()
    else:
        rig.ctrl._reserve(holder)
    rig.start(hardware=True)
    rig.send()
    assert not rig.until("error")["restart_blocked"]
    assert not rig.fake.entered.is_set()
    assert rig.gate.locked() == (holder == "teach")
    assert rig.ctrl._side == (None if holder == "teach" else holder)


def test_fresh_commands_required_after_preparation_and_only_one_writer(rig):
    rig.fake.proceed.clear()
    rig.start(hardware=True)
    rig.send()
    assert rig.fake.entered.wait(1)
    assert rig.send(seq=2)["state"] == "preparing"
    with pytest.raises(RuntimeError, match="arm_servo"):
        rig.ctrl.reserve_servo()
    rig.fake.proceed.set()
    assert rig.until("ready")["accepted"] == 1
    assert rig.send()["discarded"] == 1
    assert rig.fake.sent == []
    rig.send(seq=3)
    status = rig.until("running")
    assert status["lease_owned"] and rig.fake.sent[0] == pytest.approx([.1225] * 7)
    assert status["measured_rad"] == [.1] * 7 and status["preview_rad"] is None
    stopped = rig.until("paused")
    assert stopped["stop_confirmed"] and stopped["release_confirmed"] and stopped["mode_exit_confirmed"]
    assert not rig.gate.locked() and rig.ctrl._side is None
    assert rig.call("stop")["state"] == "idle"


def test_stop_during_preparation_never_sends(rig):
    rig.fake.proceed.clear()
    rig.start(hardware=True)
    rig.send()
    assert rig.fake.entered.wait(1)
    assert rig.call("stop")["state"] == "stopping"
    assert rig.until("idle")["release_confirmed"] and not rig.fake.sent
    assert not rig.gate.locked() and rig.ctrl._side is None


@pytest.mark.parametrize("side", ["left", "right"])
def test_stream_through_real_session_with_simulated_hmi_and_worker(rig, monkeypatch, side):
    from rokae.helios import servo_session
    from test_helios_servo_session import Robot

    robot = Robot()
    robot.limits = 155
    robot.angles[side] = [math.degrees(.1)] * 7
    monkeypatch.setattr(servo_session, "connection", robot.connect)
    monkeypatch.setattr(servo_session, "native_servo", robot.servo)
    monkeypatch.setattr(arm_servo, "servo_session", servo_session.servo_session)
    rig.call("config", side=side)
    rig.start(hardware=True)
    rig.send()
    rig.until("ready")
    assert not robot.commands
    rig.send(seq=2, values=[.106] * 7)
    wait_for(lambda: rig.call("info")["state"] in ("error", "paused") or
             any(isinstance(cmd, list) and cmd[0] > math.degrees(.1) for cmd in robot.commands))
    assert rig.call("info")["state"] == "running", (rig.call("info").get("reason"), robot.commands)
    rig.card.begin_shutdown()
    with pytest.raises(RuntimeError, match="shutdown"):
        rig.call("start", input_topic=TOPIC)
    stopped = rig.until("idle")
    assert stopped["stop_confirmed"] and stopped["release_confirmed"] and stopped["mode_exit_confirmed"]
    assert robot.commands[0] == "start" and robot.commands[-2:] == ["halt", "idle"]
    assert robot.commands[1] == pytest.approx([math.degrees(.1)] * 7)
    assert robot.part == {"left": 1, "right": 2}[side]
    assert not rig.gate.locked() and rig.ctrl._side is None


def test_preserve_first_fault_and_block_inputs_during_cleanup(rig, monkeypatch):
    closing, finish = threading.Event(), threading.Event()

    @asynccontextmanager
    async def broken(url, side, limits, status, *, cancelled):
        async def send(*args, **kwargs):
            raise RuntimeError("publish failed")

        status(lease_owned=True, release_confirmed=False)
        try:
            yield SimpleNamespace(measured=lambda: [.1] * 7, send=send)
        finally:
            closing.set()
            assert finish.wait(1)
            raise RuntimeError("release failed")

    monkeypatch.setattr(arm_servo, "servo_session", broken)
    rig.start(hardware=True)
    rig.send()
    rig.until("ready")
    rig.send(seq=2)
    try:
        assert closing.wait(1)
        state = rig.send(seq=3)
        assert state["state"] == "stopping" and state["accepted"] == 2
        with pytest.raises(RuntimeError):
            rig.call("start", input_topic=TOPIC)
    finally:
        finish.set()
    error = rig.until("error")
    assert error["reason"] == "publish failed" and error["cleanup_error"] == "release failed"
    assert error["restart_blocked"]


def test_preparation_without_fresh_command_releases_lease(rig, monkeypatch):
    monkeypatch.setattr(arm_servo, "READY_TIMEOUT_S", .05)
    rig.start(hardware=True)
    rig.send()
    state = rig.until("paused")
    assert state["release_confirmed"] and "timed out" in state["reason"]
    assert not rig.fake.sent and not rig.gate.locked()


@pytest.mark.parametrize("uncertain", ["stop", "mode", "release"])
def test_unconfirmed_shutdown_holds_both_reservations(rig, uncertain):
    rig.fake.uncertain = uncertain
    rig.start(hardware=True)
    rig.send()
    rig.until("ready")
    rig.send(seq=2)
    rig.until("running")
    rig.call("pause")
    assert rig.until("error")["restart_blocked"]
    assert rig.call("stop")["state"] == "error"
    with pytest.raises(RuntimeError, match="unconfirmed"):
        rig.call("start", input_topic=TOPIC)
    assert rig.gate.locked() and rig.ctrl._side == "arm_servo"

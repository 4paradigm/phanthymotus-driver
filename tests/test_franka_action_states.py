"""Offline contracts for the FR3 read-only action/state recorder source."""

import importlib
import importlib.util
import json
import os
import re
import socket
import subprocess
import time
import sys
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest

from common.vendor_runtime import DriverBundle
from test_franka_driver import DRIVER, discovery, hardware


IP, RIGHT = "192.0.2.3", "192.0.2.4"
INSTANCE = "12-recorder"
NAMES = [*(f"fr3_joint{i}" for i in range(1, 8)), "fr3_gripper"]
Q = [.1, .2, .3, -1.4, .5, 1.6, -.7]
QD = [-.1, -.2, -.3, -1.5, -.5, 1.7, .7]
CONVENTION = "closure_0_open_1_closed"
TOPIC = f"/franka/action_states_{INSTANCE.replace('-', '_')}"


class ReadOnly:
    def __init__(self):
        self.samples = {}
        self.reads = []

    def read_active_state(self, ip):
        self.reads.append(ip)
        return self.samples.get(ip, {})

    def __getattr__(self, name):
        raise AssertionError(f"action_states tried to call manager.{name}")


@pytest.fixture
def ros(monkeypatch, request):
    nodes = []

    class Node:
        def __init__(self, *_args, **_kwargs):
            self.frames = {}
            self.profiles = {}
            self.destroyed = False
            nodes.append(self)

        def create_publisher(self, msg_type, topic, qos):
            assert msg_type is String
            frames = self.frames.setdefault(topic, [])
            self.profiles[topic] = qos
            def publish(msg):
                assert not self.destroyed, "late publication through a destroyed node"
                frames.append(json.loads(msg.data))

            return SimpleNamespace(publish=publish)

        def destroy_node(self):
            self.destroyed = True

    class String:
        pass

    for name, attrs in {
        "rclpy": {}, "rclpy.node": {"Node": Node},
        "rclpy.qos": dict(QoSProfile=SimpleNamespace,
                          ReliabilityPolicy=SimpleNamespace(BEST_EFFORT="best_effort"),
                          HistoryPolicy=SimpleNamespace(KEEP_LAST="keep_last"),
                          DurabilityPolicy=SimpleNamespace(VOLATILE="volatile")),
        "std_msgs": {}, "std_msgs.msg": {"String": String},
    }.items():
        stub = ModuleType(name)
        vars(stub).update(attrs)
        monkeypatch.setitem(sys.modules, name, stub)
    return SimpleNamespace(ctx_core=None, nodes=nodes, live_worker=getattr(request, "param", False))


@pytest.fixture
def modules(monkeypatch, ros):
    monkeypatch.setitem(sys.modules, "hardware", hardware)
    monkeypatch.setitem(sys.modules, "discovery", discovery)
    spec = importlib.util.spec_from_file_location("fr3_device_for_action_test", DRIVER / "device.py")
    device = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, "device", device)
    spec.loader.exec_module(device)
    action_states = importlib.import_module("franka.fr3.action_states")
    if not ros.live_worker:
        # Exact wire tests drive tick directly, without concurrent background samples.
        monkeypatch.setattr(action_states.FrankaActionStatesPlugin, "_publish_loop",
                            lambda self, card, run, period: run.publisher_stop.wait())
    return device, action_states


class Recorder:
    def __init__(self, action_states, ros, controller=None, **options):
        self.arm, self.hand = ReadOnly(), ReadOnly()
        self.wall = 1_780_000_000_000
        self.mono = 10_000_000_000
        self.ros = ros
        self.plugin = action_states.FrankaActionStatesPlugin(
            {}, "franka", ros, arm_manager=self.arm, gripper_manager=self.hand,
            discovery=SimpleNamespace(snapshot=lambda: {"robots": []}), controller_configuration=controller,
            wall_clock=lambda: (self.wall + .25) / 1000,
            monotonic_clock=lambda: self.mono / 1e9,
            **options,
        )
        self.plugin.start()
        self.bundle = DriverBundle([self.plugin])

    def call(self, action, instance=INSTANCE, **fields):
        return self.bundle.dispatch("action_states", dict(action=action, instance_id=instance, **fields))

    def sample(self, *, ip=IP, arm=None, hand=None):
        self.arm.samples[ip] = dict(connected=True, q=Q, q_d=QD, timestamp_ms=self.wall - 8,
                                    captured_ns=self.mono - 20_000_000) | (arm or {})
        self.hand.samples[ip] = dict(connected=True, width=.038, max_width=.08, is_grasped=True,
                                     timestamp_ms=self.wall - 10, sdk_received_ns=self.mono - 30_000_000,
                                     motion={"status": "idle"}) | (hand or {})

    def tick(self, *, advance=0, instance=INSTANCE):
        self.wall += advance
        self.mono += advance * 1_000_000
        return self.plugin.tick(instance)

    def frames(self, leaf):
        return [frame for node in self.ros.nodes for frame in node.frames.get(TOPIC + leaf, [])]

    @property
    def states(self):
        return self.frames("/state/joints")

    @property
    def actions(self):
        return self.frames("/action/joints")


@pytest.fixture
def sensor(modules, ros):
    item = Recorder(modules[1], ros)
    try:
        yield item
    finally:
        item.plugin.stop()


@pytest.fixture
def active(sensor):
    assert sensor.call("config", robot_ip="__manual__", manual_robot_ip=IP)["state"] == "idle"
    assert sensor.call("start")["state"] == "running"
    return sensor


def test_starts_without_data_and_makes_two_recorder_outputs(active):
    info = active.call("info")
    assert info["state"] == "running" and info["observing"] is False
    assert info["robot_type"] == "franka" and info["publish_hz"] == 14.0
    assert isinstance(info.get("message"), str) and info["message"].strip()
    assert {(item["topic"], item["format"]) for item in info["topic_out"]} == {
        (TOPIC + "/state/joints", "state/joint"), (TOPIC + "/action/joints", "control/joint")}
    for output in info["topic_out"]:
        assert re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", output["topic"])
    node, = active.ros.nodes
    for qos in node.profiles.values():
        assert (qos.depth, qos.reliability, qos.history, qos.durability) == (
            1, "best_effort", "keep_last", "volatile")
    active.tick()
    assert active.states == active.actions == []
    active.sample()
    active.tick()
    assert len(active.states) == len(active.actions) == 1
    assert active.call("info")["observing"] is True
    assert active.call("stop")["state"] == "idle"
    assert node.destroyed
    assert active.tick() is None
    assert len(active.states) == len(active.actions) == 1


@pytest.mark.parametrize("ros", [True], indirect=True)
def test_real_publisher_recovers_and_joins_before_destroying_node(sensor, monkeypatch, caplog):
    entered, release = Event(), Event()
    real_tick = sensor.plugin._tick
    attempts = 0

    def sample_after_transient_error(card, run):
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            raise OSError("unexpected test sampling failure")
        if attempts == 3:
            entered.set()
            assert release.wait(2)
        return real_tick(card, run)

    monkeypatch.setattr(sensor.plugin, "_tick", sample_after_transient_error)
    sensor.sample()
    assert sensor.call("start", robot_ip=IP, publish_hz=30)["state"] == "running"
    run = sensor.plugin._cards[INSTANCE].run
    assert run.publisher_thread.daemon
    node, = sensor.ros.nodes
    destroy = node.destroy_node

    def destroy_after_join():
        assert not run.publisher_thread.is_alive()
        destroy()

    monkeypatch.setattr(node, "destroy_node", destroy_after_join)
    with ThreadPoolExecutor(max_workers=1) as pool:
        try:
            assert entered.wait(2)
            assert len(sensor.states) == len(sensor.actions) == 1
            stopped = pool.submit(sensor.call, "stop")
            assert run.publisher_stop.wait(1)
            assert not stopped.done() and not node.destroyed
            assert sensor.call("start", robot_ip=IP)["state"] == "error"
        finally:
            release.set()
        assert stopped.result(timeout=2)["state"] == "idle"
    assert node.destroyed and not run.publisher_thread.is_alive()
    assert len(sensor.states) == len(sensor.actions) == 1
    assert "unexpected test sampling failure" in caplog.text
    assert sensor.call("start", robot_ip=IP, publish_hz=30)["state"] == "running"
    new_run = sensor.plugin._cards[INSTANCE].run
    assert new_run.publisher_thread is not run.publisher_thread
    wait_for_observation(lambda: len(sensor.actions) >= 2)
    assert sensor.actions[1]["seq"] == 2
    assert len(node.frames[TOPIC + "/action/joints"]) == 1


@pytest.mark.parametrize("ros", [True], indirect=True)
def test_worker_self_stop_defers_cleanup_and_suppresses_second_publish(sensor, monkeypatch):
    sensor.sample()
    stopped = Event()
    result = []
    cls = sys.modules["rclpy.node"].Node
    create = cls.create_publisher

    def create_stopping_publisher(node, msg_type, topic, qos):
        publisher = create(node, msg_type, topic, qos)
        if topic.endswith("/state/joints"):
            publish = publisher.publish

            def stop_from_publish(message):
                publish(message)
                result.append(sensor.call("stop")["state"])
                assert not node.destroyed
                assert sensor.call("start", robot_ip=IP)["state"] == "error"
                stopped.set()

            publisher.publish = stop_from_publish
        return publisher

    monkeypatch.setattr(cls, "create_publisher", create_stopping_publisher)
    assert sensor.call("start", robot_ip=IP, publish_hz=10)["state"] == "running"
    run = sensor.plugin._cards[INSTANCE].run
    assert stopped.wait(2)
    run.publisher_thread.join(timeout=1)
    assert not run.publisher_thread.is_alive()
    assert sensor.ros.nodes[0].destroyed
    assert run.node is None and not run.publish
    assert result == ["idle"]
    assert len(sensor.states) == 1 and not sensor.actions


def test_stop_retires_a_tick_waiting_on_a_snapshot(active, monkeypatch):
    active.sample()
    entered, release = Event(), Event()
    read = active.arm.read_active_state

    def blocked(ip):
        entered.set()
        assert release.wait(3)
        return read(ip)

    monkeypatch.setattr(active.arm, "read_active_state", blocked)
    with ThreadPoolExecutor(max_workers=2) as pool:
        ticking = pool.submit(active.tick)
        try:
            assert entered.wait(1)
            stopped = pool.submit(active.call, "stop")
            assert stopped.result(timeout=1)["state"] == "idle"
            assert active.ros.nodes[-1].destroyed
        finally:
            release.set()
        assert ticking.result(timeout=1) is None
    assert active.states == active.actions == []


def test_instance_slug_collision_cannot_open_second_publisher(active):
    assert active.call("start", INSTANCE.replace("-", "_"), robot_ip=IP)["state"] == "error"
    assert len(active.ros.nodes) == 1
    assert active.call("info")["state"] == "running"


def test_wire_fields_share_earliest_observation_but_q_is_not_qd(active):
    active.sample()
    active.tick()
    state, = active.states
    action, = active.actions
    assert state == dict(schema="motus.control/1", kind="joint_state", dof=8, joint_names=NAMES,
                         stamp_ms=active.wall - 30, values=pytest.approx([*Q, .525]),
                         gripper_convention=CONVENTION, telemetry_source="local_fci")
    assert action == dict(schema="motus.control/1", seq=1, stamp_ms=active.wall,
                          obs_stamp_ms=state["stamp_ms"], ttl_ms=500, source="fr3.action_states",
                          priority=50, mode="joint_position", dof=8, names=NAMES, joint_names=NAMES,
                          values=[*QD, 1.], action_source="native_qd_and_gripper_command",
                          gripper_convention=CONVENTION, telemetry_source="local_fci")
    active.wall += 80
    active.mono += 80_000_000
    active.sample()
    active.tick()
    assert active.actions[-1]["seq"] == 2
    assert active.actions[-1]["stamp_ms"] > action["stamp_ms"]
    assert active.states[-1]["stamp_ms"] == active.actions[-1]["obs_stamp_ms"]


@pytest.mark.parametrize("endpoint", ["arm", "hand"])
@pytest.mark.parametrize("clock_key", ["timestamp_ms", "capture"])
def test_both_endpoints_require_strictly_under_500ms(active, endpoint, clock_key):
    for age in (499, 500):
        active.wall += 80
        active.mono += 80_000_000
        key = ("captured_ns" if endpoint == "arm" else "sdk_received_ns") if clock_key == "capture" else clock_key
        aged = active.wall - age if clock_key == "timestamp_ms" else active.mono - age * 1_000_000
        active.sample(**{endpoint: {key: aged}})
        active.tick()
        assert len(active.states) == len(active.actions) == 1
        assert active.call("info")["observing"] is (age < 500)


@pytest.mark.parametrize(("endpoint", "field", "value"), [
    ("arm", "connected", False), ("hand", "connected", False),
    ("arm", "q", [0.] * 6), ("arm", "q_d", [False] * 7),
    ("arm", "q_d", [float("nan")] * 7), ("hand", "width", True),
    ("hand", "width", float("inf")), ("hand", "width", -.0021),
    ("hand", "max_width", 0), ("hand", "is_grasped", 1),
    ("arm", "timestamp_ms", True), ("hand", "timestamp_ms", -1),
    ("arm", "captured_ns", True), ("hand", "sdk_received_ns", "invalid"),
])
def test_bad_samples_publish_neither_stream(active, endpoint, field, value):
    active.sample(**{endpoint: {field: value}})
    active.tick()
    assert active.states == active.actions == []
    assert active.call("info")["observing"] is False


def test_missing_qd_publishes_neither_stream(active):
    active.sample()
    del active.arm.samples[IP]["q_d"]
    active.tick()
    assert active.states == active.actions == []
    assert active.call("info")["observing"] is False


def test_submitted_grasp_and_fully_open_measured_hand_are_distinct(active):
    active.sample(hand={"width": .08, "is_grasped": False,
                        "motion": {"status": "submitted", "target": {"action": "grasp", "width_m": 0.}}})
    active.tick()
    state, = active.states
    action, = active.actions
    assert state["values"] == [*Q, 0.]
    assert action["values"] == [*QD, 1.]


def test_numeric_instance_id_creates_exact_valid_topics(sensor):
    info = sensor.call("start", instance="1", robot_ip=IP)
    assert info["state"] == "running"
    expected = {"/franka/action_states_1/state/joints": "state/joint",
                "/franka/action_states_1/action/joints": "control/joint"}
    assert {item["topic"]: item["format"] for item in info["topic_out"]} == expected
    node, = sensor.ros.nodes
    assert node.frames.keys() == expected.keys()
    assert all(re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", topic) for topic in node.frames)


@pytest.mark.parametrize("endpoint", ["arm", "hand"])
@pytest.mark.parametrize("native", [False, True])
def test_future_raw_or_native_timestamp_is_not_masked_by_old_other_endpoint(active, endpoint, native):
    capture = "captured_ns" if endpoint == "arm" else "sdk_received_ns"
    active.sample(**{endpoint: {capture: active.mono + 1_000_000} if native else {
        "timestamp_ms": active.wall + 1}})
    active.tick()
    assert active.states == active.actions == []


def test_absent_optional_native_timestamps_use_earliest_wall_stamp(active):
    active.sample()
    del active.arm.samples[IP]["captured_ns"], active.hand.samples[IP]["sdk_received_ns"]
    active.tick()
    assert active.states[-1]["stamp_ms"] == active.actions[-1]["obs_stamp_ms"] == active.wall - 10


@pytest.mark.parametrize(("endpoint", "key"), [("arm", "captured_ns"), ("hand", "sdk_received_ns")])
def test_capture_age_floors_fractional_milliseconds(active, endpoint, key):
    active.sample(**{endpoint: {key: active.mono - 499_500_000}})
    active.tick()
    state, = active.states
    action, = active.actions
    assert state["stamp_ms"] == action["obs_stamp_ms"] == active.wall - 499
    active.wall += 80
    active.mono += 80_000_000
    active.sample(**{endpoint: {key: active.mono - 500_000_000}})
    active.tick()
    assert len(active.states) == len(active.actions) == 1
    assert active.call("info")["observing"] is False


def test_same_card_restart_continues_sequence_and_keeps_same_millisecond_samples(active):
    active.sample()
    active.tick()
    active.sample(hand={"motion": {"status": "submitted", "target": {"action": "set_position", "width_m": .08}}})
    active.tick()
    assert active.call("stop")["state"] == "idle"
    assert active.call("start")["state"] == "running"
    active.tick(advance=80)
    assert [item["seq"] for item in active.actions] == [1, 2, 3]
    assert active.actions[0]["stamp_ms"] == active.actions[1]["stamp_ms"]
    assert [item["values"][-1] for item in active.actions] == [1., 0., 0.]
    assert len(active.states) == 3


@pytest.mark.parametrize(("status", "target", "grasped", "expected"), [
    ("submitted", {"action": "set_position", "width_m": .02}, False, .75),
    ("accepted", {"action": "set_position", "width_m": .08}, True, 0),
    ("running", {"action": "set_position", "width_m": .04}, True, .5),
    ("succeeded", {"action": "set_position", "width_m": .02}, False, .75),
    ("running", {"action": "grasp", "width_m": .038}, False, 1),
    ("succeeded", {"action": "grasp", "width_m": .038}, True, 1),
    ("running", {"action": "homing"}, True, 0),
    ("stopping", None, True, 1),
    ("stopping", "invalid", False, 0),
    ("stopping", {"action": "stopmotion"}, True, 0),
    ("stopping", {"action": "grasp", "width_m": .038}, True, 0),
    ("stopping", {"action": "set_position", "width_m": .02}, True, 0),
    ("cancelled", {"action": "set_position", "width_m": .02}, True, 1),
    ("failed", {"action": "grasp", "width_m": .038}, False, 0),
    ("rejected", {"action": "grasp", "width_m": .038}, False, 0),
    ("idle", {}, False, 0),
])
def test_native_gripper_action_precedence(active, status, target, grasped, expected):
    active.sample(hand=dict(is_grasped=grasped, motion=dict(status=status, target=target)))
    active.tick()
    assert active.states[-1]["values"] == pytest.approx([*Q, .525])
    assert active.actions[-1]["values"] == pytest.approx([*QD, expected])


def test_active_and_idle_native_stop_records_are_read_without_issuing_commands(active, modules, monkeypatch):
    backend = importlib.import_module("franka.fr3.gripper_hardware")
    # Initialize the real native parser/session state without a process or worker thread.
    with monkeypatch.context() as patch:
        patch.setattr(hardware.threading.Thread, "start", lambda _: None)
        hand = backend.GripperSession(IP, process_factory=Mock(side_effect=AssertionError("native process")))
    sent = []
    monkeypatch.setattr(hand, "_send_locked", sent.append)
    owner = "existing-control-card"
    hand.register_owner(owner)
    hand._accept(json.dumps(dict(width=.038, max_width=.08, is_grasped=True,
                                 control_ready=True, temperature=32)))
    idle_stop = hand.stop_gripper(owner)
    assert idle_stop["target"] == {"action": "stopmotion"}
    assert idle_stop["status"] == "stopping"

    def observe(expected):
        active.sample(hand={"motion": hand.snapshot()["motion"]})
        active.tick()
        assert active.actions[-1]["values"][-1] == expected
        active.wall += 80
        active.mono += 80_000_000

    observe(0)
    hand._accept_event(dict(event="stop", command_id=idle_stop["command_id"], status="stopped"))
    move_id = hand.command(owner, "set_position", width_m=.02)
    hand._accept_event(dict(event="motion", command_id=move_id, status="running"))
    observe(.75)
    stopping = hand.stop_gripper(owner)
    assert stopping["command_id"] == move_id and stopping["status"] == "stopping"
    assert stopping["target"]["action"] == "set_position"
    observe(0)
    hand._accept_event(dict(event="motion", command_id=move_id, status="cancelled"))
    hand._accept_event(dict(event="stop", command_id=move_id, status="stopped"))
    observe(1)
    assert [record.split()[0] for record in sent] == ["STOP", "MOVE", "STOP"]


@pytest.mark.parametrize("pnp", [False, True])
def test_real_bundle_registers_readonly_recorder_and_shares_managers(modules, ros, monkeypatch, pnp):
    import yaml

    device, action_states = modules
    arm_ip_sync = importlib.import_module("franka.fr3.arm_ip_sync")
    monkeypatch.setitem(sys.modules, "arm_ip_sync", arm_ip_sync)
    monkeypatch.setitem(sys.modules, "pyrealsense2", None)
    monkeypatch.setattr(arm_ip_sync, "read_state", lambda _: {})
    monkeypatch.setattr(arm_ip_sync.ControllerConfiguration, "start", lambda _: None)
    plugins = device.build_plugins({}, "franka", ros, access_configured=lambda: pnp)
    by_name = {plugin.PREFIX: plugin for plugin in plugins if hasattr(plugin, "PREFIX")}
    card, = [plugin for plugin in plugins if isinstance(plugin, action_states.FrankaActionStatesPlugin)]
    bundle = DriverBundle(plugins)
    tool, = [tool for tool in bundle.get_all_tools() if tool["name"] == "action_states"]
    assert tool["type"] == "sensor" and tool["multiInstance"] is True
    fields = tool["configSchema"]["properties"]
    assert ("arm" in fields) is pnp and ("robot_ip" in fields) is not pnp
    assert fields["publish_hz"]["default"] == 14.0
    expected_ip = RIGHT if pnp else IP
    if pnp:
        config = by_name["controller_configuration"]
        config.binding = ("192.0.2.10", {"left": IP, "right": RIGHT})
    for mgr in (by_name["joint_states"]._manager, by_name["gripper"]._manager):
        monkeypatch.setattr(mgr, "read_active_state", Mock(return_value={}))
        for operation in ("acquire", "release"):
            monkeypatch.setattr(mgr, operation, Mock(side_effect=AssertionError(operation)))
    try:
        selection = {"arm": "right"} if pnp else {"robot_ip": "__manual__", "manual_robot_ip": IP}
        args = dict(action="start", instance_id=INSTANCE, **selection)
        assert bundle.dispatch("action_states", args)["state"] == "running"
        card.tick(INSTANCE)
        for mgr in (by_name["joint_states"]._manager, by_name["gripper"]._manager):
            assert mgr.read_active_state.called
            assert {call.args for call in mgr.read_active_state.call_args_list} == {(expected_ip,)}
            mgr.acquire.assert_not_called()
            mgr.release.assert_not_called()
    finally:
        card.stop()
    cards = yaml.safe_load((DRIVER / "driver.yaml").read_text())["cards"]
    assert [row for row in cards if row["name"] == "action_states"] == [
        {"name": "action_states", "type": "sensor"}]


HOST = "pnp@192.0.2.10"
PNP_MODES = [("following", "pnp_teleop_follow"), ("playback_running", "pnp_playback")]


def pnp_frame(**fields):
    return dict(schema="fr3.pnp_telemetry/1", side="right", robot_ip=IP, phase="following",
                source_mode="pnp_teleop_follow", seq=1, observed_ns=1, wall_ms=9_000_000_000_000,
                q=Q, gripper_closure=.525, action_q=QD, action_gripper_closure=.9,
                gripper_convention=CONVENTION) | fields


def wait_for_observation(check):
    deadline = time.monotonic() + 2
    while not check():
        assert time.monotonic() < deadline, "local fixture did not reach expected state"
        time.sleep(.002)


class PipeProcess:
    """No subprocess or SSH: read the real PNP parser's end of a local pipe."""

    def __init__(self):
        reader, self.writer = os.pipe()
        self.stdout = os.fdopen(reader, "rb", buffering=0)
        self.stdin = Mock()
        self.returncode = None
        self.waited = False

    def poll(self):
        return self.returncode

    def terminate(self):
        self.disconnect()

    def kill(self):
        self.disconnect()

    def disconnect(self):
        if self.returncode is None:
            os.close(self.writer)
            self.returncode = 0

    def wait(self, timeout=None):
        self.waited = True
        return self.returncode


@pytest.fixture
def pnp_recorder(modules, ros, monkeypatch):
    def make(*, keys=True, pnp_config=False):
        auth = importlib.import_module("franka.fr3.pnp_initialize")
        identity = SimpleNamespace(is_file=lambda: keys)
        monkeypatch.setattr(auth, "paths", lambda: (identity, identity))
        teach = SimpleNamespace(_hosts={"right": HOST}, _settings={"left_slave_ip": RIGHT, "right_slave_ip": IP})
        controller = SimpleNamespace(snapshot=lambda: ("192.0.2.10", {"left": RIGHT, "right": IP}, "pnp", "")) if pnp_config else None
        process = PipeProcess() if keys else None
        factory = Mock(return_value=process, side_effect=None if keys else AssertionError("unexpected SSH"))
        if process:
            def close():
                process.disconnect()
                process.stdout.close()
            monkeypatch.setattr(process.stdin, "close", process.disconnect)
        recorder = Recorder(modules[1], ros, controller, pnp_teleop=teach, process_factory=factory)
        try:
            yield recorder, process, factory
        finally:
            recorder.plugin.stop()
            if process:
                close()

    from contextlib import contextmanager
    return contextmanager(make)


@pytest.mark.parametrize(("phase", "source"), PNP_MODES)
@pytest.mark.parametrize("with_ip", [False, True])
def test_pnp_modes_map_exact_recorder_pair_and_use_local_time(pnp_recorder, phase, source, with_ip):
    with pnp_recorder(pnp_config=with_ip) as (card, _, factory):
        assert card.call("start", **({"arm": "right"} if with_ip else {"robot_ip": IP}))["state"] == "running"
        wait_for_observation(lambda: factory.called)
        stream = card.plugin._pnp_streams[(HOST, "right")]
        frame = pnp_frame(phase=phase, source_mode=source)
        if not with_ip:
            del frame["robot_ip"]
        assert stream._accept_line(json.dumps(frame).encode())
        received = card.wall
        card.tick(advance=5)
        assert card.states == [dict(schema="motus.control/1", kind="joint_state", dof=8, joint_names=NAMES,
                                    gripper_convention=CONVENTION, telemetry_source=source,
                                    stamp_ms=received, values=[*Q, .525])]
        assert card.actions == [dict(schema="motus.control/1", mode="joint_position", dof=8, names=NAMES,
                                     joint_names=NAMES, gripper_convention=CONVENTION, telemetry_source=source,
                                     action_source=source, source="fr3.action_states", priority=50, ttl_ms=500,
                                     seq=1, stamp_ms=card.wall, obs_stamp_ms=received, values=[*QD, .9])]
        assert card.call("info")["telemetry_source"] == source


@pytest.mark.parametrize("bad", [
    b"", b"not json", b" " * 4097, dict(side="left"), dict(robot_ip=""), dict(robot_ip="172.016.0.2"),
    dict(phase="playback_paused"), dict(source_mode="pnp_playback"), dict(schema="other"),
    dict(q=[True] * 7), dict(q=Q[:6]), dict(action_q=[float("inf")] * 7), dict(gripper_closure=1.1),
    dict(action_gripper_closure=-.001), dict(gripper_convention="wrong"), dict(seq=True),
])
def test_pnp_parser_rejects_bad_records_without_publishing(pnp_recorder, bad):
    with pnp_recorder() as (card, _, factory):
        assert card.call("start", robot_ip=IP)["state"] == "running"
        wait_for_observation(lambda: factory.called)
        line = bad if isinstance(bad, bytes) else json.dumps(pnp_frame(**bad)).encode()
        assert not card.plugin._pnp_streams[(HOST, "right")]._accept_line(line)
        assert card.tick() is None
        assert card.states == card.actions == []


def test_pnp_conflict_no_pair_and_stale_stream_returns_to_local(pnp_recorder):
    with pnp_recorder() as (card, _, factory):
        assert card.call("start", robot_ip=IP)["state"] == "running"
        wait_for_observation(lambda: factory.called)
        stream = card.plugin._pnp_streams[(HOST, "right")]
        assert not stream._accept_line(json.dumps(pnp_frame(robot_ip=RIGHT)).encode())
        assert card.tick() is None  # A valid frame for the wrong robot is not our sample.
        assert stream._accept_line(json.dumps(pnp_frame(seq=2)).encode())
        card.tick(advance=499)
        assert len(card.actions) == 1
        card.sample()
        assert card.tick() is None
        assert card.call("info")["telemetry_source"] is None
        card.tick(advance=1)
        assert [action["telemetry_source"] for action in card.actions] == ["pnp_teleop_follow", "local_fci"]
        card.tick(advance=500)
        assert len(card.actions) == len(card.states) == 2


def test_pnp_ssh_is_pinned_readonly_and_one_process_lives_until_last_card(pnp_recorder):
    with pnp_recorder() as (card, process, factory):
        for name in (INSTANCE, "other"):
            assert card.call("start", instance=name, robot_ip=IP)["state"] == "running"
        wait_for_observation(lambda: factory.called)
        factory.assert_called_once()
        cmd, = factory.call_args.args
        assert cmd[0] == "ssh" and cmd[-4:] == ["--", HOST, "pnp-stream-telemetry", "right"]
        assert {"IdentitiesOnly=yes", "BatchMode=yes", "StrictHostKeyChecking=yes", "ConnectTimeout=4",
                "ServerAliveInterval=2", "ServerAliveCountMax=2"} <= set(cmd)
        assert cmd.count("-i") == 1 and any(x.startswith("UserKnownHostsFile=") for x in cmd)
        for name in ("stdin", "stdout"):
            assert factory.call_args.kwargs[name] == subprocess.PIPE
        assert factory.call_args.kwargs["stderr"] == subprocess.DEVNULL
        assert not factory.call_args.kwargs.get("shell", False)
        card.call("stop")
        assert process.poll() is None and (HOST, "right") in card.plugin._pnp_streams
        card.call("stop", instance="other")
        assert (HOST, "right") not in card.plugin._pnp_streams
        assert process.poll() is not None and process.waited


def test_pnp_missing_keys_does_not_spawn_ssh(pnp_recorder):
    with pnp_recorder(keys=False) as (card, _, factory):
        assert card.call("start", robot_ip=IP)["state"] == "running"
        wait_for_observation(lambda: card.call("info")["pnp_stream_status"] == "missing_keys")
        factory.assert_not_called()
        assert card.tick() is None


@pytest.fixture
def deployment_modules(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER / "deploy" / "pnp-remote"))
    return importlib.import_module


def test_remote_telemetry_converts_and_emits_compact_datagrams(deployment_modules, monkeypatch):
    import numpy as np

    telem = deployment_modules("pnp_telemetry")
    datagram = Mock()
    monkeypatch.setattr(telem.socket, "socket", Mock(return_value=datagram))
    emitter = telem.TelemetryEmitter("right", IP, "following")
    assert telem.closure_from_openness(np.float32(.75)) == .25
    assert telem.closure_from_width(np.float64(.038)) == pytest.approx(.525)
    assert telem.closure_from_command(np.float32(.75)) == .75
    assert telem.closure_from_openness(-.02) == 1
    assert telem.closure_from_width(.085) == 0
    assert telem.closure_from_command(1.02) == 1
    for fn, value in ((telem.closure_from_openness, -.021), (telem.closure_from_width, -.0021),
                      (telem.closure_from_command, 1.021), (telem.closure_from_command, float("nan"))):
        with pytest.raises(ValueError):
            fn(value)
    assert emitter.emit(np.array(Q), .525, np.array(QD), .9, observed_ns=2, wall_ms=3)
    packet, path = datagram.sendto.call_args.args
    assert path.endswith("telemetry-right.sock")
    assert b"\n" not in packet and len(packet) <= 4096
    assert json.loads(packet) == pnp_frame(observed_ns=2, wall_ms=3)
    datagram.setblocking.assert_called_once_with(False)
    assert not emitter.emit(Q[:6], 0, QD, 1)
    assert not emitter.emit(Q, 0, [float("nan")] * 7, 1)
    assert not emitter.emit(Q, -1, QD, 1)
    datagram.sendto.assert_called_once()
    datagram.sendto.side_effect = BlockingIOError()
    assert not emitter.emit(Q, 0, QD, 1)


def test_generated_follow_emits_after_step_without_enabling_recording(deployment_modules, monkeypatch):
    prepare = deployment_modules("prepare_vendor_follow").prepare
    # Include the real upstream patch anchors; only the Follow loop is executed.
    source = '''def untouched(start_pos, joints, env, action, obs, command_joints, np):
    abs_deltas = np.abs(start_pos - joints)
    return (
            start_pos[id_mask],
            joints[id_mask],
    )
    for _ in range(1):
        current_joints = obs["joint_positions"]
        delta = command_joints - current_joints
    if (action - joints > 0.5).any():
        joint_index = np.where(action - joints > 0.8)

def follow(env, agent, args, action):
    save_path = None
    start_time = time.time()
    for _ in range(1):
        obs = env.step(action)
    return obs
'''
    report = Mock(return_value=True)
    telem = deployment_modules("pnp_telemetry")
    monkeypatch.setattr(telem.TelemetryEmitter, "emit", report)
    monkeypatch.setitem(sys.modules, "vendor_alignment", SimpleNamespace(wait_for_follow=Mock()))
    record = Mock()
    monkeypatch.setitem(sys.modules, "vendor_recordings",
                        SimpleNamespace(start_recording=lambda *_: None, record_frame=record))
    monkeypatch.setenv("FR3_ARM_SIDE", "right")
    monkeypatch.setenv("FR3_ROBOT_IP", IP)
    scope = {"time": time}
    exec(compile(prepare(source), "<vendor-fixture>", "exec"), scope)
    obs = {"joint_positions": [*Q, .25]}
    env = SimpleNamespace(get_obs=lambda: obs, step=Mock(return_value=obs))
    raw_action = [*QD, .9]
    scope["follow"](env, object(), SimpleNamespace(data_dir="unused"), raw_action)
    env.step.assert_called_once_with([*QD, .9])
    assert env.step.call_args.args[0] is raw_action and raw_action == [*QD, .9]
    record.assert_not_called()
    report.assert_called_once()
    assert list(report.call_args.args[0]) == Q and report.call_args.args[1] == .75
    assert list(report.call_args.args[2]) == QD and report.call_args.args[3] == .9


def test_playback_hand_rpc_never_blocks_and_drops_timeout_or_stale(deployment_modules, monkeypatch):
    playback = deployment_modules("playback")
    monkeypatch.setattr(playback, "_fresh", lambda stamp: stamp == "fresh")
    timeout, stale, ready, pending = (Mock() for _ in range(4))
    timeout.done.side_effect = [False, True]
    timeout.result.side_effect = TimeoutError()
    stale.result.return_value = SimpleNamespace(timestamp="old", width=.038)
    ready.result.return_value = SimpleNamespace(timestamp="fresh", width=.038)
    query = Mock()
    query.future.side_effect = [timeout, stale, ready, pending]
    probe = playback._HandTelemetry(query, lambda: "empty-rpc")
    assert probe.poll() is None  # Launch first RPC.
    assert probe.poll() is None  # Still pending; do not start another or block.
    assert query.future.call_count == 1
    timeout.result.assert_not_called()
    assert probe.poll() is None  # Timeout.
    assert probe.poll() is None  # Stale.
    assert probe.poll() == pytest.approx(.525)
    assert query.future.call_count == 4
    assert all(call.args == ("empty-rpc",) and call.kwargs == {"timeout": .05}
               for call in query.future.call_args_list)
    for future in (timeout, stale, ready):
        future.result.assert_called_once_with(timeout=0)


def test_playback_emits_only_advancing_unpaused_frames(deployment_modules, monkeypatch):
    import numpy as np

    playback = deployment_modules("playback")
    clock = [0.]
    monkeypatch.setattr(playback, "time", SimpleNamespace(monotonic=lambda: clock[0],
        monotonic_ns=lambda: int(clock[0] * 1e9), sleep=lambda delay: clock.__setitem__(0, clock[0] + delay)))
    monkeypatch.setattr(playback, "_start_backends", Mock())
    monkeypatch.setattr(playback, "stop_vendor", Mock())
    monkeypatch.setattr(playback, "_check_backends", Mock())
    monkeypatch.setattr(playback, "_ready_joints", lambda _: True)
    pause = SimpleNamespace(exists=lambda: .13 < clock[0] < .9)
    monkeypatch.setattr(playback, "PAUSE", pause)
    monkeypatch.setattr(playback, "APPROACH", SimpleNamespace(read_text=lambda: "0"))
    monkeypatch.setattr(playback, "START", SimpleNamespace(read_text=lambda: ".12"))
    report, robot, hand = Mock(), Mock(), Mock()
    robot.grpc_connection.GetRobotState.return_value = SimpleNamespace(joint_positions=Q, joint_velocities=[0.] * 7)
    monkeypatch.setattr(playback, "report", report)
    for name, module in {
        "grpc": SimpleNamespace(insecure_channel=Mock()),
        "polymetis_pb2_grpc": SimpleNamespace(GripperServerStub=Mock()),
        "polymetis_pb2": SimpleNamespace(Empty=Mock()),
        "polymetis": SimpleNamespace(RobotInterface=lambda **_: robot, GripperInterface=lambda **_: hand),
        "torch": SimpleNamespace(tensor=lambda q, **_: SimpleNamespace(numpy=lambda: np.array(q), tolist=lambda: list(q)),
                                 float32="float32"),
        "torchcontrol.planning": SimpleNamespace(generate_joint_space_min_jerk=lambda **_: []),
    }.items():
        monkeypatch.setitem(sys.modules, name, module)
    emitted = []

    def emit(*args, **kwargs):
        assert not pause.exists() and clock[0] >= .12
        emitted.append((clock[0], args))

    emitter = Mock(emit=emit)
    monkeypatch.setattr(deployment_modules("pnp_telemetry"), "Emitter", Mock(return_value=emitter))
    monkeypatch.setattr(playback, "_HandTelemetry", Mock(return_value=Mock(poll=lambda: .525)))
    playback.run(SimpleNamespace(side="right", robot_ip=IP, arm_port=5000, hand_port=5001),
                 np.array([0., 1.]), np.array([[*Q, .9], [*Q, .9]]))
    assert emitted and all(t < .13 or t >= .9 for t, _ in emitted)
    assert any(call.args == ("playback_paused",) for call in report.call_args_list)
    assert all(list(actual) == Q and closure == .525 and action == Q and action_closure == pytest.approx(.9)
               for _, (actual, closure, action, action_closure) in emitted)
    emitter.close.assert_called_once()


def test_remote_unix_stream_bounds_lines_and_cleans_up_on_eof():
    import errno
    import selectors
    import stat
    import tempfile

    # A short pathname fits AF_UNIX on both Linux and macOS.
    with tempfile.TemporaryDirectory(prefix="fr3-", dir="/tmp") as base:
        import pathlib

        path = pathlib.Path(base) / "telemetry-right.sock"
        args = [sys.executable, "-B", "-c", "import sys; from pnp_telemetry import stream; stream('right', root=sys.argv[1])", base]
        with subprocess.Popen(args, cwd=DRIVER / "deploy" / "pnp-remote", stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE) as process:
            try:
                wait_for_observation(path.exists)
                assert stat.S_IMODE(path.stat().st_mode) == 0o600
                with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender:
                    for packet in (b"", b"too\nmany", b"a" * 4097, b'{"ok":true}'):
                        try:
                            sender.sendto(packet, str(path))
                        except OSError as exc:
                            assert len(packet) == 4097 and exc.errno == errno.EMSGSIZE
                with selectors.DefaultSelector() as selector:
                    selector.register(process.stdout, selectors.EVENT_READ)
                    assert selector.select(2)
                    assert process.stdout.readline() == b'{"ok":true}\n'
                process.stdin.close()
                assert process.wait(timeout=2) == 0
                assert not path.exists()
            finally:
                if process.poll() is None:
                    process.kill()


def test_pnp_pipe_eof_invalidates_cached_telemetry(pnp_recorder):
    with pnp_recorder() as (card, process, factory):
        assert card.call("start", robot_ip=IP)["state"] == "running"
        wait_for_observation(lambda: factory.called)
        os.write(process.writer, b" " * 4097 + json.dumps(pnp_frame(seq=9)).encode() + b"\n"
                 + json.dumps(pnp_frame(seq=1, action_gripper_closure=.42)).encode() + b"\n")
        wait_for_observation(lambda: card.call("info")["pnp_stream_status"] == "fresh")
        card.tick()
        assert card.actions[-1]["values"][-1] == .42
        process.disconnect()
        wait_for_observation(lambda: card.call("info")["pnp_stream_status"] == "reconnecting")
        assert card.tick() is None
        assert len(card.states) == len(card.actions) == 1

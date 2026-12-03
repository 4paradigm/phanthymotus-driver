"""Offline contracts for the FR3 read-only action/state recorder source."""

import importlib
import importlib.util
import json
import re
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
def ros(monkeypatch):
    nodes = []

    class Node:
        def __init__(self, *_args, **_kwargs):
            self.frames = {}
            self.profiles = {}
            self.timers = []
            self.destroyed = False
            nodes.append(self)

        def create_publisher(self, msg_type, topic, qos):
            assert msg_type is String
            frames = self.frames.setdefault(topic, [])
            self.profiles[topic] = qos
            return SimpleNamespace(publish=lambda msg: frames.append(json.loads(msg.data)))

        def create_timer(self, period, callback):
            self.timers.append((period, callback))
            return SimpleNamespace(cancel=lambda: None)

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
    return SimpleNamespace(ctx_core=None, executor_core=Mock(), nodes=nodes)


@pytest.fixture
def modules(monkeypatch):
    monkeypatch.setitem(sys.modules, "hardware", hardware)
    monkeypatch.setitem(sys.modules, "discovery", discovery)
    spec = importlib.util.spec_from_file_location("fr3_device_for_action_test", DRIVER / "device.py")
    device = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, "device", device)
    spec.loader.exec_module(device)
    return device, importlib.import_module("franka.fr3.action_states")


class Recorder:
    def __init__(self, action_states, ros, controller=None):
        self.arm, self.hand = ReadOnly(), ReadOnly()
        self.wall = 1_780_000_000_000
        self.mono = 10_000_000_000
        self.ros = ros
        self.plugin = action_states.FrankaActionStatesPlugin(
            {}, "franka", ros, arm_manager=self.arm, gripper_manager=self.hand,
            discovery=SimpleNamespace(snapshot=lambda: {"robots": []}), controller_configuration=controller,
            wall_clock=lambda: (self.wall + .25) / 1000,
            monotonic_clock=lambda: self.mono / 1e9,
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


def test_starts_without_data_and_makes_two_recorder_outputs_on_one_timer(active):
    info = active.call("info")
    assert info["state"] == "running" and info["observing"] is False
    assert info["robot_type"] == "franka"
    assert isinstance(info.get("message"), str) and info["message"].strip()
    assert {(item["topic"], item["format"]) for item in info["topic_out"]} == {
        (TOPIC + "/state/joints", "state/joint"), (TOPIC + "/action/joints", "control/joint")}
    for output in info["topic_out"]:
        assert re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", output["topic"])
    node, = active.ros.nodes
    (period, callback), = node.timers
    assert period == pytest.approx(1 / 14)
    for qos in node.profiles.values():
        assert (qos.depth, qos.reliability, qos.history, qos.durability) == (
            1, "best_effort", "keep_last", "volatile")
    callback()
    assert active.states == active.actions == []
    active.sample()
    callback()
    assert len(active.states) == len(active.actions) == 1
    assert active.call("info")["observing"] is True
    assert active.call("stop")["state"] == "idle"
    assert node.destroyed
    callback()
    assert len(active.states) == len(active.actions) == 1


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
                         gripper_convention=CONVENTION)
    assert action == dict(schema="motus.control/1", seq=1, stamp_ms=active.wall,
                          obs_stamp_ms=state["stamp_ms"], ttl_ms=500, source="fr3.action_states",
                          priority=50, mode="joint_position", dof=8, names=NAMES, joint_names=NAMES,
                          values=[*QD, 1.], action_source="native_qd_and_gripper_command",
                          gripper_convention=CONVENTION)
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

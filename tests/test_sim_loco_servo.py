"""Navi velocity intake through the simulator's public cards and real LocalBackend."""

from __future__ import annotations

import json
import sys
import threading
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from common.control import parse_descriptor
from common.vendor_runtime import DriverBundle
from simulator.generic import loco_servo
from simulator.generic.cards_motion import LocoCard, SwitchModeCard
from simulator.generic.clock import FakeClock
from simulator.generic.geometry import Pose
from simulator.generic.plugins import build_plugins, build_world
from simulator.generic.world import VirtualWorld

TOPIC = "/actucore/navi/cmd"
START = {"input_topic": TOPIC, "instance_id": "base-card"}
ZERO = (0.0,) * 6


class Rig:
    def __init__(self, monkeypatch):
        self.clock = FakeClock(10.)
        self.world = build_world({}, clock=self.clock)
        self.card = loco_servo.LocoServoCard(self.world, {}, "sim", Mock())
        self.bundle = DriverBundle([self.card, LocoCard(self.world, {}, "sim"),
                                    SwitchModeCard(self.world, {}, "sim")])
        monkeypatch.setattr(loco_servo, "_wall_ms", self.wall)
        monkeypatch.setattr(self.card, "_subscribe", self.subscribe)
        # Verify each actual write independently of the scenario event log.
        drive = self.world.drive_servo
        self._commands = []

        def record_drive(session, lin, ang, expires_ms):
            drive(session, lin, ang, expires_ms)
            self._commands.append({"lin": lin, "ang": ang, "expires_ms": expires_ms})

        monkeypatch.setattr(self.world, "drive_servo", record_drive)

    def wall(self):
        return 1_780_000_000_000 + round(self.clock.now() * 1000)

    def subscribe(self, topic):
        self.card._node = Mock()

    def call(self, action, **args):
        return self.bundle.dispatch("loco_servo", {"action": action, **args})

    def start(self, *, live=True):
        if live:
            assert self.call("config", dry_run=False, instance_id="base-card")["state"] == "configured"
        reply = self.call("start", **START)
        assert reply["state"] == "running" and reply["dry_run"] == (not live), reply
        assert reply["topic_in"][0]["topic"] == TOPIC
        self.clock.advance(.005)

    def send(self, seq=1, vx=.3, wz=.45, *, node=None, **changes):
        frame = {"schema": "motus.control/1", "source": "mcp__actucore__navi",
                 "mode": "twist", "seq": seq, "priority": 50, "dof": 6,
                 "values": [vx, 0., 0., 0., 0., wz],
                 "stamp_ms": self.wall(), "obs_stamp_ms": self.wall(), "ttl_ms": 200}
        frame.update(changes)
        self.card._receive(node or self.card._node, SimpleNamespace(data=json.dumps(frame)))

    def advance(self, steps=1):
        for _ in range(steps):
            self.clock.advance(.05)
            self.world.step(.05)
        return self.world.snapshot()

    def commands(self):
        return self._commands.copy()


@pytest.fixture
def rig(monkeypatch):
    return Rig(monkeypatch)


@pytest.fixture
def subscription(rig, monkeypatch):
    # Exercise the real _subscribe and rollback paths without a DDS process.
    node = Mock()
    constructor = Mock(return_value=node)
    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(Node=constructor))
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(
        QoSProfile=Mock(), ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1)))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=str))
    monkeypatch.delattr(rig.card, "_subscribe")
    rig.card._ros2.executor_core.get_nodes.return_value = []
    return node, rig.card._ros2.executor_core, constructor


@pytest.mark.parametrize("failure", ["create_subscription", "add_raised", "add_declined"])
def test_subscription_failure_releases_only_the_orphan(rig, subscription, failure):
    node, executor, constructor = subscription
    if failure == "create_subscription":
        node.create_subscription.side_effect = RuntimeError("subscription failed")
    elif failure == "add_raised":
        executor.add_node.side_effect = RuntimeError("add failed")
    else:
        executor.add_node.return_value = False
    executor.remove_node.side_effect = RuntimeError("not registered")
    rig.call("config", dry_run=False, instance_id="base-card")
    result = rig.call("start", **START)
    assert result["state"] == "error" and result["message"]
    executor.remove_node.assert_not_called()
    node.destroy_node.assert_called_once()
    assert rig.call("info")["state"] == "idle" and not rig.commands()
    executor.add_node.side_effect = executor.remove_node.side_effect = None
    executor.add_node.return_value = True
    constructor.return_value = Mock()
    rig.start()
    rig.send(node=node)
    assert not rig.commands()
    rig.send()
    assert len(rig.commands()) == 1


def test_subscription_orphan_cleanup_preserves_both_errors(rig, subscription):
    node, executor, _ = subscription
    executor.add_node.side_effect = RuntimeError("add failed")
    node.destroy_node.side_effect = [RuntimeError("destroy failed"), None]
    result = rig.call("start", **START)
    assert result["state"] == "error"
    assert "add failed" in result["message"] and "destroy failed" in result["message"]
    executor.remove_node.assert_not_called()
    assert rig.call("stop")["state"] == "idle"
    assert node.destroy_node.call_count == 2


@pytest.mark.parametrize("node_has_executor", [False, True])
def test_partial_executor_add_failure_is_detached(rig, subscription, node_has_executor):
    node, executor, _ = subscription

    def attach_then_raise(new_node):
        executor.get_nodes.return_value = [new_node]
        new_node.executor = executor if node_has_executor else None
        raise RuntimeError("wake failed")

    executor.add_node.side_effect = attach_then_raise
    result = rig.call("start", **START)
    assert result["state"] == "error" and "wake failed" in result["message"]
    executor.remove_node.assert_called_once_with(node)
    node.destroy_node.assert_called_once()
    assert rig.call("info")["state"] == "idle"


@pytest.mark.parametrize("failure", ["detach", "destroy", "both"])
def test_subscription_teardown_failure_brakes_and_retries_only_pending_steps(rig, subscription, failure):
    node, executor, constructor = subscription
    rig.start()
    rig.send()
    rig.advance()
    if failure in ("detach", "both"):
        executor.remove_node.side_effect = [RuntimeError("detach failed"), None]
    if failure in ("destroy", "both"):
        node.destroy_node.side_effect = [RuntimeError("destroy failed"), None]
    result = rig.call("stop")
    assert result["state"] == "error"
    if failure in ("detach", "both"):
        assert "detach failed" in result["message"]
    if failure in ("destroy", "both"):
        assert "destroy failed" in result["message"]
    assert rig.call("info")["state"] == "error"
    assert rig.call("start", **START)["state"] == "error"
    rig.send(seq=2, node=node)
    assert rig.advance(6)["lin"] == 0 and len(rig.commands()) == 1
    assert rig.call("stop")["state"] == "idle"
    assert executor.remove_node.call_count == (1 if failure == "destroy" else 2)
    assert node.destroy_node.call_count == (1 if failure == "detach" else 2)
    constructor.return_value = Mock()
    rig.start(live=False)
    rig.send()
    assert len(rig.commands()) == 1


@pytest.mark.parametrize("layer", ["top", "echo"])
@pytest.mark.parametrize("conflict", [
    {"frame": "map"}, {"frame_id": "odom"}, {"joint_names": list(reversed(loco_servo.AXES))},
    {"mode": "joint_velocity"}, {"dof": 6.0}, {"units": {"linear": "mm/s", "angular": "deg/s"}},
    {"units": None}, {"format": "control/head_velocity"}, {"axes": ["wz", "vx"]},
])
def test_declaration_conflict_brakes_before_slew(rig, layer, conflict):
    rig.start()
    echo = rig.call("info")["control_interface"]
    rig.send()
    if layer == "echo":
        echo.update(conflict)
    rig.send(seq=2, control_interface=echo, **(conflict if layer == "top" else {}))
    assert rig.call("info")["last"]["verdict"] == "rejected"
    assert rig.world.events()[-1]["event"] == "servo_stop"
    assert len(rig.commands()) == 1
    rig.send(seq=2)
    assert len(rig.commands()) == 2 and rig.commands()[-1]["lin"] == pytest.approx(.04)


def test_declaration_matching_echo_and_top_level_fields(rig):
    rig.start()
    echo = rig.call("info")["control_interface"]
    echo["frame_id"] = "base_link"
    rig.send(frame="base_link", frame_id="base_link", mode="twist", units=echo["units"],
             joint_names=echo["joint_names"], control_interface=echo)
    assert rig.call("info")["last"]["submitted_to_world"]


def test_world_stop_revokes_running_subscription(rig):
    rig.start()
    rig.send()
    rig.world.stop()
    rig.send(seq=2)
    assert rig.call("info")["state"] == "error"
    assert rig.advance(5)["lin"] == 0 and len(rig.commands()) == 1


def test_hook_pause_clears_configuration_before_start(rig):
    rig.call("config", dry_run=False, instance_id="base-card")
    hook = rig.card.get_tool()["inputSchema"]["x-hooks"]["on_interrupt_motion"]
    assert rig.call(hook["action"])["state"] == "idle"
    rig.start(live=False)
    rig.send()
    assert not rig.commands()


@pytest.mark.parametrize("bad", ["false", "true", 0, 1, None, {}, []])
def test_config_replay_invalid_boolean_keeps_live_owner_and_original_expiry(rig, bad):
    rig.start()
    node = rig.card._node
    rig.send(ttl_ms=150)
    rig.advance()
    for instance in ("base-card", "base-card", "other-card"):
        result = rig.call("config", dry_run=bad, instance_id=instance)
        assert result["state"] == "error" and "dry_run" in result["message"]
        info = rig.call("info")
        assert info["state"] == "running" and info["dry_run"] is False
        assert rig.card._node is node and len(rig.commands()) == 1
    node.destroy_node.assert_not_called()
    assert rig.advance()["lin"] == pytest.approx(.04)
    rig.send(seq=1, ttl_ms=300)
    assert rig.call("info")["last"]["verdict"] == "dropped"
    assert rig.advance(2)["lin"] == 0 and len(rig.commands()) == 1
    rig.send(seq=2)
    assert len(rig.commands()) == 2 and rig.commands()[-1]["lin"] == pytest.approx(.04)


def test_config_replay_invalid_clears_idle_permission_and_cannot_arm_dry_run(rig):
    rig.call("config", dry_run=False, instance_id="base-card")
    assert rig.call("config", dry_run="false", instance_id="base-card")["state"] == "error"
    rig.start(live=False)
    assert rig.call("config", dry_run=0)["state"] == "error"
    assert rig.call("info")["state"] == "running" and rig.call("info")["dry_run"]
    rig.send()
    assert not rig.commands()


def test_config_replay_cannot_resume_or_cancel_a_fault(rig):
    rig.start()
    rig.send()
    rig.call("pause")
    assert rig.call("config", dry_run=None)["state"] == "error"
    assert rig.call("info")["state"] == "paused"
    rig.send(seq=2)
    assert len(rig.commands()) == 1
    rig.world.set_velocity(-.1, 0.)
    assert rig.call("config", dry_run=0)["state"] == "error"
    assert rig.call("info")["state"] == "error"
    rig.send(seq=3)
    assert len(rig.commands()) == 1 and rig.advance(6)["lin"] < 0


def test_config_replay_valid_dry_run_still_brakes_and_disarms(rig):
    rig.start()
    rig.send()
    rig.advance()
    assert rig.call("config", dry_run="true")["state"] == "error"
    assert rig.call("config", dry_run=True)["dry_run"]
    assert rig.call("info")["state"] == "running"
    rig.send(seq=2)
    assert rig.advance(3)["lin"] == 0 and len(rig.commands()) == 1
    rig.call("config", dry_run=False, instance_id="base-card")
    rig.send(seq=3)
    assert len(rig.commands()) == 1


def test_servo_simulation_limits_lifetime_and_origin(rig):
    assert rig.card._motion is None
    rig.start()
    assert rig.card._motion == rig.world.servo_limits()
    interface = rig.call("info")["control_interface"]
    assert interface["rate"]["source"] == "simulation_defaults"
    parsed = parse_descriptor(interface)
    assert parsed.watchdog_ms == 300 and parsed.max_obs_age_ms == 500
    rig.call("stop")
    assert rig.card._motion is None


@pytest.mark.parametrize("echo_source", ["policy", "other", "policy_head", None])
def test_source_echo_only_matches_the_frame_producer(rig, echo_source):
    rig.start()
    descriptor = rig.call("info")["control_interface"]
    rig.send(source="policy")
    rig.send(seq=2, source="policy", control_interface=dict(descriptor, source=echo_source))
    if echo_source == "policy":
        assert len(rig.commands()) == 2 and rig.call("info")["last"]["submitted_to_world"]
    else:
        assert len(rig.commands()) == 1 and rig.call("info")["last"]["verdict"] == "rejected"
        assert rig.world.events()[-1]["event"] == "servo_stop"


def test_source_echo_low_priority_raw_violation_still_brakes(rig):
    rig.start()
    rig.send()
    rig.advance()
    rig.send(source="policy", priority=1, vx=5.)
    info = rig.call("info")
    assert info["last"]["verdict"] == "rejected" and info["sink"]["holder"] == "mcp__actucore__navi"
    assert len(rig.commands()) == 1 and rig.advance(2)["lin"] == 0


def test_servo_transition_identity_preserves_an_equal_scenario_record(rig):
    rig.start()
    scenario = rig.world.log("servo_velocity", lin=.04, ang=.12)
    marker = rig.world.log("injection", text="unrelated")
    for seq in range(1, 34):
        rig.send(seq=seq, vx=.3 if seq % 2 else 0., wz=.45 if seq % 2 else 0.)
    assert rig.world.events()[:2] == [scenario, marker]


@pytest.mark.parametrize("live", [False, True])
def test_start_retry_keeps_one_subscription_sequence_and_deadline(rig, subscription, live):
    node, executor, constructor = subscription
    rig.start(live=live)
    rig.send(ttl_ms=150)
    rig.advance(2)
    original = rig.commands()
    for args in (START, {"input_topics": [TOPIC], "instance_id": "base-card", "dry_run": not live}):
        reply = rig.call("start", **args)
        assert reply["state"] == "running" and reply["dry_run"] is (not live)
        assert reply["topic_in"][0]["topic"] == TOPIC
    constructor.assert_called_once()
    executor.add_node.assert_called_once_with(node)
    node.destroy_node.assert_not_called()
    rig.send(seq=1, ttl_ms=300)
    assert rig.call("info")["last"]["verdict"] == "dropped" and rig.commands() == original
    assert rig.advance(3)["lin"] == 0
    rig.send(seq=2)
    assert rig.call("info")["last"]["submitted_to_world"] is live
    assert len(rig.commands()) == (2 if live else 0)


@pytest.mark.parametrize("overrides", [
    {"instance_id": "other-card"}, {"input_topic": "/other"}, {"input_topic": "/head_cmd"},
    {"input_topics": [TOPIC, "/other"]}, {"dry_run": "false"}, {"dry_run": True},
])
def test_start_retry_conflict_never_replaces_a_live_owner(rig, overrides):
    rig.start()
    rig.send()
    node = rig.card._node
    reply = rig.call("start", **{**START, **overrides})
    assert reply["state"] == "error" and reply["message"]
    assert rig.call("info")["state"] == "running" and rig.card._node is node
    rig.send(seq=2)
    assert len(rig.commands()) == 2 and rig.commands()[-1]["lin"] == pytest.approx(.08)


def test_start_retry_cannot_activate_dry_run_or_undo_pause(rig):
    rig.start(live=False)
    rig.call("config", dry_run=False, instance_id="base-card")
    assert rig.call("start", **START, dry_run=False)["state"] == "error"
    assert rig.call("start", **START)["dry_run"] is True
    rig.send()
    assert not rig.commands()
    rig.call("stop")
    rig.start()
    rig.send()
    rig.call("pause")
    assert rig.call("start", **START)["state"] == "paused"
    rig.send(seq=2)
    assert len(rig.commands()) == 1
    rig.call("resume")
    rig.advance()
    rig.send(seq=2)
    assert len(rig.commands()) == 2


def test_start_retry_cannot_reclaim_a_revoked_session(rig):
    rig.start()
    rig.send()
    rig.world.set_velocity(-.1, 0.)
    assert rig.call("start", **START)["state"] == "error"
    assert rig.call("info")["state"] == "error"
    rig.send(seq=2)
    assert len(rig.commands()) == 1 and rig.advance(6)["lin"] < 0


def test_start_retry_first_request_must_still_roll_back_if_info_fails(rig, monkeypatch, subscription):
    node, executor, constructor = subscription
    rig.call("config", dry_run=False, instance_id="base-card")
    with monkeypatch.context() as patch:
        patch.setattr(rig.card, "info", Mock(side_effect=RuntimeError("inspection failed")))
        result = rig.call("start", **START)
        assert result["state"] == "error" and "inspection failed" in result["message"]
    assert rig.call("info")["state"] == "idle"
    executor.remove_node.assert_called_once_with(node)
    node.destroy_node.assert_called_once()
    constructor.return_value = Mock()
    rig.start()
    rig.send()
    assert len(rig.commands()) == 1


def test_start_retry_no_instance_id_keeps_legacy_dry_run(rig):
    assert rig.call("start", input_topic=TOPIC)["dry_run"]
    retry = rig.call("start", input_topics=[TOPIC])
    assert retry["state"] == "running" and retry["dry_run"]
    rig.send()
    assert not rig.commands()


def test_start_retry_pause_warns_when_arm_configuration_is_discarded(rig):
    rig.call("config", dry_run=False, instance_id="base-card")
    reply = rig.call("pause")
    assert reply["state"] == "idle" and "配置已作废" in reply["message"]
    assert "配置已作废" not in rig.call("pause")["message"]
    rig.start(live=False)
    rig.send()
    assert not rig.commands()


@pytest.mark.parametrize("layer", ["packet", "echo"])
@pytest.mark.parametrize("units, accepted", [
    ({"linear": "m/s", "angular": "rad/s"}, True), ({"angular": "rad/s"}, True),
    ({"linear": "mm/s"}, False), ({"time": "ms"}, False), ({"angle": "rad"}, False),
    ({"unknown": None}, False), ({}, False), ([], False),
])
def test_supplied_units_checked_individually(rig, layer, units, accepted):
    rig.start()
    descriptor = rig.call("info")["control_interface"]
    frame = {"control_interface": descriptor}
    (descriptor if layer == "echo" else frame)["units"] = units
    rig.send(**frame)
    last = rig.call("info")["last"]
    if accepted:
        assert last["submitted_to_world"] and len(rig.commands()) == 1
    else:
        assert last["verdict"] == "rejected" and not rig.commands()


@pytest.mark.parametrize("case", ["ttl", "observation", "zero", "before_deadline", "takeover"])
def test_world_wait_respects_original_deadline_and_owner(rig, monkeypatch, case):
    rig.start()
    rig.send()
    rig.advance()
    driving = threading.Event()
    original = rig.world.drive_servo

    def signal_drive(*args):
        driving.set()
        return original(*args)

    monkeypatch.setattr(rig.world, "drive_servo", signal_drive)
    args = {"obs_stamp_ms": rig.wall() - 450} if case == "observation" else {"ttl_ms": 50}
    if case == "zero":
        args.update(vx=0., wz=0.)
    # The worker has passed sink.submit but cannot enter drive_servo's lock.
    # Advance only the simulated clock, avoiding a scheduling-dependent sleep.
    with ThreadPoolExecutor(max_workers=1) as pool:
        with rig.world._lock:
            future = pool.submit(rig.send, seq=2, **args)
            assert driving.wait(timeout=3)
            if case == "takeover":
                rig.world.set_velocity(-.1, 0.)
            rig.clock.advance(.03 if case == "before_deadline" else .051)
        future.result(timeout=3)

    info = rig.call("info")
    if case == "takeover":
        assert info["state"] == "error"
        rig.send(seq=3)
        assert len(rig.commands()) == 1 and rig.advance(6)["lin"] < 0
        return
    assert info["state"] == "running"
    if case == "before_deadline":
        assert len(rig.commands()) == 2 and info["last"]["submitted_to_world"]
        assert rig.commands()[-1]["expires_ms"] == pytest.approx(rig.world.servo_time_ms() + 20.)
        rig.clock.advance(.021)
        rig.world.step(.05)
        assert rig.world.events()[-1]["event"] == "servo_stop"
        return
    assert info["last"]["verdict"] == "dropped" and not info["last"]["submitted_to_world"]
    assert "过期" in info["last"]["reason"] and info["last"]["seq"] == 2
    assert rig.world.events()[-1]["event"] == "servo_stop"
    assert len(rig.commands()) == 1 and rig.advance(4)["lin"] == 0
    rig.send(seq=2)
    assert rig.call("info")["last"]["verdict"] == "dropped" and len(rig.commands()) == 1
    rig.send(seq=3)
    assert len(rig.commands()) == 2 and rig.commands()[-1]["lin"] == pytest.approx(.04)
    assert rig.advance()["lin"] > 0


@pytest.mark.parametrize("error", [ValueError("等待仿真锁时指令过期"), TimeoutError("backend"), RuntimeError()])
def test_world_wait_unrelated_failures_still_latch(rig, monkeypatch, error):
    rig.start()
    rig.send()
    with monkeypatch.context() as patch:
        patch.setattr(rig.world, "drive_servo", Mock(side_effect=error))
        rig.send(seq=2)
    info = rig.call("info")
    assert info["state"] == "error" and info["message"]
    rig.send(seq=3)
    assert len(rig.commands()) == 1 and rig.advance(5)["lin"] == 0


def test_info_when_local_backend_limits_unavailable(rig, monkeypatch):
    monkeypatch.setattr(rig.world, "servo_limits", Mock(side_effect=ValueError("no local backend")))
    info = rig.call("info")
    assert info["state"] == "idle" and info["dry_run"] and not info["control_interface"]
    assert "no local backend" in info["message"]
    assert rig.call("start", **START)["state"] == "error"
    assert rig.call("stop")["state"] == "idle"


def test_lost_backend_limits_during_motion_revoke_control(rig, monkeypatch):
    rig.start()
    rig.send()
    rig.advance()
    with monkeypatch.context() as patch:
        patch.setattr(rig.world, "servo_limits", Mock(side_effect=ValueError()))
        info = rig.call("info")
        assert info["state"] == "error" and info["message"] and not info["control_interface"]
    rig.send(seq=2)
    assert rig.advance(5)["lin"] == 0 and len(rig.commands()) == 1
    assert rig.call("stop")["state"] == "idle"
    rig.start()
    rig.send()
    assert len(rig.commands()) == 2


def test_footprint_reports_scenario_geometry_as_estimated(rig):
    rig.world.reset({"motion": {"radius": .37}})
    footprint = rig.call("info")["control_interface"]["footprint"]
    assert footprint["source"] == "estimate" and footprint["half_width"] == .37


def test_default_discovery_and_config_scope(monkeypatch):
    monkeypatch.setattr(VirtualWorld, "start", lambda self: None)
    for cfg, present in (({}, True), ({"plugins": {"loco_servo": {"enabled": False}}}, False),
                         ({"embodiment": {"kind": "arm"}}, False)):
        bundle = DriverBundle(build_plugins(cfg, "sim"))
        assert ("loco_servo" in {t["name"] for t in bundle.get_all_tools()}) == present
        if present:
            tool = next(t for t in bundle.get_all_tools() if t["name"] == "loco_servo")
            assert tool["topic_in"][0]["format"] == "control/velocity"
            assert tool["configSchema"]["properties"]["dry_run"]["default"] is True
            schema = tool["inputSchema"]
            assert set(schema["x-action-params"]) == {"pause", "info"}
            assert schema["x-resource"] == ["base"]
            assert schema["x-hooks"]["on_interrupt_all"] == {"action": "pause"}
            assert schema["x-hooks"]["on_interrupt_motion"] == {"action": "pause"}
            assert bundle.dispatch("loco_servo", {"action": "start", **START})["state"] == "error"


def test_loaded_world_controls_negotiation(rig):
    rig.bundle.start_all()
    info = rig.call("info")
    assert info["dry_run"] and info["state"] == "idle" and not info["topic_in"]
    assert "dry_run" not in info["control_interface"]  # Core negotiates before config replay
    rig.world.reset({"motion": {"max_lin": .25, "max_ang": .4, "radius": .36,
                                "accel": .12, "ang_accel": .54}})
    interface = rig.call("info")["control_interface"]
    parsed = parse_descriptor(interface)
    assert parsed.joint_names == ("vx", "vy", "vz", "wx", "wy", "wz")
    assert parsed.units == {"linear": "m/s", "angular": "rad/s", "time": "s"}
    assert parsed.upper == (.25, 0, 0, 0, 0, .4)
    assert parsed.lower == (-.25, 0, 0, 0, 0, -.4)
    assert parsed.max_delta_per_step[0] == pytest.approx(.012)
    assert parsed.max_delta_per_step[5] == pytest.approx(.054)
    assert parsed.zero_immediate and parsed.frame == "base_link"
    assert interface["footprint"]["half_width"] == interface["footprint"]["half_length"] == .36


@pytest.mark.parametrize("kind", ["arm", "wheeled", "humanoid", "quadruped"])
def test_base_registration_by_embodiment(monkeypatch, kind):
    monkeypatch.setattr(VirtualWorld, "start", lambda self: None)
    bundle = DriverBundle(build_plugins({"embodiment": {"kind": kind}}, "sim"))
    names = {tool["name"] for tool in bundle.get_all_tools()}
    base = {"loco", "loco_servo", "controlled_spatial", "switch_mode"}
    assert {"arm", "model", "sim_report"} <= names
    if kind == "arm":
        assert base.isdisjoint(names)
    else:
        assert base <= names


def test_motion_schema_danger_and_no_model_arming(rig):
    schema = rig.card.get_tool()["inputSchema"]
    assert schema["x-is-dangerous"] is True
    assert set(schema["x-action-params"]) == {"pause", "info"}
    assert set(schema["properties"]["action"]["enum"]) == {"pause", "info", "start", "stop", "resume"}
    assert rig.call("unknown") == {"error": "unknown action: unknown"}


def test_stream_arbitration_uses_priority_per_source_and_honours_expiry(rig):
    rig.start()
    rig.send(ttl_ms=150)
    rig.advance()
    first = rig.commands()
    rig.send(source="mcp__actucore__vla", priority=10, ttl_ms=300)
    dropped = rig.call("info")
    assert dropped["last"]["verdict"] == "dropped" and "outranked" in dropped["last"]["reason"]
    assert dropped["sink"]["holder"] == "mcp__actucore__navi"
    assert rig.commands() == first and rig.advance()["lin"] == pytest.approx(.04)
    assert rig.advance()["lin"] < .04  # original deadline, no renewal by the VLA
    rig.advance(4)
    rig.send(source="mcp__actucore__vla", priority=10)
    assert rig.call("info")["sink"]["holder"] == "mcp__actucore__vla"
    assert len(rig.commands()) == 2 and rig.commands()[-1]["lin"] == pytest.approx(.04)
    rig.send(seq=2, priority=50)
    assert rig.call("info")["sink"]["holder"] == "mcp__actucore__navi"
    rig.send(source="mcp__actucore__vla", seq=1, priority=80)
    assert rig.call("info")["last"]["verdict"] == "dropped" and len(rig.commands()) == 3


def test_stream_arbitration_high_priority_and_independent_sequences(rig):
    rig.start()
    rig.send(seq=27)
    rig.send(seq=1, source="sim_policy", priority=60, vx=0.)
    info = rig.call("info")
    assert info["sink"]["holder"] == "sim_policy" and info["last"]["submitted_to_world"]
    assert rig.commands()[-1]["lin"] == 0
    rig.send(seq=28, source="mcp__actucore__navi")
    assert rig.call("info")["last"]["verdict"] == "dropped"
    assert len(rig.commands()) == 2
    rig.send(seq=28, priority=70)
    assert rig.call("info")["last"]["submitted_to_world"] and len(rig.commands()) == 3


@pytest.mark.parametrize("source", [None, False, 1, {}, "", "  ", " policy", "policy ", "navi\nhead",
                                    "mcp__actucore__navi_head", "other_head", "OTHER_HEAD", "head"])
def test_stream_rejects_bad_or_head_source_even_with_pure_yaw(rig, source):
    rig.start()
    rig.send()
    rig.send(seq=2, source=source, priority=100, vx=0.)
    assert rig.call("info")["last"]["verdict"] == "rejected"
    assert rig.world.events()[-1]["event"] == "servo_stop" and len(rig.commands()) == 1


@pytest.mark.parametrize("conflict", [
    {"format": "control/head_velocity"}, {"frame_id": "map"}, {"resource": "head"},
    {"groups": [{"name": "yaw", "resource": "head"}]}, {"groups": None},
    {"mode": "position"}, {"axes": ["wz", "vx"]}, {"units": {"linear": "mm/s"}},
])
@pytest.mark.parametrize("layer", ["packet", "echo"])
def test_stream_foreign_source_cannot_hide_conflicts(rig, layer, conflict):
    rig.start()
    interface = rig.call("info")["control_interface"]
    rig.send()
    if layer == "echo":
        interface.update(conflict)
    rig.send(seq=2, source="alternate", priority=100, vx=0., control_interface=interface,
             **(conflict if layer == "packet" else {}))
    assert rig.call("info")["last"]["verdict"] == "rejected"
    assert rig.world.events()[-1]["event"] == "servo_stop" and len(rig.commands()) == 1


def test_stream_refuses_the_head_port_at_start(rig):
    rig.call("config", dry_run=False, instance_id="base-card")
    assert rig.call("start", input_topic="/actucore/navi/head_cmd", instance_id="base-card")["state"] == "error"
    assert rig.call("info")["state"] == "idle" and not rig.commands()


@pytest.mark.parametrize("mode", ["normal", "stand"])
def test_stream_repeated_mode_preserves_velocity_owner(rig, mode):
    rig.world.set_mode(mode)
    rig.start()
    rig.send()
    rig.bundle.dispatch("switch_mode", {"action": mode})
    assert rig.call("info")["state"] == "running"
    rig.send(seq=2)
    assert len(rig.commands()) == 2 and rig.advance()["lin"] > 0
    rig.bundle.dispatch("switch_mode", {"action": "normal" if mode == "stand" else "stand"})
    assert rig.call("info")["state"] == "error"
    rig.send(seq=3)
    assert len(rig.commands()) == 2


def test_repeat_stand_keeps_pending_action_and_one_completion(rig, monkeypatch):
    complete = Mock()
    monkeypatch.setattr("simulator.generic.cards_motion.acp.notify", complete)
    first = rig.bundle.dispatch("switch_mode", {"action": "stand"})
    assert first["state"] == "running" and first["action_id"]
    assert rig.bundle.dispatch("switch_mode", {"action": "stand"}) == first
    complete.assert_not_called()
    rig.advance()
    complete.assert_called_once()
    assert complete.call_args.args[:2] == (first["action_id"], "completed")
    rig.start()
    rig.send()
    assert rig.bundle.dispatch("switch_mode", {"action": "stand"}) == {"state": "idle", "mode": "stand"}
    assert rig.advance()["lin"] > 0
    complete.assert_called_once()


def test_stream_event_log_retains_scenario_and_only_bounded_transitions(rig):
    rig.start()
    first = rig.world.log("arrive", label="first")
    for seq in range(1, 301):
        rig.send(seq=seq, vx=0., wz=.1 if seq % 2 else .2)
        rig.clock.advance(.1)
    assert len(rig.commands()) == 300
    assert [e["event"] for e in rig.world.events()] == ["arrive", "servo_velocity"]
    rig.send(seq=301, vx=0., wz=0.)
    for seq in range(302, 402):
        rig.send(seq=seq, vx=0., wz=0.)
    assert [e["event"] for e in rig.world.events()] == ["arrive", "servo_velocity", "servo_stop"]
    marker = rig.world.log("injection", text="keep")
    for seq in range(402, 602):
        rig.send(seq=seq, vx=0., wz=.1 if seq % 2 == 0 else 0.)
        rig.clock.advance(.1)
    events = rig.world.events()
    assert events[:2] == [first, marker] and len(events) <= 34
    assert events[-1]["event"] == "servo_stop" and len(rig.commands()) == 601
    assert rig.world.snapshot()["event_count"] == len(events)
    rig.world.reset({})
    assert not rig.world.events()


@pytest.mark.parametrize("key", ["radius", "max_lin", "max_ang", "accel", "ang_accel"])
def test_invalid_motion_keeps_status_available_but_refuses_start(rig, key):
    rig.world.reset({"motion": {key: 0.0}})
    info = rig.call("info")
    assert info["state"] == "idle" and info["dry_run"]
    assert not info.get("control_interface") and info["message"]
    rig.call("config", dry_run=False, instance_id="base-card")
    assert rig.call("start", **START)["state"] == "error"
    assert rig.call("stop")["state"] == "idle"
    assert not rig.commands()


@pytest.mark.parametrize("reason", ["duplicate", "late_command", "stale_observation"])
def test_lease_preserved_by_dropped_frames(rig, reason):
    rig.start()
    rig.send()
    rig.advance()
    if reason == "duplicate":
        rig.send(seq=1)
    elif reason == "late_command":
        stamp = rig.wall() - 50
        rig.send(seq=2, stamp_ms=stamp, obs_stamp_ms=stamp, ttl_ms=50)
    else:
        rig.send(seq=2, obs_stamp_ms=rig.wall() - 500)
    assert rig.call("info")["last"]["verdict"] == "dropped"
    assert len(rig.commands()) == 1
    assert rig.advance()["lin"] == pytest.approx(.04)
    rig.send(seq=3)
    assert rig.commands()[-1]["lin"] == pytest.approx(.08)


def test_lease_duplicate_does_not_renew_or_stop_the_previous_target(rig):
    rig.start()
    rig.send(ttl_ms=150)
    rig.advance(2)
    rig.send(seq=1, ttl_ms=300)
    assert rig.world.events()[-1]["event"] == "servo_velocity"
    rig.advance()
    assert rig.world.events()[-1]["event"] == "servo_stop"
    assert rig.advance(2)["lin"] == 0
    rig.send(seq=2)
    assert rig.commands()[-1]["lin"] == pytest.approx(.04)


def test_shared_raw_rejection_brakes_without_consuming_seq(rig):
    rig.start()
    rig.send()
    rig.advance()
    rig.send(seq=2, vx=5.)
    info = rig.call("info")
    assert info["last"]["verdict"] == "rejected"
    assert info["sink"]["counters"]["rejected"] == 1
    assert rig.world.events()[-1]["event"] == "servo_stop"
    assert rig.advance()["lin"] == 0
    rig.send(seq=2)
    assert rig.commands()[-1]["lin"] == pytest.approx(.04)
    assert len(rig.commands()) == 2


def test_slow_world_uses_declared_rate_for_both_slew_limits(rig):
    limits = dict(rig.world.servo_limits(), tick_hz=5.)
    interface = parse_descriptor(loco_servo.descriptor(limits))
    assert interface.max_hz == interface.expected_hz == 5.
    assert interface.max_delta_per_step[0] == pytest.approx(limits["accel"] / 5)
    assert interface.max_delta_per_step[5] == pytest.approx(limits["ang_accel"] / 5)


def test_resume_excludes_same_millisecond_and_retains_sequence(rig):
    rig.start()
    rig.send()
    rig.call("pause")
    rig.advance()
    rig.call("resume")
    rig.send(seq=2)
    assert rig.call("info")["last"]["verdict"] == "rejected"
    rig.advance()
    rig.send(seq=1)
    assert rig.call("info")["last"]["verdict"] == "dropped"
    rig.send(seq=2)
    assert len(rig.commands()) == 2


@pytest.mark.parametrize("wire", [
    {}, {"input_topics": "bad"}, {"input_topic": " "}, {"input_topic": 1},
    {"input_topic": TOPIC, "input_topics": [TOPIC, "/another"]},
    {"input_topic": TOPIC, "input_topics": ["/another"]},
    {"input_topics": [TOPIC, TOPIC]},
])
def test_one_unambiguous_input_only(rig, wire):
    assert rig.call("start", **wire)["state"] == "error"
    assert not rig.call("info")["topic_in"] and not rig.commands()


def test_dry_run_never_arms_from_a_frame_or_config_replay(rig):
    assert rig.call("config", dry_run="false")["state"] == "error"
    rig.call("config", dry_run=False, instance_id="other")
    rig.start(live=False)
    rig.call("config", dry_run=False, instance_id="base-card")
    rig.send()
    assert rig.call("info")["last"]["verdict"] == "clamped"
    assert rig.call("info")["last"]["submitted_to_world"] is False
    assert rig.advance(3)["lin"] == 0 and not rig.commands()
    rig.call("stop")
    rig.start(live=False)
    rig.send()
    assert not rig.commands()


def test_start_does_not_override_safety_without_instance_config(rig):
    assert rig.call("start", **START, dry_run=False)["state"] == "error"
    rig.call("config", dry_run=False, instance_id="base-card")
    assert rig.call("start", **START, dry_run=True)["dry_run"] is True
    rig.advance()
    rig.send()
    assert not rig.commands()


def test_periodic_navi_descriptor_echo_checks_units_and_axis_order(rig):
    interface = rig.call("info")["control_interface"]
    rig.start()
    rig.send(control_interface=interface)
    assert rig.call("info")["last"]["submitted_to_world"] is True
    rig.send(seq=2, control_interface=dict(interface, units={"angular": "deg/s"}))
    rig.send(seq=3, control_interface=dict(interface, joint_names=list(reversed(interface["joint_names"]))))
    assert rig.call("info")["last"]["verdict"] == "rejected"
    assert len(rig.commands()) == 1


@pytest.mark.parametrize("changes", [
    {"source": "mcp__actucore__navi_head"}, {"mode": "joint_position"}, {"dof": 3},
    {"schema": "motion"}, {"values": [1, 2, 3]}, {"values": [True] + [0] * 5},
    {"values": [float("nan")] + [0] * 5}, {"values": [0] * 5 + [float("inf")]},
    {"values": [.501] + [0] * 5}, {"values": [0] * 5 + [-.601]},
    *({"values": [0] * axis + [.01] + [0] * (5 - axis)} for axis in (1, 2, 3, 4)),
    {"seq": -1}, {"seq": False}, {"seq": 0}, {"ttl_ms": 301}, {"ttl_ms": 0},
    {"priority": None}, {"obs_stamp_ms": None}, {"gripper": .05}, {"frame": "map"},
])
def test_reject_before_slew_and_do_not_drive(rig, changes):
    rig.start()
    rig.send(**changes)
    assert rig.call("info")["last"]["verdict"] == "rejected"
    assert not rig.commands()
    assert rig.advance(2)["odometer"] == 0


def test_replay_and_freshness_boundaries_and_malformed_json_brake(rig):
    rig.start()
    rig.send()
    rig.advance(4)
    now = rig.wall()
    rig.send(seq=2, stamp_ms=now - 200, obs_stamp_ms=now - 200)
    rig.send(seq=2, obs_stamp_ms=now - 500)
    rig.send(seq=2, stamp_ms=now + 1)
    rig.send(seq=2, obs_stamp_ms=now + 1)
    rig.send(seq=1)
    assert len(rig.commands()) == 1
    rig.send(seq=2)
    rig.card._receive(rig.card._node, SimpleNamespace(data="not JSON"))
    assert rig.call("info")["last"]["verdict"] == "rejected"
    assert rig.advance(4)["lin"] == 0
    assert len(rig.commands()) == 2


def test_slew_from_rest_axis_zero_full_zero_and_odometry(rig):
    rig.start()
    for seq in range(1, 6):
        rig.send(seq=seq)
        snapshot = rig.advance(2)
    assert rig.commands()[0]["lin"] == pytest.approx(.04)
    assert rig.commands()[0]["ang"] == pytest.approx(.12)
    assert snapshot["pose"]["x"] > 0 and snapshot["pose"]["yaw"] > 0
    rig.send(seq=6, vx=0.)
    assert rig.commands()[-1]["lin"] == 0 and rig.commands()[-1]["ang"] > 0
    rig.send(seq=7, wz=0.)
    assert rig.commands()[-1]["ang"] == 0 and rig.commands()[-1]["lin"] > 0
    rig.send(seq=8, vx=0., wz=0.)
    assert rig.call("info")["last"]["values"] == ZERO
    snapshot = rig.advance(14)
    assert snapshot["lin"] == snapshot["ang"] == 0 and snapshot["odometer"] > 0


@pytest.mark.parametrize("age, ttl", [(400, 200), (0, 100)])
def test_world_expires_without_ros_timer_and_restart_from_rest(rig, age, ttl):
    rig.start()
    rig.send()
    rig.advance()
    rig.send(seq=2, obs_stamp_ms=rig.wall() - age, ttl_ms=ttl)
    rig.clock.advance(.101)
    rig.world.step(.05)
    assert rig.world.events()[-1]["event"] == "servo_stop"
    assert rig.advance(2)["lin"] == 0
    rig.send(seq=2)
    assert len(rig.commands()) == 2
    rig.send(seq=3)
    assert rig.commands()[-1]["lin"] == pytest.approx(.04)


def test_pause_resume_and_late_callback_after_stop(rig):
    rig.start()
    rig.send()
    old_node = rig.card._node
    stamp = rig.wall()
    assert rig.call("pause")["state"] == "paused"
    rig.send(seq=2)
    assert rig.advance(10)["lin"] == 0
    rig.call("resume")
    rig.send(seq=2, stamp_ms=stamp, obs_stamp_ms=stamp)
    rig.advance()
    rig.send(seq=1)
    assert len(rig.commands()) == 1
    rig.send(seq=2)
    assert len(rig.commands()) == 2
    rig.call("stop")
    old_node.destroy_node.assert_called_once()
    rig.start()
    rig.send(node=old_node)
    assert len(rig.commands()) == 2
    rig.send()
    assert len(rig.commands()) == 3
    rig.call("config", dry_run=True)
    rig.send(seq=2)
    assert rig.advance(6)["lin"] == 0 and len(rig.commands()) == 3


def test_navigation_keeps_its_action_id_and_cannot_be_preempted(rig):
    job = rig.world.submit_job("navigate_to", Pose(1., 0., 0.))
    rig.call("config", dry_run=False, instance_id="base-card")
    assert rig.call("start", **START)["state"] == "error"
    rig.start(live=False)
    rig.send()
    rig.call("stop")
    current = rig.advance(3)["job"]
    assert current["action_id"] == job.id and current["status"] == "running"
    assert not rig.commands()


@pytest.mark.parametrize("override", ["manual", "stop", "navigate", "damp", "reset"])
def test_preemption_latches_and_old_stop_never_overwrites_new_owner(rig, override):
    rig.start()
    rig.send()
    if override == "manual":
        rig.world.set_velocity(-.20, 0.)
    elif override == "stop":
        rig.bundle.dispatch("loco", {"action": "stop_move"})
    elif override == "navigate":
        job = rig.world.submit_job("navigate_to", Pose(1., 0., 0.))
    elif override == "damp":
        rig.bundle.dispatch("switch_mode", {"action": "damp"})
    else:
        rig.world.reset({"motion": {"max_lin": .25}})
    assert rig.call("resume")["state"] == "error"
    before = rig.commands()
    rig.send(seq=2)
    rig.call("stop")
    status = rig.advance(8)
    assert rig.commands() == before
    if override == "manual":
        assert status["lin"] < 0
    elif override == "navigate":
        assert status["job"]["action_id"] == job.id and status["lin"] > 0
    else:
        assert status["lin"] == 0
    if override == "damp":
        rig.call("config", dry_run=False, instance_id="base-card")
        assert rig.call("start", **START)["state"] == "error"


def test_start_failure_releases_control_and_world_failure_latches(rig, monkeypatch):
    with monkeypatch.context() as patch:
        patch.setattr(rig.card, "_subscribe", Mock(side_effect=ValueError("invalid topic")))
        rig.call("config", dry_run=False, instance_id="base-card")
        assert rig.call("start", **START)["state"] == "error"
    rig.start()
    rig.send()
    with monkeypatch.context() as patch:
        patch.setattr(rig.world._backend, "apply", Mock(side_effect=RuntimeError("failure")))
        with pytest.raises(RuntimeError, match="failure"):
            rig.advance()
    rig.send(seq=2)
    assert rig.call("info")["state"] == "error"
    assert rig.advance(4)["lin"] == 0 and len(rig.commands()) == 1


def test_collision_latches_both_axes_and_clears_old_docking_exemption(rig, monkeypatch):
    backend = rig.world._backend
    backend.set_clearance_exempt([(0., 0.)])
    blocked = Mock(return_value=True)
    monkeypatch.setattr(backend.state()["grid"], "swept_blocked", blocked)
    rig.start()
    rig.send()
    assert rig.advance()["contact"] == "base"
    assert blocked.call_args.args[-1] == rig.world.servo_limits()["radius"]
    assert "碰撞" in rig.call("info")["message"]
    rig.send(seq=2)
    status = rig.advance(10)
    assert status["lin"] == status["ang"] == 0 and len(rig.commands()) == 1


def test_cannot_start_on_occupied_or_moving_base(rig):
    rig.world.set_velocity(.20, 0.)
    for _ in range(2):
        rig.call("config", dry_run=False, instance_id="base-card")
        assert rig.call("start", **START)["state"] == "error"
        rig.advance(5)
        rig.world.set_velocity(0., 0.)
    assert not rig.commands()

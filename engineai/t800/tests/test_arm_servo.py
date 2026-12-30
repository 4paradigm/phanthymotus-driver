"""End-to-end arm stream tests with real ControlSink and T800 ROS test doubles."""
import importlib.util
import json
import sys
import threading
from types import SimpleNamespace

import pytest
import test_device_contract as stubs

from arm_servo import NAMES, ArmServoPlugin
from control import joint_payload


class Rig:
    def __init__(self, dry=False, threaded=False):
        self.now = 100.0
        self.device = stubs.load_device()
        self.device._now_ms = lambda: int(self.now * 1000)
        self.ros = stubs.FakeRos()
        self.state = self.device.StatePlugin(stubs.CONFIG, "test", self.ros)
        self.group = self.device.MotionInterruptGroup()
        config = dict(stubs.CONFIG, plugins={"arm_servo": {"dry_run": dry}})
        self.plugin = ArmServoPlugin(config, "test", self.ros, self.state, self.group,
                                     clock=lambda: self.now, wall=lambda: self.now)
        self.group.register("arm_servo", self.plugin.halt, self.plugin.motion_active)
        if not threaded:
            self.plugin._start_loop = lambda session: None
        self.state._set("motion_state", {"current_motion_task": "lower_body_balance"})
        self.state._set("battery", {"enabled": True, "error_code": 0})
        self.motor = {"offline": [0]*25, "enabled": [1]*25, "error_code": [0]*25,
                      "motor_temperature_c": [21.0]*25}
        self.state._set("motor_health", self.motor)
        self.observe([0.0]*10)

    def observe(self, values):
        payload = joint_payload([0.0]*13 + values + [0.0]*2, [0.0]*25, [0.0]*25,
                                timestamp_ms=int(self.now * 1000))
        payload["joints"].reverse()
        self.state._set("joints", payload)

    def start(self):
        return self.plugin.dispatch("start", {"input_topics": ["/vla/cmd"], "confirm": True})

    def send(self, seq=1, **changes):
        frame = dict(schema="motus.control/1", mode="joint_position", dof=10,
                     source="vla", seq=seq, values=[0.01]*10, priority=50,
                     stamp_ms=int(self.now*1000), obs_stamp_ms=int(self.now*1000), ttl_ms=100)
        frame.update(changes)
        self.plugin._sub.callback(SimpleNamespace(data=json.dumps(frame)))

    def step(self, dt=0.01):
        self.now += dt
        self.plugin._tick()

    @property
    def out(self):
        return self.plugin._pub.messages


@pytest.fixture
def rig():
    rig = Rig()
    yield rig
    rig.plugin.stop()


def test_latched_model_available_before_motion_session():
    from xml.etree import ElementTree

    r = Rig(dry=True)
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

    p = r.plugin
    p.start()
    info = p.dispatch("info", {})
    pub = p._urdf_pub
    assert info["state"] == "stopped" and info["urdf_published"]
    assert not p.motion_active() and p._robot is None and p._sub is None
    assert pub.topic == info["control_interface"]["urdf_topic"] == "/test/arm_servo/urdf"
    assert pub.qos.depth == 1 and pub.qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert pub.qos.reliability == ReliabilityPolicy.RELIABLE
    model = ElementTree.fromstring(pub.messages[0].data)
    joints = {joint.get("name"): joint for joint in model.findall("joint")}
    for i in (0, 5):
        link = info["control_interface"]["frame"]
        for name in NAMES[i:i+5]:
            assert joints[name].find("parent").get("link") == link
            link = joints[name].find("child").get("link")
    r.start()
    p.stop()
    assert pub is p._urdf_pub and len(pub.messages) == 1


def test_descriptor_and_dry_run_feedback():
    r = Rig(dry=True)
    p = r.plugin
    tool = p.get_tool()
    assert tool["topic_in"][0]["format"] == "control/joint"
    assert tool["topic_out"][0]["format"] == "state/joint"
    assert {"pause", "resume", "draw", "follow_path", "get_pose"} <= set(tool["inputSchema"]["x-action-params"])
    assert tool["inputSchema"]["x-completion"]["actions"] == ["draw", "follow_path"]
    assert "error" in p.dispatch("start", {"input_topics": ["/a", "/b"]})
    desc = r.start()["control_interface"]
    assert desc["joint_names"] == NAMES and desc["dof"] == 10
    assert [(g["offset"], g["resource"]) for g in desc["groups"]] == [(0, "arm_l"), (5, "arm_r")]
    assert desc["force_torque"] is None
    expected = [i/100 for i in range(10)]
    r.observe(expected)
    r.step()
    state = json.loads(p._feedback_pub.messages[0].data)
    assert state == dict(schema="motus.control/1", kind="joint_state", values=expected,
                         joint_names=NAMES, stamp_ms=100000, dof=10)
    r.send()
    r.step()
    assert len(p._feedback_pub.messages) == 1
    assert p._counts["dry_run"] == 1 and p._robot is None
    assert not p.motion_active()
    p.stop()


def test_live_requires_confirmation_and_reserves_before_first_frame(rig):
    p = rig.plugin
    assert "error" in p.dispatch("start", {"input_topic": "/vla/cmd"})
    rig.group.register("teleop_control", lambda: None, lambda: True)
    assert rig.start()["blocking_outputs"] == ["teleop_control"]
    rig.group.register("teleop_control", lambda: None, lambda: False)
    assert rig.start()["state"] == "running"
    rig.step()
    assert rig.group.blocking_outputs() == ["arm_servo"] and not rig.out
    assert "arm_servo" in rig.group.interrupt()["outputs"]
    assert not p.motion_active()


@pytest.mark.parametrize("changes", [
    {"values": [0]*9}, {"dof": 11}, {"values": [True]*10}, {"values": [float("nan")]*10},
    {"values": [float("inf")]*10}, {"values": [10.0]*10}, {"mode": "twist"},
    {"joint_names": NAMES[::-1]}, {"schema": "invalid"}, {"stamp_ms": 99000},
    {"obs_stamp_ms": 99000}, {"ttl_ms": 0}, {"stamp_ms": 101000},
])
def test_invalid_never_published(rig, changes):
    rig.start()
    rig.send(**changes)
    rig.step()
    assert not rig.out
    assert rig.plugin._last_input["verdict"] in ("rejected", "dropped")


def test_bimanual_follow_and_pause(rig):
    rig.start()
    for seq, value in enumerate([0, .01, .02, .03, .03, .02, .01, 0], 1):
        values = [value, 0., 0., 0., 0., -value, 0., 0., 0., 0.]
        rig.send(seq, values=values)
        for _ in range(4):
            rig.step()
            msg = rig.out[-1]
            assert msg.joint_indices == list(range(13, 23))
            assert max(map(abs, msg.velocity)) <= 0.500001
            assert msg.torque == msg.feed_forward_torque == [0.0]*10
            assert msg.position[0] == -msg.position[5]
            rig.observe(msg.position)
        assert msg.position == pytest.approx(values)
    assert 0 < rig.out[0].weight < rig.out[-1].weight <= 1
    p = rig.plugin
    assert p.pause_for_explicit_command("teleop_control.start")
    assert rig.out[-1].weight == 0 and not p.motion_active()
    n = len(rig.out)
    rig.send(9)
    rig.step()
    assert "error" in p.dispatch("resume", {})
    assert p.dispatch("resume", {"confirm": True})["state"] == "running"
    rig.send(10, stamp_ms=100000)
    rig.step()
    assert len(rig.out) == n
    rig.send(11)
    rig.step()
    assert len(rig.out) == n + 1


@pytest.mark.parametrize("ttl,obs,deadline", [(60, 100000, .06), (400, 100000, .2), (200, 99750, .05)])
def test_expiry_holds_actual_then_releases_even_for_zero(rig, ttl, obs, deadline):
    rig.observe([.1]*10)
    rig.start()
    rig.send(values=[0.0]*10, ttl_ms=ttl, obs_stamp_ms=obs)
    rig.step()
    assert rig.out[-1].position == pytest.approx([.095]*10)
    rig.send(1, ttl_ms=400)
    assert rig.plugin._last_input["verdict"] == "dropped"
    rig.send(2, source="other", priority=1)
    assert rig.plugin._last_input["verdict"] == "dropped"
    rig.step(deadline)
    assert rig.out[-1].position == [.1]*10 and rig.out[-1].velocity == [0]*10
    rig.step(.2)
    assert rig.out[-1].weight == 0 and not rig.plugin.motion_active()
    rig.send(3)
    rig.step()
    assert rig.out[-1].weight == 0


def test_release_failure_blocks_then_retries(rig, monkeypatch):
    p = rig.plugin
    rig.start()
    rig.send()
    rig.step()
    with monkeypatch.context() as patch:
        patch.setattr(p._pub, "publish", lambda msg: (_ for _ in ()).throw(RuntimeError("DDS")))
        assert "error" in p.stop()
        assert rig.group.blocking_outputs() == ["arm_servo"]
        assert "error" in p.dispatch("resume", {"confirm": True})
    rig.step()
    assert rig.out[-1].weight == 0 and not p.motion_active()
    old = p._sub
    p.stop()
    assert not p._core.subscriptions
    rig.start()
    old.callback(SimpleNamespace(data="{}"))
    assert p._counts["rejected"] == 0


@pytest.mark.parametrize("field", ["enabled", "offline", "error_code", "motor_temperature_c"])
def test_motor_fault_blocks_start(rig, field):
    rig.motor[field][22] = 0 if field == "enabled" else 99
    assert "error" in rig.start()
    assert not rig.plugin.motion_active()


def test_thread_fault_and_shutdown():
    r = Rig(threaded=True)
    p = r.plugin
    published = threading.Event()
    released = threading.Event()
    try:
        assert r.start()["state"] == "running"
        def capture(msg):
            (published if msg.weight else released).set()
        p._pub.publish = capture
        r.send()
        r.now += .01
        assert published.wait(1)
        r.state._set("joints", {"joints": []})
        assert released.wait(1)
        assert p.dispatch("info", {})["state"] == "paused"
    finally:
        p.stop()
    assert not p.motion_active() and not p._core.subscriptions


def test_bundle_wiring_and_preemption(monkeypatch):
    spec = importlib.util.spec_from_file_location("arm_bundle", stubs.ROOT / "main.py")
    main = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(main)
    device = stubs.load_device()
    monkeypatch.setitem(sys.modules, "device", device)
    cfg = dict(stubs.CONFIG, plugins={"arm_servo": {"enabled": True, "dry_run": False},
                                      "joint_override": {"enabled": True}})
    bundle = main.T800DeviceBundle(cfg, "robot", stubs.FakeRos())
    p = bundle._streaming_servos["arm_servo"]
    bundle._active_plugins = bundle._plugins
    rig = Rig()
    p._state = rig.state
    monkeypatch.setattr(p, "_start_loop", lambda session: None)
    assert "arm_servo" in bundle._MOTION_OUTPUT_TOOLS
    assert "arm_servo" in device.MotionEventsPlugin._MOTION_TOOLS
    assert bundle.dispatch("arm_servo", {
        "action": "start", "input_topic": "/vla/cmd", "confirm": True})["state"] == "running"
    assert bundle._motion_interrupt_group.blocking_outputs() == ["arm_servo"]
    bundle.dispatch("joint_override", {"action": "info"})
    assert p.motion_active()
    bundle._pause_streams_for("teleop_control", "start")
    assert not p.motion_active() and p.dispatch("info", {})["state"] == "paused"
    p.stop()


def test_delay_past_hold_does_not_revive_previous_session(rig):
    rig.start()
    rig.send()
    rig.step()
    rig.now += .4
    rig.send(2)
    assert rig.out[-1].weight == 0
    assert rig.plugin.dispatch("info", {})["state"] == "paused"


def test_queued_planner_and_dance_block_admission(rig):
    p = rig.plugin
    plan = {"status": 1, "request_id": 7, "last_request": {"request_id": 8}}
    p._planner = SimpleNamespace(dispatch=lambda *_: plan)
    assert "joint_plan" in rig.start()["error"]
    plan.update(status=2, request_id=8)
    assert "joint_plan" in rig.start()["error"]
    plan.update(status=1)
    p._dance = SimpleNamespace(motion_active=lambda: True)
    assert "dance" in rig.start()["error"]


def test_mode_and_power_loss_block_start(rig):
    rig.state._set("motion_state", {"current_motion_task": "passive"})
    assert "lower_body_balance" in rig.start()["error"]
    rig.state._set("motion_state", {"current_motion_task": "lower_body_balance"})
    rig.state._set("battery", {"enabled": False, "error_code": 0})
    assert "power" in rig.start()["error"]


def test_large_first_jump_and_tracking_error(rig):
    rig.start()
    rig.send(values=[1.] + [0.]*9)
    rig.step()
    assert rig.plugin._last_input["verdict"] == "clamped"
    assert rig.out[-1].position[0] == pytest.approx(.005)
    rig.observe([-.2] + [0.]*9)
    rig.step()
    assert rig.out[-1].weight == 0 and not rig.plugin.motion_active()


def test_external_target_spans_the_input_period(rig):
    rig.start()
    rig.send(values=[.003] * 10)
    for i in range(1, 4):
        rig.step()
        assert rig.out[-1].position == pytest.approx([i * .0009] * 10)
        assert rig.out[-1].velocity == pytest.approx([.09] * 10)
    rig.step()
    assert rig.out[-1].position == pytest.approx([.003] * 10)


def test_feedback_does_not_reuse_incomplete_or_stale_samples(rig):
    rig.state._set("joints", {"joints": [{"idx": 13, "q": .1}]*10})
    assert "index" in rig.start()["error"]
    rig.observe([0.]*10)
    rig.state._updated["joints"] -= .25
    assert "stale" in rig.start()["error"]

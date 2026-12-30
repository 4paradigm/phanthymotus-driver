"""Exercise the real Inspire encoder and ControlSink without ROS or hardware."""

import importlib.util
import json
import math
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

DRIVER = Path(__file__).resolve().parents[1]


@pytest.fixture
def rig(monkeypatch):
    # Only patch the exact module names we own. pytest restores even pre-existing
    # device/ROS modules on teardown, including when a module import fails.
    def stub(name, **attrs):
        module = ModuleType(name)
        vars(module).update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
        return module

    def load(name, filename):
        spec = importlib.util.spec_from_file_location(name, DRIVER / filename)
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, name, module)
        spec.loader.exec_module(module)
        return module

    nodes, active, active_tianyi, sent, state_subs = [], [], [], {}, {}

    class Node:
        def __init__(self, name, context):
            self.context = context
            self.destroyed = False
            self.subscriptions = {}
            self.publishers = {}
            nodes.append(self)

        def create_subscription(self, cls, topic, callback, qos):
            self.topic, self.callback, self.qos = topic, callback, qos
            self.message_type = cls
            self.subscriptions[topic] = (cls, callback, qos)
            if topic.startswith("/inspire_hand/state/"):
                state_subs.setdefault(topic, []).append((self, callback))

        def create_timer(self, interval, callback):
            self.tick = callback

        def create_publisher(self, cls, topic, qos):
            assert self.context is ros.ctx_tianyi
            assert cls is sensor.msg.JointState
            self.publishers[topic] = (cls, qos)
            sent[topic] = []
            return SimpleNamespace(publish=sent[topic].append)

        def destroy_node(self):
            assert self not in active and self not in active_tianyi and not self.destroyed
            self.destroyed = True

    policy = SimpleNamespace(BEST_EFFORT=1, RELIABLE=2, KEEP_LAST=3, VOLATILE=4)
    stub("rclpy", node=stub("rclpy.node", Node=Node),
         qos=stub("rclpy.qos", QoSProfile=SimpleNamespace, ReliabilityPolicy=policy,
                  HistoryPolicy=policy, DurabilityPolicy=policy))
    std = stub("std_msgs", msg=stub("std_msgs.msg", String=SimpleNamespace,
                                   Bool=object, UInt32MultiArray=object))
    sensor = stub("sensor_msgs", msg=stub("sensor_msgs.msg", JointState=SimpleNamespace))
    device = load("_tianyi_imitate_device", "device.py")
    monkeypatch.setitem(sys.modules, "device", device)
    mod = load("_tianyi_imitate", "hand_imitate.py")
    ros = SimpleNamespace(
        ctx_core=object(), ctx_tianyi=object(),
        executor_core=SimpleNamespace(add_node=active.append, remove_node=active.remove),
        executor_tianyi=SimpleNamespace(add_node=active_tianyi.append, remove_node=active_tianyi.remove),
    )
    clock = SimpleNamespace(now=1_700_000_000.0)
    mono_clock = lambda: clock.now - 1_699_999_000
    wall_clock = lambda: clock.now
    plugin = mod.TianyiHandImitatePlugin({}, "test", ros, clock=mono_clock, wall_clock=wall_clock)

    def call(action, **args):
        return plugin.dispatch(action, args)

    def feed_state(side="both", closure=0.0, stamp_lead_s=182.5):
        vec = [closure] * 6 if isinstance(closure, (int, float)) else list(closure)
        sides = ("left", "right") if side == "both" else (side,)
        msg = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=int(clock.now + stamp_lead_s), nanosec=0)),
            name=list("123456"),
            position=[1.0 - x for x in vec],
        )
        for s in sides:
            for node, cb in list(state_subs.get(f"/inspire_hand/state/{s}_hand", [])):
                if not node.destroyed:
                    cb(msg)

    def frame(*persons, dt=0.1, age=0):
        clock.now += dt
        image_stamp = clock.now - age
        out_persons = []
        for p in persons:
            rec = dict(p)
            if "hand_image_stamp" not in rec:
                rec["hand_image_stamp"] = {"left": image_stamp, "right": image_stamp}
            out_persons.append(rec)
        return {"timestamp": clock.now, "image_stamp": image_stamp, "persons": out_persons}

    def send(*persons, **kwargs):
        return plugin.accept(frame(*persons, **kwargs))

    def messages(side="right"):
        return sent[f"/inspire_hand/ctrl/{side}_hand"]

    def run(**args):
        args.setdefault("input_topic", "/camera/pose")
        started = call("start", **args)
        assert started["state"] == "ready" and started["armed"] is True
        feed_state("both", 0.0)
        assert not send(person())
        assert call("execute", confirm_motion=True)["state"] == "running"

    yield SimpleNamespace(**locals())
    plugin.stop()
    assert not active and not active_tianyi and all(node.destroyed for node in nodes)


def hand(closed=False, bent=None):
    # Realistic human-hand proportions (scale = dist(wrist=0, middle_mcp=9) = 1.0):
    # open thumb extends outward (~1.35*scale from pinky MCP), closed thumb bends across palm.
    thumb = [(0.35, 0.2), (0.55, 0.55), (0.15, 0.85), (-0.25, 0.80)] if closed else [
        (0.35, 0.15), (0.70, 0.35), (1.05, 0.55), (1.40, 0.75)
    ]
    points = [(0.0, 0.0)] + thumb
    for i, x in enumerate((0.35, 0.0, -0.32, -0.62)):
        points.extend([(x, 1.0), (x, 1.45), (x, 1.20), (x, 0.95)]
                      if closed or i == bent else [(x, 1.0 + 0.42 * k) for k in range(4)])
    return [[x, y, 1.0] for x, y in points]


def person(left=False, right=False, pid=1, score=1):
    return {"id": pid, "score": score, "keypoints": [[0, 0, 0]] * 17 + hand(left) + hand(right)}


def test_geometry(rig):
    target, cfg = rig.mod.hand_target, rig.mod.Settings()
    open_v = target(hand(), cfg)
    fist_v = target(hand(True), cfg)
    assert open_v == pytest.approx([0] * 6, abs=0.05)
    assert fist_v[:4] == pytest.approx([1] * 4)
    assert fist_v[4] >= 0.85 and fist_v[5] >= 0.65
    # Verify realistic human open palm does NOT saturate thumb (regression for real-robot finding)
    assert open_v[4] <= 0.05 and open_v[5] <= 0.05
    for finger in range(4):
        expected = [0] * 6
        expected[3 - finger] = 1
        assert target(hand(bent=finger), cfg) == pytest.approx(expected, abs=0.05)
    for pct, wire in ((0, 1.0), (100, 0.0)):
        assert rig.device._inspire_hand_command([pct] * 6).position == [wire] * 6


@pytest.mark.parametrize("side,mirror,closed", [
    ("right", True, {"right"}), ("both", True, {"right"}),
    ("both", False, {"left"}), ("left", True, set()), ("right", False, set()),
])
def test_mapping_and_polarity(rig, side, mirror, closed):
    rig.run(bound_side=side, mirror=mirror)
    # First write from open baseline is step-clamped; converge over ceil(1/min_step)+2 frames.
    steps = math.ceil(1.0 / min(rig.mod.Settings().step_limits)) + 2
    for _ in range(steps):
        rig.send(person(left=True))
    for robot in (("left", "right") if side == "both" else (side,)):
        if robot in closed:
            msg = rig.messages(robot)[-1]
            assert msg.name == list("123456")
            assert msg.position[:4] == pytest.approx([0] * 4, abs=0.025)
            assert msg.position[4] <= 0.15 and msg.position[5] <= 0.35
        else:
            # Open hand matched open baseline (within deadband), so no unnecessary motion sent.
            assert not rig.messages(robot)


def test_domains_lifecycle_and_hooks(rig):
    rig.plugin.start()
    assert not rig.nodes
    tool = rig.plugin.get_tool()
    schema = tool["inputSchema"]
    assert tool["name"] == "hand_imitate" and tool["type"] == "actuator"
    assert schema["x-is-dangerous"] and schema["x-resource"] == ["hand_l", "hand_r"]
    assert "stop" not in schema["x-action-params"]
    assert "bound_side" not in schema["properties"]
    assert "mirror" not in schema["properties"]
    assert tool["configSchema"]["properties"]["bound_side"]["default"] == "right"
    for hook in ("on_interrupt_motion", "on_interrupt_all"):
        assert schema["x-hooks"][hook]["action"] == "pause"
    rig.call("start", input_topic="/camera/pose")
    sub, pub = rig.nodes
    assert rig.active == [sub] and sub.context is rig.ros.ctx_core
    assert rig.active_tianyi == [pub] and pub.context is rig.ros.ctx_tianyi
    assert sub.topic == "/camera/pose" and sub.message_type is rig.std.msg.String
    assert sub.qos.depth == 1 and sub.qos.reliability == rig.policy.BEST_EFFORT
    assert "/inspire_hand/state/right_hand" in pub.subscriptions
    ctrl_cls, ctrl_qos = pub.publishers["/inspire_hand/ctrl/right_hand"]
    assert ctrl_cls is rig.sensor.msg.JointState
    assert ctrl_qos.depth == 1 and ctrl_qos.reliability == rig.policy.RELIABLE
    unknown = rig.call("nonexistent_action")
    assert unknown["state"] == "error" and "unknown action" in unknown["error"]
    sub.callback(SimpleNamespace(data=json.dumps(rig.frame(person()))))
    assert not rig.messages()
    assert rig.call("info")["input_ready"]
    sub.callback(SimpleNamespace(data="{"))
    assert not rig.call("info")["input_ready"]
    rig.call("stop")
    assert not rig.active and not rig.active_tianyi and sub.destroyed and pub.destroyed
    rig.run()
    sub.callback(SimpleNamespace(data=json.dumps(rig.frame(person(True)))))
    assert not rig.messages()
    rig.active[0].callback(SimpleNamespace(data=json.dumps(rig.frame(person(True)))))
    assert len(rig.messages()) == 1


def test_gate_and_pause(rig):
    assert "error" in rig.call("start")
    rig.call("start", input_topic="/camera/pose")
    assert "error" in rig.call("execute", confirm_motion=True)
    assert not rig.send(person())
    # Missing hardware feedback must fail closed even when pose stream is ready.
    err = rig.call("execute", confirm_motion=True)
    assert err["state"] == "error" and "feedback" in err["error"]
    rig.feed_state("right", 0.0)
    for bad in (None, False, 1, "true"):
        assert "error" in rig.call("execute", confirm_motion=bad)
    # Mismatched binding args on execute must fail closed.
    assert "error" in rig.call("execute", confirm_motion=True, bound_side="left")
    rig.clock.now += 1
    assert "error" in rig.call("execute", confirm_motion=True)
    rig.feed_state("right", 0.0)
    assert not rig.send(person())
    assert rig.call("execute", confirm_motion=True)["state"] == "running"
    assert not rig.messages()
    assert rig.send(person(True))
    first_step = rig.mod.VELOCITY_MARGIN * rig.mod.Settings().step_limits[0]
    assert rig.messages()[-1].position[0] == pytest.approx(1.0 - first_step)
    rig.call("pause")
    assert not rig.send(person(True))
    assert "error" in rig.call("resume")
    rig.feed_state("right", 0.0)
    assert rig.call("resume", confirm_motion=True)["state"] == "running"
    assert len(rig.messages()) == 1
    assert rig.send(person(True))
    # First step after pause/resume is also capped to one period (no jump after silence).
    assert rig.messages()[-1].position[0] == pytest.approx(1.0 - first_step)


@pytest.mark.parametrize("bad", [
    "future", "old", "body", "missing_keypoints", "missing_image_stamp", "zero_image_stamp", "missing_hand_stamp",
])
def test_invalid_observation_cannot_arm_or_drive(rig, bad):
    rig.call("start", input_topic="/camera/pose")
    rig.feed_state("right", 0.0)
    p = person(True)
    frame = rig.frame(p, age={"future": -1, "old": 2}.get(bad, 0))
    if bad == "missing_hand_stamp":
        # Producer without hand_image_stamp contract at all must hard-reject.
        del frame["persons"][0]["hand_image_stamp"]
    if bad == "body":
        frame["persons"][0]["keypoints"] = frame["persons"][0]["keypoints"][:17]
    if bad == "missing_keypoints":
        del frame["persons"][0]["keypoints"]
    if bad == "missing_image_stamp":
        # Even with a fresh post-inference timestamp, missing image_stamp must fail closed.
        del frame["image_stamp"]
    if bad == "zero_image_stamp":
        frame["image_stamp"] = 0
    assert not rig.plugin.accept(frame)
    assert "error" in rig.call("execute", confirm_motion=True)
    assert rig.call("info")["rejects"]
    if bad == "missing_keypoints":
        assert "pose hands not enabled" in rig.call("info")["input_error"]
    assert not rig.messages()
    rig.feed_state("right", 0.0)
    assert not rig.send(person())
    assert rig.call("execute", confirm_motion=True)["state"] == "running"
    if bad in ("body", "missing_keypoints", "missing_hand_stamp"):
        rig.clock.now += 0.1
        frame["timestamp"] = frame["image_stamp"] = rig.clock.now
    assert not rig.plugin.accept(frame)
    assert not rig.messages()


@pytest.mark.parametrize("occluded", ["empty", "invisible", "nan", "edge_on", "held_hand", "omitted_side_stamp"])
def test_occluded_or_edge_on_hand_arms_cleanly_and_holds(rig, occluded):
    rig.call("start", input_topic="/camera/pose")
    rig.feed_state("right", 0.0)

    def make_frame():
        if occluded == "empty":
            return rig.frame()
        p = person(True)
        if occluded == "invisible":
            for point in p["keypoints"][17:38]:
                point[2] = 0
        elif occluded == "nan":
            p["keypoints"][20][0] = float("nan")
        elif occluded == "edge_on":
            # Collapse palm width (x -> 0.05*x) to simulate 90-degree sideways hand flip
            for point in p["keypoints"][17:38]:
                point[0] = point[0] * 0.05
        f = rig.frame(p)
        if occluded == "held_hand":
            # Perception replayed cached hand keypoints from an earlier frame.
            f["persons"][0]["hand_image_stamp"] = {
                "left": f["image_stamp"] - 0.15,
                "right": f["image_stamp"] - 0.15,
            }
        elif occluded == "omitted_side_stamp":
            # Producer (phanthymotus#566, hand_hold_s=0) omits a side from hand_image_stamp
            # when that hand was not decoded on this frame: must hold softly, not disarm.
            f["persons"][0]["hand_image_stamp"] = {}
        return f

    assert not rig.plugin.accept(make_frame())
    # Stream is fresh so operator can click execute before walking into frame!
    assert rig.call("execute", confirm_motion=True)["state"] == "running"
    assert not rig.messages()
    if occluded in ("held_hand", "omitted_side_stamp"):
        assert "held or stale hand landmarks" in rig.call("info")["rejects"][-1]
    # Once hand appears with fresh capture stamp, first operator locks and tracking starts.
    assert rig.send(person(True))
    assert len(rig.messages()) == 1
    assert rig.call("info")["confirmed_person_id"] == 1
    # Re-entering occlusion/edge-on/held holds last pose without sending junk.
    assert not rig.plugin.accept(make_frame())
    assert len(rig.messages()) == 1


def test_person_lock_rate_filter_and_watchdog(rig):
    rig.run()
    a, b = person(False), person(True, pid=2, score=10)
    # Operator a is open (matches 0.0 baseline -> deadband), bystander b is closed -> must be ignored.
    assert not rig.send(b, a)
    assert rig.call("info")["confirmed_person_id"] == 1
    assert not rig.messages()
    # Bystander CANNOT hijack control even long after operator steps away!
    assert not rig.send(b, dt=0.5)
    assert not rig.send(b, dt=2.0)
    info = rig.call("info")
    assert info["person_id"] == 1 and info["confirmed_person_id"] == 1 and info["commands"] == 0
    assert "bystander ignored" in info["hand_error"]
    # Explicit pause + resume re-binds to the new operator.
    assert rig.call("pause")["state"] == "paused"
    rig.feed_state("right", 0.0)
    assert not rig.send(b)
    assert rig.call("resume", confirm_motion=True)["state"] == "running"
    assert rig.send(b)
    assert not rig.send(b, dt=0.01)
    info = rig.call("info")
    assert info["confirmed_person_id"] == 2 and info["commands"] == 1
    first_step = rig.mod.VELOCITY_MARGIN * rig.mod.Settings().step_limits[0]
    assert info["last_target"]["right"][0] == pytest.approx(first_step)
    # Routine throttling is counted rather than drowning rejects.
    assert info["counters"]["right"]["throttled"] >= 1
    assert not any("throttled" in r for r in info["rejects"])
    assert not rig.send()
    rig.clock.now += 1
    rig.active[0].tick()
    info = rig.call("info")
    assert info["control_stream"]["right"]["holding"]
    assert info["commands"] == len(rig.messages()) == 1
    assert not info["input_ready"] and info["obs_age_ms"]["samples"] > 0
    assert info["capture_to_command_ms"]["samples"] == 1
    # After watchdog hold, stale feedback fails closed until fresh feedback arrives.
    assert not rig.send(person(False, pid=2))
    assert any("missing or stale hand feedback" in r for r in rig.call("info")["rejects"])
    # Fresh feedback arrives (hand externally at 0.5) -> rebases from 0.5 and resumes cleanly
    # with first post-hold step capped to min_period_steps (no jump after silence).
    rig.feed_state("right", 0.5)
    assert rig.send(person(False, pid=2))
    assert len(rig.messages()) == 2
    assert rig.messages()[-1].position[0] == pytest.approx(1.0 - (0.5 - first_step))
    info = rig.call("info")
    assert not info["control_stream"]["right"]["holding"]
    assert any("resumed after watchdog" in r for r in info["rejects"])


def test_yuqiang_stress_flip_shake_and_multi_hand(rig):
    import math
    target, cfg = rig.mod.hand_target, rig.mod.Settings()
    for closed in (False, True):
        base = hand(closed)
        ref = target(base, cfg)
        # 1. Palm <-> back-of-hand flip (horizontal mirror x -> -x)
        flipped = [[-x, y, v] for x, y, v in base]
        assert target(flipped, cfg) == pytest.approx(ref, abs=1e-6)
        # 2. Shake / translate / scale (0.5x..2.5x) / rotate (±40 deg)
        for scale, deg, dx, dy in ((0.6, 35, 240, -120), (2.2, -40, -180, 310)):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            transformed = [[(x * c - y * s) * scale + dx, (x * s + y * c) * scale + dy, v]
                           for x, y, v in base]
            assert target(transformed, cfg) == pytest.approx(ref, abs=1e-6)
    # 3. Multi-hand: operator puts BOTH hands in frame + bystander puts hands in frame
    rig.run(bound_side="right", mirror=True)
    # Operator left=closed, right=open -> robot right tracks operator left (closed, clamped on first write)
    assert rig.send(person(left=True, right=False, pid=1))
    assert len(rig.messages()) == 1
    # Bystander (pid=2) enters with bigger/higher-score hand -> ignored
    bystander = person(left=False, right=False, pid=2, score=99)
    assert not rig.send(bystander)
    assert rig.call("info")["confirmed_person_id"] == 1
    assert len(rig.messages()) == 1


def test_gap_before_watchdog_cannot_accumulate_travel(rig):
    rig.run()
    assert rig.send(person(True))
    before = rig.messages()[-1].position
    assert not rig.send(dt=0.4)
    assert rig.send(person(True), dt=0.1)
    after = rig.messages()[-1].position
    cfg = rig.mod.Settings()
    for old, new in zip(before, after):
        assert 0 < old - new <= 0.9 * rig.device.HAND_MAX_VELOCITY / cfg.max_hz + 1e-6


def test_shared_conservative_hand_velocity_limits(rig):
    cfg = rig.mod.Settings()
    limits = cfg.descriptor()["limits"]
    measured_firmware = [3.49, 3.63, 3.61, 3.10, 3.92, 2.58]
    assert limits["max_velocity"] == [rig.device.HAND_MAX_VELOCITY] * 6 == [2.0] * 6
    assert all(speed < native for speed, native in zip(limits["max_velocity"], measured_firmware))
    assert limits["max_delta_per_step"] == pytest.approx(
        [min(cfg.max_step, v / cfg.max_hz) for v in limits["max_velocity"]], abs=1e-6)


def test_ema_step_and_deadband(rig):
    rig.run()
    cfg = rig.mod.Settings()
    first = rig.mod.VELOCITY_MARGIN * cfg.step_limits[0]
    # Next frame arrives 100 ms later, capped to 1/max_hz * 0.9 * velocity.
    second = rig.mod.VELOCITY_MARGIN * cfg.step_limits[0]
    steps = math.ceil(1.0 / second) + 2
    for _ in range(steps):
        rig.send(person(True))
    pos = [m.position[0] for m in rig.messages()]
    assert pos[:2] == pytest.approx([1.0 - first, 1.0 - first - second])
    assert pos[-1] <= cfg.deadband
    # Once converged to full fist, repeated identical frames hit deadband counter without flooding rejects.
    for _ in range(5):
        rig.send(person(True))
    assert not rig.send(person(True))
    info = rig.call("info")
    assert info["counters"]["right"]["deadband"] >= 1
    assert not any("deadband" in r for r in info["rejects"])


@pytest.mark.parametrize("max_hz,fps", [(30.0, 30.0), (30.0, 24.0), (30.0, 16.0), (30.0, 8.0), (15.0, 15.0)])
def test_velocity_margin_no_sink_rejections_at_max_hz(rig, max_hz, fps):
    plugin = rig.mod.TianyiHandImitatePlugin(
        {"max_hz": max_hz, "expected_hz": min(16.0, max_hz)}, "test", rig.ros,
        clock=rig.mono_clock, wall_clock=rig.wall_clock)
    try:
        started = plugin.dispatch("start", {"input_topic": "/camera/pose"})
        assert started["state"] == "ready" and started["armed"] is True
        assert started["control_interface"]["limits"]["max_velocity"] == [rig.device.HAND_MAX_VELOCITY] * 6
        rig.feed_state("right", 0.0)
        assert not plugin.accept(rig.frame(person(), age=0.15))
        assert plugin.dispatch("execute", {"confirm_motion": True})["state"] == "running"
        # Saturate from open -> fist across 8..30 Hz; dt-adaptive slew stays below shared
        # HAND_MAX_VELOCITY with zero sink rejections.
        steps = max(20, int(math.ceil(1.0 / (0.9 * min(plugin._cfg.step_limits)))) + 4)
        for _ in range(steps):
            plugin.accept(rig.frame(person(True), dt=1.0 / fps, age=0.15))
        info = plugin.dispatch("info", {})
        sink_counters = info["control_stream"]["right"]["counters"]
        assert sink_counters.get("rejected", 0) == 0
        assert sink_counters.get("dropped", 0) == 0
        assert info["last_target"]["right"][0] >= 1.0 - plugin._cfg.deadband
        assert info["capture_to_command_ms"]["samples"] > 0
        assert info["capture_to_command_ms"]["last"] == pytest.approx(150.0, abs=2.0)
        assert all(obs <= rig.device.HAND_MAX_VELOCITY + 1e-6 for obs in info["peak_velocity"]["right"])
        assert info["peak_velocity"]["right"][0] > 0.0
    finally:
        plugin.stop()


def test_instances_and_missing_hand(rig):
    rig.call("config", instance_id="a", bound_side="left")
    rig.call("start", instance_id="a", input_topic="/camera/pose")
    assert rig.call("info")["instance_id"] == "a"
    assert "error" in rig.call("start", instance_id="c", bound_side="both", input_topic="/camera/pose")
    rig.call("start", instance_id="b", input_topic="/camera/pose")
    assert "error" in rig.call("execute", confirm_motion=True)
    assert not rig.send(person())
    rig.feed_state("both", 0.0)
    for iid in ("a", "b"):
        assert not rig.plugin.accept(rig.frame(person()), iid)
        assert rig.call("execute", instance_id=iid, confirm_motion=True)["state"] == "running"
        assert rig.plugin.accept(rig.frame(person(True, True)), iid)
    rig.call("pause")
    assert all(rig.call("info", instance_id=i)["paused"] for i in ("a", "b"))
    rig.call("stop", instance_id="a")
    assert rig.call("info")["instance_id"] == "b"
    rig.plugin.stop()
    rig.run(bound_side="both")
    p = person(True, True)
    p["keypoints"][38:] = [[0, 0, 0]] * 21
    assert rig.send(p)
    assert rig.messages() and not rig.messages("left")


def test_config_and_start_fail_closed(rig, monkeypatch):
    for cfg in ({"max_step": 0}, {"open_ref": 0.8}, {"thumb_rotation_max": 0.9},
                {"mirror": "false"}, {"ema_alpha": float("nan")}):
        with pytest.raises(ValueError):
            rig.mod.TianyiHandImitatePlugin(cfg, "test", rig.ros)
    assert "error" in rig.call("config", bound_side="invalid")
    assert not rig.nodes

    def fail(*args):
        raise RuntimeError("publisher unavailable")

    monkeypatch.setattr(rig.Node, "create_publisher", fail)
    result = rig.call("start", input_topic="/camera/pose")
    assert result["state"] == "error"
    assert not rig.active and not rig.active_tianyi and all(node.destroyed for node in rig.nodes)
    assert rig.call("info")["state"] == "idle"


def test_replay_and_deadband_do_not_move_or_starve(rig):
    rig.run()
    first = rig.frame(person(True))
    assert rig.plugin.accept(first)
    assert not rig.plugin.accept(dict(first, persons=[person(False)]))
    # Drive to saturation first then hold still.
    for _ in range(math.ceil(1.0 / min(rig.mod.Settings().step_limits)) + 3):
        rig.send(person(True))
    cmds_after_converge = rig.call("info")["commands"]
    for _ in range(10):
        assert not rig.send(person(True))
        rig.active[0].tick()
    info = rig.call("info")
    assert info["commands"] == cmds_after_converge
    assert not info["control_stream"]["right"]["holding"]
    assert "error" in rig.call("config", mirror=False)
    assert "error" in rig.call("start", input_topic="/camera/pose")
    assert len(rig.active) == 1
    # Rebinding while paused cleanly reopens the stream disarmed; running still refuses.
    assert rig.call("pause")["state"] == "paused"
    rebound = rig.call("config", bound_side="both", mirror=False)
    assert rebound["state"] == "configured" and rebound["bound_side"] == "both"
    info = rig.call("info")
    assert info["state"] == "ready" and info["armed"] is True
    assert len(rig.active) == 1 and len(rig.active_tianyi) == 1


def test_hand_preempts_hand_imitate_and_blocks_while_in_flight(rig):
    arbiter = rig.device.HandMotionArbiter()
    hand = rig.device.HandPlugin({}, "test", rig.ros, hand_arbiter=arbiter)
    hand.start()
    imitate = rig.mod.TianyiHandImitatePlugin(
        {}, "test", rig.ros, hand_arbiter=arbiter, clock=rig.mono_clock, wall_clock=rig.wall_clock)
    try:
        assert imitate.dispatch("start", {"input_topic": "/camera/pose", "bound_side": "right"})["state"] == "ready"
        rig.feed_state("right", 0.0)
        assert not imitate.accept(rig.frame(person()))
        assert imitate.dispatch("execute", {"confirm_motion": True})["state"] == "running"
        assert imitate.accept(rig.frame(person(True)))

        # Opposite hand must not disturb a right-only stream.
        assert "error" not in hand.dispatch("open_palm", {"side": "left"})
        assert imitate.dispatch("info", {})["state"] == "running"

        # Explicit right-hand gesture pauses the right stream before publishing.
        assert "error" not in hand.dispatch("open_palm", {"side": "right"})
        info = imitate.dispatch("info", {})
        assert info["state"] == "paused"
        assert "preempted by hand.open_palm" in info["rejects"][-1]
        assert not imitate.accept(rig.frame(person()))

        # Resume, then verify set_fingers_raw preempts it too.
        rig.feed_state("right", 0.0)
        assert imitate.dispatch("resume", {"confirm_motion": True})["state"] == "running"
        assert "error" not in hand.dispatch("set_fingers_raw", {"side": "both", "index": 50})
        info = imitate.dispatch("info", {})
        assert info["state"] == "paused"
        assert "preempted by hand.set_fingers_raw" in info["rejects"][-1]

        # During hand.reset, stream is paused first and resume fails closed until reset completes.
        rig.feed_state("right", 0.0)
        assert imitate.dispatch("resume", {"confirm_motion": True})["state"] == "running"
        observed = {}

        def fake_clear(side):
            observed["state_during_reset"] = imitate.dispatch("info", {})["state"]
            observed["in_flight"] = hand.motion_in_flight(side)
            observed["resume_during_reset"] = imitate.dispatch("resume", {"confirm_motion": True})
            return {"ok": True}

        hand._clear_error = fake_clear
        hand._calibrate = lambda side: {"ok": True}
        reset_res = hand.dispatch("reset", {"side": "right"})
        assert reset_res["ok"] is True
        assert observed["state_during_reset"] == "paused"
        assert observed["in_flight"] is True
        assert observed["resume_during_reset"]["state"] == "error"
        assert "hand motion in flight" in observed["resume_during_reset"]["error"]
        assert not hand.motion_in_flight("right")
        rig.feed_state("right", 0.0)
        assert imitate.dispatch("resume", {"confirm_motion": True})["state"] == "running"
    finally:
        imitate.stop()
        rig.active_tianyi.remove(hand._pub_node)
        hand._pub_node.destroy_node()


def test_servo_hand_and_hand_imitate_arbitration(rig, monkeypatch):
    # Stub bodyctrl_msgs needed by servo._open without leaking outside rig.
    rig.stub("bodyctrl_msgs", msg=rig.stub(
        "bodyctrl_msgs.msg",
        CmdSetMotorPosition=SimpleNamespace,
        SetMotorPosition=SimpleNamespace,
        MotorStatusMsg=SimpleNamespace,
    ))
    servo_mod = rig.load("_tianyi_imitate_servo", "servo.py")

    # servo._open creates both domain-0 and domain-42 publishers (JointState, CmdSetMotorPosition, String).
    def any_publisher(self, cls, topic, qos):
        rig.sent.setdefault(topic, [])
        return SimpleNamespace(publish=rig.sent[topic].append)

    monkeypatch.setattr(rig.Node, "create_publisher", any_publisher)

    arbiter = rig.device.HandMotionArbiter()
    hand = rig.device.HandPlugin({}, "test", rig.ros, hand_arbiter=arbiter)
    hand.start()
    servo = servo_mod.TianyiServoPlugin({}, "test", rig.ros, hand_arbiter=arbiter)
    imitate = rig.mod.TianyiHandImitatePlugin(
        {}, "test", rig.ros, hand_arbiter=arbiter, servo_plugin=servo,
        clock=rig.mono_clock, wall_clock=rig.wall_clock)
    try:
        assert imitate.dispatch("start", {"input_topic": "/camera/pose", "bound_side": "right"})["state"] == "ready"
        rig.feed_state("right", 0.0)
        assert not imitate.accept(rig.frame(person()))
        assert imitate.dispatch("execute", {"confirm_motion": True})["state"] == "running"

        # A failed servo.start must NOT preempt a running hand_imitate stream.
        orig_open = servo._open
        servo._open = lambda topic: (_ for _ in ()).throw(RuntimeError("boom"))
        try:
            err = servo.dispatch("start", {"input_topic": "/vla/action"})
            assert err["state"] == "error"
            assert not servo.is_streaming()
            assert imitate.dispatch("info", {})["state"] == "running"
            assert imitate.dispatch("info", {})["confirmed_person_id"] == 1
        finally:
            servo._open = orig_open

        # Starting servo preempts hand_imitate and blocks resume while streaming.
        assert servo.dispatch("start", {"input_topic": "/vla/action"})["state"] == "running"
        assert servo.is_streaming()
        info = imitate.dispatch("info", {})
        assert info["state"] == "paused"
        assert "preempted by servo.start" in info["rejects"][-1]
        rig.feed_state("right", 0.0)
        blocked = imitate.dispatch("resume", {"confirm_motion": True})
        assert blocked["state"] == "error" and "servo stream is active" in blocked["error"]

        # Pausing servo lets hand_imitate resume; resuming servo preempts hand_imitate again.
        assert servo.dispatch("pause", {})["state"] == "paused"
        assert not servo.is_streaming()
        rig.feed_state("right", 0.0)
        assert imitate.dispatch("resume", {"confirm_motion": True})["state"] == "running"
        assert servo.dispatch("resume", {})["state"] == "running"
        info = imitate.dispatch("info", {})
        assert info["state"] == "paused"
        assert "preempted by servo.resume" in info["rejects"][-1]

        # Explicit hand gesture preempts live servo stream too.
        assert "error" not in hand.dispatch("open_palm", {"side": "right"})
        assert not servo.is_streaming()
        assert servo.dispatch("info", {})["state"] == "paused"
        assert any("preempted by hand.open_palm" in r for r in servo.dispatch("info", {})["recent_rejects"])

        # While hand motion is in flight, servo refuses resume.
        with hand.claim_motion("right", "hand.reset"):
            err = servo.dispatch("resume", {})
            assert err["state"] == "error"
    finally:
        imitate.stop()
        servo.stop()
        rig.active_tianyi.remove(hand._pub_node)
        hand._pub_node.destroy_node()


def test_back_of_hand_visibility_threshold_and_feedback_roundtrip(rig):
    cfg = rig.mod.Settings()
    # Moderate visibility (0.35, typical for curled back-of-hand) passes with default 0.30.
    low_vis_hand = [[x, y, 0.35] for x, y, _ in hand(True)]
    assert rig.mod.hand_target(low_vis_hand, cfg)[0] == pytest.approx(1.0)
    # Very low visibility (0.20) is still rejected under default 0.30.
    too_low = [[x, y, 0.20] for x, y, _ in hand(True)]
    with pytest.raises(ValueError, match="low visibility"):
        rig.mod.hand_target(too_low, cfg)
    # Lowering min_hand_visibility moves the palm (wrist / middle-MCP) gate together.
    relaxed = rig.mod.Settings(min_hand_visibility=0.15)
    assert rig.mod.hand_target(too_low, relaxed)[0] == pytest.approx(1.0)
    bad_palm = list(too_low)
    bad_palm[0] = [bad_palm[0][0], bad_palm[0][1], 0.10]
    with pytest.raises(ValueError, match="low palm visibility"):
        rig.mod.hand_target(bad_palm, relaxed)
    # Repeated per-frame held-hand warnings increment reject_counts without evicting rare events.
    rig.run()
    rig.plugin.preempt("right", "hand.open_palm")
    for _ in range(15):
        f = rig.frame(person(True))
        f["persons"][0]["hand_image_stamp"] = {}
        assert not rig.plugin.accept(f)
    info = rig.call("info")
    assert info["reject_counts"]["held or stale hand landmarks"] == 15
    assert "preempted by hand.open_palm" in info["rejects"]
    # Wire command <-> state feedback conversion is exact inverse.
    for pct in ([0, 25, 50, 75, 95, 75], [100, 100, 100, 100, 95, 75]):
        msg = rig.device._inspire_hand_command(pct)
        closure = rig.device._inspire_hand_state_to_closure(msg)
        assert closure == pytest.approx([p / 100.0 for p in pct])


def test_stop_releases_lock_before_destroying_ros_nodes(rig):
    import threading

    lock_free_during_remove = []
    orig_remove = rig.ros.executor_core.remove_node

    def probe_lock(node):
        def worker():
            got = rig.plugin._lock.acquire(blocking=False)
            lock_free_during_remove.append(got)
            if got:
                rig.plugin._lock.release()
        t = threading.Thread(target=worker)
        t.start()
        t.join()
        orig_remove(node)

    rig.ros.executor_core.remove_node = probe_lock
    rig.call("start", input_topic="/camera/pose")
    assert rig.call("stop")["state"] == "idle"
    assert lock_free_during_remove == [True]


def test_concurrent_stop_during_unlocked_start_leaves_no_orphan_nodes(rig, monkeypatch):
    orig_create_sub = rig.Node.create_subscription
    fired = []

    def stop_mid_open(self, cls, topic, callback, qos):
        orig_create_sub(self, cls, topic, callback, qos)
        if topic == "/camera/pose" and not fired:
            fired.append(True)
            assert rig.call("stop")["state"] == "idle"

    monkeypatch.setattr(rig.Node, "create_subscription", stop_mid_open)
    res = rig.call("start", input_topic="/camera/pose")
    assert res["state"] == "error" and "stopped" in res["error"]
    assert rig.call("info")["state"] == "idle"
    assert not rig.active and not rig.active_tianyi and all(node.destroyed for node in rig.nodes)


def test_arm_gesture_and_weigh_arbitrate_without_hand_plugin_enabled(rig, monkeypatch, tmp_path):
    # Arbitration must work through standalone HandMotionArbiter even when
    # plugins.hand.enabled is false (no HandPlugin instantiated at all).
    arbiter = rig.device.HandMotionArbiter()
    imitate = rig.mod.TianyiHandImitatePlugin(
        {}, "test", rig.ros, hand_arbiter=arbiter, clock=rig.mono_clock, wall_clock=rig.wall_clock)
    try:
        assert imitate.dispatch("start", {"input_topic": "/camera/pose", "bound_side": "right"})["state"] == "ready"
        rig.feed_state("right", 0.0)
        assert not imitate.accept(rig.frame(person()))
        assert imitate.dispatch("execute", {"confirm_motion": True})["state"] == "running"

        # ArmGesturePlugin wired to hand_arbiter preempts hand_imitate and holds claim during gesture.
        arm_g = rig.device.ArmGesturePlugin({}, "test", rig.ros, hand_arbiter=arbiter)
        arm_g._publisher = SimpleNamespace(publish=lambda msg: None)
        arm_g._hand_publishers = {
            s: SimpleNamespace(get_subscription_count=lambda: 1, publish=lambda msg: None)
            for s in ("left", "right")
        }
        arm_g._preflight = lambda side: None
        arm_g._feedback_snapshot = lambda side: (0, {})
        arm_g._wait_for_arm_feedback = lambda *a: {"state": "moving"}
        observed = {}

        class _InlineSeq:
            def start(self, worker, on_done=None):
                observed["during_gesture_state"] = imitate.dispatch("info", {})["state"]
                observed["during_gesture_in_flight"] = arbiter.motion_in_flight("right")
                rig.feed_state("right", 0.0)
                observed["during_gesture_resume"] = imitate.dispatch("resume", {"confirm_motion": True})
                if on_done:
                    on_done(False)

            def cancel(self):
                return True

        arm_g._sequence = _InlineSeq()
        res = arm_g.dispatch("welcome", {"side": "right", "cycles": 1})
        assert res["state"] == "running"
        assert observed["during_gesture_state"] == "paused"
        assert observed["during_gesture_in_flight"] is True
        assert observed["during_gesture_resume"]["state"] == "error"
        assert "hand motion in flight" in observed["during_gesture_resume"]["error"]
        assert not arbiter.motion_in_flight("right")

        # WeighPlugin wired to hand_arbiter also preempts hand_imitate and blocks resume while in flight.
        rig.feed_state("right", 0.0)
        assert imitate.dispatch("resume", {"confirm_motion": True})["state"] == "running"
        weigh_mod = rig.load("_tianyi_imitate_weigh", "weigh.py")
        weigh = weigh_mod.WeighPlugin(
            {"state_file": str(tmp_path / "weigh.json"), "sides": ["right"]},
            "test", rig.ros, acp_notify=lambda *a: None, hand_arbiter=arbiter)
        weigh._node = object()  # already started
        weigh_obs = {}
        started_ev = __import__("threading").Event()
        release_ev = __import__("threading").Event()

        def fake_prepare(args):
            weigh_obs["state"] = imitate.dispatch("info", {})["state"]
            weigh_obs["in_flight"] = arbiter.motion_in_flight("right")
            rig.feed_state("right", 0.0)
            weigh_obs["resume"] = imitate.dispatch("resume", {"confirm_motion": True})
            started_ev.set()
            release_ev.wait(timeout=2.0)
            return {"state": "ready", "side": "right"}

        weigh._engine.prepare = fake_prepare
        wres = weigh.dispatch("prepare", {"side": "right", "confirm": True})
        assert wres["state"] == "moving"
        assert started_ev.wait(timeout=2.0)
        assert weigh_obs["state"] == "paused"
        assert weigh_obs["in_flight"] is True
        assert weigh_obs["resume"]["state"] == "error"
        assert "hand motion in flight" in weigh_obs["resume"]["error"]
        release_ev.set()
        weigh._worker.join(timeout=2.0)
        assert not arbiter.motion_in_flight("right")

        # weigh.calibrate must also claim hand motion and reject invalid sides without claiming "both".
        rig.feed_state("right", 0.0)
        assert imitate.dispatch("resume", {"confirm_motion": True})["state"] == "running"
        cal_obs = {}

        def fake_calibrate(args):
            cal_obs["state"] = imitate.dispatch("info", {})["state"]
            cal_obs["in_flight"] = arbiter.motion_in_flight("right")
            return {"state": "ok"}

        weigh._engine.calibrate = fake_calibrate
        assert weigh.dispatch("calibrate", {"side": "right"})["state"] == "ok"
        assert cal_obs["state"] == "paused" and cal_obs["in_flight"] is True
        assert not arbiter.motion_in_flight("right")
        rig.feed_state("right", 0.0)
        assert imitate.dispatch("resume", {"confirm_motion": True})["state"] == "running"
        bad_side = weigh.dispatch("weigh", {"side": "invalid"})
        assert bad_side["state"] == "error"
        assert imitate.dispatch("info", {})["state"] == "running"

        # If a preempt callback raises during weigh._start_async, _busy must not leak.
        def failing_preempt(side, reason):
            raise RuntimeError("preempt boom")

        arbiter.register_stream_preempt(failing_preempt)
        try:
            with pytest.raises(RuntimeError, match="preempt boom"):
                weigh.dispatch("prepare", {"side": "right", "confirm": True})
            assert not arbiter.motion_in_flight("right")
            assert not weigh._busy.locked()
        finally:
            arbiter._stream_preempts.remove(failing_preempt)
    finally:
        imitate.stop()
        rig.active_tianyi.remove(arm_g._pub_node)
        arm_g._pub_node.destroy_node()


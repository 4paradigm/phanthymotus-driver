"""A3 bundle, Core bridge and raw leg odometry. All transports are fakes."""
import json
import math
import sys
import time
from types import SimpleNamespace
from unittest.mock import ANY, Mock, patch

import pytest

import test_device as td
import domain_bridge
from a3_bridge_worker import bridge_worker
from agibot.A3.loco_servo import ODOMETRY_TOPIC
from common.vendor_runtime import DriverBundle


TOPIC = "/actucore/navi/cmd"


def build(*, ros2=None, **plugins):
    config = json.loads(json.dumps(td.BASE_CONFIG))
    config["plugins"] = {"loco": {"enabled": True}, **plugins}
    return td.build_bundle_plugins(config, ros2=ros2)


def direct(**plugins):
    ros2 = td.FakeROS2()
    ros2.executor_core.context = ros2.ctx_core = SimpleNamespace(on_shutdown=Mock())
    return build(ros2=ros2, **plugins)


def test_shipped_and_legacy_config_with_core_bridge():
    config = td.yaml.safe_load((td.DEVICE_DIR / "config.yaml").read_text(encoding="utf8"))
    assert config["plugins"]["loco_servo"]["enabled"] is True
    assert td.load_driver_yaml_cards()["loco_servo"] == "actuator"
    assert config["ros"]["core_bridge"] is True
    with patch.object(td.device, "CoreBridge") as factory:
        plugins, transport = td.build_bundle_plugins(config)
        bundle = DriverBundle(plugins)
        card = plugins["loco_servo"]
        bridge = factory.return_value
        nodes = plugins["loco"].nodes
        assert card.get_tool()["topic_in"][0]["format"] == "control/velocity"
        assert bundle.dispatch("loco_servo", {"action": "info"})["state"] == "idle"
        assert bundle.dispatch("loco_servo", {"action": "start", "input_topic": TOPIC})["state"] == "ready"
        bridge.subscribe.assert_called_once_with(TOPIC, nodes._String, ANY, 1, on_lost=ANY)
        assert TOPIC not in dict(nodes.robot.subscriptions)
        assert bundle.dispatch("loco_servo", {"action": "stop"})["state"] == "idle"
        bridge.unsubscribe.assert_called_once_with(bridge.subscribe.return_value)
        assert transport.calls == [] and not nodes.locomotion_pub.published
    assert "loco_servo" in build()[0]
    assert "loco_servo" in build(loco_servo={})[0]


@pytest.fixture
def monitored(monkeypatch):
    config = json.loads(json.dumps(td.BASE_CONFIG))
    config["ros"]["core_bridge"] = True
    config["plugins"] = {"loco": {"enabled": True}}
    monkeypatch.setitem(sys.modules, "rclpy.serialization",
                        SimpleNamespace(deserialize_message=lambda payload, cls: cls(),
                                        serialize_message=lambda msg: b""))
    with (patch.object(td.device.CoreBridge, "start"),
          patch.object(domain_bridge, "_run_subscription", bridge_worker)):
        # The disabled publisher workers need no queues or OS semaphores.
        # Restore the real context before starting the monitored subscriber.
        with patch.object(domain_bridge.mp.get_context("spawn"), "Queue"):
            plugins, transport = td.build_bundle_plugins(config)
        preview = plugins["loco_servo"]
        nodes = plugins["loco"].nodes
        try:
            yield preview, nodes.core_bridge
        finally:
            preview.stop()
            nodes.core_bridge.stop()
        assert not nodes.locomotion_pub.published and transport.calls == []


@pytest.mark.parametrize("topic", ["/bad_init", "/timeout", "/unsupported"])
def test_bridge_start_requires_worker_confirmation(monitored, topic, monkeypatch):
    card, bridge = monitored
    if topic == "/timeout":
        monkeypatch.setattr(domain_bridge._BridgeSubscription, "START_TIMEOUT_S", .1)
    result = card.dispatch("start", {"input_topic": topic})
    assert result["state"] == "error"
    if topic == "/timeout":
        assert "初始化超时" in result["message"]
    if topic == "/unsupported":
        assert "UnsupportedSubscriptionType" in result["message"]
    assert not bridge._subscriptions
    info = card.dispatch("info", {})
    assert info["state"] == "idle" and info["topic_in"] == []
    assert info["preview"] == [0.] * 6


def test_unsupported_type_sends_failure_before_ros_start(monkeypatch):
    import os
    messages = Mock()
    ros = Mock()
    with patch.dict(os.environ), patch.dict(sys.modules, {
        "rclpy": ros, "rclpy.node": Mock(), "rclpy.qos": Mock(),
        "rclpy.serialization": Mock(), "sensor_msgs.msg": Mock(),
        "std_msgs.msg": Mock(), "audio_msgs.msg": Mock(),
    }), patch("common.logsafe.install"):
        domain_bridge._run_subscription(messages, Mock(), "", 42, TOPIC,
                                        "unknown/msg/Unsupported", 1, monitored=True)
    ros.init.assert_not_called()
    messages.send_bytes.assert_called_once_with(b"unsupported_type")


@pytest.mark.parametrize("error", [RuntimeError, OSError])
def test_monitored_callback_fault_is_logged_and_closes_subscription(monkeypatch, capsys, error):
    msg = object()
    monkeypatch.setitem(sys.modules, "rclpy.serialization",
                        SimpleNamespace(deserialize_message=lambda data, cls: msg))
    sub = domain_bridge._BridgeSubscription.__new__(domain_bridge._BridgeSubscription)
    sub._reader, sub._process, sub._stop = Mock(), Mock(), Mock()
    sub._reader.recv_bytes.side_effect = [b"sample", EOFError()]
    sub._stop.is_set.return_value = False
    sub._process.is_alive.return_value = True
    sub._topic, sub._msg_type = TOPIC, object
    sub._callback = Mock(side_effect=error("receiver failed"))
    sub._on_lost = Mock()
    sub._dispatch_monitored()
    sub._callback.assert_called_once_with(msg)
    sub._reader.recv_bytes.assert_called_once()
    sub._reader.close.assert_called_once()
    sub._on_lost.assert_called_once()
    log = capsys.readouterr().out
    assert TOPIC in log and error.__name__ in log and "receiver failed" in log


def test_bridge_exit_clears_preview_and_requires_fresh_subscription(monitored):
    card, bridge = monitored
    started = card.dispatch("start", {"input_topic": TOPIC})
    assert started["state"] == "ready", started
    assert started["topic_in"] == [
        {"topic": TOPIC, "format": "control/velocity"}]
    handle, = bridge._subscriptions
    time.sleep(.01)
    now = time.time_ns() // 1_000_000
    handle._callback(SimpleNamespace(data=json.dumps({
        "schema": "motus.control/1", "seq": 1, "source": "mcp__actucore__navi", "ttl_ms": 200,
        "stamp_ms": now, "obs_stamp_ms": now, "mode": "twist", "dof": 6,
        "values": [.05, 0, 0, 0, 0, .1]})))
    assert card.dispatch("info", {})["preview"][0] == .05
    handle._process.terminate()
    handle._thread.join(timeout=2)
    assert not handle._thread.is_alive()
    lost = card.dispatch("info", {})
    assert lost["state"] == "error" and lost["reason"] == "subscription lost"
    assert lost["preview"] == [0.] * 6 and lost["topic_in"] == []
    assert card.dispatch("resume", {})["state"] == "error"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not bridge._subscriptions and not handle._process.is_alive()
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "ready"
    replacement, = bridge._subscriptions
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not replacement._process.is_alive() and not replacement._thread.is_alive()
    assert card.dispatch("info", {})["state"] == "idle"


@pytest.mark.parametrize("settings", [
    {"loco_servo": {"enabled": False}}, {"loco_servo": {"enabled": "false"}},
    {"loco_servo": None}, {"loco": {"enabled": False}, "loco_servo": {"enabled": True}},
])
def test_preview_respects_disablement(settings):
    assert "loco_servo" not in build(**settings)[0]
    with td.missing_ros_module("ros2_plugin_proto.msg"):
        plugins, _ = build(joints={"enabled": True}, **settings)
        assert "loco_servo" not in plugins
        assert plugins["joints"].nodes.leg_velocity is None


def test_explicit_preview_request_explains_parent_disablement(capsys):
    plugins, transport = build(loco={"enabled": False}, loco_servo={"enabled": True})
    assert "loco_servo" not in plugins and not transport.calls
    log = capsys.readouterr().out
    assert "[loco_servo]" in log and "plugins.loco.enabled" in log
    build(loco={"enabled": False}, loco_servo={"enabled": False})
    assert "[loco_servo]" not in capsys.readouterr().out


@pytest.mark.parametrize("value", ["true", "false", 1, 0, None])
def test_non_boolean_loco_switch_never_registers_motion_or_preview(value, capsys):
    plugins, transport = build(joints={"enabled": True}, loco={"enabled": value},
                               loco_servo={"enabled": True})
    nodes = plugins["joints"].nodes
    assert "loco" not in plugins and "loco_servo" not in plugins
    assert nodes.leg_velocity is None
    assert ODOMETRY_TOPIC not in dict(nodes.robot.subscriptions)
    assert nodes.locomotion_pub.published == [] and not transport.calls
    log = capsys.readouterr().out
    assert "plugins.loco.enabled" in log and "布尔" in log


@pytest.mark.parametrize("settings", [{}, {"loco_servo": {"enabled": True}}])
def test_preview_needs_no_command_wrapper_but_motion_cards_still_do(settings):
    with td.missing_ros_module("ros2_plugin_proto.msg"):
        plugins, transport = direct(joints={"enabled": True}, waist_control={"enabled": True}, **settings)
        nodes = plugins["joints"].nodes
        assert "loco" not in plugins and "waist_control" not in plugins
        assert nodes.locomotion_pub is nodes.waist_pub is None
        assert nodes.leg_velocity is not None
        assert [name for name, _ in nodes.robot.subscriptions].count(ODOMETRY_TOPIC) == 1
        assert "loco_servo" in plugins
        card = plugins["loco_servo"]
        assert card.dispatch("start", {"input_topic": TOPIC, "dry_run": False})["state"] == "error"
        assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "ready"
        assert TOPIC in dict(nodes.core.subscriptions)
        info = card.dispatch("info", {})
        assert info["dry_run"] and not info["physical_output"]
        assert info["feedback"]["status"] == "missing"
        assert card.dispatch("stop", {})["state"] == "idle"
        assert not transport.calls


@pytest.mark.parametrize("loss", ["context", "node"])
def test_direct_core_loss_invalidates_preview_but_idle_publisher_does_not(loss):
    plugins, transport = direct()
    card = plugins["loco_servo"]
    nodes = plugins["loco"].nodes
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "ready"
    waiting = card.dispatch("info", {})
    assert waiting["ok"] and waiting["accepted"] == 0 and waiting["topic_in"]
    if loss == "context":
        nodes.core.context.on_shutdown.assert_called_once()
        nodes.core.context.on_shutdown.call_args.args[0]()
    else:
        nodes.core.destroy_node()
    lost = card.dispatch("info", {})
    assert lost["state"] == "error" and not lost["ok"]
    assert lost["reason"] == "subscription lost" and not lost["topic_in"]
    assert lost["preview"] == [0.] * 6
    assert card.dispatch("resume", {})["state"] == "error"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    assert not nodes.locomotion_pub.published and not transport.calls


def test_direct_core_unmonitored_context_cannot_claim_ready():
    plugins, transport = build()
    nodes = plugins["loco"].nodes
    card = plugins["loco_servo"]
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    assert TOPIC not in dict(nodes.core.subscriptions)
    assert not card.dispatch("info", {})["topic_in"]
    assert not nodes.locomotion_pub.published and not transport.calls


def test_direct_core_shutdown_only_notifies_current_subscription_once():
    plugins, _ = direct()
    nodes = plugins["loco"].nodes
    old, current = Mock(), Mock()
    assert nodes.subscribe_core_text(TOPIC, old)()
    close = nodes.subscribe_core_text(TOPIC, current)
    nodes.core.context.on_shutdown.assert_called_once()
    nodes.core.context.on_shutdown.call_args.args[0]()
    nodes.core.destroy_node()
    old.assert_not_called()
    current.assert_called_once_with(None)
    assert close()


def test_direct_core_shutdown_during_subscribe_rolls_back_handle():
    plugins, _ = direct()
    nodes = plugins["loco"].nodes
    card = plugins["loco_servo"]
    native = nodes.core._node
    subscribe = native.create_subscription

    def race(*args):
        handle = subscribe(*args)
        native.context.on_shutdown.call_args.args[0]()
        return handle

    with patch.object(native, "create_subscription", race):
        assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    assert TOPIC in native.destroyed_subscriptions and TOPIC not in dict(native.subscriptions)
    assert not card.dispatch("info", {})["topic_in"]


def test_core_input_is_exclusive_and_cannot_enable_live_motion(monkeypatch):
    plugins, transport = direct()
    bundle = DriverBundle(plugins)
    nodes = plugins["loco"].nodes
    now = 10000
    monkeypatch.setattr(time, "time_ns", lambda: now * 1_000_000)
    monkeypatch.setattr(time, "time", lambda: now / 1000)
    monkeypatch.setattr(time, "monotonic", lambda: now / 1000)

    def call(action="info", **args):
        return bundle.dispatch("loco_servo", {"action": action, **args})

    def message(seq, **fields):
        payload = {"schema": "motus.control/1", "mode": "twist", "dof": 6, "seq": seq,
                   "source": "mcp__actucore__navi", "priority": 50, "stamp_ms": now,
                   "obs_stamp_ms": now, "ttl_ms": 100, "values": [.04, .02, 0, 0, 0, .1],
                   **fields}
        return SimpleNamespace(data=json.dumps(payload))

    assert call("start", input_topics=[TOPIC, "/second/cmd"])["state"] == "error"
    assert call("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    assert TOPIC not in dict(nodes.core.subscriptions)
    assert call("start", input_topics=[TOPIC])["state"] == "ready"
    assert call()["control_interface"]["footprint"] == {
        "shape": "box", "half_width": .26, "half_length": .15, "height": 1.74, "source": "estimate"}
    receive = dict(nodes.core.subscriptions)[TOPIC]
    now += 10
    receive(message(1, frame="map"))
    assert call()["rejected"] == 1 and call()["preview"] == [0.] * 6
    receive(message(2))
    assert call()["preview"] == [.04, .02, 0, 0, 0, .1]
    assert call()["feedback"]["status"] == "missing"
    now += 150
    assert call()["preview"] == [0.] * 6
    assert call("stop")["state"] == "idle"
    assert TOPIC in nodes.core.destroyed_subscriptions
    assert call("start", input_topic=TOPIC)["state"] == "ready"
    now += 10
    receive(message(3))
    assert call()["accepted"] == 0
    assert call()["physical_output"] is False and call()["dry_run"] is True
    assert nodes.locomotion_pub.published == [] and transport.calls == []
    assert call("stop")["state"] == "idle"


@pytest.fixture
def odometry():
    plugins, transport = build()
    nodes = plugins["loco"].nodes
    assert [name for name, _ in nodes.robot.subscriptions].count(ODOMETRY_TOPIC) == 1
    callback = dict(nodes.robot.subscriptions)[ODOMETRY_TOPIC]
    nodes.robot.get_clock = Mock()
    nodes.robot.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000

    def receive(*, stamp_ns=1_950_000_000, vx=.1, vy=-.08, wz=.2,
                frames=("odom", "pelvis"), stamp_parts=None, orientation_w=1.):
        msg = td.FakeMsg()
        msg.header.frame_id, msg.child_frame_id = frames
        msg.header.stamp.sec, msg.header.stamp.nanosec = stamp_parts or divmod(stamp_ns, 10**9)
        q = msg.pose.pose.orientation
        q.w, q.x, q.y, q.z = orientation_w, 0., 0., 0.
        msg.twist.twist.linear.x, msg.twist.twist.linear.y = vx, vy
        msg.twist.twist.angular.z = wz
        callback(msg)
        feedback = plugins["loco_servo"].dispatch("info", {})["feedback"]
        json.dumps(feedback, allow_nan=False)
        return feedback

    yield receive, nodes
    assert transport.calls == [] and nodes.locomotion_pub.published == []


def test_feedback_preserves_units_and_legacy_turn_state(odometry):
    receive, nodes = odometry
    sample = receive()
    assert sample["status"] == "fresh" and sample["child_frame"] == "pelvis"
    assert 50 <= sample["age_ms"] < sample["max_age_ms"] == 400
    assert sample["standstill"] is None
    axes = sample["axes"]
    assert [(axes[k]["value"], axes[k]["unit"]) for k in ("vx", "vy", "wz")] == [
        (.1, "m/s"), (-.08, "m/s"), (.2, "rad/s")]
    assert nodes.loco_odometry.rate_deg_s == pytest.approx(math.degrees(.2))


@pytest.mark.parametrize(("fields", "status", "turn_sample"), [
    ({"orientation_w": 0.}, "fresh", False),
    ({"stamp_ns": 2_020_000_000}, "invalid", True),
    ({"stamp_ns": 2_051_000_000}, "invalid", False),
    ({"stamp_ns": 1_500_000_000}, "stale", False),
])
def test_twist_diagnostics_do_not_authorize_a_turn(odometry, fields, status, turn_sample):
    receive, nodes = odometry
    sample = receive(**fields)
    assert sample["status"] == status
    assert (nodes.loco_odometry is not None) is turn_sample
    assert sample["orientation_checked"] is False and sample["standstill"] is None
    if status == "invalid":
        assert all(axis["value"] is None for axis in sample["axes"].values())
    else:
        assert sample["axes"]["vx"]["value"] == .1


@pytest.mark.parametrize(("fields", "status"), [
    ({"stamp_ns": 1_500_000_000}, "stale"), ({"stamp_ns": 2_010_000_000}, "invalid"),
    ({"stamp_ns": 0}, "invalid"), ({"vx": None}, "missing"),
    ({"vx": float("nan")}, "invalid"), ({"vy": float("inf")}, "invalid"),
    ({"wz": float("nan")}, "invalid"), ({"wz": 1.}, "over_limit"),
])
def test_bad_odometry_is_not_zero_or_standstill(odometry, fields, status):
    receive, _ = odometry
    sample = receive(**fields)
    assert sample["status"] == status and sample["standstill"] is None
    if "stamp_ns" not in fields:
        axis = sample["axes"][next(iter(fields))]
        assert axis["status"] == status
        if status == "over_limit":
            assert axis["value"] == 1. and axis["card_limits"][1] == pytest.approx(math.pi / 4)
        else:
            assert axis["value"] is None


def test_identical_odometry_stamp_does_not_refresh_age(odometry):
    receive, _ = odometry
    with patch("agibot.A3.loco_servo.time") as clock:
        clock.monotonic.return_value = 10.
        assert receive()["status"] == "fresh"
        clock.monotonic.return_value = 10.5
        duplicate = receive()
        assert duplicate["status"] == "stale" and duplicate["age_ms"] == 550
        assert duplicate["axes"]["vx"]["value"] == .1
        assert all(axis["status"] == "stale" for axis in duplicate["axes"].values())
        assert receive(stamp_ns=1_960_000_000)["status"] == "fresh"


@pytest.mark.parametrize(("fields", "status"), [
    ({"stamp_parts": (0, 1_960_000_000)}, "invalid"),
    ({"stamp_ns": 2_010_000_000}, "invalid"),
    ({"frames": ("odom", "")}, "invalid"),
    ({"frames": ("odom", "odom")}, "invalid"),
    ({"vx": -.2}, "conflict"),
    ({"stamp_ns": 1_940_000_000}, "conflict"),
])
def test_invalid_frame_never_reports_plausible_velocities(odometry, fields, status):
    receive, _ = odometry
    assert receive()["status"] == "fresh"
    bad = receive(wz=1., **fields)
    for sample in (bad, receive()):  # the last good sequence cannot clear the fault
        assert sample["status"] == status and sample["standstill"] is None
        assert set(sample["axes"]) == {"vx", "vy", "wz"}
        for axis in sample["axes"].values():
            assert axis["value"] is None and axis["status"] == status
            assert axis["unit"] and axis["card_limits"]
    recovered = receive(stamp_ns=1_970_000_000)
    assert recovered["status"] == "fresh" and recovered["axes"]["vx"]["value"] == .1


def test_replayed_or_conflicting_feedback_does_not_become_fresh(odometry):
    receive, _ = odometry
    assert receive()["status"] == "fresh"
    assert receive(vx=-.2)["status"] == "conflict"
    assert receive()["status"] == "conflict"
    assert receive(stamp_ns=1_940_000_000)["status"] == "conflict"
    assert receive(stamp_ns=1_970_000_000)["status"] == "fresh"

"""Exercise the real bundle, command callback, ControlSink and raw DDS taps.

Run from the driver root with python3 -m pytest unitree/go2/tests.
All ROS and Unitree entry points are replaced before importing main.
"""

import importlib
import json
import queue
import sys
import threading
import time
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS
from unittest.mock import Mock, call, patch

import pytest
import yaml

from common import logsafe
from common.control import sink


ROOT = Path(__file__).resolve().parents[1]
TOPIC = "/actucore/navi/cmd"


class Node:
    def __init__(self, name):
        self.name = name
        self.closed = False

    def create_subscription(self, kind, topic, callback, depth):
        assert depth == 1
        self.callback = callback

    def get_logger(self):
        return Mock()

    def create_publisher(self, *args):
        return Mock()

    def destroy_node(self):
        self.closed = True


def bundle(m, **overrides):
    plugins = {key: {"enabled": True} for key in ("state", "loco", "motion_switcher", "obstacles_avoid")}
    plugins.update(overrides)
    return m.Go2DeviceBundle({"plugins": plugins}, "go2", Mock(), Mock())


@pytest.fixture()
def rig(monkeypatch, request):
    monkeypatch.syspath_prepend(str(ROOT))
    for module in ("rclpy", "rclpy.executors", "rclpy.node", "rclpy.qos", "std_msgs",
                   "std_msgs.msg", "audio_msgs", "audio_msgs.msg", "unitree_sdk2py",
                   "unitree_sdk2py.core", "unitree_sdk2py.core.channel",
                   "unitree_sdk2py.idl.unitree_go.msg.dds_"):
        monkeypatch.setitem(sys.modules, module, ModuleType(module))
    sys.modules["rclpy.node"].Node = Node
    qos = sys.modules["rclpy.qos"]
    qos.QoSProfile = NS
    qos.ReliabilityPolicy = qos.HistoryPolicy = qos.DurabilityPolicy = Mock()
    sys.modules["std_msgs.msg"].String = NS
    sys.modules["audio_msgs.msg"].AudioChunk = NS
    channel = sys.modules["unitree_sdk2py.core.channel"]
    channel.ChannelFactoryInitialize = channel.ChannelSubscriber = Mock()
    dds = sys.modules["unitree_sdk2py.idl.unitree_go.msg.dds_"]
    dds.LowState_ = dds.SportModeState_ = object
    monkeypatch.setattr(logsafe, "install", Mock())
    modules = ("main", "device", "rpc_proxy", "servo_feedback", "loco_servo")
    for module in modules:
        monkeypatch.delitem(sys.modules, module, raising=False)
    main, device, proxy, feedback, servo = map(importlib.import_module, modules)
    clock = NS(t=100000, time=lambda: clock.t / 1000, monotonic=lambda: clock.t / 1000)
    for module in (device, servo, feedback, sink):
        monkeypatch.setattr(module, "time", clock)
    sdk = Mock()
    sdk.Move.return_value = sdk.StopMove.return_value = 0
    mode = Mock()
    mode.CheckMode.return_value = (0, {"form": "0", "name": "mcf"})
    monkeypatch.setattr(servo, "_clients", Mock(return_value=(sdk, mode)))
    watch = servo.LocoServo._watch
    # This fixture exercises the explicitly authorised simulation, including
    # all live-path rejection tests. Default and old mounts are tested below.
    app = bundle(main, loco_servo={"allow_live": True})
    app._rpc_proxy.StopMove.return_value = app._rpc_proxy.Move.return_value = 0
    card = app._servo
    if getattr(request, "param", None) != "watchdog":
        monkeypatch.setattr(card, "_watch", lambda *args: None)
    nodes = {p._node.name: p._node for p in app._plugins if isinstance(getattr(p, "_node", None), Node)}
    r = NS(clock=clock, main=main, device=device, proxy=proxy, module=servo, app=app, card=card,
           sdk=sdk, mode=mode, nodes=nodes, seq=0, stamp=0, watch=watch)
    r.dispatch = lambda action, **args: app.dispatch("loco_servo", {"action": action, **args})
    r.info = lambda: r.dispatch("info")
    try:
        yield r
    finally:
        card.stop()
        for module in modules:
            sys.modules.pop(module, None)


def sample(r, *, soc=90, remote=None, stamp=None, **changes):
    r.stamp += 1
    n = r.stamp if stamp is None else stamp
    common = {"error_code": 100, "mode": 0, "gait_type": 0, "progress": 0.,
              "imu_state": NS(gyroscope=[0., 0., 0.]),
              "stamp": NS(sec=1, nanosec=n), "velocity": [0., 0., 0.], "yaw_speed": 0.}
    # These are the same callbacks registered with ChannelSubscriber. Skip
    # only the unrelated outbound ROS relays, not the raw data consumption.
    sport = r.nodes["go2_loco_state"]
    sport._last_pub_time = r.clock.monotonic()
    sport._on_state(NS(**{**common, **changes}))
    low = r.nodes["go2_low_state"]
    low._last_bms_time = low._last_imu_time = low._last_joints_time = low._last_remote_time = r.clock.monotonic()
    low._on_state(NS(tick=n, bms_state=NS(soc=soc),
                     wireless_remote=bytearray(40) if remote is None else remote))


def activate_live(r, action, **args):
    args["dry_run"] = False
    offer = r.dispatch("request_confirmation", **args)
    return r.dispatch(action, confirm=True, confirmation_id=offer.get("confirmation_id"), **args)


def live(r, **args):
    sample(r)
    sample(r)
    result = activate_live(r, "start", input_topic=TOPIC, **args)
    assert result["state"] == "ready", result


def send(r, vx=.3, wz=0., node=None, **changes):
    r.seq += 1
    r.clock.t += 4
    frame = dict(schema="motus.control/1", dof=6, mode="twist", source="mcp__actucore__navi",
                 priority=50, stamp_ms=r.clock.t, obs_stamp_ms=r.clock.t, seq=r.seq,
                 ttl_ms=300, values=[vx, 0, 0, 0, 0, wz])
    frame.update(changes)
    if changes.get("obs_stamp_ms") == "missing":
        del frame["obs_stamp_ms"]
    (node or r.card._node).callback(NS(data=json.dumps(frame)))


def test_registration_defaults_and_disabled(rig):
    r = rig
    cfg = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]
    assert cfg["loco_servo"] == {"enabled": True, "allow_live": False,
                                 "dry_run": True, "rotate_only": False}
    assert "loco_servo" in {t["name"] for t in yaml.safe_load((ROOT / "driver.yaml").read_text())["cards"]}
    assert "COPY loco_servo.py servo_feedback.py /work/" in (ROOT / "Dockerfile").read_text()
    for app in (r.app, bundle(r.main), bundle(r.main, loco_servo=cfg["loco_servo"])):
        tools = [t for t in app.get_all_tools() if t["name"] == "loco_servo"]
        assert len(tools) == 1
        tool = tools[0]
        assert tool["topic_in"][0]["format"] == "control/velocity"
        assert list(tool["inputSchema"]["x-action-params"]) == ["pause"]
        assert tool["configSchema"]["properties"]["dry_run"]["default"] is True
        assert tool["configSchema"]["properties"]["dry_run"]["enum"] == [True]
        assert set(tool["configSchema"]["properties"]) == {"dry_run", "rotate_only"}
        assert "request_confirmation" in tool["inputSchema"]["properties"]["action"]["enum"]
        assert "allow_live" not in tool["inputSchema"]["properties"]
    for key in ("loco_servo", "loco", "state", "motion_switcher"):
        assert bundle(r.main, **{key: {"enabled": False}})._servo is None
    r.app.start_all()
    assert r.info()["state"] == "idle"
    assert r.dispatch("start", input_topics=[TOPIC])["control_interface"]["dry_run"] is True
    send(r)
    assert r.info()["dry_run_commands"] == 1
    r.app.stop_all()
    r.module._clients.assert_not_called()
    assert not r.app._rpc_proxy.mock_calls


@pytest.mark.parametrize("args", [
    {}, {"input_topic": ""}, {"input_topics": [TOPIC, "/other"]},
    {"input_topic": TOPIC, "input_topics": ["/other"]}, {"input_topics": TOPIC},
    {"input_topic": TOPIC, "dry_run": "false"},
    {"input_topic": TOPIC, "require_standing": False},
    {"input_topic": TOPIC, "config": {"dry_run": True}, "dry_run": False},
])
def test_bad_start(rig, args):
    assert rig.dispatch("start", **args)["state"] == "error"
    assert rig.info()["state"] == "idle" and not rig.sdk.mock_calls


@pytest.mark.parametrize("change", [
    {"values": [12, 0, 0, 0, 0, 0]}, {"values": [0, .01, 0, 0, 0, 0]},
    {"values": [0, 0, 0, 0, 0, 1.1]}, {"values": [True, 0, 0, 0, 0, 0]},
    {"values": [float("nan"), 0, 0, 0, 0, 0]}, {"stamp_ms": 160004, "obs_stamp_ms": 160004},
    {"stamp_ms": 100000}, {"obs_stamp_ms": "missing"}, {"obs_stamp_ms": 99504},
    {"source": "mcp__actucore__navi_head"}, {"ttl_ms": 501}, {"seq": -1}, {"seq": False},
    {"gripper": 1}, {"mode": "pose"}, {"schema": "other"}, {"dof": 5},
])
def test_bad_frame_cannot_be_step_limited_into_a_move(rig, change):
    live(rig)
    send(rig, **change)
    assert rig.info()["refused"] == 1
    assert not rig.sdk.mock_calls


@pytest.mark.parametrize("change", [
    {"frame": "map"}, {"frame": None}, {"units": {"angular": "deg/s"}},
    {"control_interface": {"frame": "map"}},
    {"control_interface": {"units": {"linear": "cm/s"}}},
    {"control_interface": {"units": {"angular": "deg/s"}}},
    {"control_interface": {"units": {"time": "ms"}}},
    {"control_interface": {"units": "rad/s"}},
    {"control_interface": {"joint_names": ["vy", "vx", "vz", "wx", "wy", "wz"]}},
    {"control_interface": {"mode": "joint_velocity"}},
    {"frame": "base_link", "frame_id": "map"},
    {"frame_id": "odom", "control_interface": {"frame": "base_link"}},
    {"control_interface": {"frame": "base_link", "frame_id": "map"}},
    {"control_mode": "pose"},
    {"control_interface": {"schema": "motus.control/2"}},
    {"control_interface": {"mode": "twist", "control_mode": "pose"}},
    {"linear_unit": "mm/s", "units": {"linear": "m/s"}},
    {"control_interface": {"angular_unit": "deg/s", "units": {"angular": "rad/s"}}},
    {"control_interface": {"unit": "mm"}},
    {"control_interface": None},
])
def test_contradictory_twist_metadata(rig, change):
    r = rig
    live(r)
    send(r, **change)
    assert not r.sdk.mock_calls
    assert r.info()["last_command"]["verdict"] == "REJECTED"


def test_core_full_minimal_and_no_echo(rig):
    r = rig
    live(r)
    desc = r.info()["control_interface"]
    minimal = {k: desc[k] for k in ("control_interface", "mode", "dof", "joint_names")}
    send(r, control_interface=desc)
    send(r, control_interface=minimal)
    send(r)
    send(r, frame="base_link", units={"linear": "m/s", "angular": "rad/s"})
    assert r.sdk.Move.call_count == 4 and r.info()["refused"] == 0


@pytest.mark.parametrize("target", [
    {"format": "control/head_velocity", "resource": "head"},
    {"format": "control/head_velocity"}, {"resource": "head"},
    {"format": "control/velocity", "resource": "head"},
    {"format": "control/head_velocity", "resource": "base"},
    {"resource": None}, {"format": ["control/velocity"]},
    {"control_interface": {"resource": "head"}},
    {"resource": "base", "control_interface": {"format": "control/head_velocity"}},
    {"groups": [{"resource": "head"}]},
    {"format": "control/velocity", "resource": "base", "control_interface": {
        "resource": "base", "groups": [{"resource": "base"}, {"resource": "head"}]}},
    {"control_interface": {"groups": [{"format": "control/head_velocity"}]}},
    {"control_interface": {"groups": {"resource": "head"}}},
    {"control_interface": {"groups": ["head"]}},
    {"groups": [{"frame": "head_link"}]},
    {"groups": [{"frame_id": "head_link"}]},
    {"groups": [{"format": "control/head_velocity"}]},
    {"control_interface": {"frame": "base_link", "groups": [{"frame": "head_link"}]}},
    {"control_interface": {"groups": [{"frame": "base_link", "frame_id": "head_link"}]}},
    {"x-resource": ["head"]},
    {"resource": "base", "x-resource": ["base", "head"]},
    {"groups": [{"x-resource": "head"}]},
    {"control_interface": {"x-resource": ["head"]}},
    {"control_interface": {"groups": [{"resource": "base", "x-resource": ["head"]}]}},
])
def test_primary_port_rejects_conflicting_velocity_target(rig, target):
    r = rig
    live(r)
    # A head bound to port 0 uses the same topic and source as the chassis.
    # Most commands (including seq 2) have no descriptor echo.
    send(r, vx=0., wz=.25, seq=2, **target)
    assert not r.sdk.mock_calls and r.mode.CheckMode.call_count == 1
    assert r.info()["last_command"]["verdict"] == "REJECTED"


@pytest.mark.parametrize("target", [
    {}, {"resource": "base"}, {"format": "control/velocity"},
    {"format": "control/velocity", "resource": "base", "control_interface": {
        "groups": [{"name": "base", "offset": 0, "count": 6, "unit": "m/s", "resource": "base"}]}},
    {"x-resource": "base"}, {"x-resource": ["base"]},
    {"control_interface": {"x-resource": ["base"], "groups": [
        {"frame": "base_link", "frame_id": "base_link", "x-resource": "base"}]}},
])
def test_primary_port_base_yaw_and_zero_keep_legacy_compatibility(rig, target):
    r = rig
    live(r)
    send(r, vx=0., wz=.25, **target)
    send(r, vx=0., wz=0., format="control/head_velocity", resource="head", seq=2)
    assert r.sdk.mock_calls == [call.Move(0., 0., .2)]
    assert r.info()["refused"] == 1
    send(r, vx=0., wz=0., seq=2, **target)
    assert r.sdk.mock_calls == [call.Move(0., 0., .2), call.StopMove()]


def test_primary_port_head_yaw_cannot_extend_base_lease(rig):
    r = rig
    live(r, rotate_only=True)
    send(r, vx=0., wz=.25, ttl_ms=200, format="control/velocity", resource="base")
    r.clock.t += 100
    send(r, vx=0., wz=.25, ttl_ms=300, format="control/head_velocity", resource="head")
    r.clock.t += 96
    r.card._tick()
    assert r.sdk.mock_calls == [call.Move(0., 0., .2), call.StopMove()]


@pytest.mark.parametrize("ttl,late,stop_ret", [(200, 0, 0), (200, 1, 0), (200, 1, 3104), (300, 25, 3104)])
def test_expired_previous_lease_before_next_timer(rig, ttl, late, stop_ret):
    r = rig
    live(r)
    send(r, ttl_ms=ttl)
    r.sdk.StopMove.return_value = stop_ret
    r.clock.t += ttl + late - 4  # send advances another 4 ms
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["stop_pending"] is bool(stop_ret)
    send(r, vx=.6)
    assert r.sdk.Move.call_count == (1 if stop_ret else 2)
    assert r.sdk.Move.call_args == call(.25, 0., 0.)


def test_previous_lease_expires_inside_mode_check(rig):
    r = rig
    live(r)
    send(r, ttl_ms=200)
    r.clock.t += 185
    def delayed_check():
        r.clock.t += 15
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = delayed_check
    send(r, vx=.6)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["last_command"]["verdict"] == "DROPPED"
    send(r, vx=.6)
    assert r.sdk.mock_calls[-1] == call.Move(.25, 0., 0.)


@pytest.mark.parametrize("ret", [0, 3104])
def test_previous_lease_expires_in_final_feedback_check(rig, ret):
    r = rig
    live(r)
    send(r, ttl_ms=100)
    check = r.card._check_feedback
    def last_check(control):
        check(control)
        r.clock.t += 96
    r.card._check_feedback = last_check
    r.sdk.StopMove.return_value = ret
    send(r, ttl_ms=300)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["stop_pending"] is bool(ret)
    assert r.info()["last_command"]["verdict"] == ("ERROR" if ret else "DROPPED")


@pytest.mark.parametrize("elapsed", [49, 50, 96])
@pytest.mark.parametrize("activation", ["start", "resume", "moving"])
def test_sdk_success_after_mode_timeout_cannot_enable_motion(rig, activation, elapsed):
    r = rig
    sample(r)
    sample(r)
    if activation != "start":
        live(r)
        if activation == "resume":
            assert r.dispatch("pause")["state"] == "paused"
        else:
            send(r)
    def late_success():
        r.clock.t += elapsed
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = late_success
    if activation == "moving":
        send(r)
        assert r.sdk.Move.call_count == (2 if elapsed < 50 else 1)
        assert r.sdk.StopMove.call_count == int(elapsed >= 50)
        assert r.info()["state"] == ("running" if elapsed < 50 else "error")
    else:
        result = activate_live(r, activation, input_topic=TOPIC)
        good = "ready" if activation == "start" else "running"
        assert result["state"] == (good if elapsed < 50 else "error")
        assert not r.sdk.mock_calls


def test_step_and_zero_axes_and_full_stop(rig):
    r = rig
    live(r)
    send(r, .6, 1.)
    send(r, .6, 1.)
    send(r, 0., .4)
    send(r, .6, 0.)
    send(r, 0., 0.)
    send(r, .6, -1.)
    assert r.sdk.mock_calls == [call.Move(.25, 0., .2), call.Move(.5, 0., .4),
                                call.Move(0., 0., .4), call.Move(.25, 0., 0.),
                                call.StopMove(), call.Move(.25, 0., -.2)]
    assert r.info()["move_sent"] == 5


def test_expiry_rebases_and_latches_failed_stop(rig):
    r = rig
    live(r)
    send(r)
    r.clock.t += 325
    r.sdk.StopMove.return_value = 3104
    r.card._tick()
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["stop_pending"] is True
    for verb in ("pause", "resume", "start"):
        assert r.dispatch(verb)["state"] == "error"
    assert r.app.dispatch("loco", {"action": "move"})["state"] == "error"
    assert r.dispatch("stop")["state"] == "error"
    r.sdk.StopMove.return_value = 0
    assert r.dispatch("stop") == {"state": "idle"}
    live(r)
    send(r)
    assert r.sdk.mock_calls[-1] == call.Move(.25, 0., 0.)


def test_watchdog_and_zero_brake_once(rig):
    r = rig
    live(r)
    send(r, obs_stamp_ms=r.clock.t - 480)
    assert not r.sdk.mock_calls and r.info()["refused"] == 1
    send(r, obs_stamp_ms=r.clock.t - 400)
    r.clock.t += 100
    r.card._tick()
    assert r.sdk.mock_calls[-1] == call.StopMove()
    send(r)
    r.sdk.StopMove.side_effect = ValueError("RPC disconnected")
    send(r, 0)
    assert r.info()["stop_pending"]
    assert r.sdk.StopMove.call_count == 2
    send(r)
    assert r.sdk.Move.call_count == 2


def test_pause_sequence_replay_control_plane_and_old_callback(rig):
    r = rig
    live(r)
    send(r)
    send(r, seq=1)
    send(r, seq=1, source="mcp__actucore__navi_head")
    assert r.dispatch("pause")["state"] == "paused"
    assert activate_live(r, "resume")["state"] == "running"
    send(r, stamp_ms=r.clock.t)
    send(r, seq=1)
    assert r.sdk.Move.call_count == 1
    send(r)
    assert r.sdk.Move.call_count == 2
    old = r.card._node
    assert r.dispatch("stop")["state"] == "idle" and old.closed
    live(r)
    send(r, node=old)
    assert r.sdk.Move.call_count == 2
    assert r.dispatch("stop")["state"] == "idle"
    r.dispatch("config", config={"dry_run": True})
    r.dispatch("start", input_topic=TOPIC)
    with pytest.raises(ValueError):
        r.dispatch("config", dry_run=False)
    send(r)
    assert r.info()["dry_run_commands"] == 1 and r.sdk.Move.call_count == 2


def test_rotate_only_rejects_translation(rig):
    r = rig
    live(r, rotate_only=True)
    send(r, .3, .3)
    send(r, 0., .3)
    # Never execute translation, but retain both legal yaw samples.
    assert r.sdk.mock_calls == [call.Move(0., 0., .2), call.Move(0., 0., .3)]
    assert r.info()["last_output"] == [0., 0., 0., 0., 0., .3]


def test_rotate_only_preserves_yaw_and_rejects_out_of_range(rig):
    r = rig
    live(r, rotate_only=True)
    assert r.info()["control_interface"]["limits"]["upper"][0] == .6
    send(r, .601, .3)
    send(r, .5, 1.01)
    send(r, values=[.1, .1, 0, 0, 0, .2])
    assert not r.sdk.mock_calls and r.info()["refused"] == 3
    send(r, .3, .3)
    send(r, .3, 0.)
    assert r.sdk.mock_calls == [call.Move(0., 0., .2), call.StopMove()]
    assert r.info()["last_output"] == [0.] * 6


@pytest.mark.parametrize("change", [
    {"soc": 20}, {"soc": None}, {"remote": [0, 0, 1, 0] + [0] * 36}, {"remote": []},
    {"error_code": 1002}, {"error_code": 1001}, {"error_code": 999}, {"mode": 6},
    {"gait_type": 3}, {"progress": 1.}, {"velocity": [0., -.02, 0.]}, {"velocity": []},
    {"velocity": [float("inf"), 0., 0.]}, {"yaw_speed": None}, {"yaw_speed": .02},
])
def test_bad_feedback_never_sends_rpc(rig, change):
    r = rig
    sample(r)
    sample(r, **change)
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    assert not r.sdk.mock_calls and r.info()["feedback"]["issues"]
    json.dumps(r.info(), allow_nan=False)


def test_missing_nonprogressing_and_stale_feedback(rig):
    r = rig
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    sample(r)
    sample(r, stamp=1)
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    sample(r)
    r.clock.t += 501
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    assert not r.sdk.mock_calls


@pytest.mark.parametrize("code", [1001, 1002])
def test_stale_leg_lock_never_released_by_stop(rig, code):
    r = rig
    live(r)
    send(r)
    sample(r, error_code=code)
    r.clock.t += 600
    r.card._tick()
    assert r.dispatch("stop")["state"] == "error"
    assert r.info()["stop_pending"]
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.)]
    sample(r)
    assert r.dispatch("stop")["state"] == "idle"
    assert r.sdk.mock_calls[-1] == call.StopMove()


@pytest.mark.parametrize("mode", [(0, {"name": "normal", "form": "0"}),
                                  (0, {"name": "mcf", "form": "1"}), (3104, None)])
def test_wrong_or_unavailable_mode(rig, mode):
    rig.mode.CheckMode.return_value = mode
    assert activate_live(rig, "start", input_topic=TOPIC)["state"] == "error"
    assert not rig.sdk.mock_calls


def test_late_mode_and_move_failure(rig):
    r = rig
    live(r)
    def delay():
        r.clock.t += 301
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = delay
    send(r)
    assert r.info()["state"] == "error" and not r.sdk.mock_calls
    r.dispatch("stop")
    r.mode.CheckMode.side_effect = None
    live(r)
    r.sdk.Move.side_effect = ValueError("send failed")
    send(r)
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["state"] == "error"


def test_other_owners_and_manual_stop(rig, navigation):
    r = rig
    r.app.dispatch("loco", {"action": "move", "vx": .3})
    sample(r)
    sample(r)
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    r.app.dispatch("loco", {"action": "stop_move"})
    live(r)
    send(r)
    for name, action in (("motion_switcher", "select_mode"), ("obstacles_avoid", "move"),
                         ("gesture", "sit"), ("loco", "move"), ("switch_gait", "free_walk")):
        assert r.app.dispatch(name, {"action": action})["state"] == "error"
    assert r.app.dispatch("spatial", {"action": "navigate_to_tag", "tag_name": "home"})["state"] == "error"
    assert r.app.dispatch("loco", {"action": "stop_move"}) == {"ret": 0}
    send(r)
    assert r.sdk.Move.call_count == 1
    assert r.dispatch("stop")["state"] == "idle"
    r.app._plugins.append(NS(motion_busy=lambda: True))
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"


def test_timeout_reply_cannot_confirm_manual_stop(rig):
    p = object.__new__(rig.proxy.RpcProxy)
    p._lock = threading.Lock()
    p._serial = 0
    p._cmd_q, p._result_q = queue.Queue(), queue.Queue()
    assert p._call("sport", "Move", timeout=.001) is None
    p._result_q.put({"request": 1, "result": 0})
    p._result_q.put({"request": 2, "result": 3104})
    assert p.StopMove() == 3104
    assert [p._cmd_q.get()["request"] for _ in range(2)] == [1, 2]


def test_stop_while_checking_mode_cannot_submit_move(rig):
    r = rig
    live(r)
    waiting = threading.Event()
    entered = threading.Event()
    def check():
        entered.set()
        assert waiting.wait(timeout=3)
        return 0, {"name": "mcf", "form": "0"}
    r.mode.CheckMode.side_effect = check
    thread = threading.Thread(target=send, args=(r,))
    thread.start()
    assert entered.wait(timeout=3)
    release = threading.Timer(.05, waiting.set)
    release.start()
    assert r.dispatch("pause")["state"] == "paused"
    thread.join(timeout=3)
    assert not r.sdk.mock_calls


def test_inconsistent_yaw_blocks_more_motion(rig):
    r = rig
    live(r)
    send(r)
    sample(r, yaw_speed=.4, imu_state=NS(gyroscope=[0., 0., -.3]))
    send(r)
    assert r.info()["state"] == "error" and "冲突" in r.info()["message"]
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]


def test_dry_by_default_after_one_live_start(rig):
    r = rig
    live(r)
    r.dispatch("stop")
    assert r.dispatch("start", input_topic=TOPIC)["control_interface"]["dry_run"] is True
    send(r)
    assert r.info()["dry_run_commands"] == 1 and not r.sdk.mock_calls


@pytest.mark.parametrize("duration", [-1, .15])
def test_manual_stop_cannot_be_overtaken_by_a_move(rig, duration):
    r = rig
    r.device.time = time
    order, started, release = [], threading.Event(), threading.Event()
    def move(*args):
        started.set()
        assert release.wait(timeout=3)
        order.append("Move")
        return 0
    r.app._rpc_proxy.Move.side_effect = move
    r.app._rpc_proxy.StopMove.side_effect = lambda: order.append("StopMove") or 0
    sender = threading.Thread(target=r.app.dispatch,
                              args=("loco", {"action": "move", "duration": duration, "vx": .1}))
    sender.start()
    assert started.wait(timeout=3)
    timer = threading.Timer(.05, release.set)
    timer.start()
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    sender.join(timeout=3)
    timer.join(timeout=3)
    deadline = time.monotonic() + 1
    while r.app._base.loco.motion_busy() and time.monotonic() < deadline:
        time.sleep(.001)
    assert order == ["Move", "StopMove"]
    assert not r.app._base.loco.motion_busy()


def test_timed_move_propagates_failed_final_stop(rig):
    r = rig
    r.device.time = time
    r.app._rpc_proxy.StopMove.return_value = 3104
    result = r.app.dispatch("loco", {"action": "move", "duration": .001, "vx": .1})
    assert result["ret"] == 3104 and r.app._base.loco.motion_busy()
    assert r.app.dispatch("loco", {"action": "move", "vx": .2})["ret"] != 0
    assert r.app.dispatch("gesture", {"action": "sit"})["ret"] != 0
    assert r.app._rpc_proxy.mock_calls == [call.Move(.1, 0., 0.), call.StopMove()]
    r.app._rpc_proxy.StopMove.return_value = 0
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    assert r.app.dispatch("loco", {"action": "move", "vx": .2})["ret"] == 0


def test_failed_continuous_thread_start_cancels_reservation(rig, monkeypatch):
    r = rig
    monkeypatch.setattr(threading.Thread, "start", Mock(side_effect=RuntimeError("spawn failed")))
    with pytest.raises(RuntimeError):
        r.app.dispatch("loco", {"action": "move", "duration": -1, "vx": .2})
    assert not r.app._base.loco.motion_busy()
    assert not r.app._rpc_proxy.mock_calls


def test_receiving_error_disarms_active_stream(rig):
    r = rig
    live(r)
    send(r)
    r.card.receive_fault(RuntimeError("executor stopped"))
    send(r)
    assert r.info()["state"] == "error"
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]


def test_real_yaml_and_legacy_mount_at_bundle_entry(rig, monkeypatch, tmp_path):
    r = rig
    class Peripheral:
        def __init__(self, *args, **kwargs):
            pass

        def get_tool(self):
            return {"name": "fixture", "type": "sensor"}

    for name in ("MicPlugin", "SpeakerPlugin", "CameraPlugin", "AsrPlugin"):
        monkeypatch.setattr(r.device, name, Peripheral)
    for name, plugins in (("ext_devices", ("ExtMicPlugin", "ExtCameraPlugin")),
                          ("vision_capture", ("VisionCapturePlugin",)), ("lidar", ("LidarPlugin",)),
                          ("spatial", ("SpatialPlugin",)), ("controlled_spatial", ("ControlledSpatialPlugin",))):
        monkeypatch.setitem(sys.modules, name, NS(**dict.fromkeys(plugins, Peripheral)))
    monkeypatch.delenv("CONFIG_PATH", raising=False)
    cfg = r.main._load_config()
    def registered():
        app = r.main.Go2DeviceBundle(r.main._load_config(), "go2", Mock(), Mock())
        return [t["name"] for t in app.get_all_tools()].count("loco_servo")
    assert registered() == 1
    path = tmp_path / "config.yaml"
    monkeypatch.setenv("CONFIG_PATH", str(path))
    del cfg["plugins"]["loco_servo"]
    path.write_text(yaml.safe_dump(cfg))
    assert registered() == 1
    cfg["plugins"]["controlled_spatial"]["enabled"] = True
    path.write_text(yaml.safe_dump(cfg))
    assert registered() == 0
    cfg["plugins"]["controlled_spatial"]["enabled"] = False
    cfg["plugins"]["loco_servo"] = {"enabled": False}
    path.write_text(yaml.safe_dump(cfg))
    assert registered() == 0


@pytest.mark.parametrize("action", ["damp", "stop_move", "move"])
def test_loco_interrupt_is_not_blocked_by_live_servo(rig, action):
    r = rig
    live(r)
    send(r)
    r.sdk.Damp.return_value = 0
    r.app._rpc_proxy.Damp.side_effect = r.app._rpc_proxy.StopMove.side_effect = AssertionError("busy IPC")
    result = r.app.dispatch("loco", {"action": action, "duration": 0})
    assert result["ret"] == 0
    assert r.info()["state"] == "error"
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.Damp() if action == "damp" else call.StopMove()]
    assert not r.app._rpc_proxy.mock_calls


def test_motor_sdk_timeout_removes_only_matching_future(monkeypatch):
    name = "unitree_sdk2py.rpc.request_future"
    monkeypatch.setitem(sys.modules, "unitree_sdk2py.idl.unitree_api.msg.dds_", NS(Response_=object))
    monkeypatch.setitem(sys.modules, "unitree_sdk2py.utils.future", NS(Future=object, FutureResult=object))
    spec = importlib.util.spec_from_file_location(name, ROOT / "unitree_sdk2py/rpc/request_future.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    pending = mod.RequestFutureQueue()
    one, two = object(), object()
    pending.Set(1, one)
    pending.Set(2, two)
    pending.Remove(1)
    pending.Remove(1)
    assert pending.Get(1) is None and pending.Get(2) is two


def test_transient_feedback_during_read_is_checked_before_emission(rig):
    r = rig
    live(r)
    def check():
        sample(r, soc=5)
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = check
    send(r)
    assert r.info()["state"] == "error" and not r.sdk.mock_calls


def test_manual_control_cannot_run_concurrently_with_live_start(rig):
    r = rig
    sample(r)
    sample(r)
    def pending_call():
        return activate_live(r, "start", input_topic=TOPIC)
    result = r.app._base.call(pending_call, prepare=lambda _: None, emergency=False, handoff=False)
    assert result["state"] == "error" and not r.sdk.mock_calls
    r.app.dispatch("obstacles_avoid", {"action": "take_control"})
    assert pending_call()["state"] == "error"


@pytest.mark.parametrize("reply, code, confirmed, detail", [
    (0, 0, True, "接管已确认"),
    (3104, 3104, None, "3104"),
    (3105, 3105, None, "3105"),
    (False, -1, None, "无效"),
    (None, -1, None, "无效"),
    (OSError("transport"), -1, None, "OSError"),
])
def test_avoidance_take_control_receipt_and_servo_blocker(rig, reply, code, confirmed, detail):
    r = rig
    sample(r)
    sample(r)
    proxy = r.app._rpc_proxy
    proxy.OA_UseRemoteCommandFromApi.side_effect = [reply]
    proxy.OA_SwitchGet.return_value = (0, True)
    assert "obstacles_avoid" not in r.info()["base_blockers"]
    receipt = r.app.dispatch("obstacles_avoid", {"action": "take_control"})
    assert receipt["api_control"] is confirmed and receipt["ret"] == code
    assert detail in receipt["message"]
    if confirmed is None:
        assert "接管未确认" in receipt["message"]
    else:
        assert "释放" in receipt["message"]
    # An enabled switch and a healthy status RPC do not confirm a takeover
    # or release. Keep the two receipts distinct.
    status = r.app.dispatch("obstacles_avoid", {"action": "get_status"})
    assert status["ret"] == 0 and status["enabled"] is True
    assert status["last_take_control"] == receipt
    assert r.info()["base_blockers"]["obstacles_avoid"] == receipt["message"]
    assert r.dispatch("stop")["state"] == "idle"
    result = activate_live(r, "start", input_topic=TOPIC)
    assert result["state"] == "error" and receipt["message"] in result["message"]
    assert not r.module._clients.called and not r.sdk.mock_calls
    assert proxy.mock_calls == [call.OA_UseRemoteCommandFromApi(True), call.OA_SwitchGet()]


def test_avoidance_take_control_in_flight_is_unconfirmed(rig):
    r = rig
    started, finish = threading.Event(), threading.Event()
    def request(flag):
        started.set()
        assert finish.wait(3)
        return 3104
    proxy = r.app._rpc_proxy
    proxy.OA_UseRemoteCommandFromApi.side_effect = request
    received = {}
    def take_control():
        received.update(r.app.dispatch("obstacles_avoid", {"action": "take_control"}))
    worker = threading.Thread(target=take_control)
    worker.start()
    try:
        assert started.wait(1)
        assert "等待" in r.info()["base_blockers"]["obstacles_avoid"]
        assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    finally:
        finish.set()
        worker.join(1)
    assert not worker.is_alive() and received["api_control"] is None
    assert "3104" in r.info()["base_blockers"]["obstacles_avoid"]
    assert proxy.mock_calls == [call.OA_UseRemoteCommandFromApi(True)]


def test_avoidance_move_does_not_confirm_takeover(rig):
    r = rig
    proxy = r.app._rpc_proxy
    proxy.OA_Move.return_value = 0
    proxy.OA_SwitchGet.return_value = (0, True)
    assert r.app.dispatch("obstacles_avoid", {"action": "move", "vx": .1})["ret"] == 0
    status = r.app.dispatch("obstacles_avoid", {"action": "get_status"})
    assert status["last_take_control"] is None
    assert "避障移动" in r.info()["base_blockers"]["obstacles_avoid"]
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    assert proxy.mock_calls == [call.OA_Move(.1, 0., 0.), call.OA_SwitchGet()]


def oa(r, action, **args):
    return r.app.dispatch("obstacles_avoid", {"action": action, **args})


def claim_oa(r, **args):
    sample(r)
    sample(r)
    proxy = r.app._rpc_proxy
    proxy.OA_UseRemoteCommandFromApi.return_value = 0
    proxy.OA_SwitchGet.return_value = (0, True)
    receipt = oa(r, "take_control", **args)
    assert receipt["api_control"] is True
    r.clock.t += 1
    sample(r)
    return receipt.get("claim_id")


@pytest.mark.parametrize("motion", [None, "move", "move_to_increment", "move_to_absolute"])
def test_oa_release_only_current_claim_and_new_stopped_feedback(rig, motion):
    r = rig
    key = claim_oa(r, instance_id="oa-1")
    proxy = r.app._rpc_proxy
    if motion:
        proxy.OA_Move.return_value = proxy.OA_MoveToIncrementPosition.return_value = 0
        proxy.OA_MoveToAbsolutePosition.return_value = 0
        request = oa(r, motion, instance_id="oa-1", vx=.1)
        assert request["ret"] == 0
        assert oa(r, "release_control", instance_id="oa-1", claim_id=key)["ret"] == -1
        key = request["claim_id"]
        r.clock.t += 1
        sample(r)
    oa(r, "stop")
    assert "obstacles_avoid" in r.info()["base_blockers"]
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    assert proxy.OA_UseRemoteCommandFromApi.call_args_list == [call(True)]
    prior = proxy.mock_calls.copy()
    receipt = oa(r, "release_control", instance_id="oa-1", claim_id=key)
    assert receipt["ret"] == 0 and receipt["api_control"] is False and receipt["claim_id"] == key
    assert proxy.mock_calls[:-1] == prior and proxy.mock_calls[-1].args == (False,)
    assert proxy.OA_UseRemoteCommandFromApi.call_count == 2
    assert "obstacles_avoid" not in r.info()["base_blockers"]
    assert oa(r, "get_status")["last_release_control"] == receipt
    assert oa(r, "release_control", instance_id="oa-1", claim_id=key)["ret"] == -1
    assert proxy.OA_UseRemoteCommandFromApi.call_count == 2
    stale = activate_live(r, "start", input_topic=TOPIC)
    assert stale["state"] == "error" and "避障" in stale["message"]
    r.clock.t += 1
    sample(r, velocity=[.2, 0., 0.])
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    sample(r)
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "ready"
    assert not r.sdk.mock_calls


@pytest.mark.parametrize("reply", [3104, 3105, False, None, RuntimeError("broken")])
def test_oa_release_failure_locks_and_cannot_use_other_receipts(rig, reply):
    r = rig
    key = claim_oa(r)
    proxy = r.app._rpc_proxy
    proxy.OA_UseRemoteCommandFromApi.side_effect = [reply]
    result = oa(r, "release_control", claim_id=key)
    assert result["api_control"] is None and result["ret"] == (reply if type(reply) is int else -1)
    assert "未确认" in result["message"]
    assert oa(r, "get_status")["last_release_control"] == result
    r.card.feedback.navigation_released()  # Unrelated source, no OA receipt.
    r.clock.t += 1
    sample(r)
    assert result["message"] in r.info()["base_blockers"]["obstacles_avoid"]
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    assert oa(r, "release_control", claim_id=key)["ret"] == -1
    for action in ("move", "take_control", "disable"):
        assert oa(r, action)["ret"] == -1
    assert not proxy.OA_Move.called and not proxy.OA_SwitchSet.called
    assert proxy.OA_UseRemoteCommandFromApi.call_count == 2 and not r.sdk.mock_calls


@pytest.mark.parametrize("tool, action", [
    ("loco", "move"), ("gesture", "move"), ("gesture", "sit"),
    ("switch_gait", "free_walk"), ("acrobatics", "front_flip"),
    ("motion_switcher", "select_mode"), ("motion_switcher", "release_mode"),
])
def test_oa_release_timeout_denies_all_competing_writers(rig, tool, action):
    r = rig
    key = claim_oa(r)
    proxy = r.app._rpc_proxy
    proxy.OA_UseRemoteCommandFromApi.return_value = 3104
    proxy.MSC_SelectMode.return_value = proxy.MSC_ReleaseMode.return_value = (0, {})
    assert oa(r, "release_control", claim_id=key)["ret"] == 3104
    r.clock.t += 1
    sample(r)
    before = proxy.mock_calls.copy()
    request = {"action": action}
    if action == "move":
        request["vx"] = .2
    result = r.app.dispatch(tool, request)
    assert proxy.mock_calls == before and not proxy.Move.called
    assert result["ret"] == -1 and "3104" in result["message"]


def test_oa_release_timeout_preserves_brakes_and_read_only_access(rig):
    r = rig
    key = claim_oa(r)
    proxy = r.app._rpc_proxy
    proxy.OA_UseRemoteCommandFromApi.return_value = 3104
    proxy.MSC_CheckMode.return_value = (0, {"name":"mcf"})
    proxy.Damp.return_value = 0
    assert oa(r, "release_control", claim_id=key)["ret"] == 3104
    before = len(proxy.mock_calls)
    assert r.app.dispatch("motion_switcher", {"action":"check_mode"})["ret"] == 0
    assert r.app.dispatch("loco", {"action":"stop_move"})["ret"] == 0
    assert r.app.dispatch("loco", {"action":"move", "duration":0})["ret"] == 0
    assert r.app.dispatch("loco", {"action":"damp"})["ret"] == 0
    assert proxy.mock_calls[before:] == [call.MSC_CheckMode(), call.StopMove(), call.StopMove(), call.Damp()]
    assert "3104" in r.info()["base_blockers"]["obstacles_avoid"]


def test_oa_control_denies_manual_movement_until_released(rig):
    r = rig
    key = claim_oa(r)
    assert r.app.dispatch("loco", {"action":"move", "vx":.2})["ret"] == -1
    assert not r.app._rpc_proxy.Move.called
    assert oa(r, "release_control", claim_id=key)["ret"] == 0
    r.clock.t += 1
    sample(r)
    assert r.app.dispatch("loco", {"action":"move", "vx":.2})["ret"] == 0
    assert r.app._rpc_proxy.Move.call_args_list == [call(.2, 0., 0.)]
    assert r.app.dispatch("loco", {"action":"stop_move"})["ret"] == 0


def test_oa_control_cannot_take_over_manual_motion(rig):
    r = rig
    assert r.app.dispatch("loco", {"action":"move", "vx":.2})["ret"] == 0
    try:
        assert oa(r, "take_control")["ret"] == -1
        assert not r.app._rpc_proxy.OA_UseRemoteCommandFromApi.called
    finally:
        assert r.app.dispatch("loco", {"action":"stop_move"})["ret"] == 0


def test_oa_control_reserves_before_dispatch(rig):
    r = rig
    plugin = next(p for p in r.app._plugins if isinstance(p, r.device.ObstaclesAvoidPlugin))
    r.app._rpc_proxy.OA_UseRemoteCommandFromApi.return_value = 0
    entered, finish = threading.Event(), threading.Event()
    original = plugin.dispatch
    def pending(*args, **kwargs):
        entered.set()
        assert finish.wait(3)
        return original(*args, **kwargs)
    plugin.dispatch = pending
    worker = threading.Thread(target=oa, args=(r, "take_control"))
    worker.start()
    try:
        assert entered.wait(1)
        assert r.app.dispatch("loco", {"action":"move", "vx":.2})["ret"] == -1
        assert not r.app._rpc_proxy.Move.called
    finally:
        finish.set()
        worker.join(1)
    assert not worker.is_alive() and r.app._rpc_proxy.OA_UseRemoteCommandFromApi.call_count == 1


def test_oa_operator_handoff_visible_without_new_model_actions(rig):
    r = rig
    tool = next(t for t in r.app.get_all_tools() if t["name"] == "obstacles_avoid")
    actions = tool["inputSchema"]["x-action-params"]
    assert set(actions) == {"enable", "disable", "get_status", "take_control", "move",
                            "move_to_increment", "move_to_absolute"}
    for key in ("操作员", "claim_id", "release_control", "take_control", "停稳"):
        assert key in tool["description"]
    assert "release_control" not in actions
    assert not r.app._rpc_proxy.mock_calls


@pytest.mark.parametrize("action", ["take_control", "move", "move_to_increment", "move_to_absolute"])
def test_oa_operator_handoff_in_reply(rig, action):
    r = rig
    proxy = r.app._rpc_proxy
    proxy.OA_Move.return_value = proxy.OA_MoveToIncrementPosition.return_value = 0
    proxy.OA_MoveToAbsolutePosition.return_value = proxy.OA_UseRemoteCommandFromApi.return_value = 0
    if action != "take_control":
        claim_oa(r, instance_id="operator")
    result = oa(r, action, instance_id="operator")
    assert result["ret"] == 0 and result["claim_id"]
    for field in ("操作员", "release_control", "claim_id", "停稳"):
        assert field in result.get("message", "")
    assert r.app._avoidance.motion_busy()
    assert proxy.OA_UseRemoteCommandFromApi.mock_calls == [call(True)]


@pytest.mark.parametrize("action", ["move", "take_control"])
def test_oa_operator_must_not_retry_unknown_ownership(rig, action):
    r = rig
    r.app._rpc_proxy.OA_Move.return_value = 0
    r.app._rpc_proxy.OA_UseRemoteCommandFromApi.return_value = 3104
    result = oa(r, action)
    assert "操作员" in result.get("message", "") and "未确认" in result["message"]
    assert "禁止" in result["message"] and r.app._avoidance.motion_busy()
    assert len(r.app._rpc_proxy.mock_calls) == 1


def test_oa_release_is_explicit_and_bound_to_original_instance(rig):
    r = rig
    schema = next(t for t in r.app.get_all_tools() if t["name"] == "obstacles_avoid")["inputSchema"]
    assert "release_control" in schema["properties"]["action"]["enum"]
    assert "release_control" not in schema["x-action-params"]
    assert oa(r, "release_control", claim_id="invalid")["ret"] == -1
    key = claim_oa(r, instance_id="A")
    for args in ({}, {"instance_id": "B", "claim_id": key}, {"claim_id": key},
                 {"instance_id":"A"}, {"instance_id":"A", "claim_id":"old"}):
        assert oa(r, "release_control", **args)["ret"] == -1
    assert oa(r, "move", instance_id="B", vx=.1)["ret"] == -1
    assert oa(r, "take_control", instance_id="B")["ret"] == -1
    assert "obstacles_avoid" in r.info()["base_blockers"]
    assert r.app._rpc_proxy.mock_calls == [call.OA_UseRemoteCommandFromApi(True)]


@pytest.mark.parametrize("bad", ["missing", "old", "stale", "motion", "handheld", "pulse", "lock"])
def test_oa_release_requires_new_resting_feedback(rig, bad):
    r = rig
    r.app._rpc_proxy.OA_UseRemoteCommandFromApi.return_value = 0
    if bad != "missing":
        sample(r)
        sample(r)
    key = oa(r, "take_control").get("claim_id")
    r.clock.t += 1
    if bad == "stale":
        sample(r)
        r.clock.t += 501
    elif bad == "motion":
        sample(r, velocity=[0., -.02, 0.])
    elif bad in ("handheld", "pulse"):
        sample(r, remote=bytearray([0, 0, 0, 1] + [0]*36))
        if bad == "pulse":
            sample(r)
    elif bad == "lock":
        sample(r, error_code=1002)
    result = oa(r, "release_control", claim_id=key)
    assert result["ret"] == -1 and "反馈" in result["message"]
    assert "obstacles_avoid" in r.info()["base_blockers"]
    assert r.app._rpc_proxy.mock_calls == [call.OA_UseRemoteCommandFromApi(True)]


@pytest.mark.parametrize("source", ["move", "take_control"])
def test_oa_release_cannot_use_unknown_takeover(rig, source):
    r = rig
    proxy = r.app._rpc_proxy
    proxy.OA_UseRemoteCommandFromApi.return_value = 3104
    proxy.OA_Move.return_value = 0
    key = oa(r, source)["claim_id"]
    r.card.feedback.navigation_released()
    r.clock.t += 1
    sample(r)
    sample(r)
    assert oa(r, "release_control", claim_id=key)["ret"] == -1
    assert len(proxy.mock_calls) == 1 and "obstacles_avoid" in r.info()["base_blockers"]


def test_oa_release_no_feedback_interlock_if_servo_disabled(rig):
    app = bundle(rig.main, loco_servo={"enabled": False})
    proxy = app._rpc_proxy
    proxy.OA_UseRemoteCommandFromApi.return_value = 0
    key = app.dispatch("obstacles_avoid", {"action":"take_control"})["claim_id"]
    result = app.dispatch("obstacles_avoid", {"action":"release_control","claim_id":key})
    assert result["ret"] == -1 and "反馈" in result["message"]
    assert proxy.mock_calls == [call.OA_UseRemoteCommandFromApi(True)]


def base_only(r, monkeypatch, missing="loco_servo", nav=None):
    options = {missing: {"enabled": False}}
    native = None
    if missing == "controlled_spatial":
        options[missing]["enabled"] = True
        spec = importlib.util.spec_from_file_location("controlled_spatial", ROOT / "controlled_spatial.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        native = object.__new__(module.ControlledSpatialPlugin)
        native._client = Mock()
        native._client.NavigateTo.return_value = (0, {})
        native._client.PauseNav.return_value = (0, {})
        native._client.ResumeNav.return_value = (0, {})
        native._active_map = "offline"
        native._db = Mock()
        native._db.find_poi.return_value = {"x": 0., "y": 0., "yaw": 0.}
        native._nav_arrived = threading.Event()
        monkeypatch.setitem(sys.modules, "controlled_spatial", NS(ControlledSpatialPlugin=lambda *a: native))
    if nav is not None:
        def attach(cfg, ns, executor, proxy, *, servo_feedback=None):
            nav.servo_feedback, nav._rpc_proxy = servo_feedback, proxy
            return nav
        options["spatial"] = {"enabled": True}
        monkeypatch.setitem(sys.modules, "spatial", NS(SpatialPlugin=attach))
    with patch.object(r.module, "LocoServo", side_effect=AssertionError("servo must remain disabled")):
        app = bundle(r.main, **options)
    assert app._servo is None and "loco_servo" not in {t["name"] for t in app.get_all_tools()}
    assert not r.module._clients.called
    nodes = {p._node.name: p._node for p in app._plugins if isinstance(getattr(p, "_node", None), Node)}
    proxy = app._rpc_proxy
    proxy.Move.return_value = proxy.Damp.return_value = proxy.StopMove.return_value = 0
    return NS(app=app, clock=r.clock, nodes=nodes, stamp=0, proxy=proxy, native=native)


@pytest.mark.parametrize("missing", ["loco_servo", "motion_switcher", "controlled_spatial"])
def test_bundle_without_servo_holds_and_releases_oa(rig, monkeypatch, missing):
    r = base_only(rig, monkeypatch, missing)
    key = claim_oa(r, instance_id="owner")
    result = oa(r, "release_control", instance_id="owner", claim_id=key)
    assert result["ret"] == 0 and result["api_control"] is False
    assert [c.args for c in r.proxy.OA_UseRemoteCommandFromApi.mock_calls] == [(True,), (False,)]
    assert r.app.dispatch("loco", {"action": "move", "vx": .1})["ret"] == 0
    assert oa(r, "take_control")["ret"] == -1
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    assert r.proxy.OA_UseRemoteCommandFromApi.call_count == 2


@pytest.mark.parametrize("missing", ["loco_servo", "state", "motion_switcher", "controlled_spatial"])
def test_bundle_without_servo_respects_damp(rig, monkeypatch, missing):
    r = base_only(rig, monkeypatch, missing)
    if missing != "state":
        sample(r)
        sample(r)
    assert r.app.dispatch("loco", {"action": "damp"})["ret"] == 0
    for action in ("stop_move", "move"):
        assert r.app.dispatch("loco", {"action": action, "vx": .1})["ret"] == -1
    assert r.proxy.mock_calls == [call.Damp()]


@pytest.mark.parametrize("missing", ["loco_servo", "state", "motion_switcher", "controlled_spatial"])
def test_bundle_without_servo_blocks_competing_motion(rig, monkeypatch, missing):
    r = base_only(rig, monkeypatch, missing)
    r.proxy.OA_UseRemoteCommandFromApi.return_value = 0
    key = oa(r, "take_control")["claim_id"]
    assert r.app.dispatch("loco", {"action": "move", "vx": .1})["ret"] == -1
    assert oa(r, "release_control", claim_id=key)["ret"] == -1
    if missing == "state":
        assert "go2_low_state" not in r.nodes
    if r.native is not None:
        assert r.app.dispatch("controlled_spatial", {"action": "navigate_to_pose"})["ret"] == -1
        assert r.app.dispatch("controlled_spatial", {"action": "stop_nav"})["status"] == "stopped"
        assert r.native._client.mock_calls == [call.PauseNav()]
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    assert r.proxy.mock_calls == [call.OA_UseRemoteCommandFromApi(True), call.StopMove()]


def test_bundle_without_servo_shares_spatial_reservation(rig, monkeypatch, navigation):
    nav = navigation
    r = base_only(rig, monkeypatch, nav=nav)
    r.app.dispatch("loco", {"action": "move", "vx": .1})
    result = r.app.dispatch("spatial", {"action": "navigate_to_map_coordinate", "x": 0., "y": 0.})
    assert "error" in result and not r.proxy.OA_SwitchSet.called
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    nav._nav_release_error = "navigation release timeout 3104"
    assert r.app.dispatch("loco", {"action": "move", "vx": .1})["ret"] == -1
    assert oa(r, "take_control")["ret"] == -1 and not r.proxy.OA_UseRemoteCommandFromApi.called
    assert r.proxy.Move.call_count == 1


def test_bundle_without_servo_missing_sport_keeps_oa_locked(rig, monkeypatch):
    r = base_only(rig, monkeypatch, "loco")
    assert "go2_loco_state" not in r.nodes
    r.proxy.OA_UseRemoteCommandFromApi.return_value = 0
    key = oa(r, "take_control")["claim_id"]
    result = oa(r, "release_control", claim_id=key)
    assert result["ret"] == -1 and "sport" in result["message"]
    assert r.proxy.mock_calls == [call.OA_UseRemoteCommandFromApi(True)]


@pytest.mark.parametrize("action", ["navigate_to_pose", "navigate_to_tag", "resume_nav"])
def test_bundle_without_servo_native_start_respects_manual_move(rig, monkeypatch, action):
    r = base_only(rig, monkeypatch, "controlled_spatial")
    r.app.dispatch("loco", {"action": "move", "vx": .1})
    result = r.app.dispatch("controlled_spatial", {"action": action, "tag_name": "home"})
    assert result.get("ret") == -1 and not r.native._client.mock_calls


def test_bundle_without_servo_native_request_in_flight(rig, monkeypatch):
    r = base_only(rig, monkeypatch, "controlled_spatial")
    entered, release = threading.Event(), threading.Event()
    def navigate(*args, **kwargs):
        entered.set()
        assert release.wait(2)
        return 0, {}
    r.native._client.NavigateTo.side_effect = navigate
    result = {}
    worker = threading.Thread(target=lambda: result.update(
        r.app.dispatch("controlled_spatial", {"action": "navigate_to_pose"})))
    worker.start()
    try:
        assert entered.wait(1)
        assert r.app.dispatch("loco", {"action": "move", "vx": .1})["ret"] == -1
        assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
        assert r.proxy.mock_calls == [call.StopMove()]
    finally:
        release.set()
        worker.join(2)
    assert result["status"] == "navigating"


def test_oa_release_cannot_race_an_older_pending_motion(rig):
    r = rig
    key = claim_oa(r)
    proxy = r.app._rpc_proxy
    entered, finish = threading.Event(), threading.Event()
    def move(*args):
        entered.set()
        assert finish.wait(3)
        return 0
    proxy.OA_Move.side_effect = move
    worker = threading.Thread(target=oa, args=(r, "move"), kwargs={"vx":.1})
    worker.start()
    try:
        assert entered.wait(1)
        assert oa(r, "release_control", claim_id=key)["ret"] == -1
    finally:
        finish.set()
        worker.join(1)
    assert not worker.is_alive() and proxy.OA_UseRemoteCommandFromApi.call_count == 1
    assert "obstacles_avoid" in r.info()["base_blockers"]


@pytest.mark.parametrize("rig", ["watchdog"], indirect=True)
@pytest.mark.parametrize("ttl", [200, 500])
def test_oa_release_during_dry_run_watchdog(rig, ttl):
    r = rig
    assert r.dispatch("start", input_topic=TOPIC)["state"] == "ready"
    send(r, ttl_ms=ttl)
    assert r.info()["dry_run_commands"] == 1 and any(r.info()["last_output"])
    key = claim_oa(r)
    proxy = r.app._rpc_proxy

    def release(flag, *, guard):
        with guard():
            assert flag is False
        # Hold the successful reply until the real watchdog thread handles
        # the simulated lease expiry. Keep both independent samples fresh.
        with r.card._lock:
            r.clock.t += ttl
            sample(r)
        deadline = time.monotonic() + 1
        while any(r.info()["last_output"]) and time.monotonic() < deadline:
            time.sleep(.005)
        return 0

    proxy.OA_UseRemoteCommandFromApi.side_effect = release
    result = oa(r, "release_control", claim_id=key)
    status = r.info()
    assert status["last_command"]["verdict"] == "DROPPED" and not any(status["last_output"])
    assert result["ret"] == 0 and result["api_control"] is False, result
    assert "obstacles_avoid" not in status["base_blockers"]
    assert proxy.OA_UseRemoteCommandFromApi.call_count == 2
    assert not r.module._clients.called and not proxy.StopMove.called and not proxy.Damp.called


@pytest.mark.parametrize("event", ["start", "pause", "resume", "stop", "receive_fault"])
@pytest.mark.parametrize("before_enqueue", [True, False])
def test_oa_release_ignores_dry_run_lifecycle(rig, event, before_enqueue):
    r = rig
    if event != "start":
        assert r.dispatch("start", input_topic=TOPIC)["state"] == "ready"
        send(r)
        if event == "resume":
            assert r.dispatch("pause")["state"] == "paused"
    key = claim_oa(r)
    proxy = r.app._rpc_proxy
    states = {"start": "running", "pause": "paused", "resume": "running",
              "stop": "idle", "receive_fault": "error"}

    def release(flag, *, guard):
        if not before_enqueue:
            with guard():
                assert flag is False
        if event == "receive_fault":
            r.card.receive_fault(RuntimeError())
        else:
            r.dispatch(event, **({"input_topic": TOPIC} if event == "start" else {}))
        if before_enqueue:
            with guard():
                assert flag is False
        return 0

    proxy.OA_UseRemoteCommandFromApi.side_effect = release
    result = oa(r, "release_control", claim_id=key)
    assert r.info()["state"] == states[event]
    assert result["ret"] == 0 and result["api_control"] is False, result
    assert proxy.OA_UseRemoteCommandFromApi.call_count == 2
    assert not r.module._clients.called and not proxy.StopMove.called and not proxy.Damp.called


def test_oa_release_interrupted_before_enqueue_keeps_reservation(rig):
    r = rig
    key = claim_oa(r)
    proxy = r.app._rpc_proxy
    enqueued = []

    def release(flag, *, guard):
        assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
        assert oa(r, "move", vx=.1)["ret"] == -1
        with guard():
            enqueued.append(flag)
        return 0

    proxy.OA_UseRemoteCommandFromApi.side_effect = release
    result = oa(r, "release_control", claim_id=key)
    assert not enqueued and proxy.StopMove.call_count == 1 and not proxy.OA_Move.called
    assert result["ret"] == -1 and result["rpc_ret"] is None and "交接已中断" in result["message"]
    assert "obstacles_avoid" in r.info()["base_blockers"]


@pytest.mark.parametrize("interrupt,simulate", [
    pytest.param(event, dry, id=("dry_" if dry else "") + event)
    for dry in (False, True)
    for event in ("stop_move", "duration_zero", "damp", "remote", "shutdown", "none")
])
def test_oa_release_in_flight_excludes_motion_but_not_braking(rig, interrupt, simulate):
    r = rig
    if simulate:
        assert r.dispatch("start", input_topic=TOPIC)["state"] == "ready"
        send(r)
    key = claim_oa(r)
    proxy = r.app._rpc_proxy
    entered, finish = threading.Event(), threading.Event()
    def release(flag, *, guard):
        with guard():
            assert flag is False
            entered.set()
        assert finish.wait(3)
        return 0
    proxy.OA_UseRemoteCommandFromApi.side_effect = release
    receipt = {}
    def request():
        receipt.update(oa(r, "release_control", claim_id=key))
    worker = threading.Thread(target=request)
    worker.start()
    try:
        assert entered.wait(1)
        assert "等待" in r.info()["base_blockers"]["obstacles_avoid"]
        assert oa(r, "take_control")["ret"] == -1
        assert oa(r, "release_control", claim_id=key)["ret"] == -1
        assert oa(r, "move", vx=.1)["ret"] == -1
        assert r.app.dispatch("loco", {"action":"move","vx":.1})["ret"] == -1
        assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
        if interrupt == "stop_move":
            assert r.app.dispatch("loco", {"action":"stop_move"})["ret"] == 0
        elif interrupt == "duration_zero":
            assert r.app.dispatch("loco", {"action":"move", "duration":0})["ret"] == 0
        elif interrupt == "damp":
            proxy.Damp.return_value = 0
            assert r.app.dispatch("loco", {"action":"damp"})["ret"] == 0
        elif interrupt == "shutdown":
            r.app.stop_all()
        elif interrupt == "remote":
            sample(r, remote=bytearray([0,0,0,1] + [0]*36))
            sample(r)
    finally:
        finish.set()
        worker.join(1)
    assert not worker.is_alive() and not proxy.OA_Move.called and not proxy.Move.called
    assert proxy.OA_UseRemoteCommandFromApi.call_count == 2
    assert proxy.StopMove.call_count == int(interrupt in ("stop_move", "duration_zero"))
    assert proxy.Damp.call_count == int(interrupt == "damp")
    if interrupt == "none":
        assert receipt["ret"] == 0 and receipt["api_control"] is False
    else:
        assert receipt["ret"] == -1 and receipt["rpc_ret"] == 0
        assert "obstacles_avoid" in r.info()["base_blockers"]


@pytest.mark.parametrize("late", [True, False])
def test_oa_release_ipc_matches_reply_and_rechecks_freshness(rig, late):
    r = rig
    key = claim_oa(r)
    proxy = object.__new__(r.proxy.RpcProxy)
    proxy._serial = 1
    proxy._lock = threading.Lock()
    proxy._cmd_q, proxy._result_q = queue.Queue(), queue.Queue()
    proxy._result_q.put({"request":1, "result":0})
    proxy._result_q.put({"request":2, "result":3104})
    original = proxy.OA_UseRemoteCommandFromApi
    def wait_before_call(*args, **kwargs):
        if late:
            r.clock.t += 501
        return original(*args, **kwargs)
    proxy.OA_UseRemoteCommandFromApi = wait_before_call
    plugin = next(p for p in r.app._plugins if isinstance(p, r.device.ObstaclesAvoidPlugin))
    plugin._proxy = proxy
    result = oa(r, "release_control", claim_id=key)
    if late:
        assert result["ret"] == -1 and "过期" in result["message"]
    else:
        assert result["ret"] == 3104
        assert proxy._cmd_q.get_nowait() == {"request":2,"client":"obstacles_avoid",
            "method":"UseRemoteCommandFromApi","args":(False,),"kwargs":{}}
    assert proxy._cmd_q.empty() and "obstacles_avoid" in r.info()["base_blockers"]


@pytest.mark.parametrize("action", ["stop", "pause"])
def test_explicit_pause_stop_timeout_never_schedule_retry(rig, action):
    r = rig
    live(r)
    send(r)
    r.sdk.StopMove.return_value = 3104
    result = r.dispatch(action)
    assert result["state"] == "error" and result["stop_pending"] and r.card._retry is None
    assert r.sdk.StopMove.call_count == 1
    r.sdk.StopMove.return_value = 0
    assert r.dispatch("stop")["state"] == "idle"


def test_bad_cancellation_before_check_and_existing_locks(rig):
    r = rig
    live(r)
    send(r)
    sample(r, error_code=1002)
    result = r.app.dispatch("loco", {"action": "stop_move"})
    assert result["state"] == "error"
    assert r.info()["stop_pending"] and not r.app._rpc_proxy.mock_calls
    r.app.stop_all()
    assert not r.sdk.StopMove.called and not r.app._rpc_proxy.mock_calls


@pytest.mark.parametrize("args", [
    {"dry_run": False}, {"config": {"dry_run": False}},
    {"dry_run": False, "confirm": True},
    {"dry_run": False, "confirm": True, "confirmation_id": "replay"},
])
def test_live_requires_operator_confirmation_on_start(rig, args):
    r = rig
    sample(r)
    sample(r)
    assert r.dispatch("start", input_topic=TOPIC, **args)["state"] == "error"
    assert r.info()["state"] == "idle"
    assert not r.module._clients.called and r.card._node is None


@pytest.mark.parametrize("args", [
    {"dry_run": False}, {"config": {"dry_run": False}},
    {"dry_run": False, "confirm": True}, {"confirm": True}, {"confirmation_id": "old"},
])
def test_config_replay_cannot_enable_motion(rig, args):
    r = rig
    sample(r)
    sample(r)
    with pytest.raises(ValueError):
        r.dispatch("config", instance_id="saved", **args)
    assert r.dispatch("start", instance_id="saved", input_topic=TOPIC)["control_interface"]["dry_run"]
    send(r)
    assert not r.module._clients.called and not r.sdk.mock_calls


@pytest.mark.parametrize("setting", [None, {}, {"enabled": True}, {"allow_live": False}])
def test_deployment_gate_defaults_to_visible_dry_run(rig, setting):
    r = rig
    app = bundle(r.main, **({} if setting is None else {"loco_servo": setting}))
    def dispatch(action, **kw):
        return app.dispatch("loco_servo", {"action": action, **kw})
    try:
        args = {"input_topic": TOPIC, "dry_run": False}
        offer = dispatch("request_confirmation", **args)
        assert offer["state"] == "error" and "allow_live" in offer["message"]
        assert "confirmation_id" not in offer
        assert dispatch("start", **args, confirm=True, confirmation_id="old")["state"] == "error"
        assert dispatch("info")["allow_live"] is False
        with pytest.raises(ValueError, match="allow_live"):
            dispatch("config", allow_live=True)
        with pytest.raises(ValueError, match="allow_live"):
            dispatch("config", config={"allow_live": True})
        assert dispatch("start", allow_live=True, input_topic=TOPIC)["state"] == "error"
        assert dispatch("start", input_topic=TOPIC)["control_interface"]["dry_run"] is True
        assert dispatch("info")["allow_live"] is False
        assert not r.module._clients.called and not r.sdk.mock_calls
    finally:
        app.stop_all()


@pytest.mark.parametrize("value", ["true", 1, None, [], {}])
def test_deployment_gate_requires_boolean(rig, value):
    app = bundle(rig.main, loco_servo={"allow_live": value})
    try:
        info = app.dispatch("loco_servo", {"action": "info"})
        assert info["allow_live"] is False and info["state"] == "error"
        assert "allow_live" in info["message"] and not rig.module._clients.called
    finally:
        app.stop_all()


def test_deployment_gate_enabled_requires_fresh_confirmation(rig):
    r = rig
    sample(r)
    sample(r)
    assert r.info()["allow_live"] is True and r.info()["dry_run"] is True
    assert r.dispatch("start", dry_run=False, input_topic=TOPIC)["state"] == "error"
    assert not r.module._clients.called
    live(r)
    send(r)
    assert r.sdk.Move.call_count == 1 and r.dispatch("stop")["state"] == "idle"
    assert r.dispatch("start", input_topic=TOPIC)["control_interface"]["dry_run"] is True


def test_mounted_live_setting_cannot_enable_motion(rig):
    r = rig
    app = bundle(r.main, loco_servo={"enabled": True, "dry_run": False})
    try:
        info = app.dispatch("loco_servo", {"action": "info"})
        assert info["dry_run"] is True and info["state"] == "error"
        assert app.dispatch("loco_servo", {"action": "start", "input_topic": TOPIC})["state"] == "error"
        assert not r.module._clients.called and app._servo._node is None
    finally:
        app.stop_all()


def test_core_instance_config_precedes_start_and_never_leaks(rig):
    r = rig
    sample(r)
    sample(r)
    cfg = r.dispatch("config", instance_id="live", dry_run=True, rotate_only=True)
    assert cfg == {"ok": True, "dry_run": True, "rotate_only": True}
    assert not r.module._clients.called
    assert activate_live(r, "start", input_topics=[TOPIC], instance_id="live")["state"] == "ready"
    send(r, .3, .2)
    assert r.sdk.mock_calls == [call.Move(0., 0., .2)]
    assert r.dispatch("stop")["state"] == "idle"
    result = r.dispatch("start", input_topic=TOPIC, instance_id="other")
    assert result["control_interface"]["dry_run"] is True
    send(r)
    assert r.info()["dry_run_commands"] == 1 and r.sdk.Move.call_count == 1


def offer_for(r, **args):
    params = {"dry_run": False, "instance_id": "operator", "input_topic": TOPIC, **args}
    offer = r.dispatch("request_confirmation", **params)
    assert offer["state"] == "confirmation_required" and offer["expires_in_ms"] == 30000
    assert offer["operation"] == ("start" if r.info()["state"] == "idle" else "resume")
    return {**params, "confirm": True, "confirmation_id": offer["confirmation_id"]}


@pytest.mark.parametrize("change", [
    {"instance_id": "other"}, {"input_topic": "/other"}, {"rotate_only": True},
    {"confirmation_id": None}, {"confirmation_id": "old"}, {"confirm": 1},
    {"confirm": False}, {"confirm": "true"}, {"config": {"dry_run": False}},
    {"config": {"confirm": True}}, {"dry_run": True},
])
def test_confirmation_bound_and_consumed_on_mismatch(rig, change):
    r = rig
    sample(r)
    sample(r)
    args = offer_for(r)
    assert r.dispatch("start", **{**args, **change})["state"] == "error"
    assert r.dispatch("start", **args)["state"] == "error"
    assert not r.module._clients.called and r.info()["state"] == "idle"


@pytest.mark.parametrize("cancel", ["elapsed", "stop", "pause", "new", "override", "config", "stop_move"])
def test_confirmation_invalidated_before_start(rig, cancel):
    r = rig
    sample(r)
    sample(r)
    args = offer_for(r)
    if cancel == "elapsed":
        r.clock.t += 30000
        sample(r)
        sample(r)
    elif cancel == "new":
        assert offer_for(r)["confirmation_id"] != args["confirmation_id"]
    elif cancel == "override":
        override_pulse(r, elapsed=0)
    elif cancel == "config":
        r.dispatch("config", instance_id="operator", rotate_only=True)
    elif cancel == "stop_move":
        assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    else:
        r.dispatch(cancel)
    assert r.dispatch("start", **args)["state"] == "error"
    assert not r.module._clients.called


def test_confirmation_not_logged_reissued_or_persisted(rig, capsys):
    r = rig
    sample(r)
    sample(r)
    first = offer_for(r)
    for _ in range(3):
        assert first["confirmation_id"] not in json.dumps(r.info())
    assert not r.sdk.mock_calls and not r.module._clients.called
    assert r.dispatch("start", **first)["state"] == "ready"
    send(r)
    assert r.dispatch("pause")["state"] == "paused"
    assert r.dispatch("resume", instance_id="operator")["state"] == "error"
    assert r.dispatch("resume", **first)["state"] == "error"
    assert r.info()["state"] == "paused"
    second = offer_for(r)
    assert second["confirmation_id"] != first["confirmation_id"]
    assert r.dispatch("resume", **second)["state"] == "running"
    assert r.dispatch("stop")["state"] == "idle"
    assert r.dispatch("start", **second)["state"] == "error"
    assert r.dispatch("start", input_topic=TOPIC, instance_id="operator")["control_interface"]["dry_run"]
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    captured = str(capsys.readouterr())
    assert all(x["confirmation_id"] not in captured for x in (first, second))


def test_failed_mode_check_consumes_confirmation(rig):
    r = rig
    sample(r)
    sample(r)
    args = offer_for(r)
    r.mode.CheckMode.return_value = (3104, {})
    assert r.dispatch("start", **args)["state"] == "error"
    r.mode.CheckMode.return_value = (0, {"form": "0", "name": "mcf"})
    assert r.dispatch("start", **args)["state"] == "error"
    assert r.mode.CheckMode.call_count == 1 and not r.sdk.mock_calls
    assert r.dispatch("start", **offer_for(r))["state"] == "ready"


def test_client_setup_cannot_outlive_operator_confirmation(rig):
    r = rig
    sample(r)
    sample(r)
    args = offer_for(r)
    def slow_setup():
        r.clock.t += 30000
        sample(r)
        sample(r)
        return r.sdk, r.mode
    r.module._clients.side_effect = slow_setup
    result = r.dispatch("start", **args)
    assert result["state"] == "error" and "确认" in result["message"]
    assert r.card._node is None and not r.sdk.mock_calls


def test_wall_clock_jump_after_query_cannot_mask_expiry(rig):
    r = rig
    live(r)
    send(r)
    def jump():
        r.clock.time = lambda: (r.clock.t + 400) / 1000
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = jump
    send(r)
    assert r.info()["state"] == "error"
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]


def test_dry_run_can_resume_without_motion_confirmation(rig):
    r = rig
    assert r.dispatch("start", input_topic=TOPIC)["state"] == "ready"
    assert r.dispatch("pause")["state"] == "paused"
    assert r.dispatch("resume")["state"] == "running"
    send(r)
    assert r.info()["dry_run_commands"] == 1 and not r.module._clients.called


@pytest.mark.parametrize("boundary", ["start", "resume", "restart"])
def test_same_millisecond_queue_and_stream_sequence(rig, boundary):
    r = rig
    live(r)
    if boundary != "start":
        send(r, seq=21)
        if boundary == "resume":
            r.dispatch("pause")
            assert activate_live(r, "resume")["state"] == "running"
        else:
            r.dispatch("stop")
            live(r)
    barrier = r.clock.t
    count = r.sdk.Move.call_count
    send(r, seq=22, stamp_ms=barrier, obs_stamp_ms=barrier)
    assert r.sdk.Move.call_count == count
    send(r, seq=1)  # Core resets seq on a full start only.
    assert r.sdk.Move.call_count == count + (boundary != "resume")
    send(r, seq=23)
    send(r, seq=23)
    assert r.sdk.Move.call_count == count + 1 + (boundary != "resume")


@pytest.mark.parametrize("delay,fields", [
    (0, {"ttl_ms": 1}), (0, {"ttl_ms": 49}), (0, {"obs_stamp_ms": 99553}),
    (30, {"ttl_ms": 70}), (30, {"obs_stamp_ms": 99575}),
])
def test_too_short_to_send_including_mode_query(rig, delay, fields):
    r = rig
    live(r)
    def slow_mode():
        r.clock.t += delay
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = slow_mode
    send(r, **fields)
    assert r.info()["refused"] == 1 and not r.sdk.mock_calls
    send(r, ttl_ms=delay + 50)
    send(r, vx=0., ttl_ms=1)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]


def start_watchdog(r):
    done = threading.Event()
    def watch(*args):
        try:
            r.watch(r.card, *args)
        finally:
            done.set()
    r.card._watch = watch
    live(r)
    return done


@pytest.mark.parametrize("interrupt", ["pause", "timeout"])
def test_watchdog_and_pause_do_not_wait_for_mode_ipc(rig, interrupt):
    r = rig
    done = start_watchdog(r)
    send(r, ttl_ms=200)
    entered, release, stopped = threading.Event(), threading.Event(), threading.Event()
    def check():
        entered.set()
        assert release.wait(3)
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = check
    r.sdk.StopMove.side_effect = lambda: stopped.set() or 0
    sender = threading.Thread(target=send, args=(r,))
    sender.start()
    assert entered.wait(2)
    if interrupt == "pause":
        stopper = threading.Thread(target=r.dispatch, args=("pause",))
        stopper.start()
    else:
        r.clock.t += 200
    try:
        assert stopped.wait(.5), "watchdog and pause must not wait on CheckMode"
    finally:
        release.set()
        sender.join(2)
        if interrupt == "pause":
            stopper.join(2)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.dispatch("stop")["state"] == "idle" and done.wait(.5)


@pytest.mark.parametrize("retry", [0, 3104])
def test_one_bounded_stop_retry_with_new_moving_feedback(rig, retry):
    r = rig
    done = start_watchdog(r)
    send(r)
    r.sdk.StopMove.side_effect = [3104, retry, 0]
    send(r, vx=0.)
    assert r.info()["stop_pending"]
    r.clock.t += 60
    sample(r, velocity=[.2, 0., 0.])
    deadline = time.monotonic() + .5
    while not r.sdk.StopMove.call_count == 2 and time.monotonic() < deadline:
        time.sleep(.01)
    assert r.sdk.StopMove.call_count == 2
    r.clock.t += 60
    sample(r, velocity=[.2, 0., 0.])
    time.sleep(.08)
    assert r.info()["state"] == "error" and r.info()["stop_pending"] is bool(retry)
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove(), call.StopMove()]
    assert r.dispatch("stop")["state"] == "idle" and done.wait(.5)


@pytest.mark.parametrize("case", ["no_sample", "locked", "remote", "rest", "late", "pause", "unknown_error"])
def test_no_automatic_stop_after_inconclusive_feedback_or_operator_interrupt(rig, case):
    r = rig
    start_watchdog(r)
    send(r)
    r.sdk.StopMove.return_value = 3105 if case == "unknown_error" else 3104
    send(r, vx=0.)
    assert r.info()["stop_pending"]
    if case == "pause":
        r.dispatch("pause")
    r.clock.t += 600 if case == "late" else 60
    if case != "no_sample":
        sample(r, velocity=[0. if case == "rest" else .2, 0., 0.],
               error_code=1001 if case == "locked" else 100,
               remote=bytearray([0, 0, 1, 0] + [0] * 36) if case == "remote" else None)
    time.sleep(.1)
    assert r.info()["stop_pending"] and r.sdk.StopMove.call_count == 1
    sample(r)
    r.sdk.StopMove.return_value = 0
    assert r.dispatch("stop")["state"] == "idle"


def test_new_actuator_is_reserved_even_through_sensor_alias(rig):
    r = rig
    plugin = NS(get_tools=lambda: [{"name": "new_motion", "type": "actuator"},
                                   {"name": "position", "type": "sensor"}],
                dispatch=Mock(return_value={"ret": 0}))
    r.app._plugins.append(plugin)
    live(r)
    for name in ("new_motion", "position"):
        result = r.app.dispatch(name, {"action": "unknown_motion"})
        assert result["state"] == "error"
    plugin.dispatch.assert_not_called()
    r.app._rpc_proxy.MSC_CheckMode.return_value = (0, {"name": "mcf"})
    assert r.app.dispatch("motion_switcher", {"action": "check_mode"})["ret"] == 0
    assert r.dispatch("stop")["state"] == "idle"
    assert r.app.dispatch("new_motion", {"action": "unknown_motion"}) == {"ret": 0}


def test_spin_failure_logs_transition_and_every_hundred(rig, monkeypatch, capsys):
    r = rig
    executor = Mock()
    error = RuntimeError("ROS broken")
    executor.spin_once.side_effect = [error] * 101 + [None, error, KeyboardInterrupt()]
    monkeypatch.setattr(sys.modules["rclpy"], "ok", lambda: True, raising=False)
    monkeypatch.setattr(r.main, "time", NS(sleep=Mock()))
    live(r)
    send(r)
    with pytest.raises(KeyboardInterrupt):
        r.main._spin(executor, r.app)
    logs = capsys.readouterr().out
    assert logs.count("ROS spin failed (1)") == 2 and logs.count("ROS spin failed (100)") == 1
    assert logs.count("ROS broken") == 3
    assert r.info()["state"] == "error" and r.sdk.StopMove.call_count == 1


def test_damp_timeout_blocks_stop_move_until_explicit_damp_succeeds(rig):
    r = rig
    live(r)
    send(r)
    r.sdk.Damp.side_effect = [3104, 0]
    result = r.app.dispatch("loco", {"action": "damp"})
    assert result["state"] == "error" and result["ret"] == 3104
    assert r.dispatch("stop")["state"] == "error"
    assert r.info()["stop_pending"] and not r.sdk.StopMove.called
    assert r.app.dispatch("loco", {"action": "damp"})["ret"] == 0
    assert r.dispatch("stop")["state"] == "idle" and not r.sdk.StopMove.called


def test_frame_that_triggered_expiry_cannot_be_replayed(rig):
    r = rig
    live(r)
    send(r, ttl_ms=100)
    r.clock.t += 100
    send(r)
    stamp = r.clock.t
    send(r, seq=2, stamp_ms=stamp, obs_stamp_ms=stamp)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    send(r)
    assert r.sdk.Move.call_count == 2


def test_manual_override_cancels_retry_even_if_released_quickly(rig):
    r = rig
    start_watchdog(r)
    send(r)
    r.sdk.StopMove.return_value = 3104
    send(r, vx=0.)
    r.clock.t += 10
    sample(r, remote=bytearray([0, 0, 1, 0] + [0] * 36))
    r.clock.t += 50
    sample(r, velocity=[.2, 0., 0.])
    time.sleep(.1)
    assert r.sdk.StopMove.call_count == 1 and r.info()["stop_pending"]
    r.sdk.StopMove.return_value = 0
    assert r.dispatch("stop")["state"] == "idle"


def test_no_replay_on_wall_clock_rollback_across_restart(rig):
    r = rig
    live(r)
    r.clock.t += 100
    send(r)
    stamp = r.clock.t
    r.clock.t -= 20
    r.dispatch("stop")
    live(r)
    r.clock.t += 20
    send(r, seq=1, stamp_ms=stamp, obs_stamp_ms=stamp)
    assert r.sdk.Move.call_count == 1
    send(r, seq=1)
    assert r.sdk.Move.call_count == 2


def test_transport_return_after_lease_stops_immediately(rig):
    r = rig
    live(r)
    def slow(*args):
        r.clock.t += 201
        return 0
    r.sdk.Move.side_effect = slow
    send(r, ttl_ms=200)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["last_command"]["verdict"] == "DROPPED"


def test_reject_counter_and_raw_reasons_come_from_sink(rig):
    r = rig
    live(r)
    send(r, vx=999)
    assert r.card._sink.stats()["counters"] == {"rejected": 1}
    assert r.mode.CheckMode.call_count == 1 and not r.sdk.mock_calls


@pytest.mark.parametrize("velocity", [[-.2, 0., 0.], [0., .2, 0.]])
def test_retry_requires_feedback_consistent_with_issued_move(rig, velocity):
    r = rig
    start_watchdog(r)
    send(r)
    r.sdk.StopMove.return_value = 3104
    send(r, vx=0.)
    r.clock.t += 60
    sample(r, velocity=velocity)
    time.sleep(.1)
    assert r.sdk.StopMove.call_count == 1 and r.info()["stop_pending"]
    r.sdk.StopMove.return_value = 0
    assert r.dispatch("stop")["state"] == "idle"


def test_locked_raw_motion_path_refuses_live_start_without_waiting(rig):
    r = rig
    sample(r)
    sample(r)
    answer = []
    def start():
        answer.append(activate_live(r, "start", input_topic=TOPIC))
    with r.app._base.loco._move_lock:
        runner = threading.Thread(target=start)
        runner.start()
        runner.join(.5)
        assert not runner.is_alive() and answer[0]["state"] == "error"
    assert not r.module._clients.called


def test_racing_queued_velocity_during_stop_cannot_be_replayed(rig):
    r = rig
    live(r)
    send(r, ttl_ms=100)
    r.clock.t += 110
    def stop():
        r.clock.t += 50
        return 0
    r.sdk.StopMove.side_effect = stop
    r.card._tick()
    send(r, stamp_ms=r.clock.t, obs_stamp_ms=r.clock.t)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    send(r)
    assert r.sdk.Move.call_count == 2


def test_watchdog_expiry_retries_timeout_once_and_stays_disarmed(rig):
    r = rig
    done = start_watchdog(r)
    send(r, ttl_ms=200)
    r.sdk.StopMove.side_effect = [3104, 0]
    r.clock.t += 200
    deadline = time.monotonic() + 1
    while not r.info()["stop_pending"] and time.monotonic() < deadline:
        time.sleep(.01)
    assert r.info()["stop_ret"] == 3104
    with r.card._lock:
        r.clock.t += 60
        sample(r, velocity=[.2, 0., 0.])
    deadline = time.monotonic() + 1
    while r.info()["stop_pending"] and time.monotonic() < deadline:
        time.sleep(.01)
    assert r.info()["stop_ret"] == 0 and r.info()["stop_retries"] == 1
    assert r.info()["state"] == "error"
    assert activate_live(r, "resume")["state"] == "error"
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove(), call.StopMove()]
    assert r.dispatch("stop")["state"] == "idle" and done.wait(.5)


@pytest.mark.parametrize("changes", [
    {"instance_id": "B", "dry_run": True}, {"instance_id": "B"}, {},
    {"instance_id": "A", "dry_run": True}, {"instance_id": "A", "config": {"dry_run": True}},
    {"instance_id": "A", "rotate_only": True}, {"instance_id": "A", "input_topic": "/other"},
])
def test_resume_requires_original_instance_and_unchanged_intent(rig, changes):
    r = rig
    live(r, instance_id="A")
    send(r)
    assert r.dispatch("pause", instance_id="A")["state"] == "paused"
    result = r.dispatch("resume", **changes)
    send(r)
    assert result["state"] == "error" and r.info()["state"] == "paused"
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert activate_live(r, "resume", instance_id="A", input_topic=TOPIC)["state"] == "running"
    send(r)
    assert r.sdk.Move.call_count == 2
    assert r.dispatch("pause")["state"] == "paused"  # Global safety hook.
    assert r.dispatch("stop")["state"] == "idle"


def override_pulse(r, *, elapsed=1):
    r.clock.t += elapsed
    sample(r, remote=bytearray([0, 0, 1, 0] + [0] * 36))
    r.clock.t += elapsed * 8
    sample(r)


@pytest.mark.parametrize("elapsed", [0, 1])
def test_takeover_inside_stop_rpc_cancels_retry(rig, elapsed):
    r = rig
    done = start_watchdog(r)
    send(r)
    def timeout():
        override_pulse(r, elapsed=elapsed)
        return 3104
    r.sdk.StopMove.side_effect = timeout
    send(r, vx=0.)
    assert r.info()["stop_pending"]
    with r.card._lock:
        r.clock.t += 60
        sample(r, velocity=[.2, 0., 0.])
    time.sleep(.1)
    assert r.sdk.StopMove.call_count == 1 and r.info()["stop_retries"] == 0
    r.sdk.StopMove.side_effect = None
    assert r.dispatch("stop")["state"] == "idle" and done.wait(.5)


@pytest.mark.parametrize("phase", ["start", "first", "motion", "between", "paused", "resume"])
def test_brief_takeover_invalidates_control_session(rig, phase):
    r = rig
    def query():
        override_pulse(r)
        return 0, {"form": "0", "name": "mcf"}
    if phase == "start":
        sample(r)
        sample(r)
        r.mode.CheckMode.side_effect = query
        assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
        assert not r.sdk.mock_calls
        return
    live(r)
    if phase != "first":
        send(r)
    if phase in ("resume", "paused"):
        assert r.dispatch("pause")["state"] == "paused"
    if phase in ("between", "paused"):
        override_pulse(r, elapsed=0)
    else:
        r.mode.CheckMode.side_effect = query
    if phase in ("resume", "paused"):
        assert activate_live(r, "resume")["state"] == "error"
    send(r)
    send(r)
    assert r.info()["state"] in ("error", "paused")
    assert r.sdk.Move.call_count == (0 if phase == "first" else 1)
    assert r.dispatch("stop")["state"] == "idle"
    r.mode.CheckMode.side_effect = None
    live(r)
    send(r)
    assert r.sdk.Move.call_count == (1 if phase == "first" else 2)


@pytest.mark.parametrize("activation", ["start", "resume"])
def test_damp_can_interrupt_pending_activation(rig, activation):
    r = rig
    sample(r)
    sample(r)
    if activation == "resume":
        live(r)
        assert r.dispatch("pause")["state"] == "paused"
    entered, release, damp = threading.Event(), threading.Event(), threading.Event()
    def blocked():
        entered.set()
        assert release.wait(3)
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = blocked
    r.app._rpc_proxy.Damp.side_effect = r.sdk.Damp.side_effect = lambda: damp.set() or 0
    result = []
    def activate():
        result.append(activate_live(r, activation, input_topic=TOPIC))
    worker = threading.Thread(target=activate)
    worker.start()
    assert entered.wait(1)
    operator = threading.Thread(target=r.app.dispatch, args=("loco", {"action": "damp"}))
    operator.start()
    try:
        assert damp.wait(.5), "Damp must not wait for CheckMode"
        assert r.app.dispatch("loco", {"action": "move", "vx": .2})["state"] == "error"
    finally:
        release.set()
        worker.join(1)
        operator.join(1)
    assert result[0]["state"] == "error"
    assert not r.sdk.Move.called and not r.app._rpc_proxy.Move.called


@pytest.mark.parametrize("servo", [True, False])
def test_damp_ack_requires_new_independent_state_before_stop_move(rig, servo):
    r = rig
    sample(r)
    sample(r)
    if servo:
        live(r)
        send(r)
    writer = r.sdk if servo else r.app._rpc_proxy
    def damp():
        # This still-walkable sample is older than the successful reply.
        r.clock.t += 1
        sample(r)
        return 0
    writer.Damp.side_effect = damp
    assert r.app.dispatch("loco", {"action": "damp"})["ret"] == 0
    if not servo:
        assert r.app.dispatch("loco", {"action": "move", "vx": .1})["ret"] != 0
        assert not writer.Move.called
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] != 0
    assert not writer.StopMove.called
    r.clock.t += 10
    sample(r, gait_type=3)
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] != 0
    assert not writer.StopMove.called
    r.clock.t += 10
    sample(r, error_code=1001)
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] != 0
    assert not writer.StopMove.called
    r.clock.t += 10
    sample(r)
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    assert writer.StopMove.call_count == 1


@pytest.mark.parametrize("activation", ["start", "resume"])
def test_recheck_ownership_after_mode_query(rig, activation):
    r = rig
    sample(r)
    sample(r)
    if activation == "resume":
        live(r)
        assert r.dispatch("pause")["state"] == "paused"
    def claim_during_query():
        r.app._plugins.append(NS(motion_busy=lambda: True))
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = claim_during_query
    result = activate_live(r, activation, input_topic=TOPIC)
    assert result["state"] == "error" and not r.sdk.mock_calls
    assert r.info()["state"] == ("idle" if activation == "start" else "paused")


def test_stop_and_config_during_client_setup(rig):
    r = rig
    sample(r)
    sample(r)
    entered, release = threading.Event(), threading.Event()
    def blocked_setup():
        entered.set()
        assert release.wait(2)
        return r.sdk, r.mode
    r.module._clients.side_effect = blocked_setup
    answer = []
    def activate():
        answer.append(activate_live(r, "start", input_topic=TOPIC))
    worker = threading.Thread(target=activate)
    worker.start()
    assert entered.wait(1)
    try:
        assert r.dispatch("start", input_topic=TOPIC)["state"] == "error"
        with pytest.raises(ValueError):
            r.dispatch("config", dry_run=False)
        assert r.dispatch("stop")["state"] == "idle"
    finally:
        release.set()
        worker.join(1)
    assert answer[0]["state"] == "error" and not r.sdk.mock_calls
    assert r.card._node is None and r.info()["dry_run"] is True


def test_only_a_new_session_can_recover_from_takeover(rig):
    r = rig
    live(r, instance_id="one")
    send(r)
    assert r.dispatch("pause")["state"] == "paused"
    override_pulse(r, elapsed=0)
    for _ in range(2):
        assert activate_live(r, "resume", instance_id="one")["state"] == "error"
    assert r.dispatch("stop")["state"] == "idle"
    live(r, instance_id="two")
    send(r)
    assert r.info()["instance_id"] == "two" and r.sdk.Move.call_count == 2


@pytest.fixture()
def vision(rig, monkeypatch, tmp_path):
    # Exercise the camera plugin's own dispatch. No camera or encoder opens.
    sys.modules["rclpy.qos"].qos_profile_sensor_data = 1
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", NS(CompressedImage=object))
    spec = importlib.util.spec_from_file_location("go2_vision", ROOT / "vision_capture.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    camera = module.VisionCapturePlugin({"output_dir": str(tmp_path)}, "go2", Mock())
    rig.app._plugins.append(camera)
    return camera


def test_vision_capture_can_run_during_live_servo(rig, vision):
    r = rig
    live(r)
    send(r)
    def camera(action, **kwargs):
        return r.app.dispatch("vision_capture", {"action": action, **kwargs})
    assert camera("start")["state"] == "ready"
    assert camera("list_cameras")["cameras"][0]["topic"] == "/go2/camera/front"
    assert camera("record_video", duration_s=0)["code"] == "INVALID_DURATION"
    assert camera("stop")["state"] == "idle"
    assert r.info()["state"] == "running" and r.sdk.mock_calls == [call.Move(.25, 0., 0.)]


def test_camera_waiting_for_a_photo_does_not_reserve_base(rig, vision):
    r = rig
    entered, release = threading.Event(), threading.Event()
    def blocked_frame(*args):
        entered.set()
        assert release.wait(2)
        raise RuntimeError("simulated camera timeout")
    vision._frame = blocked_frame
    photo = []
    worker = threading.Thread(target=lambda: photo.append(
        r.app.dispatch("vision_capture", {"action": "capture_photo"})))
    worker.start()
    assert entered.wait(1)
    try:
        live(r)
        assert r.dispatch("pause")["state"] == "paused"
        assert activate_live(r, "resume")["state"] == "running"
    finally:
        release.set()
        worker.join(1)
    assert photo[0]["code"] == "CAPTURE_FAILED" and not r.sdk.mock_calls


def test_no_unmeasured_velocity_deadband(rig):
    r = rig
    live(r)
    limits = r.info()["control_interface"]["limits"]
    assert "min_magnitude" not in limits and "min_magnitude_moving" not in limits
    assert limits["max_delta_per_step"][0] == .25
    send(r, vx=.05)
    assert r.sdk.mock_calls == [call.Move(.05, 0., 0.)]


def test_descriptor_exposes_only_core_diagnostics_from_settings(rig):
    r = rig
    flags = {"dry_run": True, "rotate_only": True}
    contract = r.module._motion_descriptor()
    assert not (set(flags) & set(contract))
    public = r.module.descriptor({**flags, "instance_id": "camera_2", "unrelated": "internal"})
    assert public == {**contract, **flags}
    assert r.dispatch("start", input_topic=TOPIC, **flags)["control_interface"] == public
    send(r, vx=.3, wz=.15, control_interface=public)
    assert r.info()["dry_run_commands"] == 1 and r.info()["last_output"] == [0., 0., 0., 0., 0., .15]
    assert not r.sdk.mock_calls


@pytest.mark.parametrize("failure", [3104, 3105, RuntimeError("stop failed")])
def test_zero_frame_failed_stop_never_reenters_brake(rig, failure):
    r = rig
    live(r)
    send(r)
    r.sdk.StopMove.side_effect = [failure, 0]
    send(r, vx=0.)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["stop_pending"] and r.info()["last_command"]["verdict"] == "ERROR"
    assert r.info()["stop_retries"] == 0
    send(r, vx=0.)
    send(r)
    assert r.sdk.Move.call_count == r.sdk.StopMove.call_count == 1
    assert r.dispatch("stop")["state"] == "idle" and r.sdk.StopMove.call_count == 2


@pytest.mark.parametrize("rig", ["watchdog"], indirect=True)
@pytest.mark.parametrize("elapsed, retry", [(60, True), (110, False)])
def test_real_watchdog_thread_period_retry_window_and_exit(rig, elapsed, retry):
    r = rig
    assert r.card._watch.__func__ is r.module.LocoServo._watch
    live(r)
    done = r.card._done
    wait = done.wait
    intervals, calls = [], []
    first, next_window = threading.Event(), threading.Event()
    def observe(period):
        intervals.append(period)
        return wait(period)
    done.wait = observe
    def stop():
        calls.append(threading.current_thread())
        if len(calls) == 1:
            first.set()
            return 3104
        next_window.set()
        return 0
    r.sdk.StopMove.side_effect = stop
    send(r, ttl_ms=200)
    r.clock.t += 200
    assert first.wait(1) and r.info()["stop_pending"]
    with r.card._lock:
        r.clock.t += 49
        sample(r, velocity=[.2, 0., 0.])
    assert not next_window.wait(.08) and len(calls) == 1
    assert intervals and set(intervals) == {.02}
    r.clock.t += elapsed - 49
    assert next_window.wait(.5 if retry else .1) is retry
    assert r.info()["state"] == "error" and r.info()["stop_retries"] == int(retry)
    assert calls[0].name == "go2_navi_watchdog" and all(c is calls[0] for c in calls)
    assert r.dispatch("stop")["state"] == "idle"
    calls[0].join(1)
    assert done.is_set() and not calls[0].is_alive()


@pytest.mark.parametrize("config", [{"rotate": True}, {"dry_run": "false"},
                                     {"dry_run": False, "typo": True}])
def test_malformed_mount_disarms_only_the_servo(rig, config):
    r = rig
    app = bundle(r.main, loco_servo=config)
    app.start_all()
    try:
        assert app.dispatch("loco_state", {"action": "info"})["state"] == "running"
        info = app.dispatch("loco_servo", {"action": "info"})
        assert info["state"] == "error" and "plugins.loco_servo" in info["message"]
        assert info["dry_run"] is True
        assert app.dispatch("loco_servo", {"action": "start", "input_topic": TOPIC,
                                           "dry_run": False})["state"] == "error"
        with pytest.raises(ValueError):
            app.dispatch("loco_servo", {"action": "config", "dry_run": False})
        assert app._servo._node is None and not r.module._clients.called
        assert app._base.loco.servo_feedback is app._servo.feedback
    finally:
        app.stop_all()


@pytest.mark.parametrize("stop", [{"action": "stop_move"}, {"action": "move", "duration": 0}])
def test_stale_manual_lock_remains_visible_and_rejects_old_clear(rig, stop):
    r = rig
    sample(r)
    sample(r, error_code=1002)
    r.clock.t += 600
    result = r.app.dispatch("loco", stop.copy())
    assert result["ret"] == -1 and "过期" in result["message"] and "600" in result["message"]
    assert not r.app._rpc_proxy.StopMove.called
    # A delayed pre-lock callback with an advancing device timestamp does not
    # count as fresh confirmation of unlock.
    msg = NS(stamp=NS(sec=1, nanosec=3), velocity=[0., 0., 0.], yaw_speed=0.,
             mode=0, gait_type=0, progress=0., error_code=100,
             imu_state=NS(gyroscope=[0., 0., 0.]))
    r.card.feedback.sport(msg, r.clock.monotonic() - .601)
    assert r.app.dispatch("loco", stop.copy())["ret"] == -1
    assert not r.app._rpc_proxy.StopMove.called
    sample(r, stamp=4)
    assert r.app.dispatch("loco", stop.copy())["ret"] == 0
    assert r.app._rpc_proxy.StopMove.call_count == 1


@pytest.mark.parametrize("stop", [{"action": "stop_move"}, {"action": "move", "duration": 0}])
@pytest.mark.parametrize("lock", [1001, 1002, "damp"])
def test_idle_refused_stop_does_not_latch_failed_brake(rig, lock, stop):
    r = rig
    sample(r)
    sample(r)
    loco = r.app._base.loco
    if lock == "damp":
        r.app._rpc_proxy.Damp.return_value = 0
        assert r.app.dispatch("loco", {"action": "damp"}) == {"ret": 0}
    else:
        sample(r, error_code=lock)
    assert not loco.motion_busy() and not loco.stop_failed
    result = r.app.dispatch("loco", stop.copy())
    assert result["ret"] == -1 and not r.app._rpc_proxy.StopMove.called
    assert not loco.motion_busy() and not loco.stop_failed
    assert r.app.dispatch("loco", {"action": "move", "vx": .1})["ret"] == -1
    assert not r.app._rpc_proxy.Move.called
    r.clock.t += 1
    sample(r)
    assert r.app.dispatch("loco", {"action": "move", "vx": .1})["ret"] == 0
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    assert r.app._rpc_proxy.StopMove.call_count == 1


@pytest.mark.parametrize("cause", ["motion", "timeout"])
def test_idle_refusal_retains_unconfirmed_motion_or_prior_failure(rig, cause):
    r = rig
    sample(r)
    sample(r)
    loco, proxy = r.app._base.loco, r.app._rpc_proxy
    if cause == "motion":
        assert r.app.dispatch("loco", {"action": "move", "vx": .1})["ret"] == 0
    else:
        proxy.StopMove.return_value = 3104
        assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 3104
    sample(r, error_code=1002)
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == -1
    assert loco.stop_failed and loco.motion_busy()
    sample(r)
    assert r.app.dispatch("loco", {"action": "move", "vx": .2})["ret"] == -1
    assert proxy.StopMove.call_count == int(cause == "timeout")
    proxy.StopMove.return_value = 0
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0


def test_manual_repeat_honors_new_stand_lock(rig):
    r = rig
    sample(r)
    sample(r, error_code=1002)
    loco = r.app._base.loco
    token = loco._move_token = threading.Event()
    assert loco._repeat_move(token, (.2, 0., 0.), .01) == -1
    assert token.is_set() and loco.stop_failed and not r.app._rpc_proxy.mock_calls


@pytest.fixture()
def navigation(rig):
    # Construct only the planner and worker path. Never run the SpatialPlugin
    # constructor, which otherwise starts native SLAM services on the host.
    r = rig
    sys.modules["std_msgs.msg"].UInt8MultiArray = NS
    spec = importlib.util.spec_from_file_location("go2_spatial", ROOT / "spatial.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.time = NS(time=r.clock.time, monotonic=r.clock.monotonic, sleep=lambda _: None)
    nav = object.__new__(module.SpatialPlugin)
    nav._nav_executing, nav._nav_workers = False, 0
    nav._nav_lock = threading.Lock()
    nav._nav_release_error = None
    nav._nav_closed = False
    nav._nav_idle = threading.Event()
    nav._nav_idle.set()
    nav._client = Mock()
    nav.servo_feedback = r.card.feedback
    nav._node = Mock(_nav_arrived=threading.Event(), _nav_error=None)
    nav._node.get_pose_nav.return_value = {"x": 0., "y": 0., "yaw": 0.}
    nav._node.is_slam_alive.return_value = True
    nav._ensure_planner_loaded = lambda: True
    nav._planner = Mock()
    nav._planner.get_grid_as_points.return_value = None
    nav._planner.plan.return_value = [(0., 0.)]
    nav._pos_tag_topic = nav._mapping_topic = nav._slam_cloud_topic = nav._grid_map_topic = ""
    nav._rpc_proxy = r.app._rpc_proxy
    nav._rpc_proxy.OA_SwitchSet.return_value = 0
    nav._rpc_proxy.OA_Move.return_value = 0
    nav._rpc_proxy.OA_UseRemoteCommandFromApi.return_value = 0
    r.app._plugins.append(nav)
    sample(r)
    sample(r)
    return nav


def navigate(r, nav):
    result = r.app.dispatch("spatial", {"action": "navigate_to_map_coordinate", "x": 0., "y": 0.})
    assert result["status"] == "navigating"
    assert nav._node._nav_arrived.wait(1)


@pytest.mark.parametrize("failure", [False, RuntimeError("mock SLAM exception"), None])
def test_nav_terminal_paths_release_and_require_new_feedback(rig, navigation, failure):
    r, nav = rig, navigation
    if failure is not None:
        nav._node.is_slam_alive.side_effect = [True, failure]
    navigate(r, nav)
    assert nav._rpc_proxy.mock_calls == [
        call.OA_SwitchSet(True, guard=nav._nav_guard),
        call.OA_UseRemoteCommandFromApi(True, guard=nav._nav_guard),
        call.OA_Move(0, 0, 0), call.OA_UseRemoteCommandFromApi(False)]
    assert not nav.motion_busy()
    end = nav.dispatch("wait_navigation_done", {})
    assert end["status"] == ("error" if failure is not None else "arrived")
    assert nav.dispatch("wait_navigation_done", {})["status"] == end["status"]
    # OA_Move uses the no-reply API. Even a successful control release cannot
    # make an old stationary sample proof of the current velocity.
    result = activate_live(r, "start", input_topic=TOPIC)
    assert result["state"] == "error" and "导航" in result["message"]
    assert not r.sdk.mock_calls
    r.clock.t += 1
    sample(r, velocity=[.2, 0., 0.])
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
    sample(r)
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "ready"


@pytest.mark.parametrize("zero, release, stage", [
    (3104, 0, "OA_Move"), (False, 0, "OA_Move"), (0, 3104, "OA_UseRemoteCommandFromApi"),
    (0, RuntimeError("unknown release"), "OA_UseRemoteCommandFromApi"),
])
def test_nav_cleanup_failure_latches_named_owner(rig, navigation, zero, release, stage):
    r, nav = rig, navigation
    nav._rpc_proxy.OA_Move.return_value = zero
    nav._rpc_proxy.OA_UseRemoteCommandFromApi.side_effect = [0, release]
    navigate(r, nav)
    assert nav.motion_busy() and nav._rpc_proxy.OA_Move.call_count == 1
    assert nav.dispatch("wait_navigation_done", {})["status"] == "error"
    assert stage in r.info()["base_blockers"]["spatial"]
    r.clock.t += 100
    sample(r)
    result = activate_live(r, "start", input_topic=TOPIC)
    assert result["state"] == "error" and "spatial" in result["message"] and stage in result["message"]
    assert "error" in nav.dispatch("navigate_to_map_coordinate", {"x": 0., "y": 0.})
    assert nav.motion_busy() and nav._rpc_proxy.OA_Move.call_count == 1 and not r.sdk.mock_calls
    move = r.app.dispatch("loco", {"action": "move", "vx": .1})
    assert move["ret"] == -1 and stage in move["message"] and not nav._rpc_proxy.Move.called
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    assert nav.motion_busy()


def test_nav_release_in_flight_blocks_next_navigation_and_servo(rig, navigation):
    r, nav = rig, navigation
    entered, allow = threading.Event(), threading.Event()
    def control(acquire, **kwargs):
        if not acquire:
            entered.set()
            assert allow.wait(3)
        return 0
    nav._rpc_proxy.OA_UseRemoteCommandFromApi.side_effect = control
    args = {"action": "navigate_to_map_coordinate", "x": 0., "y": 0.}
    try:
        assert r.app.dispatch("spatial", args.copy())["status"] == "navigating"
        assert entered.wait(1)
        assert r.app.dispatch("spatial", {"action": "stop_nav"})["release_pending"]
        assert nav.motion_busy() and "spatial" in r.info()["base_blockers"]
        assert "error" in r.app.dispatch("spatial", args.copy())
        assert activate_live(r, "start", input_topic=TOPIC)["state"] == "error"
        r.clock.t += 1
        sample(r)
    finally:
        allow.set()
    assert nav._node._nav_arrived.wait(1)
    assert not nav.motion_busy() and nav._rpc_proxy.OA_Move.call_count == 1
    assert nav.dispatch("wait_navigation_done", {})["status"] != "arrived"
    r.clock.t += 1
    msg = NS(stamp=NS(sec=1, nanosec=4), velocity=[0., 0., 0.], yaw_speed=0.,
             mode=0, gait_type=0, progress=0., error_code=100,
             imu_state=NS(gyroscope=[0., 0., 0.]))
    r.card.feedback.sport(msg, r.clock.monotonic())
    result = activate_live(r, "start", input_topic=TOPIC)
    assert result["state"] == "error" and "low" in result["message"] and not r.sdk.mock_calls
    sample(r, stamp=5)
    assert activate_live(r, "start", input_topic=TOPIC)["state"] == "ready"


@pytest.mark.parametrize("step", ["switch", "control"])
def test_nav_denied_control_never_moves(rig, navigation, step):
    nav = navigation
    if step == "switch":
        nav._rpc_proxy.OA_SwitchSet.return_value = 3104
    else:
        nav._rpc_proxy.OA_UseRemoteCommandFromApi.side_effect = [3104, 0]
    navigate(rig, nav)
    assert nav.dispatch("wait_navigation_done", {})["status"] == "error"
    assert not nav.motion_busy() and not nav._rpc_proxy.OA_Move.called and not nav._rpc_proxy.Move.called
    control = nav._rpc_proxy.OA_UseRemoteCommandFromApi
    expected = [] if step == "switch" else [call(True, guard=nav._nav_guard), call(False)]
    assert control.call_args_list == expected


@pytest.mark.parametrize("action", ["stop_nav", "pause_nav"])
def test_nav_cancel_pending_plan(rig, navigation, action):
    nav = navigation
    entered, allow = threading.Event(), threading.Event()
    def plan(*args):
        entered.set()
        assert allow.wait(3)
        return [(0., 0.)]
    nav._planner.plan.side_effect = plan
    result = {}
    def start():
        result.update(nav.dispatch("navigate_to_map_coordinate", {"x": 0., "y": 0.}))
    worker = threading.Thread(target=start)
    worker.start()
    try:
        assert entered.wait(1)
        nav.dispatch(action, {})
    finally:
        allow.set()
        worker.join(1)
    assert "error" in result and not nav.motion_busy()
    assert not nav._rpc_proxy.mock_calls
    assert nav.dispatch("wait_navigation_done", {})["status"] == "error"


@pytest.mark.parametrize("stop", ["stop_nav", "stop", "stop_move", "damp"])
def test_nav_cancel_while_reading_front_distance(rig, navigation, stop):
    nav = navigation
    entered, allow = threading.Event(), threading.Event()
    def distance():
        if entered.is_set():
            raise AssertionError("motion continued after stop")
        entered.set()
        assert allow.wait(3)
        return 2.
    nav._node.get_front_obstacle_dist.side_effect = distance
    nav._planner.plan.return_value = [(1., 0.)]
    try:
        assert nav.dispatch("navigate_to_map_coordinate", {"x": 1., "y": 0.})["status"] == "navigating"
        assert entered.wait(1)
        assert rig.app.dispatch("slam_mapping", {"action": "stop"})["state"] == "idle"
        assert nav._nav_executing
        if stop in ("stop_nav", "stop"):
            rig.app.dispatch("spatial", {"action": stop})
        else:
            nav._rpc_proxy.Damp.return_value = 0
            assert rig.app.dispatch("loco", {"action": stop})["ret"] == 0
    finally:
        allow.set()
    assert nav._node._nav_arrived.wait(1) and not nav.motion_busy()
    assert nav._rpc_proxy.OA_Move.call_args_list == [call(0, 0, 0)]
    assert nav.dispatch("wait_navigation_done", {})["status"] == "error"


def test_nav_shutdown_rejects_new_requests(rig, navigation):
    nav = navigation
    nav.stop()
    assert "error" in nav.dispatch("navigate_to_map_coordinate", {"x": 0., "y": 0.})
    assert not nav._rpc_proxy.mock_calls


def test_nav_cannot_take_manual_control(rig, navigation):
    nav = navigation
    assert rig.app.dispatch("loco", {"action": "move", "vx": .1})["ret"] == 0
    denied = rig.app.dispatch("spatial", {"action": "navigate_to_map_coordinate", "x": 0., "y": 0.})
    assert "error" in denied and not nav._rpc_proxy.OA_SwitchSet.called
    assert rig.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    navigate(rig, nav)


def test_nav_old_wait_cannot_cancel_next_request(rig, navigation):
    nav = navigation
    previous = nav._nav_idle
    def switch_request(timeout):
        assert nav.reserve_navigation() is None
    previous.wait = switch_request
    assert nav.dispatch("wait_navigation_done", {"stall_timeout": 0})["status"] == "error"
    assert nav._nav_executing
    result = nav.dispatch("wait_navigation_done", {"stall_timeout": 0})
    assert result["status"] == "timeout" and not nav._nav_executing
    assert "error" in nav.run_reserved_navigation("navigate_to_map_coordinate", {"x": 0., "y": 0.})
    assert nav.dispatch("wait_navigation_done", {})["error"] == result["error"]
    assert not nav._rpc_proxy.mock_calls and not nav.motion_busy()


@pytest.mark.parametrize("enqueued", [False, True])
def test_nav_queued_ipc_rechecks_cancel_before_enqueue(rig, navigation, enqueued):
    nav = navigation
    proxy = object.__new__(rig.proxy.RpcProxy)
    proxy._serial = 0
    proxy._cmd_q, proxy._result_q = queue.Queue(), queue.Queue()
    proxy._lock = threading.Lock()
    nav._rpc_proxy = proxy
    nav._planner.plan.return_value = [(1., 0.)]
    nav._node.get_front_obstacle_dist.return_value = 2.
    waiting, allow = threading.Event(), threading.Event()
    original = proxy.OA_Move
    def move(*args, **kwargs):
        if any(args):
            waiting.set()
            if not enqueued:
                assert allow.wait(3)
        return original(*args, **kwargs)
    proxy.OA_Move = move
    def reply():
        cmd = proxy._cmd_q.get(timeout=1)
        assert cmd["kwargs"] == {}
        proxy._result_q.put({"request": cmd["request"], "result": 0})
        return cmd["method"], cmd["args"]
    assert nav.dispatch("navigate_to_map_coordinate", {"x": 1., "y": 0.})["status"] == "navigating"
    assert reply() == ("SwitchSet", (True,))
    assert reply() == ("UseRemoteCommandFromApi", (True,))
    try:
        assert waiting.wait(1)
        if enqueued:
            cmd = proxy._cmd_q.get(timeout=1)
            assert (cmd["method"], cmd["args"]) == ("Move", (.8, 0, 0.))
        assert nav.dispatch("stop_nav", {})["release_pending"]
        if enqueued:
            proxy._result_q.put({"request": cmd["request"], "result": 0})
    finally:
        allow.set()
    # No velocity can enter IPC after cancellation, including one that
    # already passed the check before calling the proxy.
    assert reply() == ("Move", (0, 0, 0))
    assert reply() == ("UseRemoteCommandFromApi", (False,))
    assert nav._nav_idle.wait(1) and proxy._cmd_q.empty() and not nav.motion_busy()

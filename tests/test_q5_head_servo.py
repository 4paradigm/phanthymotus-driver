import json
import math
import multiprocessing as mp
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
Q5_DIR = ROOT / "robotera" / "q5_bundle"
for p in (str(ROOT), str(Q5_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import body_command  # noqa: E402
import head_control  # noqa: E402
import head_servo  # noqa: E402
from common.control import parse_descriptor  # noqa: E402
from q5_media_bridge import HEAD_ZERO_QUEUE_DEPTH, _HeadServoInbox  # noqa: E402
from q5_sdk_client import Q5SdkClient  # noqa: E402


WIRE = {"input_topic": "/producer/head"}


@pytest.fixture
def rig(monkeypatch):
    clock = SimpleNamespace(wall=1000.0, mono=10.0)
    monkeypatch.setattr(head_servo.time, "time", lambda: clock.wall)
    monkeypatch.setattr(head_servo.time, "monotonic", lambda: clock.mono)
    bridge = SimpleNamespace(inbox=[], configured=[], subscription="ready")

    def configure(topic, session):
        bridge.configured.append((topic, session))
        return True

    bridge.configure_head_servo = configure
    bridge.head_servo_subscription = lambda session: bridge.subscription
    bridge.pop_head_command = lambda session, *, stops_only: (
        (bridge.inbox.pop(0), False) if bridge.inbox and not stops_only else None
    )

    monkeypatch.setattr(body_command, "_HAS_ROS2", False)

    class Router(body_command.BodyCommandRouter):

        def __init__(self):
            super().__init__(None)
            self.messages = []

        @property
        def owner(self):
            return self.status()["head_owner"]

        def status(self):
            return dict(super().status(), ros_publisher_available=True,
                        endpoint_query_available=True, same_name_publisher_count=1)

        def _publish(self, positions):
            self.messages.append(dict(positions))
            return True

    router = Router()
    joints = dict(zip(head_servo.JOINTS, (0.12, -0.18)))
    robot = {"state": 4, "available": True, "age_ms": 50, "fresh": True, "lifecycle": "active"}
    client = SimpleNamespace(
        _q5_body_command_router=router,
        snapshot=lambda: dict(joints=joints, fresh=True, age_ms=10),
        sensor_snapshot=lambda name: robot, get_lifecycle_state=lambda *, max_age_s=None: robot["lifecycle"],
    )

    def make(dry_run=True, **config):
        plugin = head_servo.Plugin(
            {"dry_run": dry_run, **config}, "test", None, client, router=router, bridge=bridge
        )
        if not dry_run:
            plugin._interlocks = SimpleNamespace(
                idle=lambda now: True, poll=lambda now: None, blocking_fault=None,
                prime=lambda: None, close=lambda: None)
        return plugin

    def tick(plugin, values=None, *, seq=1, age_ms=0, obs_age_ms=0, dt=0.06, ttl_ms=100):
        clock.mono += dt
        clock.wall += dt
        if values is not None:
            now = int(clock.wall * 1000)
            message = {
                "schema": "motus.control/1", "mode": "twist", "dof": 6, "values": values,
                "seq": seq, "ttl_ms": ttl_ms, "source": "test",
                "stamp_ms": now - age_ms,
            }
            if obs_age_ms is not None:
                message["obs_stamp_ms"] = now - obs_age_ms
            bridge.inbox.append(json.dumps(message))
        plugin._poll()

    return SimpleNamespace(make=make, tick=tick, router=router, joints=joints, robot=robot,
                           bridge=bridge, clock=clock)


@pytest.mark.parametrize("loading", [True, False])
def test_explicit_head_move_pauses_stream_until_explicit_resume(rig, loading):
    servo = rig.make(False)
    point = head_control.Plugin({"hold_repetitions": 1}, "test", None, servo._client)
    assert rig.router.acquire("arm_gesture")
    assert servo.dispatch("start", WIRE)["ok"]
    if not loading:
        rig.tick(servo, [0] * 5 + [0.1])
    assert not point.dispatch("neck_yaw", {"neck_yaw_rad": 20})["ok"]
    assert rig.router.owner == "head_servo"
    assert point.dispatch("neck_yaw", {"neck_yaw_rad": 0.1})["ok"]
    paused_info = servo.dispatch("info", {})
    assert paused_info["state"] == "paused"
    assert paused_info["subscription"] == "standby"
    assert paused_info["auto_resume_armed"] is True
    assert rig.router.owner == "head_control"
    assert not servo.dispatch("resume", {})["ok"]
    point.dispatch("cancel", {})
    assert rig.router.owner is None
    assert rig.router.status()["active_owner"] == "arm_gesture"
    assert servo.dispatch("info", {})["state"] == "paused"
    assert servo.dispatch("resume", {})["ok"]
    assert servo.dispatch("stop", {})["state"] == "idle"
    assert rig.bridge.configured[-1] == (None, None)


def test_feedback_loss_during_handover_releases_head(rig):
    servo = rig.make(False)
    assert not hasattr(servo._client, "q5_head_servo")
    point = head_control.Plugin({}, "test", None, servo._client, router=rig.router)
    assert servo.dispatch("start", WIRE)["ok"]
    handover = servo.handover_to_head_card

    def lose_feedback(card):
        acquired = handover(card)
        servo._client.snapshot = lambda: {"fresh": False}
        return acquired

    rig.router.register_head_handover(lose_feedback)
    result = point.dispatch("neck_yaw", {"neck_yaw_rad": 0.1})
    assert result["code"] == "JOINT_STATE_UNAVAILABLE"
    assert rig.router.owner is None and not rig.router.messages


def test_router_acquire_head_hands_over_to_head_gesture_without_client_lookup(rig):
    servo = rig.make(False)
    assert not hasattr(servo._client, "q5_head_servo")
    assert servo.dispatch("start", WIRE)["ok"]
    rig.tick(servo, [0] * 5 + [0.1])
    assert rig.router.owner == "head_servo"
    assert rig.router.acquire_head("head_gesture") is True
    assert servo.dispatch("info", {})["state"] == "paused"
    assert rig.router.owner == "head_gesture"
    rig.router.release("head_gesture")
    assert rig.router.owner is None


def test_head_servo_requires_explicit_bridge_injection(rig):
    bare_client = SimpleNamespace(
        head_servo_bridge=rig.bridge,
        snapshot=lambda: dict(joints=rig.joints, fresh=True, age_ms=10),
        sensor_snapshot=lambda name: rig.robot,
        get_lifecycle_state=lambda *, max_age_s=None: rig.robot["lifecycle"],
    )
    # Without explicit bridge=, head_servo must fail closed and ignore client attributes.
    unwired = head_servo.Plugin({"dry_run": True}, "test", None, bare_client, router=rig.router)
    res = unwired.dispatch("start", WIRE)
    assert res["ok"] is False and "bridge is unavailable" in res["error"]
    assert not rig.bridge.configured

    servo = head_servo.Plugin(
        {"dry_run": True}, "test", None, bare_client, router=rig.router, bridge=rig.bridge
    )
    assert servo.dispatch("start", WIRE)["ok"]
    assert servo.dispatch("stop", {})["state"] == "idle"


@pytest.mark.parametrize("failure", ["hold", "stale_unsubscribe_error"])
def test_head_handover_refuses_failed_pause(rig, failure):
    servo = rig.make(False)
    point = head_control.Plugin({}, "test", None, servo._client)
    assert servo.dispatch("start", WIRE)["ok"]
    rig.tick(servo, [0] * 5 + [0.1])
    if failure == "hold":
        rig.router._publish = lambda positions: False
    else:
        # Simulate an unresolved prior unsubscribe failure (e.g. from a faulted stop).
        servo._unsubscribe_error = "bridge unsubscribe failed: previous error"
        rig.bridge.configure_head_servo = lambda topic, session: False
    for _ in range(2):
        assert not point.dispatch("neck_yaw", {"neck_yaw_rad": 0.1})["ok"]
    assert point._thread is None and rig.router.owner is None
    assert servo.dispatch("info", {})["state"] == "paused"


def test_releasing_arm_does_not_release_head(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", WIRE)["ok"]
    assert rig.router.acquire("arm_gesture")
    rig.router.release("arm_gesture")
    assert not rig.router.acquire("head_control")
    rig.tick(plugin, [0] * 5 + [0.1])
    assert rig.router.messages


@pytest.mark.parametrize("body", ["arm_gesture", "arm_control", "waist_control", "leg_control"])
def test_split_head_handover_preserves_body_lease(rig, body):
    plugin = rig.make(False)
    router = rig.router
    point = head_control.Plugin({}, "test", None, plugin._client)
    for card in (plugin, point):
        assert card.get_tool()["inputSchema"]["x-resource"] == ["head"]
    assert router.acquire(body)
    assert plugin.dispatch("start", WIRE)["ok"]
    rig.tick(plugin, [0] * 5 + [0.1])
    assert router.status()["head_owner"] == "head_servo"
    assert not router.acquire("head_control")
    assert not router.acquire("waist_control" if body != "waist_control" else "leg_control")
    assert plugin.dispatch("pause", {})["ok"]
    assert router.status()["active_owner"] == body and router.acquire("head_control")
    assert not plugin.dispatch("resume", {})["ok"]
    assert point._publish("neck_yaw_joint", 0.1)
    assert not router.publish(rig.joints, head_owner="head_servo")
    router.release("head_control")
    assert plugin.dispatch("resume", {})["ok"]
    rig.tick(plugin)
    assert plugin.dispatch("stop", {})["ok"]
    assert router.status()["active_owner"] == body and router.owner is None


def test_split_head_fault_keeps_arm_control(rig):
    plugin = rig.make(False)
    router = rig.router
    assert plugin.dispatch("start", WIRE)["ok"]
    rig.tick(plugin, [0] * 5 + [0.1])
    assert router.acquire("arm_gesture")
    rig.bridge.subscription = "bridge_exited"
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    assert plugin.dispatch("info", {})["state"] == "paused"
    assert router.status()["head_owner"] is None
    assert router.status()["active_owner"] == "arm_gesture" and not router.acquire("waist_control")


def test_split_head_interleaves_only_current_joint_targets(rig):
    router = rig.router
    arm = {"left_elbow_pitch_joint": -0.4}
    assert router.acquire("head_servo") and router.acquire("arm_gesture")
    assert router.publish(rig.joints, head_owner="head_servo")
    assert not router.publish(arm, head_owner="head_servo")
    assert not router.publish({**arm, **rig.joints})
    assert router.publish(arm)
    router.release("arm_gesture")
    assert router.publish(rig.joints, head_owner="head_servo")
    router.release("head_servo")
    assert not router.publish(rig.joints, head_owner="head_servo")
    assert router.messages == [rig.joints, arm, rig.joints]


def test_config_schema_start_and_resume(rig):
    plugin = rig.make(max_wy=0.12)
    tool = plugin.get_tool()
    schema = tool["inputSchema"]
    # Expose pause/resume in the canvas action box while keeping start/stop/config
    # lifecycle- and configSchema-driven (no config fields leaked onto the card body).
    assert set(schema["x-action-params"]) == {"pause", "resume"}
    assert schema["properties"]["action"]["enum"] == ["start", "stop", "pause", "resume", "info"]
    assert set(schema["properties"]) == {"action", "input_topic", "input_topics"}
    assert schema["x-hooks"] == {
        "on_interrupt_motion": {"action": "pause", "params": {"reason": "interrupt"}},
        "on_interrupt_all": {"action": "pause", "params": {"reason": "interrupt"}},
    }
    for key in ("dry_run", "max_wy", "max_wz", "max_lead_deg",
                "pitch_min_deg", "pitch_max_deg", "yaw_min_deg", "yaw_max_deg"):
        assert key in tool["configSchema"]["properties"]
        assert "default" in tool["configSchema"]["properties"][key]
        assert key not in schema["properties"]
    assert tool["configSchema"]["properties"]["max_wy"]["default"] == 0.12
    assert tool["configSchema"]["properties"]["yaw_min_deg"]["default"] == -15.0
    assert tool["configSchema"]["properties"]["yaw_max_deg"]["default"] == 15.0
    assert tool["configSchema"]["properties"]["yaw_min_deg"]["minimum"] == -15.0
    assert tool["configSchema"]["properties"]["yaw_max_deg"]["maximum"] == 15.0
    result = plugin.dispatch("start", {**WIRE, "max_wz": 0.15, "max_lead_deg": 1.0})
    assert result["config"] == {
        "max_wy": 0.12, "max_wz": 0.15, "max_lead_deg": 1.0,
        "pitch_min_deg": -13.0, "pitch_max_deg": 38.0,
        "yaw_min_deg": -15.0, "yaw_max_deg": 15.0,
        "dry_run": True,
    }
    assert result["limits_deg"] == {"pitch": [-13.0, 38.0], "yaw": [-15.0, 15.0], "max_lead": 1.0}
    assert result["control_interface"]["limits"]["lower"][4:] == [-0.12, -0.15]
    assert result["control_interface"]["dry_run"] is True
    plugin.dispatch("pause", {})
    assert plugin.dispatch("config", {"max_wy": 0.08, "yaw_min_deg": -12.0, "yaw_max_deg": 12.0, "instance_id": "q5"})["ok"]
    result = plugin.dispatch("resume", {})
    assert result["control_interface"]["limits"]["upper"][4:] == [0.08, 0.15]
    assert result["limits_deg"]["yaw"] == [-12.0, 12.0]


@pytest.mark.parametrize("bad", [
    {"max_wy": True}, {"max_wy": 0.501}, {"max_wz": 0.751}, {"max_wz": 0},
    {"max_lead_deg": 10.1}, {"max_lead_deg": -1}, {"max_wz": float("nan")},
    {"max_wz": float("inf")}, {"max_wz": "0.1"},
    {"yaw_min_deg": -16.0}, {"yaw_max_deg": 16.0},
    {"yaw_min_deg": -44.0}, {"yaw_max_deg": 44.0},
    {"pitch_min_deg": -14.0}, {"pitch_max_deg": 39.0},
    {"yaw_min_deg": 10.0, "yaw_max_deg": 5.0},
    {"pitch_min_deg": 10.0, "pitch_max_deg": 10.0},
    {"yaw_max_deg": True}, {"pitch_min_deg": float("nan")},
])
def test_invalid_config_is_atomic(rig, bad):
    plugin = rig.make()
    before = plugin.dispatch("info", {})
    args = {"max_wy": 0.1, **bad}
    assert not plugin.dispatch("start", {**WIRE, **args})["ok"]
    assert not rig.bridge.configured
    assert plugin.dispatch("start", WIRE)["ok"]
    with pytest.raises(ValueError):
        plugin.dispatch("config", args)
    with pytest.raises(ValueError):
        plugin.dispatch("config", {"dry_run": False})
    after = plugin.dispatch("info", {})
    assert after["config"] == before["config"]
    assert after["soft_limits_rad"] == before["soft_limits_rad"]
    assert after["control_interface"] == before["control_interface"]


def test_start_cannot_silently_ignore_dry_run_request(rig):
    plugin = rig.make(dry_run=False)
    assert not plugin.dispatch("start", {**WIRE, "dry_run": True})["ok"]
    assert not rig.bridge.configured and rig.router.owner is None


def test_failed_subscription_does_not_commit_start_settings(rig):
    plugin = rig.make()
    rig.bridge.configure_head_servo = lambda topic, session: False
    failed = plugin.dispatch("start", {**WIRE, "max_wy": 0.1, "instance_id": "q5"})
    assert not failed["ok"] and failed["state"] == "error" and failed["error"]
    assert failed["servo_state"] == "idle"
    assert plugin.dispatch("info", {})["config"]["max_wy"] == 0.40


def test_live_config_rejects_stale_navi_limits_without_resetting_session(rig):
    plugin = rig.make(dry_run=False)
    plugin.dispatch("start", WIRE)
    move = [0, 0, 0, 0, 0.20, -0.25]
    for seq in range(1, 4):
        rig.tick(plugin, move, seq=seq)
    previous = rig.router.messages[-1]
    result = plugin.dispatch("config", {"max_wy": 0.02, "max_wz": 0.03})
    assert result["ok"] and len(rig.bridge.configured) == 1
    assert rig.router.owner == "head_servo" and len(rig.router.messages) == 3
    rig.tick(plugin, move, seq=3, dt=0.01)
    assert plugin.dispatch("info", {})["last_verdict"] == "dropped"
    rig.tick(plugin, move, seq=4, dt=0.01)
    info = plugin.dispatch("info", {})
    assert info["last_verdict"] == "rejected" and info["reason"]
    assert len(rig.router.messages) == 3 and info["target_rad"] == previous
    move = [0, 0, 0, 0, 0.02, -0.03]
    rig.tick(plugin, move, seq=5, dt=0.04)
    pitch, yaw = head_servo.JOINTS
    assert rig.router.messages[-1] == pytest.approx({
        pitch: previous[pitch] + 0.02 * 0.06, yaw: previous[yaw] - 0.03 * 0.06,
    })
    assert plugin.dispatch("config", {"max_lead_deg": 0.1})["ok"]
    rig.tick(plugin, move, seq=6)
    lead = math.radians(0.1)
    assert rig.router.messages[-1] == pytest.approx({
        pitch: rig.joints[pitch] + lead, yaw: rig.joints[yaw] - lead,
    })
    rig.tick(plugin, [0] * 6, seq=7)
    assert rig.router.messages[-1] == rig.joints


def test_navi_head_port_and_topic_lifecycle(rig):
    plugin = rig.make()
    tool = plugin.get_tool()
    assert [port["format"] for port in tool["topic_in"]] == ["control/head_velocity"]
    assert "default" not in tool["inputSchema"]["properties"]["input_topic"]
    assert "input_topics" in tool["inputSchema"]["properties"]
    assert tool["inputSchema"]["x-resource"] == ["head"]
    limits = plugin.dispatch("info", {})["control_interface"]["limits"]
    assert limits["max_delta_per_step"] == [1e-6] * 4 + [0.15] * 2
    assert limits["lower"][:4] == limits["upper"][:4] == [0] * 4
    for args in ({}, {"input_topic": "relative"}, {"input_topics": ["/a", "/b"]},
                 {**WIRE, "input_topics": ["/other"]}, {**WIRE, "typo": 1}):
        assert plugin.dispatch("start", args)["state"] == "error"
    assert not plugin.dispatch("resume", {})["ok"]
    assert not rig.bridge.configured
    info = plugin.dispatch("info", {})
    assert info["topic_in"] == [{"format": "control/head_velocity"}]
    assert info["control_interface"]["limits"]["min_magnitude"] == [0.0] * 6
    for args in ({"input_topics": ["/custom/head"]},
                 {"input_topic": "/custom/head", "input_topics": ["/custom/head"]}):
        result = plugin.dispatch("start", args)
        assert result["topic_in"] == [{"topic": "/custom/head", "format": "control/head_velocity"}]
        plugin.dispatch("pause", {})
        plugin.dispatch("resume", {})
        assert rig.bridge.configured[-1][0] == "/custom/head"
        assert plugin.dispatch("stop", {})["topic_in"] == info["topic_in"]


def test_dry_run_negotiates_and_rejects_disabled_and_expired_axes(rig):
    plugin = rig.make()
    descriptor = parse_descriptor(plugin.dispatch("info", {})["control_interface"])
    assert descriptor.upper[:4] == descriptor.lower[:4] == (0.0,) * 4
    assert plugin.dispatch("start", {"input_topics": ["/producer/head"]})["state"] == "loading"
    assert rig.bridge.configured[-1][0] == "/producer/head"
    rig.tick(plugin, [0.1, 0, 0, 0, 0, 0])
    assert plugin.dispatch("info", {})["last_verdict"] == "rejected"
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0], seq=2, age_ms=110, dt=0.2)
    assert plugin.dispatch("info", {})["last_verdict"] == "dropped"
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0.2], seq=3)
    info = plugin.dispatch("info", {})
    assert info["counts"]["dry_run"] == 1
    assert info["target_rad"] == pytest.approx({"neck_pitch_joint": 0.125, "neck_yaw_joint": -0.1725})
    assert rig.router.owner is None and rig.router.messages == []


def test_hardware_uses_both_neck_joints_and_holds_on_zero_and_watchdog(rig):
    plugin = rig.make(False, pitch_sign=-1)
    assert plugin.dispatch("start", WIRE)["ok"]
    assert rig.router.owner == "head_servo"
    for seq in range(1, 13):
        rig.tick(plugin, [0, 0, 0, 0, 0.2, 0.25], seq=seq)
    assert rig.router.messages[0] == pytest.approx({"neck_pitch_joint": 0.1125, "neck_yaw_joint": -0.1725})
    lead = math.radians(head_servo.DEFAULT_MAX_LEAD_DEG)
    assert rig.router.messages[-1] == pytest.approx({"neck_pitch_joint": 0.12 - lead, "neck_yaw_joint": -0.18 + lead})
    rig.tick(plugin, [0] * 6, seq=13)
    assert rig.router.messages[-1] == rig.joints
    rig.tick(plugin, [0, 0, 0, 0, 0.15, 0], seq=14)
    rig.joints["neck_pitch_joint"] -= 0.006
    rig.tick(plugin, dt=0.6)
    assert rig.router.messages[-1] == rig.joints
    assert plugin.dispatch("info", {})["last_verdict"] == "hold"
    assert plugin.dispatch("info", {})["events"][-1]["event"] == "watchdog_hold"
    rig.tick(plugin, [0, 0, 0, 0, -0.2, 0], seq=15)
    assert rig.router.messages[-1]["neck_pitch_joint"] == pytest.approx(rig.joints["neck_pitch_joint"] + 0.0075)
    assert plugin.dispatch("info", {})["events"][-1]["event"] == "watchdog_recovered"
    paused = plugin.dispatch("pause", {})
    assert paused["state"] == "paused" and paused["subscription"] == "inactive"
    assert paused["auto_resume_armed"] is False and paused["pause_reason"] == "manual_pause"
    assert rig.router.owner is None and rig.bridge.configured[-1] == (None, None)


@pytest.mark.parametrize(("observation_age", "verdict", "reason"), [
    (None, "rejected", "obs_stamp_ms"),
    (head_servo.MAX_OBS_AGE_MS + 1, "dropped", "observation"),
])
def test_fresh_command_with_invalid_observation_cannot_move_the_head(rig, observation_age, verdict, reason):
    plugin = rig.make(False)
    assert plugin.dispatch("start", WIRE)["ok"]
    move = [0, 0, 0, 0, 0, 0.1]

    rig.tick(plugin, move, obs_age_ms=observation_age)

    info = plugin.dispatch("info", {})
    assert info["last_verdict"] == verdict
    assert reason in info["reason"]
    assert rig.router.messages == []
    rig.tick(plugin, move, seq=2)
    assert len(rig.router.messages) == 1
    rig.tick(plugin, [0] * 6, seq=3)
    assert rig.router.messages[-1] == rig.joints
    assert plugin.dispatch("info", {})["hold_status"] == "sent"


def test_start_and_resume_enforce_mpc_and_ownership(rig):
    plugin = rig.make(False)
    plugin._interlocks.idle = lambda now: False
    assert not plugin.dispatch("start", WIRE)["ok"]
    plugin._interlocks.idle = lambda now: True
    first = plugin.dispatch("start", WIRE)
    assert first["state"] == "loading"
    rig.tick(plugin)
    assert plugin.dispatch("info", {})["state"] == "running"
    first_session = rig.bridge.configured[-1][1]
    assert not plugin.dispatch("start", WIRE)["ok"] and rig.router.owner == "head_servo"
    assert plugin.dispatch("pause", {})["ok"]
    assert rig.router.acquire("head_control")
    assert not plugin.dispatch("resume", {})["ok"]
    rig.router.release("head_control")
    assert plugin.dispatch("resume", {})["ok"]
    assert rig.bridge.configured[-1][1] != first_session
    rig.tick(plugin, [0, 0, 0, 0, 0.2, 0.2])
    rig.robot["state"] = 7
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    info = plugin.dispatch("info", {})
    assert info["state"] == "paused" and "fresh ACTIVE" in info["reason"]
    assert "fresh ACTIVE" in info["fault_reason"] and "hold blocked" in info["reason"]
    assert info["hold_status"] == "blocked"
    assert len(rig.router.messages) == 1
    assert rig.router.owner is None


def test_ten_hertz_integrates_elapsed_time_and_zero_axis_stays_anchored(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", WIRE)["ok"]
    for seq in range(1, 4):
        rig.tick(plugin, [0, 0, 0, 0, 0.1, 0.1], seq=seq, dt=0.1, ttl_ms=200)
    assert rig.router.messages[-1]["neck_pitch_joint"] == pytest.approx(0.145)
    rig.tick(plugin, [0, 0, 0, 0, 0, 0.1], seq=4, dt=0.1, ttl_ms=200)
    rig.joints["neck_pitch_joint"] += 0.02
    rig.tick(plugin, [0, 0, 0, 0, 0, 0.1], seq=5, dt=0.1, ttl_ms=200)
    assert rig.router.messages[-1]["neck_pitch_joint"] == pytest.approx(0.12)


@pytest.mark.parametrize(("joint", "axis", "direction", "limit_deg", "extra_cfg"), [
    ("neck_pitch_joint", 4, -1, -13.0, {}),
    ("neck_pitch_joint", 4, 1, 38.0, {}),
    ("neck_yaw_joint", 5, -1, -15.0, {}),
    ("neck_yaw_joint", 5, 1, 15.0, {}),
    ("neck_yaw_joint", 5, -1, -10.0, {"yaw_min_deg": -10.0, "yaw_max_deg": 10.0}),
    ("neck_yaw_joint", 5, 1, 10.0, {"yaw_min_deg": -10.0, "yaw_max_deg": 10.0}),
])
def test_servo_target_stops_before_hard_limit(rig, joint, axis, direction, limit_deg, extra_cfg):
    limit = math.radians(limit_deg)
    rig.joints[joint] = limit - direction * 0.001
    plugin = rig.make(False, **extra_cfg)
    assert plugin.dispatch("start", WIRE)["ok"]
    values = [0.0] * 6
    values[axis] = direction * 0.1

    for seq in range(1, 4):
        rig.tick(plugin, values, seq=seq)

    assert [message[joint] for message in rig.router.messages] == pytest.approx([limit] * 3)
    assert plugin.dispatch("info", {})["soft_limits_rad"][joint][(direction + 1) // 2] == pytest.approx(limit)


@pytest.mark.parametrize(("joint", "axis", "direction", "position"), [
    ("neck_pitch_joint", 4, -1, -0.2599925994873047),
    ("neck_pitch_joint", 4, 1, 0.69999),
    ("neck_yaw_joint", 5, -1, -0.78999),
    ("neck_yaw_joint", 5, 1, 0.78999),
])
def test_inside_margin_hold_or_return_gradually(rig, joint, axis, direction, position):
    rig.joints[joint] = position
    plugin = rig.make(False, max_lead_deg=0.1)
    assert plugin.dispatch("start", WIRE)["ok"]
    values = [0.0] * 6
    values[axis] = direction * 0.05
    rig.tick(plugin, values)
    assert rig.router.messages[-1][joint] == position
    rig.tick(plugin, [0.0] * 6, seq=2)
    assert rig.router.messages[-1][joint] == position
    values[axis] = -direction * 0.02
    rig.tick(plugin, values, seq=3)
    assert rig.router.messages[-1][joint] == pytest.approx(position - direction * 0.001)
    rig.tick(plugin, values, seq=4)
    assert rig.router.messages[-1][joint] == pytest.approx(position - direction * math.radians(0.1))


def test_soft_margin_does_not_relax_hard_feedback_limits(rig):
    rig.joints["neck_pitch_joint"] = -0.26001
    plugin = rig.make(False)
    assert not plugin.dispatch("start", WIRE)["ok"]
    assert not rig.router.messages


@pytest.mark.parametrize("subscription", ["failed", "bridge_exited", "pending"])
def test_subscription_failure_or_timeout_releases_body_lease(rig, subscription):
    plugin = rig.make(False)
    rig.bridge.subscription = "pending"
    assert plugin.dispatch("start", WIRE)["subscription"] == "pending"
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0.1])
    assert rig.router.messages == []
    rig.bridge.subscription = subscription
    if subscription == "pending":
        rig.clock.mono += head_servo.SUBSCRIPTION_TIMEOUT_S
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    info = plugin.dispatch("info", {})
    assert info["state"] == "error" and not info["ok"] and info["error"]
    assert info["subscription"] == ("timeout" if subscription == "pending" else subscription)
    assert rig.router.owner is None and rig.router.messages == []
    configured = plugin.dispatch("config", {"dry_run": True})
    assert configured["ok"] and configured["dry_run"] and not configured["error"]
    assert plugin.dispatch("info", {})["fault_reason"] == info["fault_reason"]
    rig.bridge.subscription = "ready"
    assert plugin.dispatch("start", WIRE)["state"] == "loading"
    rig.tick(plugin)
    assert plugin.dispatch("info", {})["state"] == "running"
    assert rig.router.owner is None and not rig.router.messages


def test_invalid_gripper_payload_does_not_pause_the_controller(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", WIRE)["ok"]
    rig.bridge.inbox.append(json.dumps({"gripper": "unexpected"}))
    rig.tick(plugin)
    info = plugin.dispatch("info", {})
    assert info["state"] == "running" and info["last_verdict"] == "rejected"
    rig.tick(plugin, [0, 0, 0, 0, 0, 0.1])
    assert len(rig.router.messages) == 1


def test_hardware_lifecycle_evidence_expires(rig):
    client = Q5SdkClient()
    response = SimpleNamespace(current_state=SimpleNamespace(label="active"))
    client._on_lifecycle_state(SimpleNamespace(result=lambda: response))
    assert client.get_lifecycle_state(max_age_s=2.5) == "active"
    rig.clock.mono += 3.0
    assert client.get_lifecycle_state(max_age_s=2.5) == "unknown"


@pytest.mark.parametrize(("joint_name", "level", "blocked"), [
    ("neck_yaw_joint", 2, True),
    ("neck_yaw_joint", 3, False),
    ("left_elbow_pitch_joint", 1, True),
    ("left_elbow_pitch_joint", 2, False),
])
def test_q5_faults_use_numeric_severity_and_clear_on_update(rig, joint_name, level, blocked):
    plugin = rig.make(False)
    interlocks = plugin._interlocks
    fault = SimpleNamespace(joint_name=joint_name, fault_code=31,
                            level=level, is_active=True, CRITICAL=b"\x01", ERROR=b"\x02")
    head_servo._RobotInterlocks._on_faults(interlocks, SimpleNamespace(faults=[fault]))
    result = plugin.dispatch("start", WIRE)
    assert result["ok"] is not blocked
    if blocked:
        assert f"{joint_name} fault 31" in result["message"]
    else:
        assert plugin.dispatch("stop", {})["ok"]
    fault.is_active = False
    head_servo._RobotInterlocks._on_faults(interlocks, SimpleNamespace(faults=[fault]))
    assert plugin.dispatch("start", WIRE)["ok"]


def test_live_bridge_exit_sends_hold_and_releases_control(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", WIRE)["ok"]
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0])
    rig.bridge.subscription = "bridge_exited"
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    info = plugin.dispatch("info", {})
    assert info["state"] == "paused" and info["hold_status"] == "sent"
    assert rig.router.messages[-1] == rig.joints
    assert rig.router.owner is None


@pytest.mark.parametrize("action,local_state", [("pause", "paused"), ("stop", "idle")])
def test_failed_hold_is_reported_without_retaining_ownership(rig, action, local_state):
    plugin = rig.make(False)
    assert plugin.dispatch("start", WIRE)["ok"]
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0])
    rig.router._publish = lambda positions: False
    result = plugin.dispatch(action, {})
    assert not result["ok"] and result["state"] == "error"
    assert result["servo_state"] == local_state and result["hold_status"] == "blocked"
    assert "hold blocked" in result["error"]
    assert result["activity"]["event"] == action + "_failed"
    info = plugin.dispatch("info", {})
    assert info["state"] == local_state and not info["ok"]
    assert rig.router.owner is None
    assert plugin.dispatch("config", {"max_wy": 0.1})["ok"]
    assert plugin.dispatch("stop", {})["state"] == "error"


def test_inbox_lock_timeout_blocks_replay_after_missed_stop():
    inbox = _HeadServoInbox(mp.get_context("spawn"))
    inbox.activate(1)
    inbox.put(1, "earlier motion")
    zero = '{"values":[0,0,0,0,0,0]}'
    # Release in finally even if a regression makes an operation block.
    with inbox._lock:
        worker = threading.Thread(target=inbox.put, args=(1, zero), daemon=True)
        worker.start()
        worker.join(timeout=1)
        assert not worker.is_alive()
        with pytest.raises(RuntimeError, match="activation timed out"):
            inbox.activate(2)
    with pytest.raises(RuntimeError, match="stop enqueue timed out"):
        inbox.pop(1)
    inbox.activate(2)
    with inbox._lock:
        inbox.put(1, zero)
        inbox.put(2, "dropped motion")
    assert inbox.pop(2) is None
    inbox.put(2, "new motion")
    assert inbox.pop(2) == (b"new motion", False)


def test_inbox_keeps_zero_separate_from_motion_and_clears_on_session_change():
    inbox = _HeadServoInbox(mp.get_context("spawn"))
    zero = '{"values":[0,0,0,0,0,0]}'
    inbox.activate(1)
    inbox.put(1, "pre-stop motion")
    inbox.put(1, zero)
    for i in range(16):
        inbox.put(1, str(i))
    assert inbox.pop(1) == (zero.encode(), True)
    assert inbox.pop(1, stops_only=True) is None
    assert inbox.pop(1) == (b"15", False)
    inbox.put(1, "pre-stop")
    inbox.put(1, zero)
    assert inbox.pop(1) == (zero.encode(), True)
    assert inbox.pop(1) is None
    inbox.put(1, zero)
    inbox.activate(2)
    inbox.put(1, zero)
    inbox.put(2, "new session")
    assert inbox.pop(1) is None
    assert inbox.pop(2) == (b"new session", False)


@pytest.fixture
def queued_servo(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", WIRE)["ok"]
    inbox = _HeadServoInbox(mp.get_context("spawn"))
    session = plugin._session
    inbox.activate(session)
    rig.bridge.pop_head_command = inbox.pop

    def put(seq, speed=0, *, ttl_ms=200, age_ms=0):
        stamp = int(rig.clock.wall * 1000) - age_ms
        inbox.put(session, json.dumps(dict(schema="motus.control/1", mode="twist", dof=6,
                                         seq=seq, source="test", ttl_ms=ttl_ms, stamp_ms=stamp,
                                         obs_stamp_ms=stamp, values=[0] * 5 + [speed])))

    return plugin, put, inbox


@pytest.mark.parametrize("zeros", ["valid", "stale_only", "valid_then_stale", "stale_then_valid"])
def test_zero_has_priority_but_must_pass_the_sink(rig, queued_servo, zeros):
    plugin, put, _ = queued_servo
    put(1, 0.1)
    rig.tick(plugin)
    if zeros in ("stale_only", "stale_then_valid"):
        put(0, age_ms=500)
    if zeros != "stale_only":
        put(2)
    if zeros == "valid_then_stale":
        for _ in range(HEAD_ZERO_QUEUE_DEPTH - 1):
            put(0, age_ms=500)
    put(3, 0.1)
    rig.tick(plugin)
    if zeros == "stale_only":
        assert len(rig.router.messages) == 2
        assert plugin.dispatch("info", {})["counts"]["holds"] == 0
    else:
        assert rig.router.messages[-1] == rig.joints
        rig.tick(plugin)
    assert rig.router.messages[-1]["neck_yaw_joint"] > rig.joints["neck_yaw_joint"]


def test_continuous_20hz_zeros_survive_slower_consumer(rig, queued_servo):
    plugin, put, _ = queued_servo
    # Simulate six seconds, including 10 ms processing time per 50 ms wait.
    for ms in range(0, 6001, 10):
        if ms % 50 == 0:
            put(1 + ms // 50, ttl_ms=head_servo.WATCHDOG_MS)
        if ms % 60 == 0:
            plugin._poll()
        rig.clock.wall += 0.01
        rig.clock.mono += 0.01
    info = plugin.dispatch("info", {})
    assert info["state"] == "running"
    assert info["counts"]["received"] == 121
    assert info["last_verdict"] == "applied"


def test_rejected_stop_discards_older_motion(rig, queued_servo):
    plugin, put, _ = queued_servo
    put(1, 0.1)
    put(2, ttl_ms=head_servo.WATCHDOG_MS + 1)
    rig.tick(plugin)
    rig.tick(plugin)
    assert not rig.router.messages
    assert plugin.dispatch("info", {})["counts"]["received"] == 1
    put(3, 0.1)
    rig.tick(plugin)
    assert rig.router.messages[-1]["neck_yaw_joint"] > rig.joints["neck_yaw_joint"]


def test_stop_overflow_pauses_without_releasing_queued_motion(rig, queued_servo):
    plugin, put, inbox = queued_servo
    session = plugin._session
    put(1, 0.1)
    rig.tick(plugin)
    for _ in range(HEAD_ZERO_QUEUE_DEPTH):
        put(0, age_ms=500)
    put(2, 0.1)
    put(3)
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    info = plugin.dispatch("info", {})
    assert info["state"] == "paused" and "overflow" in info["fault_reason"]
    assert rig.router.messages[-1] == rig.joints and rig.router.owner is None
    assert [e["event"] for e in info["events"]][-2:] == ["fault", "paused"]
    inbox.activate(session + 1)
    assert inbox.pop(session + 1) is None


def test_idle_and_paused_skip_mpc_and_shutdown_closes_once(rig):
    plugin = rig.make(False)
    calls = []
    plugin._interlocks.prime = lambda: calls.append("prime")
    plugin._interlocks.poll = lambda now: calls.append("poll")
    plugin._interlocks.close = lambda: calls.append("close")
    rig.tick(plugin)
    plugin.dispatch("start", WIRE)
    rig.tick(plugin)
    plugin.dispatch("pause", {})
    rig.tick(plugin)
    plugin.dispatch("resume", {})
    rig.tick(plugin)
    plugin.stop()
    plugin.stop()
    assert calls == ["prime", "poll", "prime", "poll", "close"]


def test_mpc_requires_new_response_and_closes_ros_node():
    from concurrent.futures import Future

    calls = []
    interlocks = head_servo._RobotInterlocks.__new__(head_servo._RobotInterlocks)
    interlocks.node = SimpleNamespace(destroy_node=lambda: calls.append("destroy"))
    interlocks.executor = SimpleNamespace(remove_node=lambda node: calls.append("remove"))
    interlocks.pending = None
    interlocks.request = object()
    responses = iter((0, 1))

    def query(request):
        result = Future()
        result.set_result(SimpleNamespace(result=True, message=json.dumps({"status": next(responses)})))
        return result

    interlocks.client = SimpleNamespace(service_is_ready=lambda: True, call_async=query)
    interlocks.prime()
    assert interlocks.idle(head_servo.time.monotonic())
    interlocks.prime()
    assert not interlocks.idle(head_servo.time.monotonic())
    interlocks.close()
    assert calls == ["remove", "destroy"]


def test_one_graph_query_per_steady_tick_and_no_motion_before_ready(rig):
    plugin = rig.make(False)
    rig.bridge.subscription = "pending"
    assert plugin.dispatch("start", WIRE)["state"] == "loading"
    rig.tick(plugin)
    assert not rig.router.messages
    rig.bridge.subscription = "ready"
    rig.tick(plugin)
    status = rig.router.status
    calls = []
    rig.router.status = lambda: calls.append(1) or status()
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0])
    assert len(calls) == 1
    rig.tick(plugin, dt=0.01)
    assert len(calls) == 2


@pytest.mark.parametrize("value,reason", [(None, "invalid"), (float("nan"), "invalid"),
                                           (-0.26001, "outside")])
def test_feedback_failure_is_identifiable_without_publishing(rig, value, reason):
    plugin = rig.make(False)
    rig.joints["neck_pitch_joint"] = value
    result = plugin.dispatch("start", WIRE)
    assert not result["ok"] and reason in result["error"] and "neck_pitch_joint" in result["error"]
    assert not rig.router.messages and rig.router.owner is None


def test_missing_joint_limits_prevent_startup(rig, monkeypatch):
    monkeypatch.delitem(head_servo.JOINT_LIMITS, "neck_pitch_joint")
    with pytest.raises(ValueError, match="URDF limits for neck_pitch_joint"):
        rig.make(False)
    assert not rig.bridge.configured and not rig.router.messages


def test_rejected_packet_cannot_announce_watchdog_recovery(rig):
    plugin = rig.make(False)
    plugin.dispatch("start", WIRE)
    move = [0, 0, 0, 0, 0.1, 0]
    rig.tick(plugin, move)
    rig.tick(plugin, dt=0.6)
    rig.tick(plugin, move, seq=1)
    assert plugin.dispatch("info", {})["activity"]["event"] == "watchdog_hold"
    rig.tick(plugin, move, seq=2)
    assert plugin.dispatch("info", {})["activity"]["event"] == "watchdog_recovered"


def test_canvas_dry_run_switch_requires_inactive_servo_and_checks_hardware(rig, monkeypatch):
    plugin = rig.make()
    tool = plugin.get_tool()
    field = tool["configSchema"]["properties"]["dry_run"]
    assert field["type"] == "boolean" and field["default"] is True
    assert set(tool["inputSchema"]["x-action-params"]) == {"pause", "resume"}
    assert tool["inputSchema"]["properties"]["action"]["enum"] == ["start", "stop", "pause", "resume", "info"]
    assert "dry_run" not in tool["inputSchema"]["properties"]
    for invalid in (0, "false", None):
        with pytest.raises(ValueError):
            plugin.dispatch("config", {"dry_run": invalid})
    with pytest.raises(RuntimeError):
        plugin.dispatch("config", {"dry_run": False})
    assert plugin.dispatch("info", {})["dry_run"] is True
    gates = rig.make(False)._interlocks
    plugin._executor = object()
    monkeypatch.setattr(head_servo, "_RobotInterlocks", lambda executor: gates)
    with pytest.raises(ValueError):
        plugin.dispatch("config", {"dry_run": False, "max_wz": 1})
    assert plugin._interlocks is None
    result = plugin.dispatch("config", {"instance_id": "q5", "dry_run": False})
    assert result["ok"] and result["config"]["dry_run"] is False
    assert result["dry_run"] is False and result["control_interface"]["dry_run"] is False
    assert not rig.router.messages and rig.router.owner is None
    gates.idle = lambda now: False
    assert not plugin.dispatch("start", WIRE)["ok"]
    gates.idle = lambda now: True
    assert plugin.dispatch("start", WIRE)["state"] == "loading"
    with pytest.raises(ValueError):
        plugin.dispatch("config", {"dry_run": True})
    move = [0, 0, 0, 0, 0.1, 0]
    rig.tick(plugin, move)
    assert rig.router.messages and rig.router.owner == "head_servo"
    with pytest.raises(ValueError):
        plugin.dispatch("config", {"dry_run": True, "max_wz": 0.1})
    assert plugin.dispatch("info", {})["config"]["max_wz"] == 0.60
    assert plugin.dispatch("config", {"dry_run": False, "max_wz": 0.1})["ok"]
    plugin.dispatch("pause", {})
    with pytest.raises(ValueError):
        plugin.dispatch("config", {"dry_run": True})
    plugin.dispatch("stop", {})
    before = len(rig.router.messages)
    result = plugin.dispatch("config", {"dry_run": True})
    assert result["dry_run"] and result["config"]["dry_run"]
    assert result["control_interface"]["dry_run"] is True
    gates.poll = lambda now: pytest.fail("MPC polled in dry run")
    assert plugin.dispatch("start", WIRE)["ok"]
    rig.tick(plugin, move)
    assert plugin.dispatch("info", {})["counts"]["dry_run"] == 1
    assert len(rig.router.messages) == before and rig.router.owner is None


@pytest.mark.parametrize("action", ["start", "resume"])
def test_loading_failure_allows_explicit_retry_with_fresh_checks(rig, action):
    plugin = rig.make(False)
    if action == "resume":
        plugin.dispatch("start", WIRE)
        rig.tick(plugin)
        plugin.dispatch("pause", {})
    args = WIRE if action == "start" else {}
    rig.bridge.subscription = "failed"
    assert plugin.dispatch(action, args)["state"] == "loading"
    session = plugin._session
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    assert plugin.dispatch("info", {})["state"] == "error"
    assert rig.router.owner is None
    result = plugin.dispatch("config", {"max_wy": 0.1})
    assert result["ok"] and result["config"]["max_wy"] == 0.1
    assert result["servo_state"] == "error" and result["fault_reason"]
    if action == "start":
        assert not plugin.dispatch("resume", {})["ok"]
    rig.bridge.subscription = "ready"
    rig.robot["state"] = 7
    assert "fresh ACTIVE" in plugin.dispatch(action, args)["error"]
    assert rig.router.owner is None
    rig.robot["state"] = 4
    assert plugin.dispatch(action, args)["state"] == "loading"
    assert plugin._session != session
    rig.tick(plugin)
    info = plugin.dispatch("info", {})
    assert info["state"] == "running" and not info["fault_reason"]
    assert info["activity"]["event"] == ("resumed" if action == "resume" else "started")
    assert not rig.router.messages


def test_failed_loading_must_clear_unsubscribe_error_before_reconfiguring(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", WIRE)["ok"]
    rig.bridge.subscription = "failed"
    configure = rig.bridge.configure_head_servo
    rig.bridge.configure_head_servo = lambda topic, session: False
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    assert plugin.dispatch("info", {})["servo_state"] == "error"
    with pytest.raises(RuntimeError, match="subscription"):
        plugin.dispatch("config", {"dry_run": True})
    rig.bridge.configure_head_servo = configure
    assert plugin.dispatch("stop", {})["ok"]
    assert plugin.dispatch("config", {"dry_run": True})["ok"]
    plugin.stop()
    with pytest.raises(RuntimeError, match="shutting down"):
        plugin.dispatch("config", {"max_wy": 0.1})


def test_stop_retries_only_failed_unsubscribe(rig):
    plugin = rig.make(False)
    plugin.dispatch("start", WIRE)
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0])
    configure = rig.bridge.configure_head_servo
    rig.bridge.configure_head_servo = lambda topic, session: False
    failed = plugin.dispatch("stop", {})
    assert failed["state"] == "error" and failed["subscription"] == "unsubscribe_failed"
    assert failed["servo_state"] == "idle" and rig.router.owner is None
    with pytest.raises(RuntimeError, match="subscription"):
        plugin.dispatch("config", {"dry_run": True})
    assert not plugin.dispatch("start", WIRE)["ok"]
    messages = list(rig.router.messages)
    rig.bridge.configure_head_servo = configure
    assert rig.router.acquire("another_card")
    retry = plugin.dispatch("stop", {})
    assert retry["ok"] and retry["state"] == "idle" and not retry["error"]
    assert retry["subscription"] == "inactive" and rig.bridge.configured[-1] == (None, None)
    assert rig.router.messages == messages and rig.router.status()["active_owner"] == "another_card"
    assert plugin.dispatch("stop", {})["ok"]
    assert rig.bridge.configured.count((None, None)) == 1


def test_watchdog_zero_restores_stream_before_motion(rig):
    plugin = rig.make(False)
    plugin.dispatch("start", WIRE)
    move = [0, 0, 0, 0, 0.1, 0]
    rig.tick(plugin, move)
    rig.tick(plugin, dt=0.6)
    count = len(rig.router.messages)
    rig.tick(plugin, [0] * 6, seq=2)
    info = plugin.dispatch("info", {})
    assert info["holding_state"] == "running" and not info["sink"]["holding"]
    assert info["activity"]["event"] == "stream_restored"
    assert len(rig.router.messages) == count
    rig.tick(plugin, dt=0.6)
    assert plugin.dispatch("info", {})["activity"]["event"] == "watchdog_hold"
    rig.tick(plugin, [0] * 6, seq=3)
    rig.tick(plugin, move, seq=4)
    rig.tick(plugin, move, seq=5)
    events = [e["event"] for e in plugin.dispatch("info", {})["events"]]
    assert events.count("watchdog_recovered") == 1


def test_head_gesture_preempts_head_servo_and_preserves_arm_lease(rig):
    import head_gesture

    servo = rig.make(False)
    gesture = head_gesture.Plugin({"hold_repetitions": 1, "settle_timeout_s": 0.2}, "test", None, servo._client)
    assert rig.router.acquire("arm_gesture")
    assert servo.dispatch("start", WIRE)["ok"]
    rig.tick(servo, [0] * 5 + [0.1])
    assert rig.router.owner == "head_servo"

    result = gesture.dispatch("reset", {"speed": "fast"})
    assert result["ok"] is True
    assert servo.dispatch("info", {})["state"] == "paused"
    assert rig.router.status()["active_owner"] == "arm_gesture"
    assert rig.router.status()["head_owner"] in ("head_gesture", None)
    gesture.dispatch("cancel", {})
    if gesture._motion_thread is not None:
        gesture._motion_thread.join(timeout=2.0)
    assert rig.router.owner is None
    assert rig.router.status()["active_owner"] == "arm_gesture"
    assert servo.dispatch("resume", {})["ok"]


def test_start_and_resume_auto_activate_from_ready(rig):
    plugin = rig.make(False)
    calls = []
    plugin._interlocks.prime = lambda: calls.append("prime")

    def fake_activate(client, stop_event=None):
        calls.append(("activate", stop_event is plugin._shutdown))
        rig.robot["state"] = 4

    plugin._interlocks.ensure_active = fake_activate
    rig.robot["state"] = 3

    result = plugin.dispatch("start", WIRE)
    assert result["ok"] and result["state"] == "loading"
    assert calls == ["prime", ("activate", True), "prime"]
    assert any(e["event"] == "activated" and "READY -> ACTIVE" in e["reason"] for e in result["events"])
    rig.tick(plugin, [0, 0, 0, 0, 0, 0.1])
    assert len(rig.router.messages) == 1

    # Pause, drop back to READY (3), and verify resume also auto-activates.
    assert plugin.dispatch("pause", {})["ok"]
    calls.clear()
    rig.robot["state"] = 3
    resumed = plugin.dispatch("resume", {})
    assert resumed["ok"] and resumed["state"] == "loading"
    assert calls == ["prime", ("activate", True), "prime"]


def test_ready_auto_activation_gates_unsafe_states_and_never_fires_mid_stream(rig):
    plugin = rig.make(False)
    activations = []
    plugin._interlocks.ensure_active = lambda client, stop_event=None: (
        activations.append(1), rig.robot.__setitem__("state", 4)
    )

    # Non-READY states (E_STOP, IDLE, stale READY) must NOT trigger activation.
    for state_val, fresh in ((7, True), (2, True), (3, False)):
        rig.robot["state"] = state_val
        rig.robot["fresh"] = fresh
        res = plugin.dispatch("start", WIRE)
        assert not res["ok"] and "fresh ACTIVE" in res["error"]
    assert activations == []

    # Active blocking fault, non-idle MPC, or head lease conflict must block before activation.
    rig.robot["state"] = 3
    rig.robot["fresh"] = True
    plugin._interlocks.blocking_fault = "neck_yaw_joint fault 9"
    assert not plugin.dispatch("start", WIRE)["ok"]
    plugin._interlocks.blocking_fault = None
    plugin._interlocks.idle = lambda now: False
    assert not plugin.dispatch("start", WIRE)["ok"]
    plugin._interlocks.idle = lambda now: True
    assert rig.router.acquire("head_control")
    assert not plugin.dispatch("start", WIRE)["ok"]
    rig.router.release("head_control")
    assert activations == []

    # dry_run=True must never touch /activate_service.
    dry = rig.make(True)
    assert dry.dispatch("start", WIRE)["ok"]
    assert dry.dispatch("stop", {})["ok"]
    assert activations == []

    # Activation failure aborts cleanly without taking head ownership or subscribing.
    def fail_activate(client, stop_event=None):
        raise RuntimeError("Q5 /activate_service did not confirm activation")

    before_cfg = list(rig.bridge.configured)
    plugin._interlocks.ensure_active = fail_activate
    failed = plugin.dispatch("start", WIRE)
    assert not failed["ok"] and "activate_service" in failed["error"]
    assert rig.router.owner is None and rig.bridge.configured == before_cfg

    # Mid-stream ACTIVE -> READY drop must fault/pause instead of auto-reactivating.
    plugin._interlocks.ensure_active = lambda client, stop_event=None: (
        activations.append("mid"), rig.robot.__setitem__("state", 4)
    )
    rig.robot["state"] = 4
    assert plugin.dispatch("start", WIRE)["ok"]
    rig.tick(plugin)
    rig.robot["state"] = 3
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    info = plugin.dispatch("info", {})
    assert info["state"] == "paused" and "fresh ACTIVE" in info["fault_reason"]
    assert activations == []


def test_interlocks_ensure_active_delegates_to_control_contract(monkeypatch):
    interlocks = head_servo._RobotInterlocks.__new__(head_servo._RobotInterlocks)
    interlocks.node = object()
    interlocks.activate_client = None
    seen = []
    cached = object()

    def fake_ensure(client, node, act_client, stop_event):
        seen.append((client, node, act_client, stop_event))
        return cached, None

    monkeypatch.setattr(head_servo, "q5_ensure_active", fake_ensure)
    stop_ev = threading.Event()
    interlocks.ensure_active("client_obj", stop_event=stop_ev)
    assert interlocks.activate_client is cached
    assert seen == [("client_obj", interlocks.node, None, stop_ev)]

    monkeypatch.setattr(
        head_servo,
        "q5_ensure_active",
        lambda client, node, act_client, stop_event: (cached, {"ok": False, "message": "boom"}),
    )
    with pytest.raises(RuntimeError, match="boom"):
        interlocks.ensure_active("client_obj", stop_event=stop_ev)


def test_head_servo_auto_resumes_after_idle_handover_and_blocks_unfinished_stream(rig):
    servo = rig.make(False)
    point = head_control.Plugin({"hold_repetitions": 1}, "test", None, servo._client)
    assert servo.dispatch("start", WIRE)["ok"]
    rig.tick(servo)  # promote loading -> running without any prior navi stream

    # 1. Idle navi -> head_control takes over and finishes -> next fresh navi
    # command auto-resumes immediately (zero extra wait) without manual resume.
    assert point.dispatch("neck_yaw", {"neck_yaw_rad": 0.15})["ok"]
    assert servo.dispatch("info", {})["state"] == "paused"
    assert rig.router.owner == "head_control"
    point.dispatch("cancel", {})
    assert rig.router.owner is None

    rig.clock.wall += 0.05
    rig.clock.mono += 0.05
    msgs_before = len(rig.router.messages)
    rig.tick(servo, [0, 0, 0, 0, 0, 0.2], seq=1)
    info = servo.dispatch("info", {})
    assert info["state"] == "running" and rig.router.owner == "head_servo"
    assert any(e["event"] == "auto_resumed" for e in info["events"])
    assert len(rig.router.messages) == msgs_before + 1

    # 2. Active unfinished navi stream -> head_control truncates it and finishes ->
    # continuing 10 Hz frames from the unfinished stream stay blocked forever (no snapback!).
    assert point.dispatch("neck_yaw", {"neck_yaw_rad": -0.1})["ok"]
    assert servo.dispatch("info", {})["state"] == "paused"
    # Unfinished navi keeps sending while head_control owns the neck.
    for seq in (2, 3):
        rig.tick(servo, [0, 0, 0, 0, 0, 0.2], seq=seq, dt=0.1)
    point.dispatch("cancel", {})
    assert rig.router.owner is None
    msgs_after_release = len(rig.router.messages)

    # Continuing frames at 10 Hz (< AUTO_RESUME_QUIET_S) must NOT snap back.
    for seq in range(4, 15):
        rig.tick(servo, [0, 0, 0, 0, 0, 0.2], seq=seq, dt=0.1)
    assert servo.dispatch("info", {})["state"] == "paused"
    assert rig.router.owner is None
    assert len(rig.router.messages) == msgs_after_release

    # 3. Once the old stream goes silent >= AUTO_RESUME_QUIET_S, a brand-new navi
    # command cleanly auto-resumes head_servo.
    rig.tick(servo, [0, 0, 0, 0, 0, -0.2], seq=1, dt=head_servo.AUTO_RESUME_QUIET_S + 0.05)
    assert servo.dispatch("info", {})["state"] == "running"
    assert rig.router.owner == "head_servo"
    assert len(rig.router.messages) == msgs_after_release + 1


def test_head_servo_interrupt_pause_auto_resumes_while_manual_pause_and_fault_stay_locked(rig):
    servo = rig.make(False)
    assert servo.dispatch("start", WIRE)["ok"]
    rig.tick(servo, [0, 0, 0, 0, 0, 0.2], seq=1)

    # on_interrupt_motion -> pause(reason="interrupt") requires quiet window then auto-resumes.
    assert servo.dispatch("pause", {"reason": "interrupt"})["state"] == "paused"
    assert servo.dispatch("info", {})["auto_resume_armed"] is True
    msgs = len(rig.router.messages)
    for seq in (2, 3, 4):
        rig.tick(servo, [0, 0, 0, 0, 0, 0.2], seq=seq, dt=0.2)
    assert servo.dispatch("info", {})["state"] == "paused"
    assert len(rig.router.messages) == msgs

    # After >= AUTO_RESUME_QUIET_S silence, a fresh navi run auto-resumes.
    rig.tick(servo, [0, 0, 0, 0, 0, -0.2], seq=1, dt=head_servo.AUTO_RESUME_QUIET_S + 0.1)
    assert servo.dispatch("info", {})["state"] == "running"
    assert len(rig.router.messages) == msgs + 1

    # Manual pause yields control, unsubscribes, and never auto-resumes until explicit resume.
    manual = servo.dispatch("pause", {})
    assert manual["state"] == "paused" and manual["auto_resume_armed"] is False
    assert manual["pause_reason"] == "manual_pause" and rig.router.owner is None
    assert rig.bridge.configured[-1] == (None, None)
    msgs_manual = len(rig.router.messages)
    rig.tick(servo, [0, 0, 0, 0, 0, 0.2], seq=1, dt=head_servo.AUTO_RESUME_QUIET_S + 1.0)
    assert servo.dispatch("info", {})["state"] == "paused"
    assert len(rig.router.messages) == msgs_manual
    assert servo.dispatch("resume", {})["ok"]
    rig.tick(servo, [0, 0, 0, 0, 0, 0.2], seq=2, dt=0.06)
    assert servo.dispatch("info", {})["state"] == "running"
    assert len(rig.router.messages) == msgs_manual + 1

    # Fault pause (e.g. mid-stream E_STOP) must disarm auto-resume permanently.
    rig.robot["state"] = 7
    waits = iter((False, True))
    servo._shutdown.wait = lambda timeout: next(waits)
    servo._run()
    info = servo.dispatch("info", {})
    assert info["state"] == "paused" and info["auto_resume_armed"] is False
    rig.robot["state"] = 4
    msgs_fault = len(rig.router.messages)
    rig.tick(servo, [0, 0, 0, 0, 0, 0.2], seq=1, dt=head_servo.AUTO_RESUME_QUIET_S + 1.0)
    assert servo.dispatch("info", {})["state"] == "paused"
    assert len(rig.router.messages) == msgs_fault



import json
import multiprocessing as mp
from types import SimpleNamespace

import pytest

import head_control
import head_servo
from body_command import BodyCommandRouter
from common.control import parse_descriptor
from q5_media_bridge import HEAD_ZERO_QUEUE_DEPTH, _HeadServoInbox
from q5_sdk_client import Q5SdkClient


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
    bridge.pop_head_command = lambda session: (bridge.inbox.pop(0), None) if bridge.inbox else None

    class Router:
        owner = None

        def __init__(self):
            self.messages = []

        def status(self):
            return dict(ros_publisher_available=True, endpoint_query_available=True,
                        same_name_publisher_count=1, other_publishers=[], active_owner=self.owner)

        def acquire(self, owner):
            if self.owner is not None:
                return False
            self.owner = owner
            return True

        def release(self, owner):
            if self.owner == owner:
                self.owner = None

        def publish(self, positions):
            self.messages.append(dict(positions))
            return True

    router = Router()
    joints = dict(zip(head_servo.JOINTS, (0.12, -0.18)))
    robot = {"state": 4, "age_ms": 50, "fresh": True, "lifecycle": "active"}
    client = SimpleNamespace(
        _q5_body_command_router=router, head_servo_bridge=bridge,
        snapshot=lambda: dict(joints=joints, fresh=True, age_ms=10),
        sensor_snapshot=lambda name: robot, get_lifecycle_state=lambda *, max_age_s: robot["lifecycle"],
    )

    def make(dry_run=True, **config):
        plugin = head_servo.Plugin({"dry_run": dry_run, **config}, "test", None, client)
        if not dry_run:
            plugin._interlocks = SimpleNamespace(idle=lambda now: True, poll=lambda now: None, blocking_fault=None)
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


def test_dry_run_negotiates_and_rejects_disabled_and_expired_axes(rig):
    plugin = rig.make()
    descriptor = parse_descriptor(plugin.dispatch("info", {})["control_interface"])
    assert descriptor.upper[:4] == descriptor.lower[:4] == (0.0,) * 4
    assert plugin.get_tool()["topic_in"][0]["format"] == "control/velocity"
    assert plugin.dispatch("start", {"input_topics": ["/producer/head"]})["state"] == "running"
    assert rig.bridge.configured[-1][0] == "/producer/head"
    rig.tick(plugin, [0.1, 0, 0, 0, 0, 0])
    assert plugin.dispatch("info", {})["last_verdict"] == "rejected"
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0], seq=2, age_ms=110, dt=0.2)
    assert plugin.dispatch("info", {})["last_verdict"] == "dropped"
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0.2], seq=3)
    info = plugin.dispatch("info", {})
    assert info["counts"]["dry_run"] == 1
    assert info["target_rad"] == pytest.approx({"neck_pitch_joint": 0.1225, "neck_yaw_joint": -0.1775})
    assert rig.router.owner is None and rig.router.messages == []


def test_hardware_uses_both_neck_joints_and_holds_on_zero_and_watchdog(rig):
    plugin = rig.make(False, pitch_sign=-1)
    assert plugin.dispatch("start", {})["ok"]
    assert rig.router.owner == "head_servo"
    for seq in range(1, 13):
        rig.tick(plugin, [0, 0, 0, 0, 0.2, 0.25], seq=seq)
    assert rig.router.messages[0] == pytest.approx({"neck_pitch_joint": 0.1175, "neck_yaw_joint": -0.1775})
    assert rig.router.messages[-1] == pytest.approx({"neck_pitch_joint": 0.07, "neck_yaw_joint": -0.13})
    rig.tick(plugin, [0] * 6, seq=13)
    assert rig.router.messages[-1] == rig.joints
    rig.tick(plugin, [0, 0, 0, 0, 0.15, 0], seq=14)
    rig.joints["neck_pitch_joint"] -= 0.006
    rig.tick(plugin, dt=0.6)
    assert rig.router.messages[-1] == rig.joints
    assert plugin.dispatch("info", {})["last_verdict"] == "hold"
    rig.tick(plugin, [0, 0, 0, 0, -0.2, 0], seq=15)
    assert rig.router.messages[-1]["neck_pitch_joint"] == pytest.approx(rig.joints["neck_pitch_joint"] + 0.0025)
    assert plugin.dispatch("pause", {})["state"] == "paused"
    assert rig.router.owner is None and rig.bridge.configured[-1] == (None, None)


@pytest.mark.parametrize(("observation_age", "verdict", "reason"), [
    (None, "rejected", "obs_stamp_ms"),
    (head_servo.MAX_OBS_AGE_MS + 1, "dropped", "observation"),
])
def test_fresh_command_with_invalid_observation_cannot_move_the_head(rig, observation_age, verdict, reason):
    plugin = rig.make(False)
    assert plugin.dispatch("start", {})["ok"]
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
    assert not plugin.dispatch("start", {})["ok"]
    plugin._interlocks.idle = lambda now: True
    first = plugin.dispatch("start", {})
    assert first["state"] == "running"
    first_session = rig.bridge.configured[-1][1]
    assert not plugin.dispatch("start", {})["ok"] and rig.router.owner == "head_servo"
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
    assert info["hold_status"] == "blocked"
    assert len(rig.router.messages) == 1
    assert rig.router.owner is None


def test_ten_hertz_integrates_elapsed_time_and_zero_axis_stays_anchored(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", {})["ok"]
    for seq in range(1, 4):
        rig.tick(plugin, [0, 0, 0, 0, 0.1, 0.1], seq=seq, dt=0.1, ttl_ms=200)
    assert rig.router.messages[-1]["neck_pitch_joint"] == pytest.approx(0.1425)
    rig.tick(plugin, [0, 0, 0, 0, 0, 0.1], seq=4, dt=0.1, ttl_ms=200)
    rig.joints["neck_pitch_joint"] += 0.02
    rig.tick(plugin, [0, 0, 0, 0, 0, 0.1], seq=5, dt=0.1, ttl_ms=200)
    assert rig.router.messages[-1]["neck_pitch_joint"] == pytest.approx(0.12)


@pytest.mark.parametrize("subscription", ["failed", "bridge_exited", "pending"])
def test_subscription_failure_or_timeout_releases_body_lease(rig, subscription):
    plugin = rig.make(False)
    rig.bridge.subscription = "pending"
    assert plugin.dispatch("start", {})["subscription"] == "pending"
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0.1])
    assert rig.router.messages == []
    rig.bridge.subscription = subscription
    if subscription == "pending":
        rig.clock.mono += head_servo.SUBSCRIPTION_TIMEOUT_S
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    info = plugin.dispatch("info", {})
    assert info["state"] == "paused"
    assert info["subscription"] == ("timeout" if subscription == "pending" else subscription)
    assert rig.router.owner is None and rig.router.messages == []


def test_invalid_gripper_payload_does_not_pause_the_controller(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", {})["ok"]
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
    result = plugin.dispatch("start", {})
    assert result["ok"] is not blocked
    if blocked:
        assert f"{joint_name} fault 31" in result["message"]
    else:
        assert plugin.dispatch("stop", {})["ok"]
    fault.is_active = False
    head_servo._RobotInterlocks._on_faults(interlocks, SimpleNamespace(faults=[fault]))
    assert plugin.dispatch("start", {})["ok"]


def test_live_bridge_exit_sends_hold_and_releases_control(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", {})["ok"]
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0])
    rig.bridge.subscription = "bridge_exited"
    waits = iter((False, True))
    plugin._shutdown.wait = lambda timeout: next(waits)
    plugin._run()
    info = plugin.dispatch("info", {})
    assert info["state"] == "paused" and info["hold_status"] == "sent"
    assert rig.router.messages[-1] == rig.joints
    assert rig.router.owner is None


def test_failed_stop_hold_is_reported_without_retaining_ownership(rig):
    plugin = rig.make(False)
    assert plugin.dispatch("start", {})["ok"]
    rig.tick(plugin, [0, 0, 0, 0, 0.1, 0])
    rig.router.publish = lambda positions: False
    result = plugin.dispatch("stop", {})
    assert not result["ok"] and result["state"] == "idle" and result["hold_status"] == "blocked"
    assert rig.router.owner is None


def test_inbox_keeps_zero_separate_from_motion_and_clears_on_session_change():
    inbox = _HeadServoInbox(mp.get_context("spawn"))
    zero = '{"values":[0,0,0,0,0,0]}'
    inbox.activate(1)
    inbox.put(1, "pre-stop motion")
    inbox.put(1, zero)
    for i in range(16):
        inbox.put(1, str(i))
    assert inbox.pop(1) == (zero.encode(), 2)
    assert inbox.confirm_stop(1, 2)
    assert inbox.pop(1) == (b"15", None)
    inbox.put(1, "pre-stop")
    inbox.put(1, zero)
    packet, order = inbox.pop(1)
    assert packet == zero.encode()
    assert inbox.confirm_stop(1, order)
    assert inbox.pop(1) is None
    inbox.put(1, zero)
    inbox.activate(2)
    inbox.put(1, zero)
    inbox.put(2, "new session")
    assert inbox.pop(1) is None
    assert inbox.pop(2) == (b"new session", None)


@pytest.mark.parametrize("zeros", ["valid", "stale_only", "valid_then_stale", "stale_then_valid"])
def test_zero_has_priority_but_must_pass_the_sink(rig, zeros):
    inbox = _HeadServoInbox(mp.get_context("spawn"))
    configure = rig.bridge.configure_head_servo

    def activate(topic, session):
        inbox.activate(session or 0)
        return configure(topic, session)

    rig.bridge.configure_head_servo = activate
    rig.bridge.pop_head_command = inbox.pop
    rig.bridge.confirm_head_stop = inbox.confirm_stop
    plugin = rig.make(False)
    assert plugin.dispatch("start", {})["ok"]
    session = rig.bridge.configured[-1][1]

    def put(seq, values, age_ms=0):
        inbox.put(session, json.dumps({
            "schema": "motus.control/1", "mode": "twist", "dof": 6,
            "source": "test", "seq": seq, "ttl_ms": 200,
            "stamp_ms": int(rig.clock.wall * 1000) - age_ms,
            "obs_stamp_ms": int(rig.clock.wall * 1000), "values": values,
        }))

    move = [0, 0, 0, 0, 0, 0.1]
    put(1, move)
    rig.tick(plugin)
    if zeros in ("stale_only", "stale_then_valid"):
        put(0, [0] * 6, age_ms=500)
    if zeros != "stale_only":
        put(2, [0] * 6)
    if zeros == "valid_then_stale":
        for _ in range(HEAD_ZERO_QUEUE_DEPTH):
            put(0, [0] * 6, age_ms=500)
    put(3, move)
    rig.tick(plugin)
    if zeros == "stale_only":
        assert len(rig.router.messages) == 2
        assert plugin.dispatch("info", {})["counts"]["holds"] == 0
    else:
        assert rig.router.messages[-1] == rig.joints
        rig.tick(plugin)
    assert rig.router.messages[-1]["neck_yaw_joint"] > rig.joints["neck_yaw_joint"]


def test_duplicate_head_control_keeps_its_lease(monkeypatch):
    router = BodyCommandRouter(None)
    client = SimpleNamespace(
        _q5_body_command_router=router,
        snapshot=lambda: {"joints": {"neck_yaw_joint": 0.0}},
    )
    plugin = head_control.Plugin({}, "test", None, client)
    monkeypatch.setattr(plugin, "_allowed", lambda args, joint_name: {})
    plugin._thread = SimpleNamespace(is_alive=lambda: True)
    assert router.acquire("head_control")

    result = plugin.dispatch("neck_yaw", {"neck_yaw_rad": 0.1})

    assert result["code"] == "MOTION_IN_PROGRESS"
    assert not router.acquire("head_servo")

"""Offline unit tests for Kuavo 5-W 20-DoF ``whole_body_servo``."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import threading
import time

import pytest

DRIVER_ROOT = Path(__file__).resolve().parents[3]
KUAVO_DIR = Path(__file__).resolve().parents[1]
for p in (str(DRIVER_ROOT), str(KUAVO_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from common.control import parse_descriptor
from whole_body_servo import (
    ARM_DOF,
    DEFAULT_ARM_MAX_SPEED_RAD_S,
    DEFAULT_HEAD_MAX_SPEED_RAD_S,
    DEFAULT_TORSO_MAX_SPEED_RAD_S,
    DOF,
    HEAD_DOF,
    TORSO_DOF,
    WholeBodyServo,
    build_descriptor,
)


class _FakeRos1:
    def __init__(self, fail_on_publish=False):
        self.published = []
        self.fail_on_publish = fail_on_publish
        self.connection = (True, 1)

    def publish(self, topic, msg_type, payload):
        if self.fail_on_publish:
            raise ConnectionError("rosbridge is disconnected")
        self.published.append((topic, msg_type, payload))


class _FakeState:
    def __init__(self):
        self.motion_enabled = True
        self.motion_blocked = False
        self.motion_send_uncertain = False
        self.mode = 3

    def require_motion_enabled(self):
        if not self.motion_enabled:
            raise RuntimeError("motion is disabled in config")

    def require_motion(self, modes):
        self.require_motion_enabled()
        if self.motion_blocked:
            raise RuntimeError("control is paused/motion_blocked")
        if modes and self.mode not in modes:
            raise RuntimeError(f"unexpected mode {self.mode}")


class _FakeTracker:
    def __init__(self):
        self.lock = threading.Lock()
        self._active = {}
        self._next_id = 0

    def begin(self, channel, tool, notify=True):
        self._next_id += 1
        aid = self._next_id
        self._active[channel] = (aid, tool)
        return aid, threading.Event()

    def current(self, channel, aid):
        entry = self._active.get(channel)
        return entry is not None and entry[0] == aid

    def finish(self, channel, aid, tool, status, result):
        entry = self._active.get(channel)
        if entry is not None and entry[0] == aid:
            del self._active[channel]


class _FakeSensors:
    def __init__(self, verified=True, has_baseline=True, stale_age_s=0.0):
        self.verified = verified
        self.has_baseline = has_baseline
        self.stale_age_s = stale_age_s
        self._q = [0.0] * DOF

    def joint_bounds(self, group):
        if not self.verified:
            raise RuntimeError("bounds not verified")
        if group == "leg":
            return [(-0.5, 0.8), (-0.5, 0.8), (-0.5, 0.8), (-1.0, 1.0)]
        if group == "arm":
            return [(-2.0, 2.0)] * ARM_DOF
        raise KeyError(group)

    def joint_positions(self):
        if not self.has_baseline:
            raise RuntimeError("stale joint feedback")
        return list(self._q), time.monotonic() - self.stale_age_s, 0

    def runtime_urdf(self):
        return (
            "<robot name='kuavo5w'><link name='base_link'/>"
            "<joint name='zhead_1_joint' type='revolute'><limit lower='-1.57' upper='1.57'/></joint>"
            "<joint name='zhead_2_joint' type='revolute'><limit lower='-0.526' upper='0.526'/></joint>"
            "</robot>"
        )


class _FakeNode:
    def __init__(self):
        if "std_msgs" not in sys.modules or "std_msgs.msg" not in sys.modules:
            import types
            std_msgs = types.ModuleType("std_msgs")
            std_msgs.__path__ = []
            std_msgs_msg = types.ModuleType("std_msgs.msg")

            class _String:
                pass

            std_msgs_msg.String = _String
            std_msgs.msg = std_msgs_msg
            sys.modules["std_msgs"] = std_msgs
            sys.modules["std_msgs.msg"] = std_msgs_msg
        self.subs = []
        self.destroyed = []

    def create_subscription(self, msg_type, topic, cb, qos):
        token = (topic, cb)
        self.subs.append(token)
        return token

    def destroy_subscription(self, sub):
        self.destroyed.append(sub)


class _FakeBundle:
    def __init__(self, verified=True, has_baseline=True, fail_on_publish=False, stale_age_s=0.0):
        self.namespace = "kuavo_test"
        self.ros1 = _FakeRos1(fail_on_publish=fail_on_publish)
        self.sensors = _FakeSensors(verified=verified, has_baseline=has_baseline, stale_age_s=stale_age_s)
        self.state = _FakeState()
        self.tracker = _FakeTracker()
        self._stop_epoch = 0
        self.pause_calls = []

    def start_motion(self, channel, tool, modes, publish, validate=None, request_epoch=None, notify=True):
        self.state.require_motion(modes)
        if channel in self.tracker._active:
            raise RuntimeError(f"{channel} is busy")
        if validate is not None:
            validate()
        aid, cancelled = self.tracker.begin(channel, tool, notify=notify)
        # Mirror device.py:1405-1410: any exception from publish() latches motion_send_uncertain
        try:
            publish()
        except Exception:
            self.state.motion_send_uncertain = True
            self.state.motion_blocked = True
            raise
        return aid, cancelled, self.ros1.connection[1], time.monotonic(), {}

    def pause(self, reason, status="cancelled", expected=None):
        # Mirror device.py:1827 guard: pause is a no-op if lease was already released.
        if expected is not None and not self.tracker.current(*expected):
            return {"state": "idle"}
        self.pause_calls.append((reason, status, expected))
        self.state.motion_blocked = True
        self.tracker._active.clear()
        return {"state": "paused"}


class _FakeMsg:
    def __init__(self, payload: dict):
        import json
        self.data = json.dumps(payload)


def _feed_and_wait(servo: WholeBodyServo, payload: dict, *, want_applied: int = 1, timeout_s: float = 1.0):
    servo._on_ros_msg(_FakeMsg(payload))
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        info = servo.dispatch("info")
        if info["applied_count"] >= want_applied or info["paused"]:
            return info
        time.sleep(0.01)
    return servo.dispatch("info")


def _make_cmd(vals, seq=1):
    now_ms = int(time.time() * 1000)
    return {
        "schema": "motus.control/1",
        "seq": seq,
        "stamp_ms": now_ms,
        "obs_stamp_ms": now_ms,
        "ttl_ms": 200,
        "source": "mcp__actucore__spatial_action_sequence",
        "priority": 50,
        "mode": "joint_position",
        "dof": DOF,
        "values": vals,
    }


def test_descriptor_parses_strictly_with_groups_base_axes_and_exact_velocity():
    leg_b = [(-0.5, 0.8)] * TORSO_DOF
    arm_b = [(-2.0, 2.0)] * ARM_DOF
    head_b = [(-0.4, 0.4), (-0.3, 0.3)]
    raw = build_descriptor(leg_b, arm_b, head_b, urdf_topic="/kuavo_test/robot_description")
    desc = parse_descriptor(raw)
    assert desc.dof == 20
    assert desc.mode == "joint_position"
    assert len(desc.groups) == 4
    assert [g.name for g in desc.groups] == ["torso", "left_arm", "right_arm", "head"]
    assert raw["urdf_topic"] == "/kuavo_test/robot_description"
    assert raw["base_axes"] == {"forward": "+x", "left": "+y", "up": "+z"}
    # Declared max_velocity must match configured speed cap (head yaw 0.45 / pitch 0.35 matching head_servo)
    assert raw["limits"]["max_velocity"][0] == pytest.approx(DEFAULT_TORSO_MAX_SPEED_RAD_S)
    assert raw["limits"]["max_velocity"][TORSO_DOF] == pytest.approx(DEFAULT_ARM_MAX_SPEED_RAD_S)
    assert raw["limits"]["max_velocity"][TORSO_DOF + ARM_DOF] == pytest.approx(DEFAULT_HEAD_MAX_SPEED_RAD_S)
    assert raw["limits"]["max_velocity"][TORSO_DOF + ARM_DOF + 1] == pytest.approx(0.35)
    # Unverified head_bounds must raise instead of silently substituting soft defaults
    with pytest.raises(ValueError):
        build_descriptor(leg_b, arm_b)
    with pytest.raises(ValueError):
        build_descriptor(leg_b, arm_b, head_b, expected_hz=0)
    with pytest.raises(ValueError):
        build_descriptor(leg_b, arm_b, head_b, expected_hz=200.0)
    with pytest.raises(ValueError):
        build_descriptor(leg_b, arm_b, head_b, head_max_speed_rad_s=8.0)
    with pytest.raises(ValueError):
        build_descriptor(leg_b, arm_b, head_b, torso_max_speed_rad_s=5.0)
    with pytest.raises(ValueError):
        build_descriptor(leg_b, arm_b, head_b, arm_max_speed_rad_s=5.0)
    with pytest.raises(ValueError):
        WholeBodyServo(_FakeBundle(), node=None, config={"head_max_speed_rad_s": 8.0})
    with pytest.raises(ValueError):
        WholeBodyServo(_FakeBundle(), node=None, config={"torso_max_speed_rad_s": 5.0})
    with pytest.raises(ValueError):
        WholeBodyServo(_FakeBundle(), node=None, config={"arm_max_speed_rad_s": 5.0})
    # parse_descriptor validates optional spatial metadata fields fail-closed
    bad_urdf = dict(raw, urdf_topic="relative/urdf")
    with pytest.raises(Exception):
        parse_descriptor(bad_urdf)
    bad_floor = dict(raw, floor_z_m="ground")
    with pytest.raises(Exception):
        parse_descriptor(bad_floor)
    bad_pairs = dict(raw, disabled_collision_pairs=["not_a_pair"])
    with pytest.raises(Exception):
        parse_descriptor(bad_pairs)


def test_stop_concurrent_with_start_and_channels_busy_does_not_pause_bundle():
    # 1. stop() landing mid-_start_serialized() leaves card stopped and destroys the created subscription
    bundle = _FakeBundle(verified=True)
    node = _FakeNode()
    servo = WholeBodyServo(bundle, node=node)
    orig_ensure = servo._urdf_pub.ensure_published

    def _stop_during_start(n):
        servo.dispatch("stop")
        return orig_ensure(n)

    servo._urdf_pub.ensure_published = _stop_during_start
    try:
        res = servo.dispatch("start", {"input_topic": "/a/cmd"})
        assert res["state"] == "idle"
        assert servo.dispatch("info")["running"] is False
        assert len(node.destroyed) == len(node.subs) == 1
    finally:
        servo.close()

    # 2. Transient "channels busy" before any lease is committed drops the frame without pausing
    #    the card or the bundle, and recovers automatically once the channel is released.
    bundle2 = _FakeBundle(verified=True)
    servo2 = WholeBodyServo(bundle2, node=_FakeNode())
    try:
        assert servo2.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        # Another card grabs 'arms' before first command arrives
        bundle2.tracker._active["arms"] = (77, "arm")
        servo2._on_ros_msg(_FakeMsg(_make_cmd([0.002] * DOF, seq=1)))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            lo = servo2.dispatch("info").get("last_outcome") or {}
            if lo.get("verdict") == "dropped" and "channels busy" in (lo.get("reason") or ""):
                break
            time.sleep(0.01)
        info = servo2.dispatch("info")
        assert info["paused"] is False
        assert info["last_outcome"]["verdict"] == "dropped"
        assert "channels busy" in (info["last_outcome"]["reason"] or "")
        assert bundle2.pause_calls == []
        # Once 'arms' is released, the next command succeeds without requiring resume()
        bundle2.tracker._active.pop("arms", None)
        info_ok = _feed_and_wait(servo2, _make_cmd([0.002] * DOF, seq=2), want_applied=1, timeout_s=1.0)
        assert info_ok["applied_count"] >= 1
    finally:
        servo2.close()


def test_tool_schema_declares_group_resources_hooks_and_dangerous():
    servo = WholeBodyServo(_FakeBundle(), node=None)
    schema = servo.tool()["inputSchema"]
    assert schema["x-resource"] == ["lower_body", "arm_l", "arm_r", "head"]
    assert schema["x-is-dangerous"] is True
    assert schema["x-hooks"]["on_interrupt_motion"] == {"action": "pause"}
    assert schema["x-hooks"]["on_interrupt_all"] == {"action": "pause"}
    action_params = schema["x-action-params"]
    assert set(action_params.keys()) == {"pause", "resume"}
    for act in ("pause", "resume"):
        assert action_params[act].get("description")
    assert set(schema["properties"]["action"]["enum"]) == {"start", "stop", "info", "pause", "resume"}


def test_info_omits_fabricated_limits_when_unverified():
    bundle = _FakeBundle(verified=False)
    servo = WholeBodyServo(bundle, node=None)
    info = servo.dispatch("info")
    assert info["limits_verified"] is False
    assert "control_interface" not in info
    res = servo.dispatch("start", {"input_topic": "/actucore/spatial_action_sequence/cmd"})
    assert res["state"] == "error"


def test_start_refuses_without_fresh_measured_baseline():
    bundle = _FakeBundle(verified=True, has_baseline=False)
    servo = WholeBodyServo(bundle, node=None)
    res = servo.dispatch("start", {"input_topic": "/actucore/spatial_action_sequence/cmd"})
    assert res["state"] == "error"
    assert "baseline" in res["error"]

    stale_bundle = _FakeBundle(verified=True, has_baseline=True, stale_age_s=2.0)
    stale_servo = WholeBodyServo(stale_bundle, node=None)
    res2 = stale_servo.dispatch("start", {"input_topic": "/actucore/spatial_action_sequence/cmd"})
    assert res2["state"] == "error"
    assert "baseline" in res2["error"]


def test_start_rejects_flying_wires_and_second_start_on_different_topic(monkeypatch):
    if "std_msgs.msg" not in sys.modules:
        import types
        std_msgs = types.ModuleType("std_msgs")
        std_msgs_msg = types.ModuleType("std_msgs.msg")

        class _String:
            pass

        std_msgs_msg.String = _String
        std_msgs.msg = std_msgs_msg
        monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
        monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs_msg)
    bundle = _FakeBundle(verified=True)
    node = _FakeNode()
    servo = WholeBodyServo(bundle, node=node)
    try:
        assert servo.dispatch("start", {})["state"] == "error"
        assert servo.dispatch("start", {"input_topic": "relative/topic"})["state"] == "error"
        st1 = servo.dispatch("start", {"input_topic": "/a/cmd"})
        assert st1["state"] == "ready"
        assert st1["stream_state"] == "running"
        st2 = servo.dispatch("start", {"input_topic": "/b/cmd"})
        assert st2["state"] == "error"
        assert "stop before changing" in st2["error"]
        assert len(node.subs) == 1
    finally:
        servo.close()


def test_resume_refuses_when_motion_blocked_or_disabled():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        servo.mark_paused()
        # Even when chassis is idle/control_enabled=False (motion_blocked=True), resume
        # re-arms the servo (matching head_servo) so start_motion() can auto-enable /enable_control.
        bundle.state.motion_blocked = True
        res = servo.dispatch("resume")
        assert res["state"] == "running"
        servo.mark_paused()
        bundle.state.motion_blocked = False
        bundle.state.motion_enabled = False
        res2 = servo.dispatch("resume")
        assert res2["state"] == "error"
    finally:
        servo.close()


def test_atomic_dispatch_splits_leg_arm_head_and_acquires_tracker_leases():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        st = servo.dispatch("start", {"input_topic": "/actucore/spatial_action_sequence/cmd"})
        assert st["state"] == "ready"
        vals = [0.005] * TORSO_DOF + [0.01] * ARM_DOF + [0.004] * HEAD_DOF
        info = _feed_and_wait(servo, _make_cmd(vals), want_applied=1)
        assert info["applied_count"] >= 1
        assert info["last_outcome"]["verdict"] == "applied"
        assert set(bundle.tracker._active.keys()) == {"arms", "lower_body", "head"}
        assert len(bundle.ros1.published) >= 6
        # Last 3 frames are the applied command (preceded by the lease-acquisition hold frame)
        t0, _, p0 = bundle.ros1.published[-3]
        t1, _, p1 = bundle.ros1.published[-2]
        t2, _, p2 = bundle.ros1.published[-1]
        assert t0 == "/lb_leg_traj" and len(p0["position"]) == TORSO_DOF
        assert t1 == "/kuavo_arm_traj" and len(p1["position"]) == ARM_DOF
        assert t2 == "/robot_head_motion_data" and len(p2["joint_data"]) == HEAD_DOF
        assert abs(p0["position"][0] - math.degrees(0.005)) < 1e-4
        assert abs(p1["position"][0] - math.degrees(0.01)) < 1e-4
        assert abs(p2["joint_data"][0] - math.degrees(0.004)) < 1e-4
    finally:
        servo.close()


def test_publish_error_pauses_bundle_while_lease_is_current():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        # First command succeeds and acquires leases
        info = _feed_and_wait(servo, _make_cmd([0.001] * DOF, seq=1), want_applied=1)
        assert info["applied_count"] >= 1
        assert "arms" in bundle.tracker._active
        # Now disconnect rosbridge on next command: bundle.pause(expected=...) must fire BEFORE release
        bundle.ros1.fail_on_publish = True
        servo._on_ros_msg(_FakeMsg(_make_cmd([0.002] * DOF, seq=2)))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            info = servo.dispatch("info")
            if info["paused"]:
                break
            time.sleep(0.02)
        info = servo.dispatch("info")
        assert info["paused"] is True
        assert info["running"] is False
        assert "disconnected" in info.get("error", "")
        assert bundle.state.motion_blocked is True
        assert len(bundle.pause_calls) == 1
        assert bundle.pause_calls[0][0] == "whole_body_servo_failure"
        assert bundle.tracker._active == {}
    finally:
        servo.close()


def test_preempt_and_pause_hold_measured_pose_and_surface_hold_failure():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        servo.dispatch("start", {"input_topic": "/actucore/spatial_action_sequence/cmd"})
        _feed_and_wait(servo, _make_cmd([0.002] * DOF, seq=1), want_applied=1)
        bundle.ros1.published.clear()
        servo.preempt()
        info = servo.dispatch("info")
        assert info["paused"] is True
        assert bundle.tracker._active == {}
        assert len(bundle.ros1.published) == 3

        # Resume, acquire leases, then fail hold during stop -> must mark motion_send_uncertain & return error
        assert servo.dispatch("resume")["state"] == "running"
        _feed_and_wait(servo, _make_cmd([0.003] * DOF, seq=2), want_applied=2)
        bundle.ros1.fail_on_publish = True
        res = servo.dispatch("stop")
        assert res["state"] == "error"
        assert res["motion_send_uncertain"] is True
        assert bundle.state.motion_send_uncertain is True
        assert bundle.state.motion_blocked is True
    finally:
        servo.close()


def test_watchdog_hold_failure_pauses_bundle_and_marks_uncertain():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        info = _feed_and_wait(servo, _make_cmd([0.002] * DOF, seq=1), want_applied=1)
        assert info["applied_count"] >= 1
        assert "arms" in bundle.tracker._active
        # Disconnect rosbridge and let watchdog/TTL expire with no further commands
        bundle.ros1.fail_on_publish = True
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline:
            info = servo.dispatch("info")
            if info["paused"]:
                break
            time.sleep(0.02)
        info = servo.dispatch("info")
        assert info["paused"] is True
        assert bundle.state.motion_send_uncertain is True
        assert bundle.state.motion_blocked is True
        assert len(bundle.pause_calls) == 1
        assert bundle.tracker._active == {}
    finally:
        servo.close()


def test_preempt_fences_in_flight_publish_via_session():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        _feed_and_wait(servo, _make_cmd([0.002] * DOF, seq=1), want_applied=1)
        with servo._lock:
            stale_session = servo._session
        servo.preempt()
        bundle.ros1.published.clear()
        with pytest.raises(InterruptedError):
            servo._publish_atomic([0.005] * DOF, expected_session=stale_session)
        assert bundle.ros1.published == []
    finally:
        servo.close()


def test_preempt_during_blocking_start_motion_leaves_no_stale_lease():
    entered = threading.Event()
    release = threading.Event()
    bundle = _FakeBundle(verified=True)
    orig_start = bundle.start_motion

    def _blocking_start(channel, tool, modes, publish, validate=None, request_epoch=None, notify=True):
        entered.set()
        release.wait(timeout=2.0)
        return orig_start(channel, tool, modes, publish, validate=validate, request_epoch=request_epoch, notify=notify)

    bundle.start_motion = _blocking_start
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        servo._on_ros_msg(_FakeMsg(_make_cmd([0.002] * DOF, seq=1)))
        assert entered.wait(timeout=1.0)
        servo.preempt()
        release.set()
        time.sleep(0.15)
        assert bundle.tracker._active == {}
        assert bundle.ros1.published == []
    finally:
        release.set()
        servo.close()


def test_head_bounds_match_mechanical_stops():
    from pathlib import Path
    import xml.etree.ElementTree as ET
    from whole_body_servo import (
        HEAD_BASELINE_BOUNDS_RAD,
        HEAD_BOUNDS_RAD,
        _check_baseline_in_bounds,
        _parse_urdf_head_bounds,
        build_descriptor,
    )

    # Yaw & pitch command bounds match head_servo.DEFAULT_* (+/-28 deg yaw, +/-22 deg pitch),
    # while rest-pose admission widens only pitch to HEAD_BASELINE_BOUNDS_RAD (+/-25 deg) so a
    # sagged +24.8 deg rest pose is admitted without weakening command limits.
    assert abs(math.degrees(HEAD_BOUNDS_RAD[0][1]) - 28.0) < 1e-6
    assert abs(math.degrees(HEAD_BOUNDS_RAD[1][1]) - 22.0) < 1e-6
    assert abs(math.degrees(HEAD_BASELINE_BOUNDS_RAD[1][1]) - 25.0) < 1e-6

    desc_soft = build_descriptor(
        leg_bounds=[(-1.0, 1.0)] * 4,
        arm_bounds=[(-1.0, 1.0)] * 14,
        head_bounds=list(HEAD_BOUNDS_RAD),
    )
    q_sagged = [0.0] * 19 + [math.radians(24.8)]
    assert _check_baseline_in_bounds(q_sagged, desc_soft) is None
    q_past_stop = [0.0] * 19 + [math.radians(26.0)]
    assert _check_baseline_in_bounds(q_past_stop, desc_soft) is not None

    # URDF narrower than +/-28/+/-25 narrows the intersection
    narrow_urdf = (
        '<robot name="narrow">'
        '<joint name="zhead_1_joint" type="revolute"><limit lower="-0.2" upper="0.2"/></joint>'
        '<joint name="zhead_2_joint" type="revolute"><limit lower="-0.15" upper="0.15"/></joint>'
        '</robot>'
    )
    narrow = _parse_urdf_head_bounds(narrow_urdf)
    assert narrow == [(-0.2, 0.2), (-0.15, 0.15)]

    # Empty intersection (lo >= hi) returns None -> start fails closed
    disjoint_urdf = (
        '<robot name="disjoint">'
        '<joint name="zhead_1_joint" type="revolute"><limit lower="1.0" upper="2.0"/></joint>'
        '<joint name="zhead_2_joint" type="revolute"><limit lower="-0.1" upper="0.1"/></joint>'
        '</robot>'
    )
    assert _parse_urdf_head_bounds(disjoint_urdf) is None

    # Pin committed kuavo5w_model.urdf facts: disabled_collision_pairs, wire joint order,
    # floor_z_m derivation (4 wheels at z=0.13035 m), absent support_radius_m, and Group.cost_tier.
    urdf_path = Path(__file__).resolve().parents[1] / "resource" / "kuavo5w_model.urdf"
    if urdf_path.exists():
        root = ET.parse(urdf_path).getroot()
        urdf_links = {el.attrib.get("name") for el in root.findall("link")}
        urdf_joints = {el.attrib.get("name"): el for el in root.findall("joint")}
        desc = build_descriptor(dry_run=True)
        for a, b in desc["disabled_collision_pairs"]:
            assert a in urdf_links and b in urdf_links, (a, b)
        assert desc["floor_z_m"] == 0.0
        assert "support_radius_m" not in desc
        for wj in ("wheel_left_front_joint", "wheel_right_front_joint", "wheel_left_behind_joint", "wheel_right_behind_joint"):
            xyz = [float(x) for x in urdf_joints[wj].find("origin").attrib["xyz"].split()]
            assert xyz[2] == pytest.approx(0.13035, abs=1e-5)
        # Wire order: torso[0:4], left arm zarm_l1..l7[4:11], right arm zarm_r1..r7[11:18], head[18:20]
        assert list(desc["joint_names"][:4]) == ["knee_joint", "leg_joint", "waist_pitch_joint", "waist_yaw_joint"]
        assert list(desc["joint_names"][4:11]) == [f"zarm_l{i}_joint" for i in range(1, 8)]
        assert list(desc["joint_names"][11:18]) == [f"zarm_r{i}_joint" for i in range(1, 8)]
        assert list(desc["joint_names"][18:20]) == ["zhead_1_joint", "zhead_2_joint"]
        for jn in desc["joint_names"]:
            assert jn in urdf_joints, jn
        from common.control.descriptor import parse_descriptor
        parsed = parse_descriptor(desc)
        assert parsed.groups[0].name == "torso" and parsed.raw["groups"][0]["cost_tier"] == 1
        assert all(g.get("cost_tier", 0) == 0 for g in parsed.raw["groups"][1:])


def test_measured_q20_and_missing_node_fail_closed_and_soft_bounds_never_widen():
    bundle = _FakeBundle(verified=True)
    # 1. Missing capture timestamp (None) must fail closed
    bundle.sensors.joint_positions = lambda: ([0.0] * DOF, None, None)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo._measured_q20() is None
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "error"
    finally:
        servo.close()

    # 2. Missing ROS 2 node must fail closed on live start
    servo_no_node = WholeBodyServo(_FakeBundle(verified=True), node=None)
    try:
        res_nn = servo_no_node.dispatch("start", {"input_topic": "/a/cmd"})
        assert res_nn["state"] == "error"
        assert "ROS 2 node" in res_nn["error"]
    finally:
        servo_no_node.close()

    # 3. When head rests at +24.8 deg pitch (inside +/-25 deg baseline admission), info() and sink
    #    keep +/-22 deg soft command bounds without widening and slew smoothly inward from +24.8 deg.
    q_rest = [0.0] * DOF
    q_rest[TORSO_DOF + ARM_DOF + 1] = math.radians(24.8)
    bundle2 = _FakeBundle(verified=True)
    bundle2.sensors.joint_positions = lambda: (q_rest, time.monotonic(), None)
    servo2 = WholeBodyServo(bundle2, node=_FakeNode())
    try:
        assert servo2.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        info = servo2.dispatch("info")
        assert info["hold_frame_policy"] == "unclamped_measured_pose"
        ci = info["control_interface"]
        assert abs(math.degrees(ci["limits"]["upper"][TORSO_DOF + ARM_DOF + 1]) - 22.0) < 1e-6
        assert ci["limits"]["upper"][TORSO_DOF + ARM_DOF + 1] == pytest.approx(servo2._sink.descriptor.upper[TORSO_DOF + ARM_DOF + 1])
        assert "support_radius_m" not in ci
        # Feeding a command at +24.0 deg pitch is REJECTED (exceeds +/-22 deg soft command bound);
        # feeding a command at +22.0 deg from +24.8 deg resting pose is APPLIED and slewed smoothly.
        q_over = list(q_rest)
        q_over[TORSO_DOF + ARM_DOF + 1] = math.radians(24.0)
        cmd_over = _make_cmd(q_over, seq=1)
        servo2._on_ros_msg(_FakeMsg(cmd_over))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            lo_out = servo2.dispatch("info").get("last_outcome")
            if lo_out is not None:
                break
            time.sleep(0.01)
        assert servo2.dispatch("info")["last_outcome"]["verdict"] == "rejected"
        q_in_band = list(q_rest)
        q_in_band[TORSO_DOF + ARM_DOF + 1] = math.radians(20.0)
        bundle2.ros1.published.clear()
        info_ok = _feed_and_wait(servo2, _make_cmd(q_in_band, seq=2), want_applied=1)
        assert info_ok["applied_count"] >= 1
        # First published head frame must stay within max_delta_per_step of the +22.0 deg soft rebase
        # and move smoothly inward toward 20.0 deg.
        head_first = [msg for topic, _, msg in bundle2.ros1.published if topic == "/robot_head_motion_data"]
        assert len(head_first) >= 1
        max_step_deg = math.degrees(servo2._sink.descriptor.max_delta_per_step[TORSO_DOF + ARM_DOF + 1])
        assert abs(head_first[0]["joint_data"][1] - 22.0) <= max_step_deg + 1e-4
        assert head_first[0]["joint_data"][1] < 22.0  # moving inward toward 20.0 deg
        # Hold publishes measured pose (+24.8 deg pitch, within +/-25 deg mechanical stop) and rebases
        # ControlSink to the pulled-in soft bound (+22.0 deg) so subsequent inward commands never deadlock.
        bundle2.ros1.published.clear()
        hold_err = servo2._hold()
        assert hold_err is None
        head_holds = [msg for topic, _, msg in bundle2.ros1.published if topic == "/robot_head_motion_data"]
        assert len(head_holds) == 1
        assert head_holds[0]["joint_data"][1] == pytest.approx(24.8, abs=1e-4)
        assert math.degrees(servo2._sink._last_values[TORSO_DOF + ARM_DOF + 1]) == pytest.approx(22.0, abs=1e-4)
        # If a joint sagged past the +/-25.0 deg mechanical stop (+26.5 deg), _hold() clamps the published
        # hold to the mechanical stop (+25.0 deg) and rebases ControlSink to +22.0 deg soft bound.
        q_sag = list(q_rest)
        q_sag[TORSO_DOF + ARM_DOF + 1] = math.radians(26.5)
        bundle2.sensors.joint_positions = lambda: (q_sag, time.monotonic(), None)
        bundle2.ros1.published.clear()
        assert servo2._hold() is None
        head_raw = [msg for topic, _, msg in bundle2.ros1.published if topic == "/robot_head_motion_data"]
        assert len(head_raw) == 1
        assert head_raw[0]["joint_data"][1] == pytest.approx(25.0, abs=1e-4)
        assert math.degrees(servo2._sink._last_values[TORSO_DOF + ARM_DOF + 1]) == pytest.approx(22.0, abs=1e-4)
    finally:
        servo2.close()


def test_partial_lease_transient_conflict_drops_without_pausing():
    bundle = _FakeBundle(verified=True)
    orig_start = bundle.start_motion

    def _race_head_busy(channel, tool, modes, publish, validate=None, request_epoch=None, notify=True):
        res = orig_start(channel, tool, modes, publish, validate=validate, request_epoch=request_epoch, notify=notify)
        # Simulate another card grabbing 'head' right after secondary 'lower_body' lease acquired
        bundle.tracker._active["head"] = (999, "head")
        return res

    bundle.start_motion = _race_head_busy
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        servo._on_ros_msg(_FakeMsg(_make_cmd([0.002] * DOF, seq=1)))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            lo = servo.dispatch("info").get("last_outcome") or {}
            if lo.get("verdict") == "dropped":
                break
            time.sleep(0.01)
        info = servo.dispatch("info")
        assert info["paused"] is False
        assert info["last_outcome"]["verdict"] == "dropped"
        # Secondary 'head' busy BEFORE primary 'arms' published: zero frames published,
        # no whole_body_servo lease leaked, and bundle stays unpaused (transient contention).
        assert bundle.ros1.published == []
        assert all(owner != "whole_body_servo" for _, owner in bundle.tracker._active.values())
        assert "arms" not in bundle.tracker._active
    finally:
        servo.close()


def test_primary_nontransient_failure_after_secondaries_pauses_with_error():
    """Own secondary leases must NOT disguise a non-transient primary error as transient."""
    bundle = _FakeBundle(verified=True)
    orig_start = bundle.start_motion

    def _fail_primary_uncertain(channel, tool, modes, publish, validate=None, request_epoch=None, notify=True):
        if channel == "arms":
            raise RuntimeError("motion_send_uncertain: arm delivery unresolved")
        return orig_start(channel, tool, modes, publish, validate=validate, request_epoch=request_epoch, notify=notify)

    bundle.start_motion = _fail_primary_uncertain
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        servo._on_ros_msg(_FakeMsg(_make_cmd([0.002] * DOF, seq=1)))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            if servo.dispatch("info")["paused"]:
                break
            time.sleep(0.01)
        info = servo.dispatch("info")
        assert info["paused"] is True
        assert "motion_send_uncertain" in (info.get("error") or "")
        assert bundle.ros1.published == []
        assert bundle.tracker._active == {}
    finally:
        servo.close()


def test_initial_publish_uncertain_motion_send_pauses_bundle_and_clears_primary_lease():
    """_UncertainMotionSend leaves primary 'arms' active; must pause bundle & clear all leases."""
    class _FakeUncertainMotionSend(RuntimeError):
        def __init__(self, channel, action_id, msg):
            super().__init__(msg)
            self.channel = channel
            self.action_id = action_id

    bundle = _FakeBundle(verified=True)
    orig_start = bundle.start_motion
    pause_calls = []

    def _record_pause(reason, status="paused", expected=None):
        # Primary 'arms' lease must still be active when bundle.pause(expected=...) is called.
        assert expected is not None
        ch, aid = expected
        assert bundle.tracker.current(ch, aid) is True
        pause_calls.append((reason, status, expected))
        bundle.tracker._active.pop(ch, None)
        return {"state": "paused"}

    def _fail_with_uncertain_send(channel, tool, modes, publish, validate=None, request_epoch=None, notify=True):
        if channel == "arms":
            aid, _ = bundle.tracker.begin(channel, tool, notify=notify)
            raise _FakeUncertainMotionSend(channel, aid, "ros1 bridge dropped mid-initial-publish")
        return orig_start(channel, tool, modes, publish, validate=validate, request_epoch=request_epoch, notify=notify)

    bundle.pause = _record_pause
    bundle.start_motion = _fail_with_uncertain_send
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        servo._on_ros_msg(_FakeMsg(_make_cmd([0.002] * DOF, seq=1)))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            if servo.dispatch("info")["paused"]:
                break
            time.sleep(0.01)
        info = servo.dispatch("info")
        assert info["paused"] is True
        assert "ros1 bridge dropped" in (info.get("error") or "")
        assert len(pause_calls) == 1
        assert pause_calls[0][1] == "error"
        assert pause_calls[0][2][0] == "arms"
        assert bundle.tracker._active == {}
    finally:
        servo.close()


def test_start_and_resume_refuse_out_of_bounds_baseline_and_idle_mark_paused_stays_idle():
    # 1. Idle card after bundle.pause() -> mark_paused() must stay state="idle", paused=False
    bundle = _FakeBundle(verified=True)
    bundle.control_ownership = lambda: {"arms": None, "lower_body": None, "head": None}
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        servo.mark_paused()
        info = servo.dispatch("info")
        assert info["state"] == "idle"
        assert info["paused"] is False
        assert info["control_ownership"] == {"arms": None, "lower_body": None, "head": None}

        # 2. Out-of-bounds measured baseline (+26.0 deg > +25.0 deg head pitch) must fail closed on start
        q_oob = [0.0] * DOF
        q_oob[TORSO_DOF + ARM_DOF + 1] = math.radians(26.0)
        bundle.sensors.joint_positions = lambda: (q_oob, time.monotonic(), None)
        res = servo.dispatch("start", {"input_topic": "/a/cmd"})
        assert res["state"] == "error"
        assert "outside verified bounds" in res["error"]

        # 3. Valid baseline starts cleanly, then out-of-bounds baseline fails closed on resume
        q_ok = [0.0] * DOF
        bundle.sensors.joint_positions = lambda: (q_ok, time.monotonic(), None)
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        assert servo.dispatch("pause")["state"] == "paused"
        bundle.sensors.joint_positions = lambda: (q_oob, time.monotonic(), None)
        res_resume = servo.dispatch("resume")
        assert res_resume["state"] == "error"
        assert "outside verified bounds" in res_resume["error"]
    finally:
        servo.close()


def test_preempt_between_primary_and_secondary_lease_leaves_no_stale_lease():
    bundle = _FakeBundle(verified=True)
    orig_begin = bundle.tracker.begin
    servo_holder: list[WholeBodyServo] = []

    def _begin_with_preempt(channel, tool, notify=True):
        res = orig_begin(channel, tool, notify=notify)
        # Simulate preempt() landing right after secondary 'lower_body' begin, before _leases.update()
        if channel == "lower_body" and servo_holder:
            servo_holder[0].preempt()
        return res

    bundle.tracker.begin = _begin_with_preempt
    servo = WholeBodyServo(bundle, node=_FakeNode())
    servo_holder.append(servo)
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        info = _feed_and_wait(servo, _make_cmd([0.002] * DOF, seq=1), want_applied=1, timeout_s=1.0)
        assert info["paused"] is True
        assert bundle.tracker._active == {}
        assert servo._leases == {}
    finally:
        servo.close()


def test_tick_outcome_recorded_and_hold_count_separated_from_applied_count():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        info1 = _feed_and_wait(servo, _make_cmd([0.002] * DOF, seq=1), want_applied=1, timeout_s=1.0)
        assert info1["applied_count"] == 1
        initial_holds = info1["hold_count"]
        assert initial_holds == 1  # measured-pose hold frame published on lease acquisition
        # Wait past WATCHDOG_MS (200 ms) so sink.tick() fires watchdog hold
        time.sleep(0.35)
        info2 = servo.dispatch("info")
        assert info2["applied_count"] == 1
        assert info2["hold_count"] > initial_holds
        assert info2["holding"] is True
        assert info2["paused"] is False
        assert info2.get("error") is None
        assert bundle.pause_calls == []
        assert info2["last_outcome"]["verdict"] in ("dropped", "clamped", "aborted")
        assert info2["last_outcome"]["reason"]
    finally:
        servo.close()


def test_preempt_between_validate_and_publish_does_not_latch_uncertain_and_stale_hold_does_not_latch():
    # 1. Preempt landing between validate() and publish() inside start_motion must NOT latch motion_send_uncertain
    bundle = _FakeBundle(verified=True)
    orig_start = bundle.start_motion
    servo_ref: list[WholeBodyServo] = []

    def _start_with_mid_preempt(channel, tool, modes, publish, validate=None, request_epoch=None, notify=True):
        def _wrapped_publish():
            if channel == "arms" and servo_ref:
                servo_ref[0].preempt()
            return publish()
        return orig_start(channel, tool, modes, _wrapped_publish, validate=validate, request_epoch=request_epoch, notify=notify)

    bundle.start_motion = _start_with_mid_preempt
    servo = WholeBodyServo(bundle, node=_FakeNode())
    servo_ref.append(servo)
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        info = _feed_and_wait(servo, _make_cmd([0.002] * DOF, seq=1), want_applied=1, timeout_s=1.0)
        assert info["paused"] is True
        assert bundle.ros1.published == []
        assert bundle.state.motion_send_uncertain is False
    finally:
        servo.close()

    # 2. Watchdog hold with missing feedback pauses/errors cleanly WITHOUT latching motion_send_uncertain
    bundle2 = _FakeBundle(verified=True)
    servo2 = WholeBodyServo(bundle2, node=_FakeNode())
    try:
        assert servo2.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        _feed_and_wait(servo2, _make_cmd([0.002] * DOF, seq=1), want_applied=1, timeout_s=1.0)
        bundle2.sensors.has_baseline = False
        time.sleep(0.35)
        assert servo2.dispatch("info")["paused"] is True
        assert bundle2.state.motion_send_uncertain is False
    finally:
        servo2.close()


def test_resume_fails_closed_when_bounds_unverified():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        assert servo.dispatch("pause")["state"] == "paused"
        # Simulate runtime URDF / bounds becoming unverified while paused
        bundle.sensors.verified = False
        servo._bounds_cache = (0.0, None, None, None)
        res = servo.dispatch("resume")
        assert res["state"] == "error"
        assert "bounds" in res["error"]
        assert servo.dispatch("info")["paused"] is True
    finally:
        servo.close()


def test_worker_failure_hold_fenced_against_concurrent_preempt():
    """If preempt() runs before the worker's failure _hold() publishes, the stale hold is dropped."""
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        _feed_and_wait(servo, _make_cmd([0.002] * DOF, seq=1), want_applied=1, timeout_s=1.0)
        with servo._lock:
            release_session = servo._session + 1
            servo._paused = True
            servo._session = release_session
        # Another card's preempt/resume advances _session past release_session before worker's _hold runs
        with servo._lock:
            servo._session += 1
        bundle.ros1.published.clear()
        with pytest.raises(InterruptedError):
            servo._hold(expected_session=release_session, allow_paused=True)
        assert bundle.ros1.published == []

        # Also verify _pause() racing mark_paused() (which advances _session and clears leases)
        # skips the stale final hold and publishes zero frames after release.
        orig_hold = servo._hold

        def _hold_after_mark_paused(*args, **kwargs):
            servo.mark_paused()
            return orig_hold(*args, **kwargs)

        servo._paused = False
        servo._leases = {"arms": 1, "lower_body": 2, "head": 3}
        servo._hold = _hold_after_mark_paused
        bundle.ros1.published.clear()
        res = servo._pause()
        assert res["state"] == "paused"
        assert bundle.ros1.published == []
    finally:
        servo.close()


def test_leg_traj_streaming_publishes_in_lockstep_without_throttle():
    """Steady-state streaming publishes /lb_leg_traj in 50 Hz lockstep with velocity=[] matching leg card; unchanged leg frames are skipped."""
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=_FakeNode())
    try:
        assert servo.dispatch("start", {"input_topic": "/a/cmd"})["state"] == "ready"
        bundle.ros1.published.clear()
        # First streaming frame (force_all on new session) publishes all 3 topics with empty velocity
        servo._publish_atomic([0.0] * DOF, count_as_applied=True)
        leg_msgs = [m for t, _, m in bundle.ros1.published if t == "/lb_leg_traj"]
        assert len(leg_msgs) == 1 and leg_msgs[0]["velocity"] == []
        # Second streaming frame immediately after with leg + arm delta publishes BOTH in lockstep (no throttle)
        q2 = [0.0] * DOF
        q2[0] = 0.005
        q2[TORSO_DOF] = 0.01
        servo._publish_atomic(q2, count_as_applied=True)
        leg_msgs = [m for t, _, m in bundle.ros1.published if t == "/lb_leg_traj"]
        assert len(leg_msgs) == 2 and leg_msgs[1]["velocity"] == []
        assert sum(1 for t, _, _ in bundle.ros1.published if t == "/kuavo_arm_traj") == 2
        # Arm-only frame (leg unchanged within 1e-4 deg) skips /lb_leg_traj
        q3 = list(q2)
        q3[TORSO_DOF] = 0.02
        servo._publish_atomic(q3, count_as_applied=True)
        assert sum(1 for t, _, _ in bundle.ros1.published if t == "/lb_leg_traj") == 2
        assert sum(1 for t, _, _ in bundle.ros1.published if t == "/kuavo_arm_traj") == 3
        # Hold frame (count_as_applied=False) flushes /lb_leg_traj immediately with empty velocity
        servo._publish_atomic(q3, count_as_applied=False)
        leg_msgs = [m for t, _, m in bundle.ros1.published if t == "/lb_leg_traj"]
        assert len(leg_msgs) == 3 and leg_msgs[2]["velocity"] == []
        # Unknown action returns structured error dict instead of None
        bad = servo.dispatch("typo_action")
        assert isinstance(bad, dict) and bad["state"] == "error" and "unknown action" in bad["error"]
        # Calling resume on an already-live (unpaused) card with active own leases is idempotent
        _feed_and_wait(servo, _make_cmd([0.002] * DOF, seq=1), want_applied=1, timeout_s=1.0)
        assert servo.dispatch("resume")["state"] == "running"
    finally:
        servo.close()

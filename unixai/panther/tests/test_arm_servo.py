"""Offline Panther control, feedback and controller handover. No ROS environment."""

import json
import math
import queue
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest
import yaml

DRIVER = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(DRIVER), str(DRIVER.parents[1])]

import arm_servo as servo
import contracts
import device
from common.control import parse_descriptor
from core_bridge import encode_bridge_payload, output_topics
from plugins import build_plugins

LEFT = [.12, -.2, .1, .15, -.2, .16, .1, -.1]
RIGHT = [-.1, .2, -.1, -.15, -.2, -.16, -.1, .1]
LEFT_NAMES = [f"joint_la{i}" for i in range(8)]
RIGHT_NAMES = [f"joint_ra{i}" for i in range(8)]


class Rig:
    now = 100.

    def monotonic(self):
        return self.now

    def time(self):
        return self.now + 1700000000.

    def ms(self):
        return int(self.time() * 1000)

    def feedback(self, left=LEFT, right=RIGHT, lf=.3, rf=.4):
        self.dev._put("joints", NS(name=RIGHT_NAMES + LEFT_NAMES, position=right + left))
        self.dev._put("gripper_left", NS(name=[""], position=[lf]))
        self.dev._put("gripper_right", NS(name=["joint_rf"], position=[rf]))

    def configure(self, **settings):
        result = self.card.dispatch("config", settings)
        assert result["state"] != "error", result
        return result

    def start(self, side="right", dry_run=False):
        self.configure(side=side, dry_run=dry_run)
        result = self.card.dispatch("start", {})
        assert result["state"] == "ready", result
        return result

    def send(self, values, seq=1, **changes):
        cmd = dict(schema="motus.control/1", mode="joint_position", source="vla_cloud", seq=seq,
                   dof=len(values), values=values, stamp_ms=self.ms(), obs_stamp_ms=self.ms(), ttl_ms=500)
        cmd.update(changes)
        self.card._inbox.put_nowait((cmd, self.now))
        return cmd

    def tick(self, dt=.02):
        self.now += dt
        with self.dev._arm_lock:
            self.card._step()


@pytest.fixture
def rig(monkeypatch):
    rig = Rig()
    for module in (servo, contracts, device):
        monkeypatch.setattr(module, "time", rig)
    for name, types in (("std_msgs.msg", NS(Float64MultiArray=NS)),
                        ("sensor_msgs.msg", NS(JointState=NS)), ("unix_msgs.msg", NS(GripperCommand=NS))):
        monkeypatch.setitem(sys.modules, name, types)
    dev = rig.dev = device.PantherDevice.__new__(device.PantherDevice)
    dev._cfg = yaml.safe_load((DRIVER / "config.yaml").read_text())
    dev._topics = output_topics("test")
    dev._arm_lock, dev._lock = threading.RLock(), threading.RLock()
    dev._cache, dev._callback_errors = {}, {}
    dev._arm_active = None
    dev._model_joint_limits = contracts.parse_joint_limits(device.MODEL_PATH.read_text())
    dev._joint_limits = dict(dev._model_joint_limits, joint_ra0=(-2., .8))
    dev._bridge = Mock()
    dev._dual_arm_pub, dev._left_gripper_pub, dev._right_gripper_pub = Mock(), Mock(), Mock()
    states = rig.states = {servo.FORWARD: "active", **dict.fromkeys(servo.JTC, "inactive"),
                           "left_unix_gripper3_controller": "active", "right_unix_gripper3_controller": "active"}

    def controllers(max_cache_age_s=2.):
        dev._put("controllers", dict(states))
        return dict(states)

    def switch(enable, disable):
        states.update(dict.fromkeys(enable, "active"))
        states.update(dict.fromkeys(disable, "inactive"))

    dev.controller_states = controllers
    dev._switch_controllers_exact = Mock(side_effect=switch)
    cfg = dev._cfg["plugins"]["arm_servo"]
    rig.card, = build_plugins({"plugins": {"arm_servo": cfg}}, "test", dev)
    assert dev._arm_servo is rig.card
    ctx = rig.ctx = rig.card._ctx = Mock()
    ctx.Event.side_effect = threading.Event
    ctx.Queue.side_effect = lambda maxsize: Mock(wraps=queue.Queue(maxsize), close=Mock())
    ctx.Process.side_effect = lambda **kw: Mock(start=kw["args"][4].set, is_alive=lambda: not kw["args"][5].is_set())
    # Exercise the real session lifecycle, advancing the output clock by hand.
    monkeypatch.setattr(servo, "threading", NS(Thread=Mock(), Event=threading.Event))
    rig.feedback()
    dev._put("hardware_states", NS())
    controllers()
    return rig


@pytest.mark.parametrize("side,lanes", [("right", "r"), ("left", "l"), ("both", "lr")])
def test_descriptor_and_measured_state_order(rig, side, lanes):
    card = rig.card
    cfg = rig.configure(side=side)
    assert cfg["limits_verified"] and cfg["dry_run"]
    tool = card.get_tool()
    assert tool["control_interface"] == cfg["control_interface"]
    assert tool["topic_in"] == [{"format": "control/joint", "default_topic": "/actucore/vla/cmd"}]
    assert tool["topic_out"] == [{"format": "state/joint", "topic": "/test/panther/arm_servo/state"}]
    desc = parse_descriptor(cfg["control_interface"])
    assert (desc.mode, desc.dof) == ("joint_position", 9 * len(lanes))
    assert (desc.expected_hz, desc.max_hz, desc.watchdog_ms, desc.max_obs_age_ms) == (15, 30, 300, 5000)
    names, values = [], []
    for i, lane in enumerate(lanes):
        names.extend((LEFT_NAMES if lane == "l" else RIGHT_NAMES) + [f"joint_{lane}f"])
        values.extend(LEFT + [.3] if lane == "l" else RIGHT + [.4])
        arm, grip = desc.groups[2 * i:2 * i + 2]
        assert (arm.name, arm.resource, arm.offset, arm.count, arm.unit) == (
            f"arm_{lane}", f"arm_{lane}", 9 * i, 8, "rad")
        assert (grip.name, grip.resource, grip.offset, grip.count, grip.unit) == (
            f"gripper_{lane}", f"hand_{lane}", 9 * i + 8, 1, "normalized")
        assert grip.resource in tool["inputSchema"]["x-resource"]
        assert (desc.lower[grip.offset], desc.upper[grip.offset]) == (0., 1.)
    assert list(desc.joint_names) == names
    if "r" in lanes:
        assert (desc.lower[-9], desc.upper[-9]) == (-1.046, .8)
    oldest = rig.ms()
    rig.now += .05
    rig.dev._put("joints", NS(name=LEFT_NAMES + RIGHT_NAMES, position=LEFT + RIGHT))
    card._publish_state()
    key, payload = rig.dev._bridge.publish.call_args.args
    assert key == "arm_servo_state"
    assert json.loads(encode_bridge_payload(key, payload)["data"]) == {
        "names": names, "values": values, "stamp_ms": oldest}


@pytest.mark.parametrize("key,bad", [("expected_hz", 0), ("expected_hz", 30.1), ("max_accel_rad_s2", 3.01),
                                     ("dry_run", 0), ("max_accel_rad_s2", float("nan")), ("side", "wrong")])
def test_invalid_settings(rig, key, bad):
    with pytest.raises(ValueError):
        servo.ArmServoPlugin(rig.dev, {key: bad})


@pytest.mark.parametrize("teleop,cap", [
    (None, 45.),
    ({"enabled": False, "max_joint_speed_deg_s": 15.}, 45.),
    ({"enabled": True, "max_joint_speed_deg_s": 60.}, 45.),
    ({"enabled": True, "max_joint_speed_deg_s": 15.}, 15.),
])
def test_servo_speed_ceiling_follows_enabled_teleop(rig, teleop, cap):
    plugins = rig.dev._cfg["plugins"]
    if teleop is None:
        del plugins["teleop_control"]
    else:
        plugins["teleop_control"] = teleop
    card = servo.ArmServoPlugin(rig.dev, {})
    assert card.info()["max_speed_deg_s"] == pytest.approx(cap)
    assert card.info()["max_accel_rad_s2"] == 3.
    assert card.get_tool()["configSchema"]["properties"]["max_speed_deg_s"]["maximum"] == cap
    assert card.dispatch("config", {"max_speed_deg_s": cap + 1})["state"] == "error"
    with pytest.raises(ValueError, match="max_speed_deg_s"):
        servo.ArmServoPlugin(rig.dev, {"max_speed_deg_s": cap + 1})


@pytest.mark.parametrize("bad", [True, float("nan"), float("inf"), 4.99, 45.01])
def test_invalid_servo_speed_does_not_apply_other_settings(rig, bad):
    result = rig.card.dispatch("config", {"max_speed_deg_s": bad, "dry_run": False})
    assert result["state"] == "error" and "max_speed_deg_s" in result["error"]
    assert rig.card.info()["dry_run"] and rig.card.info()["max_speed_deg_s"] == 45.


def test_servo_speed_config_requires_stop(rig):
    card = rig.card
    tool = card.get_tool()
    for schema in ("inputSchema", "configSchema"):
        assert tool[schema]["properties"]["max_speed_deg_s"] == {
            "type": "number", "minimum": 5., "maximum": 45., "default": 45.}
    assert "max_speed_deg_s" in tool["inputSchema"]["x-action-params"]["config"]["params"]
    assert rig.configure(max_speed_deg_s=5)["max_speed_deg_s"] == 5.
    assert card.get_tool()["configSchema"]["properties"]["max_speed_deg_s"]["default"] == 5.
    rig.start(dry_run=True)
    rig.send(RIGHT + [.4])
    rig.tick()
    assert rig.configure(max_speed_deg_s=5)["state"] == "running"
    for state in ("running", "paused"):
        if state == "paused":
            card.dispatch("pause", {})
        result = card.dispatch("config", {"max_speed_deg_s": 45., "dry_run": False})
        assert result == {"state": "error", "error": "stop before changing max_speed_deg_s"}
        assert card.info()["state"] == state and card.info()["dry_run"]
        assert card._limiter.speed == math.radians(5.)
    card.dispatch("stop", {})
    assert rig.configure(max_speed_deg_s=45.)["max_speed_deg_s"] == 45.


def test_configured_observation_window(rig):
    default = servo.ArmServoPlugin(rig.dev, {})
    assert default.info()["control_interface"]["rate"]["max_obs_age_ms"] == 5000
    card = servo.ArmServoPlugin(rig.dev, {"max_obs_age_ms": 1500, "expected_hz": 30})
    assert card.info()["control_interface"]["rate"]["max_obs_age_ms"] == 1500


@pytest.mark.parametrize("bad", [True, False, 300.5, 5000., "300", None, 299, 5001])
def test_observation_window_requires_bounded_integer(rig, bad):
    with pytest.raises(ValueError, match="max_obs_age_ms"):
        servo.ArmServoPlugin(rig.dev, {"max_obs_age_ms": bad})
    result = rig.card.dispatch("config", {"max_obs_age_ms": bad, "dry_run": False})
    assert result["state"] == "error" and "max_obs_age_ms" in result["error"]
    assert rig.card.info()["dry_run"]
    assert rig.card.info()["control_interface"]["rate"]["max_obs_age_ms"] == 5000


def test_observation_window_schema_and_session_boundary(rig):
    card = rig.card
    tool = card.get_tool()
    for schema in ("inputSchema", "configSchema"):
        assert tool[schema]["properties"]["max_obs_age_ms"] == {
            "type": "integer", "minimum": 300, "maximum": 5000, "default": 5000}
    assert "max_obs_age_ms" in tool["inputSchema"]["x-action-params"]["config"]["params"]
    assert rig.configure(max_obs_age_ms=300)["control_interface"]["rate"]["max_obs_age_ms"] == 300
    assert card.get_tool()["control_interface"]["rate"]["max_obs_age_ms"] == 300
    rig.start(dry_run=True)
    rig.send(RIGHT + [.4])
    rig.tick()
    assert rig.configure(max_obs_age_ms=300)["state"] == "running"
    for state in ("running", "paused"):
        if state == "paused":
            card.dispatch("pause", {})
        result = card.dispatch("config", {"max_obs_age_ms": 5000, "dry_run": False})
        assert result == {"state": "error", "error": "stop before changing max_obs_age_ms"}
        assert card.info()["state"] == state and card.info()["dry_run"]
        assert card._sink.descriptor.max_obs_age_ms == 300
        assert card.info()["control_interface"]["rate"]["max_obs_age_ms"] == 300
    assert card.dispatch("stop", {})["state"] == "idle"
    rig.configure(max_obs_age_ms=5000)
    rig.start(dry_run=True)
    assert card._sink.descriptor.max_obs_age_ms == 5000


def test_default_window_accepts_full_cloud_chunk_with_one_observation(rig):
    rig.start(dry_run=True)
    observed = rig.ms() - 1000
    for seq in range(1, 51):
        rig.send(RIGHT + [.4], seq, obs_stamp_ms=observed)
        rig.tick(1 / 15)
        assert rig.card.info()["last_command"]["verdict"] == "applied"
    assert rig.card.info()["holds"] == 0


def test_unverified_limits_fail_closed_and_dry_run_change_requires_resume(rig):
    card, dev = rig.card, rig.dev
    live, dev._joint_limits = dev._joint_limits, {}
    assert not card.info()["limits_verified"]
    assert card.get_tool()["control_interface"]["limits"]["upper"][0] == 1.046
    rig.configure(dry_run=False)
    assert "robot_description" in card.dispatch("start", {})["error"]
    rig.ctx.Process.assert_not_called()
    rig.start(dry_run=True)
    rig.send(RIGHT + [.8])
    rig.tick(.06)
    assert card.info()["state"] == "running"
    dev._dual_arm_pub.publish.assert_not_called()
    dev._right_gripper_pub.publish.assert_not_called()
    assert rig.configure(dry_run=False)["state"] == "paused"
    assert "robot_description" in card.dispatch("resume", {})["error"]
    dev._joint_limits = live
    rig.send(RIGHT + [.8])
    rig.now += .05
    assert card.dispatch("resume", {})["state"] == "ready"
    rig.tick()
    assert card.info()["last_command"]["verdict"] == "rejected"
    dev._dual_arm_pub.publish.assert_not_called()
    rig.send(RIGHT + [.8])
    rig.tick(.04)
    assert dev._dual_arm_pub.publish.call_count == 1
    assert rig.configure(dry_run=True)["state"] == "paused"
    rig.tick()
    assert dev._dual_arm_pub.publish.call_count == 1


@pytest.mark.parametrize("side", ["right", "left", "both"])
def test_resting_elbows_clip_hold_and_rebase_but_not_feedback(rig, side):
    left, right = LEFT.copy(), RIGHT.copy()
    left[4], right[4] = .04, .08
    rig.feedback(left=left, right=right)
    rig.start(side)
    rig.card._publish_state()
    measured = rig.dev._bridge.publish.call_args.args[1]["values"]
    assert measured[4::9] == {"left": [.04], "right": [.08], "both": [.04, .08]}[side]

    left[4] = right[4] = 0.
    baseline = {"left": left + [.3], "right": right + [.4], "both": [*left, .3, *right, .4]}[side]
    assert rig.card._arms == left + right
    assert rig.card._sink._last_values == tuple(baseline)
    assert rig.card._limiter.q == baseline
    rig.send(baseline)
    rig.tick()
    assert rig.dev._dual_arm_pub.publish.call_args.args[0].data == left + right


@pytest.mark.parametrize("bad_side", ["left", "right"])
def test_large_elbow_offset_blocks_takeover_even_on_unselected_arm(rig, bad_side):
    pose = (LEFT if bad_side == "left" else RIGHT).copy()
    pose[4] = .20
    rig.feedback(**{bad_side: pose})
    rig.configure(side="right", dry_run=False)
    result = rig.card.dispatch("start", {})
    assert result["state"] == "error" and f"joint_{bad_side[0]}a4" in result["error"]
    rig.dev._switch_controllers_exact.assert_not_called()
    rig.dev._dual_arm_pub.publish.assert_not_called()


@pytest.mark.parametrize("side", ["right", "left", "both"])
def test_measured_takeover_chunk_smoothing_and_gripper_rate(rig, side):
    rig.start(side)
    lane = 0 if side == "left" else 8
    start = pose = (LEFT + RIGHT)[lane]
    speed = 0.
    previous_grip, previous_at = (.3 if side == "left" else .4), rig.now
    pub = rig.dev._left_gripper_pub if side == "left" else rig.dev._right_gripper_pub
    for i in range(50):
        if i % 3 == 0:
            # Subsequent encoder noise must not drift the other half of the controller.
            rig.feedback(left=[.11] + LEFT[1:], right=[-.11] + RIGHT[1:])
            target = []
            for initial in ([LEFT, RIGHT] if side == "both" else [LEFT if side == "left" else RIGHT]):
                target.extend([initial[0] + math.radians(25), *initial[1:], 1.])
            rig.send(target, i + 1, obs_stamp_ms=rig.ms() - 1000)
        count = pub.publish.call_count
        rig.tick()
        assert rig.card.info()["last_command"]["verdict"] == "applied"
        q = rig.dev._dual_arm_pub.publish.call_args.args[0].data
        assert len(q) == 16
        if side == "right":
            assert q[:8] == LEFT
            rig.dev._left_gripper_pub.publish.assert_not_called()
        elif side == "left":
            assert q[8:] == RIGHT
            rig.dev._right_gripper_pub.publish.assert_not_called()
        else:
            assert q[0] > LEFT[0] and q[8] > RIGHT[0]
        v = (q[lane] - pose) / .02
        assert 0 < v <= math.radians(45) + 1e-9
        assert abs(v - speed) <= 3. * .02 + 1e-9
        pose, speed = q[lane], v
        if pub.publish.call_count > count:
            msg = pub.publish.call_args.args[0]
            value, = msg.command.position
            assert msg.mode == "parallel" and 0 <= value <= 1
            assert rig.now - previous_at >= .05
            assert .02 <= value - previous_grip <= 2 * (rig.now - previous_at) + 1e-9
            previous_grip, previous_at = value, rig.now
    assert .95 * 25 <= math.degrees(pose - start) <= 25  # 95% of the step within one second.
    assert 1 < pub.publish.call_count < 10


@pytest.mark.parametrize("raw,expected", [(1.12, 1.), (-.05, 0.), (1.25, 1.), (-.25, 0.)])
def test_gripper_overshoot_is_clipped_without_mutating_input(rig, raw, expected):
    rig.start()
    cmd = rig.send(RIGHT + [raw])
    rig.tick()
    assert rig.card.info()["last_command"]["verdict"] == "applied"
    assert rig.card._target == (*RIGHT, expected)
    assert cmd["values"] == RIGHT + [raw]


def test_both_grippers_are_clipped_independently(rig):
    rig.start("both")
    rig.send([*LEFT, -.05, *RIGHT, 1.12])
    rig.tick()
    assert rig.card._target == (*LEFT, 0., *RIGHT, 1.)


@pytest.mark.parametrize("raw", [1.5, 1.251, -.251, float("nan")])
def test_invalid_gripper_rejects_entire_command(rig, raw):
    rig.start()
    rig.send(RIGHT + [raw])
    rig.tick()
    assert rig.card.info()["last_command"]["verdict"] == "rejected"
    assert rig.card._target is None
    rig.dev._dual_arm_pub.publish.assert_not_called()


@pytest.mark.parametrize("overshoot", [.03, .09, .12])
def test_policy_noise_clips_at_both_urdf_edges_without_changing_input(rig, overshoot):
    rig.start("both")
    values = [*LEFT, .3, *RIGHT, .4]
    values[2], values[9 + 4] = -overshoot, overshoot  # la2 lower and ra4 upper are zero.
    cmd = rig.send(values)
    rig.tick()
    assert rig.card.info()["last_command"]["verdict"] == "applied"
    assert rig.card._target[2] == rig.card._target[9 + 4] == 0.
    assert (cmd["values"][2], cmd["values"][9 + 4]) == (-overshoot, overshoot)


@pytest.mark.parametrize("overshoot", [.1201, .20])
def test_excessive_policy_overshoot_rejects_whole_frame(rig, overshoot):
    rig.start()
    values = RIGHT + [1.]
    values[4] = overshoot
    rig.send(values)
    rig.tick()
    assert rig.card.info()["last_command"]["verdict"] == "rejected"
    assert rig.card._target is None
    rig.dev._dual_arm_pub.publish.assert_not_called()
    rig.dev._right_gripper_pub.publish.assert_not_called()


def test_step_clamp_cannot_mask_raw_limit_and_old_observations(rig):
    rig.start()
    for i, (value, changes, verdict) in enumerate([
        (.93, {}, "rejected"), (.3, {"obs_stamp_ms": rig.ms() - 5100}, "dropped"),
        (.3, {"ttl_ms": 10}, "dropped"), (float("nan"), {}, "rejected"),
        (.7, {}, "clamped"),
    ]):
        rig.send([value, *RIGHT[1:], .4], i, **changes)
        rig.tick(.04)
        assert rig.card.info()["last_command"]["verdict"] == verdict
    assert rig.dev._dual_arm_pub.publish.call_count == 1
    assert rig.card._target[0] == pytest.approx(RIGHT[0] + math.radians(30))


@pytest.mark.parametrize("kind", ["watchdog", "ttl", "observation"])
def test_expiry_freezes_even_an_all_zero_target(rig, kind):
    rig.start()
    options = {"watchdog": {}, "ttl": {"ttl_ms": 70}, "observation": {"obs_stamp_ms": rig.ms() - 4930}}
    rig.send([0.] * 9, **options[kind])
    rig.tick()
    assert rig.card._limiter.v[0] > 0
    held = rig.card._limiter.q.copy()
    rig.now += .29 if kind == "watchdog" else .055
    rig.feedback()
    rig.tick()
    rig.tick()
    assert rig.card.info()["holds"] == 1 and rig.card._target is None
    assert rig.card._limiter.q == held and not any(rig.card._limiter.v)
    assert rig.dev._dual_arm_pub.publish.call_count == 1
    assert rig.dev._dual_arm_pub.publish.call_args.args[0].data == LEFT + held[:8]
    rig.send(RIGHT + [.3], 2)
    rig.tick(.04)
    assert rig.dev._dual_arm_pub.publish.call_count == 2


def test_continuous_open_sentinel_keeps_feedback_fresh(rig):
    rig.feedback(rf=.14)
    rig.start()
    for _ in range(32):  # 100 Hz for longer than the 300 ms freshness window.
        rig.now += .01
        rig.feedback(rf=-32.767)
    stamp = rig.ms()
    rig.tick()
    rig.card._publish_state()
    payload = rig.dev._bridge.publish.call_args.args[1]
    assert payload["values"] == RIGHT + [0.]
    assert payload["stamp_ms"] == stamp


@pytest.mark.parametrize("closed", [.15, .6])
def test_overflow_during_grasp_never_renews_closed_sample(rig, closed):
    card, pub = rig.card, rig.dev._bridge.publish
    card._samples.clear()
    for rf, expected in [(-32.767, 0.), (-.1, 0.), (1.1, 1.), (closed, closed)]:
        rig.feedback(rf=rf)
        card._publish_state()
        assert pub.call_args.args[1]["values"][-1] == expected
    stamp = rig.ms()
    rig.now += .1
    rig.feedback(rf=-32.767)
    card._publish_state()
    assert pub.call_args.args[1]["values"][-1] == closed
    assert pub.call_args.args[1]["stamp_ms"] == stamp
    pub.reset_mock()
    rig.now += .21
    for rf in (-32.767, 1.2, float("nan")):
        rig.feedback(rf=rf)
        card._publish_state()
        assert "right" in card.info()["feedback"]["reason"]
    rig.feedback()
    rig.dev._put("joints", NS(name=RIGHT_NAMES, position=RIGHT[:-1]))
    card._publish_state()
    assert card.info()["feedback"]["skipped"] == 4
    assert "joint_ra7" in card.info()["feedback"]["reason"]
    pub.assert_not_called()


def test_restore_only_previously_active_trajectory_and_resample_on_resume(rig):
    rig.states.update({servo.FORWARD: "inactive", servo.JTC[1]: "active"})
    original = dict(rig.states)
    rig.start()
    rig.dev._switch_controllers_exact.assert_called_once_with([servo.FORWARD], [servo.JTC[1]])
    assert rig.card.dispatch("pause", {})["state"] == "paused"
    new_left = [.33] + LEFT[1:]
    rig.feedback(left=new_left)
    assert rig.card.dispatch("resume", {})["state"] == "ready"
    rig.send(RIGHT + [.4])
    rig.tick()
    assert rig.dev._dual_arm_pub.publish.call_args.args[0].data[:8] == new_left
    assert rig.card.dispatch("stop", {})["state"] == "idle"
    assert rig.states == original
    rig.dev._switch_controllers_exact.assert_called_with([servo.JTC[1]], [servo.FORWARD])


def test_activation_fails_closed_on_stale_feedback_and_unconfirmed_switch(rig):
    rig.configure(dry_run=False)
    rig.states.update({servo.FORWARD: "inactive", servo.JTC[0]: "active"})
    rig.now += .31
    rig.dev._put("joints", NS(name=LEFT_NAMES + RIGHT_NAMES, position=LEFT + RIGHT))
    assert "right" in rig.card.dispatch("start", {})["error"]
    rig.dev._switch_controllers_exact.assert_not_called()
    rig.feedback()
    rig.dev._switch_controllers_exact.side_effect = None
    assert "controller readiness" in rig.card.dispatch("start", {})["error"]
    assert rig.card.info()["state"] == "idle"
    rig.dev._dual_arm_pub.publish.assert_not_called()


def test_explicit_commands_pause_only_on_conflicting_ownership(rig):
    card, dev = rig.card, rig.dev
    dev._arm_active = {"id": 1}
    assert "arm_control" in card.dispatch("start", {})["error"]
    dev._arm_active = None
    rig.start()
    dev.gripper({"action": "open", "side": "left"})
    assert card.info()["state"] == "ready"
    dev.gripper({"action": "open", "side": "right"})
    assert card.info()["state"] == "paused"
    assert card.dispatch("resume", {})["state"] == "ready"
    dev.teleop_prepare(live=False)
    assert card.info()["state"] == "ready"
    dev.teleop_prepare(live=True)
    assert card.info()["state"] == "paused"
    assert "teleop_control" in card.dispatch("resume", {})["error"]
    dev.teleop_release()
    assert card.dispatch("resume", {})["state"] == "ready"
    with patch.object(device.threading, "Thread"):
        assert dev.arm({"action": "move", "side": "right", "j0_deg": 5})["state"] == "queued"
    assert card.info()["state"] == "paused"
    assert "arm_control" in card.dispatch("resume", {})["error"]


@pytest.mark.parametrize("args,topic", [
    ({}, "/actucore/vla/cmd"),
    ({"input_topic": "/test/vla/cmd"}, "/test/vla/cmd"),
])
def test_info_reports_bound_input_and_pause_state_for_core(rig, args, topic):
    card = rig.card

    def check(state, bound, paused):
        info = card.info()
        assert info["state"] == state
        assert info["input"] == bound
        assert info["paused"] is paused
        return info

    check("idle", None, False)
    card.dispatch("start", args)
    assert check("ready", topic, False)["input_topic"] == topic
    card.dispatch("pause", {})
    check("paused", topic, True)
    card.dispatch("stop", {})
    assert check("idle", None, False)["input_topic"] == topic


@pytest.mark.parametrize("topic", [None, ""])
def test_blank_input_uses_default_vla_topic(rig, topic):
    result = rig.card.dispatch("start", {"input_topic": topic})
    assert result["state"] == "ready"
    assert result["input_topic"] == rig.ctx.Process.call_args.kwargs["args"][0] == "/actucore/vla/cmd"


def test_bundle_does_not_arm_and_input_is_isolated(rig, monkeypatch):
    card = rig.card
    card.start()
    rig.ctx.Process.assert_not_called()
    assert card.dispatch("start", {"input_topic": "bad/topic"})["state"] == "error"
    monkeypatch.setenv("AGENT_CORE_ROS_DOMAIN_ID", "47")
    assert card.dispatch("start", {"input_topic": "/test/vla/cmd"})["state"] == "ready"
    rig.ctx.Queue.assert_called_once_with(maxsize=1)
    spawn = rig.ctx.Process.call_args.kwargs
    assert spawn["target"] is servo._receive
    assert spawn["args"][:3] == ("/test/vla/cmd", 47, "/opt/phanthy-motus/dds-local.xml")
    assert card.dispatch("config", {"side": "left"})["state"] == "error"
    assert card.stop()["state"] == "idle"


def test_failed_restore_detaches_input_and_blocks_new_owner_until_retry(rig):
    rig.states.update({servo.FORWARD: "inactive", servo.JTC[0]: "active"})
    rig.start()
    card, switch = rig.card, rig.dev._switch_controllers_exact
    inbox, work = card._inbox, switch.side_effect
    switch.side_effect = RuntimeError("switch failed")
    assert "switch failed" in card.dispatch("stop", {})["error"]
    inbox.close.assert_called_once()
    assert card.info()["state"] == "restore_unconfirmed"
    assert "retry stop" in card.dispatch("start", {})["error"]
    with pytest.raises(RuntimeError, match="switch failed"):
        rig.dev.teleop_prepare(live=True)
    switch.side_effect = work
    assert card.dispatch("stop", {})["state"] == "idle"
    assert rig.states[servo.JTC[0]] == "active" and rig.states[servo.FORWARD] == "inactive"


@pytest.mark.parametrize("fault", ["receiver", "feedback", "limits", "subscriber"])
def test_output_loop_pauses_on_runtime_fault(rig, fault):
    rig.start()
    rig.send(RIGHT + [.7])
    rig.tick()
    if fault == "feedback":
        rig.now += .31
    elif fault == "limits":
        rig.dev._joint_limits = {}
    elif fault == "receiver":
        rig.card._process.is_alive = lambda: False
    else:
        rig.dev._dual_arm_pub.get_subscription_count.return_value = 0
    closing = rig.card._closing = Mock()
    closing.wait.side_effect = [False, True]
    rig.card._loop(closing)
    assert rig.card.info()["state"] == "paused" and rig.card.info()["error"]
    assert rig.dev._dual_arm_pub.publish.call_count == 1
    assert rig.card._target is None and not any(rig.card._limiter.v)


def test_state_lane_cadence_does_not_depend_on_motor_writes(rig):
    rig.start(dry_run=True)
    card = rig.card
    rig.send(RIGHT + [.4])
    rig.tick()
    for action, interval in [("info", .05), ("pause", .2)]:
        card.dispatch(action, {})
        card._state_stop = Mock()
        card._state_stop.is_set.side_effect = [False, True]
        card._state_loop()
        card._state_stop.wait.assert_called_once_with(interval)
    assert rig.dev._bridge.publish.call_count == 2
    rig.dev._dual_arm_pub.publish.assert_not_called()

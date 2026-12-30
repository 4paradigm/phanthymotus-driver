"""Standalone G1-23 tests. Actual URDF, QP, controller and MCP, no ROS or DDS."""
from __future__ import annotations

import ast
from http.server import BaseHTTPRequestHandler
import io
import json
import threading
import time
from unittest.mock import Mock, patch

import numpy as np
import pytest

from test_g1_arm_servo import G1, servo, setup_card, skeleton, start_and_confirm
import arm_playback as control
from motion.arm_paths import MARGIN, READY, Plan, request
from common import lifecycle


HOME = np.array([.2925, .2308, -.0153, .9727, .0656, .2917, -.2236, .0201, .9752, -.1115])
PATH = [[0]*6, [0, 0, 2, 0, 0, 2]]
DIAMOND = [[0, .5], [.5, 1], [1, .5], [.5, 0]]


def card_at(q=READY, live=False):
    card, motors = setup_card(dry_run=not live)
    for idx, value in zip(card.ids, q):
        motors[idx].q = float(value)
    return card, motors


def test_tool_binding_and_one_writer():
    card, _ = card_at()
    tool = card.get_tool()
    assert [p["format"] for p in tool["topic_in"]] == ["control/joint", "sensor/skeleton"]
    schema = tool["inputSchema"]
    assert schema["x-resource"] == ["arm_l", "arm_r"]
    actions = schema["x-action-params"]
    assert "enable_motion" not in {p for a in actions.values() for p in a["params"]}
    assert actions["follow_path"]["required"] == ["points_cm"]
    for action in ("draw", "follow_path"):
        assert {"speed_scale", "laps", "preview"} <= set(actions[action]["params"])
    for hand in ("left", "right"):
        assert "custom" in schema["properties"][hand]["enum"]
        assert hand + "_outline" in actions["draw"]["params"]
        assert hand + "_size_cm" in actions["draw"]["params"]
    assert schema["properties"]["size_cm"]["maximum"] == 30
    speed = schema["properties"]["speed_scale"]
    assert (speed["minimum"], speed["default"], speed["maximum"]) == (.5, 1, 2)
    assert set(schema["x-completion"]["actions"]) == {"draw", "follow_path"}
    assert schema["properties"]["action"]["enum"][0] == "get_pose"
    assert schema["properties"]["right"]["enum"][0] == "square"
    for args in ({"input_topic": None}, {"input_topics": [""]}, {"input_topics": False},
                 {"input_topic": "", "input_topics": ["/ik"]},
                 {"input_topic": "/ik", "input_topics": [card.joints_topic]},
                 {"input_topics": [card.joints_topic, "/ik"]}):
        assert card.dispatch("start", args)["state"] == "error"
    assert not card.dispatch("start", {"input_topic": "/ik"})["standalone"]
    assert not card.dispatch("draw", {})["ok"]
    assert card.dispatch("interrupt", {})["state"] == "paused"
    other, _ = setup_card(model="g1_29")
    assert "draw" not in other.get_tool()["inputSchema"]["x-action-params"]
    assert other.dispatch("start", {})["state"] == "error"
    assert other.dispatch("start", {"input_topic": ""})["state"] == "error"


def test_empty_input_topic_starts_unwired_g1_23_in_dry_run():
    card, _ = card_at()
    result = card.dispatch("start", {"input_topic": ""})
    assert result["state"] == "running" and result["standalone"]
    assert result["dry_run"] and not result["owns_arms"]
    card._subscribe.assert_not_called()


def test_connected_joints_require_fresh_agreeing_observation():
    card, motors = card_at()
    topic = "/g1/state/joints"
    assert card.dispatch("start", dict(input_topic=topic, instance_id="abc"))["standalone"]
    gen = card.generation
    card._subscribe.assert_called_once_with(topic, gen)
    assert not card.dispatch("get_pose", {})["ok"]

    def observe(age, offset=0):
        joints = [dict(idx=i, q=m.q) for i, m in enumerate(motors)]
        joints[15]["q"] += offset
        data = skeleton(joints, [1, 0, 0, 0], time.time_ns() // 1_000_000 - age)
        card.motion.observe(json.dumps(data), gen)

    observe(300)
    assert not card.dispatch("get_pose", {})["ok"]
    observe(100, .2)
    assert "disagree" in card.dispatch("get_pose", {})["error"]
    observe(0)
    pose = card.dispatch("get_pose", {})
    assert set(pose["position_m"]) == {"arm_l", "arm_r"}
    assert pose["standalone"] and pose["dry_run"] and not pose["owns_arms"]
    result = card.dispatch("follow_path", dict(points_cm=json.dumps(PATH), preview=True))
    assert result["status"] == "preview" and not card.frames and not card.motion.job
    card.dispatch("pause", {})
    card.dispatch("resume", {})
    observe(0)
    assert not card.dispatch("get_pose", {})["ok"]  # previous generation


@pytest.mark.parametrize("extra", [{}, {"instance_id": "arm-card"}])
def test_canvas_submits_hidden_fields_but_cannot_change_binding_or_mode(extra):
    card, _ = card_at()
    card.dispatch("start", {})
    fields = dict(_tool_name="arm_servo", left="circle", right="square", size_cm=8,
                  origin="current", points_cm=json.dumps(PATH), input_topic="/ik", preview=True, **extra)
    for action in ("draw", "follow_path"):
        assert card.dispatch(action, fields)["status"] == "preview"
        assert not card.dispatch(action, dict(fields, enable_motion=True))["ok"]
    assert card.dry and not card.topic and not card.frames


def test_agent_cannot_submit_other_action_fields_with_canvas_instance_id():
    card, _ = card_at()
    card.dispatch("start", {})
    args = dict(_tool_name="arm_servo", instance_id="card-1", _trace_id="trace", points_cm=PATH)
    result = card.dispatch("draw", args)
    assert not result["ok"] and "unexpected" in result["error"]
    assert not card.frames and not card.motion.job


def test_idle_feedback_failure_requires_operator_resume():
    card, motors = card_at()
    card.dispatch("start", {})
    motors[15].q = float("nan")
    card.tick()
    motors[15].q = READY[0]
    assert card.dispatch("get_pose", {})["paused"]
    assert not card.dispatch("draw", {})["ok"]
    assert card.dispatch("resume", {})["state"] == "running"


def test_playback_checks_the_same_margin_as_the_full_collision_model():
    card, _ = card_at()
    p = card.motion.planner
    poses = np.linspace(HOME, READY, 51)
    full = np.array([p.clearance(q, {}) for q in poses])
    bounded = np.array([p.model._gaps(p.model._state(q, {})[1], near=True)[0] for q in poses])
    assert min(full) < MARGIN < max(full)
    np.testing.assert_array_equal(full < MARGIN, bounded < MARGIN)
    np.testing.assert_allclose(full[full < MARGIN], bounded[full < MARGIN])


def test_default_circle_and_square_have_one_clock_and_no_lap_pause():
    card, _ = card_at(HOME)
    planner = card.motion.planner
    plan = planner.plan(HOME, HOME, {}, request("draw", {}), threading.Event())
    q = plan.samples[plan.approach:]
    ticks = plan.cycle_ticks
    assert 99 <= ticks <= 165  # 3.3 s target, retimed by the more constrained hand
    assert len(q) == 3 * ticks + 31 and plan.laps == 3 and planner.hz == 30
    assert plan.clearance >= MARGIN
    np.testing.assert_allclose(plan.samples[0], HOME)
    np.testing.assert_allclose(q[0], q[-1], atol=1e-10)
    delta = np.diff(plan.samples, axis=0)
    assert np.all(abs(delta) <= planner.step)
    assert np.max(abs(np.diff(delta, axis=0))) * 30**2 <= .53
    assert np.max(abs(np.diff(delta, n=2, axis=0))) * 30**3 <= 2.12
    for lap in [1, 2]:
        seam = lap * ticks + 15
        for arm in (slice(0, 5), slice(5, 10)):
            assert np.linalg.norm(q[seam + 1, arm] - q[seam - 1, arm]) > .001
        np.testing.assert_allclose(q[seam], q[0], atol=1e-9)
    # Evaluate both hands on the same frames, in the actual G1 model.
    tips = np.array([planner.pose(s, {}) for s in q[ticks+15:2*ticks+16]])
    speed = np.linalg.norm(np.diff(tips, axis=0), axis=2) * 30
    assert speed.min() > .04  # corners and seam included
    assert np.ptp(speed[:, 0]) < .002
    np.testing.assert_allclose(np.ptp(tips, axis=0), [[0, .08, .08]]*2, atol=.001)
    circle = tips[:-1, 0, 1:]
    radii = np.linalg.norm(circle - circle.mean(axis=0), axis=1)
    np.testing.assert_allclose(radii, .04, atol=.001)
    corners = [[0, 0], [.08, 0], [.08, .08], [0, .08]]
    square = tips[:, 1, 1:] - planner.pose(READY, {})[1, 1:]
    np.testing.assert_allclose(square[np.rint(np.arange(4)*ticks/4).astype(int)], corners, atol=.007)


@pytest.mark.parametrize("size,scale,laps", [(20, .75, 2), (30, 1.5, 3)])
def test_large_dual_draw_preserves_size_continuity_and_limits(size, scale, laps):
    card, _ = card_at(HOME)
    planner = card.motion.planner
    spec = request("draw", dict(size_cm=size, speed_scale=scale, laps=laps))
    plan = planner.plan(HOME, HOME, {}, spec, threading.Event())
    ticks = plan.cycle_ticks
    body = plan.samples[plan.approach:]
    assert len(body) == ticks * laps + 31 and plan.clearance >= MARGIN
    assert 0 < plan.planned_speed_scale <= scale and plan.speed_limited == (scale > 1)
    for order, limit in enumerate((.264, .528, 2.112), 1):
        assert np.max(abs(np.diff(plan.samples, n=order, axis=0))) * planner.hz**order <= limit
    seam = ticks + 15
    np.testing.assert_allclose(body[seam], body[0], atol=1e-9)
    np.testing.assert_allclose(body[-1], body[0], atol=1e-9)
    # Sample one steady revolution across the seam, using the actual G1 URDF.
    q = body[seam - ticks//2:seam + ticks//2 + 1]
    hands = np.array([planner.pose(sample, {}) for sample in q])
    assert np.min(hands[:, 0, 1]) > .08 and np.max(hands[:, 1, 1]) < -.08
    assert np.min(np.linalg.norm(np.diff(hands, axis=0), axis=2)) * planner.hz > .01
    np.testing.assert_allclose(np.ptp(hands, axis=0), [[0, size/100, size/100]] * 2, atol=.008)


def test_speed_scales_the_feasible_lap_without_changing_geometry_or_approach():
    card, _ = card_at(HOME)
    planner = card.motion.planner
    plans = [planner.plan(HOME, HOME, {}, request("draw", dict(speed_scale=s)), threading.Event())
             for s in (1, .5, 2)]
    normal, slow, fast = plans
    assert slow.cycle_ticks == 2 * normal.cycle_ticks
    assert slow.planned_speed_scale == .5 and not slow.speed_limited
    assert fast.cycle_ticks <= normal.cycle_ticks and fast.speed_limited
    for plan in plans:
        assert plan.approach == normal.approach
        np.testing.assert_allclose(plan.samples[:plan.approach], normal.samples[:normal.approach])
    # Compare the same phases in the steady middle lap, half a ramp after tick zero.
    phase = np.arange(normal.cycle_ticks, 2 * normal.cycle_ticks)
    np.testing.assert_allclose(normal.samples[normal.approach + 15 + phase],
                               slow.samples[slow.approach + 15 + 2 * phase], atol=1e-9)


def test_preview_reports_speed_limit_and_rejects_excess_duration_without_output():
    card, _ = card_at(HOME)
    assert card.dispatch("start", {})["standalone"]
    args = dict(size_cm=20, speed_scale=2, laps=2, preview=True)
    fast = card.dispatch("draw", args)
    base = card.dispatch("draw", dict(args, speed_scale=1))
    assert fast["status"] == "preview" and fast["size_cm"] == 20 and fast["laps"] == 2
    assert fast["speed_scale"] == 2 and fast["speed_limited"]
    assert 1 < fast["planned_speed_scale"] < 2
    assert base["lap_duration_s"] / fast["lap_duration_s"] == pytest.approx(fast["planned_speed_scale"], abs=.001)
    result = card.dispatch("draw", dict(size_cm=30, speed_scale=.5, laps=5))
    assert not result["ok"] and "100 s" in result["error"]
    assert not card.frames and card.motion.job is None


@pytest.mark.parametrize("bad", [True, "1.5", None, 0, .499, 2.01, float("nan"), float("inf")])
def test_bad_speed_rejected_for_both_actions(bad):
    with pytest.raises(ValueError, match="speed_scale"):
        request("draw", dict(speed_scale=bad))
    with pytest.raises(ValueError, match="speed_scale"):
        request("follow_path", dict(points_cm=PATH, speed_scale=bad))


def test_custom_outlines_share_phase_and_retain_their_size_after_rounding():
    card, _ = card_at(HOME)
    planner = card.motion.planner
    star = [[.5, 1], [.61, .65], [1, .65], [.68, .4], [.81, 0],
            [.5, .25], [.19, 0], [.32, .4], [0, .65], [.39, .65]]
    spec = request("draw", dict(left="custom", left_outline=star, right="custom",
                                right_outline=json.dumps(DIAMOND + DIAMOND[:1]),
                                size_cm=20, speed_scale=.8, laps=2))
    plan = planner.plan(HOME, HOME, {}, spec, threading.Event())
    assert plan.clearance >= MARGIN and plan.planned_speed_scale == pytest.approx(.8, abs=.002)
    body = plan.samples[plan.approach:]
    seam = plan.cycle_ticks + 15
    np.testing.assert_allclose(body[seam], body[0], atol=1e-9)
    np.testing.assert_allclose(body[-1], body[0], atol=1e-9)
    tips = np.array([planner.pose(q, {}) for q in body[30:-30:3]])
    np.testing.assert_allclose(np.ptp(tips, axis=0), [[0, .2, .2]] * 2, atol=.005)
    # The right hand visits the four tips of a diamond, not the corners of a box.
    right = tips[:, 1, 1:]
    centre = (right.min(axis=0) + right.max(axis=0)) / 2
    assert np.max(abs(right - centre).sum(axis=1)) < .115


@pytest.mark.parametrize("outline", [
    None, [], "broken", [[0, 0], [1, 0], [0, 0]], [[0, 0], [.5, .5], [1, 1]],
    DIAMOND * 5, DIAMOND + [[.5, 0]], DIAMOND + [[True, 0]], DIAMOND + [[-1, .5]],
    DIAMOND + [[.1, float("nan")]], DIAMOND + [[1, 0, 0]],
])
def test_invalid_custom_hand_rejects_the_pair(outline):
    with pytest.raises(ValueError):
        request("draw", dict(right="custom", right_outline=outline))


def test_outline_never_silently_uses_a_different_preset():
    with pytest.raises(ValueError, match="custom"):
        request("draw", dict(left="circle", left_outline=DIAMOND))


def test_independent_hand_sizes_scale_each_shape_on_one_clock():
    card, _ = card_at(HOME)
    planner = card.motion.planner
    spec = request("draw", dict(size_cm=20, right_size_cm=30, speed_scale=1.2, laps=2))
    plan = planner.plan(HOME, HOME, {}, spec, threading.Event())
    body = plan.samples[plan.approach:]
    tips = np.array([planner.pose(q, {}) for q in body[30:-30:3]])
    np.testing.assert_allclose(np.ptp(tips, axis=0), [[0, .2, .2], [0, .3, .3]], atol=.008)
    np.testing.assert_allclose(body[plan.cycle_ticks + 15], body[0], atol=1e-9)
    for key in ("size_cm", "left_size_cm", "right_size_cm"):
        for bad in (True, 1.99, 30.01, float("nan"), "20"):
            with pytest.raises(ValueError, match=key):
                request("draw", {key: bad})


def test_wrist_frames_remain_compatible_with_actucore():
    # Previously observed G1-23 joint samples and corresponding #544 FK.
    q = [.2349, .2575, -.0786, .8103, -.0133, .22, -.129, .0825, .9059, .0084]
    card, _ = card_at(q)
    pose = card.dispatch("get_pose", {})
    np.testing.assert_allclose(pose["wrist_position_m"]["arm_l"], [.01477238, .21240640, -.02890468], atol=1e-7)
    np.testing.assert_allclose(pose["wrist_position_m"]["arm_r"], [.01076097, -.17980626, -.03918828], atol=1e-7)
    assert card.dispatch("start", {})["standalone"]
    result = card.dispatch("draw", {"preview": True, "size_cm": 4})
    assert result["ok"] and result["lap_duration_s"] <= 3.6


@pytest.mark.parametrize("left,right,size", [
    ("triangle", "triangle", 8), ("heart", "figure8", 20), ("triangle", "heart", 30),
])
def test_rounded_presets_preserve_requested_extent(left, right, size):
    card, _ = card_at(HOME)
    planner = card.motion.planner
    args = dict(left=left, right=right, size_cm=size, laps=2)
    plan = planner.plan(HOME, HOME, {}, request("draw", args), threading.Event())
    tips = np.array([planner.pose(q, {}) for q in plan.samples[plan.approach::3]])
    np.testing.assert_allclose(np.ptp(tips[:, :, 1:], axis=0), size / 100, atol=.005)
    assert plan.clearance >= MARGIN


@pytest.mark.parametrize("left,right", [("square", "circle"), ("heart", "triangle"), ("triangle", "figure8")])
def test_agent_can_choose_two_contours(left, right):
    card, _ = card_at(HOME)
    assert card.dispatch("start", {})["standalone"]
    result = card.dispatch("draw", dict(left=left, right=right, laps=1, preview=True))
    assert result["ok"] and result["laps"] == 1 and result["status"] == "preview"
    assert card.frames == 0 and card.motion.job is None


@pytest.mark.parametrize("bad", [
    dict(points_cm="x"), dict(points_cm=json.dumps(json.dumps(PATH))), dict(points_cm=[0]*6),
    dict(points_cm=[[0]*6, [0]*5]), dict(points_cm=[[0]*6, [True]*6]),
    dict(points_cm=[[0]*6, [float("nan")]*6]), dict(points_cm=[[0]*6, [11]*6]),
    dict(points_cm=[[0]*6]*2), dict(points_cm=[[1]*6, [0]*6]),
    dict(points_cm=PATH, laps=2), dict(points_cm=PATH, preview="false"),
    dict(points_cm=PATH, enable_motion=True), dict(points_cm=PATH, laps=True),
    dict(points_cm=PATH, origin="invalid"), dict(points_cm=PATH, poses=PATH),
])
def test_malformed_request_rejected_before_planning(bad):
    with pytest.raises(ValueError):
        request("follow_path", bad)


def test_different_paths_hold_unused_arm_and_honor_offsets():
    card, _ = card_at()
    p = card.motion.planner
    pts = [[0]*6, [0, -2, 1, 0, 0, 0], [0, -1, 3, 0, 0, 0]]
    spec = request("follow_path", dict(points_cm=pts))
    plan = p.plan(READY, READY, {}, spec, threading.Event())
    assert np.max(abs(plan.samples[:, 5:] - READY[5:])) < 1e-8
    end = p.pose(plan.samples[-1], {}) - p.pose(READY, {})
    np.testing.assert_allclose(end[0], [0, -.01, .03], atol=.00031)
    slow = request("follow_path", dict(points_cm=pts, speed_scale=.5))
    slower = p.plan(READY, READY, {}, slow, threading.Event())
    assert slower.planned_speed_scale == .5 and len(slower.samples) > len(plan.samples)
    np.testing.assert_allclose(slower.samples[-1], plan.samples[-1], atol=1e-9)
    both = pts + [[0, 0, 0, 0, 1, 2], [0]*6]
    closed = request("follow_path", dict(points_cm=both, laps=2))
    repeated = p.plan(READY, READY, {}, closed, threading.Event())
    q = repeated.samples[repeated.approach:]
    assert np.max(abs(q[:, 5:] - READY[5:])) > .01
    np.testing.assert_allclose(q[-1], q[0], atol=1e-9)
    assert np.max(abs(np.diff(q, axis=0))) <= .01


def test_right_arm_failure_rejects_whole_command():
    card, _ = card_at()
    card.dispatch("start", {})
    pts = [[0]*6, [0, 0, 2, 15, 0, 0]]
    result = card.dispatch("follow_path", dict(points_cm=pts))
    assert not result["ok"] and "arm_r" in result["error"]
    assert not card.frames and not card.motion.job
    assert not card.dispatch("draw", dict(laps=0))["ok"]
    assert not card.dispatch("draw", dict(size_cm=30.01))["ok"]
    assert not card.dispatch("draw", dict(left="bogus"))["ok"]


def test_parked_start_requires_preparation_for_custom_paths():
    card, _ = card_at(HOME)
    card.dispatch("start", {})
    args = dict(points_cm=PATH, preview=True)
    assert "self_collision" in card.dispatch("follow_path", args)["error"]
    assert card.dispatch("follow_path", dict(args, origin="ready"))["ok"]


def test_cancel_during_planning_does_not_move_or_rearm():
    card, _ = card_at()
    card.dispatch("start", {})
    entered, release = threading.Event(), threading.Event()
    result = {}
    original = card.motion.planner.plan

    def blocked(*args):
        entered.set()
        assert release.wait(3)
        return original(*args)

    with patch.object(card.motion.planner, "plan", blocked):
        worker = threading.Thread(target=lambda: result.update(card.dispatch("draw", {})))
        worker.start()
        assert entered.wait(2)
        assert "busy" in card.dispatch("draw", {})["error"]
        assert card.dispatch("interrupt", {})["state"] == "paused"
        assert card.dispatch("resume", {})["state"] == "running"
        release.set()
        worker.join(3)
    assert not result["ok"] and not card.motion.job and not card.frames


@pytest.fixture
def live(monkeypatch):
    card, motors = card_at(live=True)
    sdk = Mock(weight=0.)
    writes = []

    def write(q, tau, weight):
        assert tau is None if card.releasing else (len(tau) == 10 and max(map(abs, tau)) <= 5.)
        assert all(type(x) is float for x in q)
        sdk.weight = weight
        writes.append(q)
        for i, x in zip(card.ids, q):
            motors[i].q = x
        return True

    sdk.publish_stream.side_effect = write
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    assert start_and_confirm(card, topic="")["owns_arms"]
    assert sdk.weight == 1
    writes.clear()
    notified = threading.Event()
    notify = Mock(side_effect=lambda *a, **kw: notified.set())
    monkeypatch.setattr(control, "acp_notify", notify)
    yield card, writes, notify, notified
    card.dispatch("stop", {})
    assert sdk.weight == 0


@pytest.mark.parametrize("lost_at,total", [(360, 807), (76, 555), (113, 1374)])
def test_delayed_ros_copy_does_not_abort_native_playback(live, monkeypatch, lost_at, total):
    card, writes, notify, done = live
    card.dispatch("stop", {})
    assert start_and_confirm(card, card.joints_topic)["owns_arms"]
    writes.clear()
    # Recreate the three observed interruption points. Use a stationary
    # target so the test isolates feedback routing from trajectory geometry.
    now = lambda: time.time_ns() // 1_000_000
    card.motion.skeleton = (now(), READY.copy())
    plan = Plan(np.tile(READY, (total, 1)), 0, 1, .03)
    card.motion.planner.plan = Mock(return_value=plan)
    card.motion.planner.clearance = lambda q, obs, **kw: .03

    def advance(_delay):
        # Recover after a brief delay in one run. Keep the copy stale
        # through the arrival check in the other two.
        late = len(writes) >= lost_at and (lost_at != 76 or len(writes) < 88)
        card.motion.skeleton = (now() - (600 if late else 0), READY.copy())

    monkeypatch.setattr(control, "sleep", advance)
    result = card.dispatch("follow_path", dict(points_cm=PATH))
    card.motion.response_sent(result["action_id"])
    assert done.wait(5)
    _, status, payload = notify.call_args.args
    assert status == "completed" and len(writes) == total
    assert payload["local_only_frames"] == (12 if lost_at == 76 else total - lost_at)
    assert not card.paused
    if lost_at != 76:
        # A new wired request still requires a fresh ROS observation.
        assert "stale joints" in card.dispatch("follow_path", dict(points_cm=PATH))["error"]


@pytest.mark.parametrize("fault", ["lowstate", "disagreement"])
def test_native_freshness_and_live_disagreement_still_pause(live, fault):
    card, writes, notify, done = live
    card.dispatch("stop", {})
    assert start_and_confirm(card, card.joints_topic)["owns_arms"]
    writes.clear()
    now = time.time_ns() // 1_000_000
    card.motion.skeleton = (now, READY.copy())
    card.motion.planner.plan = Mock(return_value=Plan(np.tile(READY, (5, 1)), 0, 1, .03))
    result = card.dispatch("follow_path", dict(points_cm=PATH))
    original = card.low_state.snapshot.side_effect
    if fault == "lowstate":
        card.motion.skeleton = (now - 500, READY.copy())
        stale = original()
        stale.sampled_ns -= 300_000_000
        card.low_state.snapshot.side_effect = lambda: stale
    else:
        card.motion.skeleton = (now, READY + .15)
    card.motion.response_sent(result["action_id"])
    assert done.wait(2)
    assert card.paused and not writes and notify.call_args.args[1] == "error"
    assert ("stale arm feedback" if fault == "lowstate" else "disagree") in card.error
    card.low_state.snapshot.side_effect = original


@pytest.mark.parametrize("gaps", [[.015, .014], [.015, .021, .0199], [.03, float("nan")]])
def test_approach_measured_clearance_cannot_regress(live, gaps):
    card, writes, _, _ = live
    card.motion.planner.clearance = Mock(side_effect=gaps)
    plan = Plan(np.tile(READY, (8, 1)), 6, 1, .03)
    with pytest.raises(RuntimeError, match="measured self_collision"):
        card.motion._play(control.Job(), plan, False)
    assert len(writes) == len(gaps) - 1


def test_pause_while_evaluating_collision_blocks_next_write(live):
    card, writes, notify, done = live
    entered, release = threading.Event(), threading.Event()

    def delayed(q, obs, **kw):
        entered.set()
        assert release.wait(2)
        return .03

    card.motion.planner.plan = Mock(return_value=Plan(np.tile(READY, (5, 1)), 0, 1, .03))
    card.motion.planner.clearance = delayed
    result = card.dispatch("follow_path", dict(points_cm=PATH))
    card.motion.response_sent(result["action_id"])
    assert entered.wait(2)
    assert card.dispatch("pause", {})["state"] == "paused"
    release.set()
    assert done.wait(2) and notify.call_args.args[1] == "cancelled" and not writes


@pytest.mark.parametrize("delay_at", ["wake", "clearance", "watchdog", "repeated",
                                      "no_new_state", "tracking", "collision", "write", "steady_sdk"])
def test_frame_587_timing_and_validation(live, monkeypatch, delay_at):
    # Drive the real scheduling loop with a virtual monotonic clock, including
    # both revalidation and fault paths. No ROS or SDK I/O.
    card, writes, _, _ = live
    now = [time.monotonic()]
    clock = Mock()
    clock.monotonic.side_effect = lambda: now[0]
    clock.monotonic_ns.side_effect = lambda: int(now[0]*1e9)
    clock.time.side_effect = time.time
    # Derive both message stamps and the sink's wall clock from the
    # simulated timeline. Host scheduling must not expire simulated frames.
    epoch = time.time_ns() - int(now[0] * 1e9)
    clock.time_ns.side_effect = lambda: epoch + int(now[0] * 1e9)
    monkeypatch.setattr("common.control.sink._wall_ms", lambda: clock.time_ns() // 1_000_000)
    monkeypatch.setattr(servo, "time", clock)
    monkeypatch.setattr(control, "time", clock)
    original = card.low_state.snapshot.side_effect
    def snapshot():
        current = original()
        current.sampled_ns = clock.monotonic_ns()
        if len(writes) == 587 and delay_at == "no_new_state":
            current.sampled_ns -= 160_000_000
        return current
    card.low_state.snapshot.side_effect = snapshot
    delays = {587, 588} if delay_at == "repeated" else {587}
    if delay_at == "steady_sdk":
        delays.clear()
    def wait(seconds):
        now[0] += seconds
        if delay_at != "clearance" and len(writes) in delays:
            delays.remove(len(writes))
            now[0] += .300 if delay_at == "watchdog" else .135
            if delay_at == "tracking":
                original().message.motor_state[15].q += .2
    monkeypatch.setattr(control, "sleep", wait)
    checks = []
    def check(q, obs):
        checks.append(len(writes))
        if delay_at == "clearance" and len(writes) in delays:
            delays.remove(len(writes))
            now[0] += .135
        return .012 if delay_at == "collision" and len(writes) == 587 else .035
    card.motion.planner.clearance = check
    timestamps = []
    sdk = card.channel.publish_stream
    original_write = sdk.side_effect
    def record(q, tau, weight):
        timestamps.append(now[0])
        if delay_at == "steady_sdk":
            now[0] += .005
        if delay_at == "write" and len(writes) == 587:
            now[0] += .26
        return original_write(q, tau, weight)
    sdk.side_effect = record
    count = 1898 if delay_at == "steady_sdk" else 807
    samples = np.tile(READY, (count, 1))
    samples[:, 0] += .01 * np.sin(np.arange(count) / 20)
    plan = Plan(samples, 311, 3, .03)
    job = control.Job()
    if delay_at == "steady_sdk":
        assert card.motion._play(job, plan, False)
        assert job.counters == {"applied": count} and card.sink is None
        np.testing.assert_allclose(np.diff(timestamps), 1/30, atol=1e-7)
        np.testing.assert_array_equal(writes, samples)
    elif delay_at in ("wake", "clearance"):
        assert card.motion._play(job, plan, False)
        assert job.sent == 807 and job.resyncs == 1
        np.testing.assert_array_equal(writes, samples)
        assert checks.count(587) == (2 if delay_at == "clearance" else 1)
        assert timestamps[587] - timestamps[586] > .13
        assert min(np.diff(timestamps)) > .031
    else:
        message = {"tracking": "tracking error", "collision": "self_collision"}.get(delay_at, "deadline missed")
        with pytest.raises(RuntimeError, match=message):
            card.motion._play(job, plan, False)
        assert job.sent == len(writes) == (588 if delay_at in ("repeated", "write") else 587)


def test_playback_waits_for_reply_and_reports_real_feedback(live):
    card, writes, notify, done = live
    args = dict(points_cm=PATH)
    result = card.dispatch("follow_path", args)
    assert result["status"] == "accepted"
    ident = result["action_id"]
    card.motion.response_sent("old-job")
    assert not done.wait(.05) and not writes
    assert "busy" in card.dispatch("draw", {})["error"]
    card.motion.response_sent(ident)
    assert done.wait(6)
    assert len(writes) == result["frames"]
    assert len(notify.call_args_list) == 1
    aid, status, payload = notify.call_args.args
    assert aid == ident and status == "completed" and payload["final_error_rad"] == 0
    assert not payload["dry_run"]
    assert payload["sink_counters"] == {"applied": len(writes)}
    assert payload["playback_hz"] > 0 and payload["endpoint"]["settle_ms"] <= 750
    assert payload["endpoint"]["measured_velocity_rad_s"] is None
    assert 0 < payload["peak_tracking_rad"] <= .01
    assert 0 <= payload["max_ms"]["observation_age"] <= 250
    assert card.sink is None
    assert card.dispatch("get_pose", {})["last_result"]["status"] == "completed"
    assert not card.dispatch("interrupt", {})["stopped"]
    assert card.dispatch("follow_path", dict(args, preview=True))["ok"]
    assert card.dispatch("pause", {})["state"] == "paused"
    assert not card.dispatch("follow_path", args)["ok"]


@pytest.mark.parametrize("action", ["interrupt", "stop", "pause"])
def test_cancel_blocks_delayed_acceptance(live, action):
    card, writes, notify, done = live
    result = card.dispatch("follow_path", dict(points_cm=PATH))
    card.dispatch(action, {})
    count = len(writes)
    card.motion.response_sent(result["action_id"])
    assert done.wait(2)
    assert len(writes) == count and card.frames == 0
    assert notify.call_args.args[1] == "cancelled"


@pytest.mark.parametrize("fault", ["fsm", "jump", "missed_target", "collision"])
def test_fault_latches_pause_and_never_reports_success(live, fault):
    card, writes, notify, done = live
    plan = Plan(np.tile(READY, (6, 1)), 0, 1, .03)
    card.motion.planner.plan = Mock(return_value=plan)
    response = card.dispatch("follow_path", dict(points_cm=PATH))
    if fault == "fsm":
        card.get_fsm = lambda: dict(fsm_id=801, ts=time.time())
    elif fault == "jump":
        plan.samples[0, 0] += .02
    elif fault == "collision":
        card.motion.planner.clearance = Mock(return_value=0.)
    else:
        plan.samples[:, 0] += np.arange(1, 7) * .009
        card.low_state.snapshot().message.motor_state[card.ids[0]].dq = -.002
        card.channel.publish_stream.side_effect = lambda *a, **k: True
    card.motion.response_sent(response["action_id"])
    assert done.wait(3)
    assert card.paused and notify.call_args.args[1] == "error" and not writes
    assert "error" in card.dispatch("draw", {})
    if fault == "jump":
        assert notify.call_args.args[2]["sink_counters"] == {"rejected": 1}
    if fault == "missed_target":
        assert "endpoint" in card.error
        result = notify.call_args.args[2]
        assert result["endpoint"]["joint"] == card.desc.joint_names[0]
        assert result["final_error_rad"] == pytest.approx(.054)
        assert result["endpoint"]["measured_velocity_rad_s"] == -.002
        assert result["endpoint"]["samples"] > 1
        card.channel.publish_stream.side_effect = lambda q, tau, weight: setattr(card.channel, "weight", weight) or True


def test_canvas_gear_replay_manual_confirm_draw_stop_and_restart(live):
    card, writes, notify, done = live
    card.dispatch("stop", {})
    writes.clear()
    guard = servo.ArmOwnership(card, None, [])
    tool = card.get_tool()
    # The actual actuator form sends every hidden select and no instance_id.
    selects = {k: prop["enum"][0] for k, prop in tool["inputSchema"]["properties"].items()
               if "enum" in prop and k != "action"}

    def click(action, **args):
        # Agent Core applies the stored shared gear before every canvas click.
        guard.dispatch(card, "config", {"enable_motion": True})
        return guard.dispatch(card, action, {**selects, "_tool_name": "arm_servo", **args})

    for _ in range(2):
        assert guard.dispatch(card, "config", {"enable_motion": True})["dry_run"]
        assert guard.dispatch(card, "start", {"instance_id": "card-id"})["dry_run"]
        assert click("get_pose")["enable_motion"] and not writes
        assert not click("draw")["ok"] and not writes
        assert click("draw", preview=True, laps=1)["status"] == "preview"
        assert not writes and not guard.busy()
        assert click("confirm_takeover")["owns_arms"] and guard.busy()
        assert card.get_tool()["description"] == tool["description"]
        assert not click("get_pose")["dry_run"] and writes
        writes.clear()
        assert click("draw", preview=True, laps=1)["status"] == "preview"
        assert not writes
        result = click("follow_path", points_cm=json.dumps(PATH))
        assert result["status"] == "accepted" and not result["dry_run"]
        card.motion.response_sent(result["action_id"])
        assert done.wait(6) and notify.call_args.args[1] == "completed"
        assert len(writes) == result["frames"]
        done.clear()
        assert guard.dispatch(card, "stop", {})["state"] == "idle"
        assert not guard.busy() and card.dry
        writes.clear()


def test_bad_live_config_disables_only_arm_servo(monkeypatch, capsys):
    import sys
    tree = ast.parse((G1 / "main.py").read_text(encoding="utf-8"))
    cls = next(n for n in tree.body if getattr(n, "name", "") == "G1DeviceBundle")
    env = {}
    exec(compile(ast.Module([cls], type_ignores=[]), "main.py", "exec"), env)
    monkeypatch.setitem(sys.modules, "low_state", Mock())
    device = Mock()
    device.StatePlugin = type("StatePlugin", (), {"__init__": lambda *a, **k: None})
    monkeypatch.setitem(sys.modules, "device", device)
    cfg = dict(plugins=dict(state=dict(enabled=True), mic=dict(enabled=True),
                            arm_servo=dict(enabled=True, dry_run=False), smart_motion=dict(enabled=False)))
    bundle = env["G1DeviceBundle"](cfg, "g1", Mock(), None, None, None, None)
    assert "arm_servo disabled: live arm_servo requires loco" in capsys.readouterr().out
    assert not hasattr(bundle, "_arm_servo") and bundle._arm_ownership is None
    assert device.MicPlugin.return_value in bundle._plugins


def test_bundle_http_gates_and_dry_run(monkeypatch):
    # Exercise the actual bundle dispatch and JSON-RPC code without importing DDS.
    tree = ast.parse((G1 / "main.py").read_text(encoding="utf-8"))
    nodes = [n for n in tree.body if getattr(n, "name", "") in ("G1DeviceBundle", "make_handler")]
    env = dict(BaseHTTPRequestHandler=BaseHTTPRequestHandler, json=json, _lifecycle=lifecycle)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), "main.py", "exec"), env)
    bundle = object.__new__(env["G1DeviceBundle"])
    card, _ = card_at()
    bundle._plugins = [card]
    bundle._arm_servo = card
    bundle._arm_ownership = servo.ArmOwnership(card, None, [])
    env["_bundle"] = bundle
    handler_cls = env["make_handler"]()
    done = threading.Event()
    notify = Mock(side_effect=lambda *a, **kw: done.set())
    monkeypatch.setattr(control, "acp_notify", notify)

    def post(args, host="127.0.0.1", origin=False):
        handler = object.__new__(handler_cls)
        raw = json.dumps(dict(id=1, method="tools/call", params=dict(name="arm_servo", arguments=args))).encode()
        handler.headers = {"Content-Length": str(len(raw))}
        if origin:
            handler.headers["Origin"] = "https://example.org"
        handler.path = "/mcp"
        handler.client_address = (host, 10000)
        handler.rfile = io.BytesIO(raw)
        handler._send = Mock()
        handler.do_POST()
        rpc = json.loads(handler._send.call_args.args[1])
        return rpc["error"] if "error" in rpc else json.loads(rpc["result"]["content"][0]["text"])

    with patch.object(servo, "ArmSdkChannel") as hardware:
        assert post({"action": "start", "instance_id": "abc"})["standalone"]
        for args in ({"action": "confirm_takeover"}, {"action": "config", "enable_motion": True}):
            assert post(args, origin=True)["code"] == -32600
            assert post(args, "192.0.2.1")["code"] == -32600
        draw = post(dict(action="draw", left="circle", right="custom", right_outline=DIAMOND,
                         left_size_cm=20, right_size_cm=30, speed_scale=1.2, laps=2, preview=True))
        assert draw["status"] == "preview" and draw["laps"] == 2
        assert (draw["left_size_cm"], draw["right_size_cm"]) == (20, 30) and "size_cm" not in draw
        assert draw["speed_scale"] == 1.2 and not card.frames
        args = dict(action="follow_path", points_cm=PATH)
        assert post(args, origin=True)["code"] == -32600
        assert post(args, "192.0.2.1")["code"] == -32600
        assert post(dict(args, preview=True))["status"] == "preview" and not card.frames
        result = post(args)
        assert result["status"] == "accepted" and result["dry_run"]
        assert done.wait(6)
        assert notify.call_args.args[1] == "completed" and notify.call_args.args[2]["dry_run"]
        assert result["frames"] == card.frames
        hardware.assert_not_called()
        # Future external-only actions may also return a job ID.
        card.motion = None
        bundle.dispatch = Mock(return_value={"action_id": "external"})
        assert post({"action": "info"})["action_id"] == "external"


def test_gravity_envelope_is_checked_before_acceptance_and_on_each_write(live):
    card, writes, notify, done = live
    model = card.gravity
    assert callable(model)
    plan = Plan(np.tile(READY, (4, 1)), 0, 1, .03)
    card.motion.planner.plan = Mock(return_value=plan)
    card.gravity = Mock(side_effect=[model(READY)] * 3 + [ValueError("gravity_torque_limit")])
    refused = card.dispatch("follow_path", dict(points_cm=PATH))
    assert not refused["ok"] and "gravity_torque_limit" in refused["error"]
    assert not writes and card.motion.job is None and not card.paused
    card.gravity = model
    accepted = card.dispatch("follow_path", dict(points_cm=PATH))
    assert accepted["status"] == "accepted"
    card.gravity = Mock(side_effect=ValueError("gravity_torque_limit"))
    card.motion.response_sent(accepted["action_id"])
    assert done.wait(3) and not writes
    assert card.paused and notify.call_args.args[1] == "error"
    assert "gravity_torque_limit" in card.error
    assert card.dispatch("stop", {})["state"] == "idle"
    assert card.channel is None and card.gravity is None


def test_gravity_uses_same_motor_order_and_protected_handback(live):
    card, _, _, _ = live
    sdk = card.channel
    sdk.publish_servo_position.assert_not_called()
    calls = sdk.publish_stream.call_args_list
    assert calls and calls[-1].kwargs["weight"] == 1.
    for call in calls:
        q, tau = call.args
        assert len(tau) == 10 and max(map(abs, tau)) <= 5.
        np.testing.assert_allclose(tau, card.gravity(q))
    sdk.publish_stream.reset_mock()
    sdk.publish_stream.side_effect = RuntimeError("handover failure")
    assert card.dispatch("stop", {})["state"] == "error"
    assert card.gravity is not None and card.occupies_arms()
    sdk.publish_stream.side_effect = lambda q, tau, weight: setattr(sdk, "weight", weight) or True
    assert card.dispatch("stop", {})["state"] == "idle"
    assert all(c.args[1] is None for c in sdk.publish_stream.call_args_list)
    assert not card.occupies_arms() and card.gravity is None

"""Check planned T800 wrist paths against the bundled URDF without ROS."""
import sys
import threading
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arm_actions import request
from arm_paths import Planner
from arm_servo import build_descriptor
from teleop_kinematics import T800ArmKinematics


HZ = 100
HOME = np.array([0., .35, 0., -.7, 0., 0., -.35, 0., -.7, 0.])
BODY = {i: 0. for i in range(25)}
DESCRIPTOR = build_descriptor({})


@pytest.fixture(scope="module")
def planner():
    return Planner(DESCRIPTOR, HZ)


def wrists(samples):
    # Teleop FK returns LINK_BASE coordinates. At zero J12 the waist
    # differs by the fixed Z translation from serial_t800.urdf.
    fk = T800ArmKinematics()
    return np.array([[fk.fk_arm("left", q[:5])["position"],
                      fk.fk_arm("right", q[5:])["position"]] for q in samples]) - [0., 0., .10384]


def draw(planner, **args):
    plan = planner.plan(HOME, BODY, request("draw", args), threading.Event())
    q = plan.samples
    assert q.shape[1] == 10 and np.isfinite(q).all()
    np.testing.assert_allclose(q[0], HOME)
    np.testing.assert_allclose(q[-1], q[plan.approach], atol=1e-6)
    limits = DESCRIPTOR["limits"]
    assert np.all(q >= limits["lower"]) and np.all(q <= limits["upper"])
    # Include zero velocity before the approach and after the final frame.
    padded = np.pad(q, ((3, 3), (0, 0)), mode="edge")
    for order, factor in enumerate((1., 3., 20.), 1):
        peak = abs(np.diff(padded, n=order, axis=0)).max(axis=0) * HZ**order
        assert np.all(peak <= factor * np.array(limits["max_velocity"]) + 1e-7)
    return plan


def test_batched_waist_jacobians_against_independent_teleop_fk():
    fk = T800ArmKinematics()
    q = np.stack((HOME, HOME + np.linspace(-.2, .2, 10)))
    for index, side in enumerate(("left", "right")):
        start = 5 * index
        xyz, jac = fk.wrist_jacobians(side, q[:, start:start + 5])
        np.testing.assert_allclose(xyz, wrists(q)[:, index], atol=1e-10)
        for j in range(5):
            d = np.eye(10)[start + j] * 1e-6
            numerical = (wrists(q + d) - wrists(q - d))[:, index] / 2e-6
            np.testing.assert_allclose(jac[:, :, j], numerical, atol=1e-8)


def test_distinct_sizes_two_synchronized_laps_with_sharp_square(planner):
    plan = draw(planner, left="circle", right="square", left_size_cm=12, right_size_cm=8, laps=2)
    body = plan.samples[plan.approach:]
    assert len(body) == 2 * plan.cycle_ticks + 1
    tips = wrists(body)
    np.testing.assert_allclose(planner.pose(body[0]), tips[0], atol=1e-7)
    np.testing.assert_allclose(np.ptp(tips, axis=0), [[0., .12, .12], [0., .08, .08]], atol=.001)
    yz = tips[:, :, 1:]
    yz -= (yz.max(axis=0) + yz.min(axis=0)) / 2
    angle = np.unwrap(np.arctan2(yz[:, :, 1], yz[:, :, 0]), axis=0)
    turns = abs(angle - angle[0]) / (2 * np.pi)
    np.testing.assert_allclose(turns[-1], [2., 2.], atol=.001)
    np.testing.assert_allclose(turns[len(turns) // 2], [1., 1.], atol=.01)
    np.testing.assert_allclose(np.linalg.norm(yz[:, 0], axis=1), .06, atol=.001)
    # The other hand keeps moving through all square corners and the lap seam.
    arc = yz[plan.cycle_ticks // 4:-plan.cycle_ticks // 4, 0]
    assert np.min(np.linalg.norm(np.diff(arc, axis=0), axis=1)) * HZ > .01

    # Every sample must lie on an edge and all four vertices must be
    # reached. Checking the bounding box alone would allow rounded turns.
    square = yz[:, 1]
    np.testing.assert_allclose(abs(square).max(axis=1), .04, atol=.001)
    for vertex in np.array([[-1, -1], [-1, 1], [1, 1], [1, -1]]) * .04:
        distance = np.linalg.norm(square - vertex, axis=1)
        i = distance[1:-1].argmin() + 1
        assert distance[i] < .001
        assert np.linalg.norm(square[i + 1] - square[i - 1]) * HZ / 2 < .01


def test_custom_diamond_preserves_aspect_and_held_arm(planner):
    outline = [[0., .25], [.5, .5], [1., .25], [.5, 0.]]
    plan = draw(planner, left="hold", right="custom", right_outline=outline, size_cm=10, laps=1)
    np.testing.assert_allclose(plan.samples[:, :5] - HOME[:5], 0., atol=1e-10)
    tip = wrists(plan.samples[plan.approach:])[:, 1]
    np.testing.assert_allclose(np.ptp(tip, axis=0), [0., .10, .05], atol=.002)
    yz = tip[:, 1:]
    yz -= (yz.min(axis=0) + yz.max(axis=0)) / 2
    np.testing.assert_allclose(abs(yz[:, 0]) + 2 * abs(yz[:, 1]), .05, atol=.003)


def test_speed_retimes_both_arms_without_speeding_up_approach(planner):
    slow, normal, fast = [draw(planner, laps=1, speed_scale=s) for s in (.5, 1., 2.)]
    assert 0 < fast.cycle_ticks <= normal.cycle_ticks < slow.cycle_ticks
    assert slow.cycle_ticks == pytest.approx(2 * normal.cycle_ticks, rel=.01)
    for plan, requested in ((slow, .5), (normal, 1.), (fast, 2.)):
        assert plan.approach == normal.approach
        np.testing.assert_allclose(plan.samples[:plan.approach], normal.samples[:normal.approach])
        assert 0 < plan.planned_speed_scale <= requested + .001
        assert plan.planned_speed_scale == pytest.approx(normal.cycle_ticks / plan.cycle_ticks, rel=.01)
        if plan.planned_speed_scale < requested - .02:
            assert plan.speed_limited


def test_large_draw_limits_speed_or_rejects_excess_duration_without_resizing(planner):
    plan = draw(planner, left="heart", right="figure8", size_cm=30, laps=1, speed_scale=2.)
    assert plan.speed_limited and 1. < plan.planned_speed_scale < 2.
    tips = wrists(plan.samples[plan.approach:])
    np.testing.assert_allclose(np.ptp(tips, axis=0), [[0., .30, .30]] * 2, atol=.001)
    with pytest.raises(ValueError, match="100 s"):
        draw(planner, size_cm=30, laps=5, speed_scale=.5)


def test_open_path_offsets_are_relative_to_each_measured_wrist(planner):
    points = [[0.] * 6, [0., 0., 1., 0., 0., 2.], [1., 0., 2., -1., 0., 3.]]
    spec = request("follow_path", {"points_cm": points})
    plan = planner.plan(HOME, BODY, spec, threading.Event())
    start, finish = wrists(plan.samples[[0, -1]])
    np.testing.assert_allclose((finish - start).ravel(), np.array(points[-1]) / 100, atol=.001)


def test_cancelled_or_unreachable_path_is_rejected_as_a_whole(planner):
    cancelled = threading.Event()
    cancelled.set()
    with pytest.raises(ValueError, match="cancel"):
        planner.plan(HOME, BODY, request("draw", {}), cancelled)
    # The lowered left wrist already lies near full extension.
    spec = request("follow_path", {"points_cm": [[0.] * 6, [0., 0., -15., 0., 0., 1.]]})
    with pytest.raises(ValueError, match="left.*unreachable"):
        planner.plan(HOME, BODY, spec, threading.Event())

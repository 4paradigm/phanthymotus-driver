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
DESCRIPTOR = build_descriptor({}, standalone=True)


@pytest.fixture(scope="module")
def planner():
    return Planner(DESCRIPTOR, HZ)


def wrists(samples):
    # Teleop FK returns LINK_BASE coordinates. At zero J12 the waist
    # differs by the fixed Z translation from serial_t800.urdf.
    fk = T800ArmKinematics()
    return np.array([[fk.fk_arm("left", q[:5])["position"],
                      fk.fk_arm("right", q[5:])["position"]] for q in samples]) - [0., 0., .10384]


def draw(planner, initial=HOME, **args):
    plan = planner.plan(initial, BODY, request("draw", args), threading.Event())
    q = plan.samples
    assert q.shape[1] == 10 and np.isfinite(q).all()
    np.testing.assert_allclose(q[0], initial)
    np.testing.assert_allclose(q[-1], q[plan.approach], atol=1e-6)
    limits = DESCRIPTOR["limits"]
    assert np.all(q >= limits["lower"]) and np.all(q <= limits["upper"])
    # Include zero velocity before the approach and after the final frame.
    padded = np.pad(q, ((3, 3), (0, 0)), mode="edge")
    v = np.pad(plan.velocities, ((2, 2), (0, 0)), mode="edge")
    for order, limit in enumerate((limits["max_velocity"], 12., 200.), 1):
        peak = abs(np.diff(padded, n=order, axis=0)).max(axis=0) * HZ**order
        assert np.all(peak <= np.asarray(limit) + 1e-7)
        peak = abs(np.diff(v, n=order-1, axis=0)).max(axis=0) * HZ**(order-1)
        assert np.all(peak <= np.asarray(limit) + 1e-7)
    assert not plan.velocities[[0, plan.approach, -1]].any()
    assert plan.peak_speed == pytest.approx(np.max(abs(np.diff(q, axis=0))) * HZ)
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
    plan = draw(planner, left="circle", right="square", left_size_cm=12, right_size_cm=8,
                laps=2, speed_scale=4.)
    assert not plan.speed_limited and plan.planned_speed_scale == pytest.approx(4.)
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
        assert not plan.velocities[plan.approach + i, 5:].any()
        assert plan.velocities[plan.approach + i, :5].any()


def test_custom_diamond_preserves_aspect_and_held_arm(planner):
    outline = [[0., .25], [.5, .5], [1., .25], [.5, 0.]]
    plan = draw(planner, left="hold", right="custom", right_outline=outline, size_cm=10, laps=1)
    np.testing.assert_allclose(plan.samples[:, :5] - HOME[:5], 0., atol=1e-10)
    tip = wrists(plan.samples[plan.approach:])[:, 1]
    np.testing.assert_allclose(np.ptp(tip, axis=0), [0., .10, .05], atol=.002)
    yz = tip[:, 1:]
    yz -= (yz.min(axis=0) + yz.max(axis=0)) / 2
    np.testing.assert_allclose(abs(yz[:, 0]) + 2 * abs(yz[:, 1]), .05, atol=.003)


def test_collinear_custom_stop_respects_feed_forward_jerk_at_full_speed(planner):
    # A mandatory stop in the middle of a straight edge has the same travel
    # direction on both sides. Position differences alone miss the jerk peak.
    outline = [[0., 0.], [.5, 0.], [1., 0.], [1., 1.], [0., 1.]]
    args = dict(left="custom", left_outline=outline, right="hold", size_cm=8, laps=1)
    normal = draw(planner, **args)
    fast = draw(planner, speed_scale=4., **args)
    assert fast.cycle_ticks * 4 == normal.cycle_ticks
    assert not fast.speed_limited
    v = fast.velocities[fast.approach:, :5]
    assert np.count_nonzero(~v.any(axis=1)) == 6


@pytest.mark.parametrize("cm,previous_lap_s,fast_lap_s", [(8, 5.76, 1.4), (20, 11.16, 2.35), (30, 17.72, 3.48)])
def test_speed_retimes_the_lap_without_speeding_up_approach(planner, cm, previous_lap_s, fast_lap_s):
    def one_lap(scale):
        return draw(planner, initial=np.zeros(10), size_cm=cm, laps=1, speed_scale=scale)

    normal = one_lap(1.)
    assert normal.cycle_ticks / HZ <= previous_lap_s
    assert normal.approach / HZ == pytest.approx(3.2, abs=.2)
    assert normal.planned_speed_scale == 1. and not normal.speed_limited
    for scale in (.5, 1.25, 2., 3., 3.5, 4.):
        plan = one_lap(scale)
        assert plan.approach == normal.approach
        np.testing.assert_allclose(plan.samples[:plan.approach], normal.samples[:normal.approach])
        actual = len(plan.samples) - 1 - plan.approach
        assert actual == plan.cycle_ticks and not plan.speed_limited
        assert 0 <= actual - normal.cycle_ticks / scale < 1  # round duration up to a whole frame
        assert plan.planned_speed_scale == pytest.approx(normal.cycle_ticks / actual)
        if scale == 4.:
            assert actual / HZ == pytest.approx(fast_lap_s, rel=.05)


def test_lower_speed_cap_preserves_reference_and_size_or_rejects_excess_duration(planner):
    capped = Planner(build_descriptor({"ik_max_speed_rad_s": .5}, standalone=True), HZ)
    args = dict(left="heart", right="figure8", size_cm=30, laps=1)
    normal = draw(planner, **args)
    plan = draw(capped, speed_scale=4., **args)
    assert plan.peak_speed <= .5 and plan.speed_limited
    assert 1. < plan.planned_speed_scale < 4.
    assert plan.planned_speed_scale == pytest.approx(normal.cycle_ticks / plan.cycle_ticks)
    tips = wrists(plan.samples[plan.approach:])
    np.testing.assert_allclose(np.ptp(tips, axis=0), [[0., .30, .30]] * 2, atol=.001)
    with pytest.raises(ValueError, match="100 s"):
        draw(planner, size_cm=30, laps=5, speed_scale=.5)


def test_open_path_reaches_each_pair_of_offsets_on_the_same_frame(planner):
    # Alternate which wrist travels farther to expose independent segment clocks.
    points = [[0.] * 6, [0., 0., 6., 0., 0., .5], [.5, 0., 6.5, 0., 0., 6.5], [1., 0., 7., -1., 0., 8.]]
    spec = request("follow_path", {"points_cm": points, "speed_scale": 4.})
    plan = planner.plan(HOME, BODY, spec, threading.Event())
    tips = wrists(plan.samples)
    offsets = (tips - tips[0]).reshape(-1, 6)
    errors = abs(offsets[:, None] - np.array(points) / 100).max(axis=2)
    assert np.all(np.diff(errors.argmin(axis=0)) > 0)
    assert errors.min(axis=0).max() < 1e-6 and errors[-1, -1] < 1e-6


def test_cancelled_or_unreachable_path_is_rejected_as_a_whole(planner):
    cancelled = threading.Event()
    cancelled.set()
    with pytest.raises(ValueError, match="cancel"):
        planner.plan(HOME, BODY, request("draw", {}), cancelled)
    # The lowered left wrist already lies near full extension.
    spec = request("follow_path", {"points_cm": [[0.] * 6, [0., 0., -15., 0., 0., 1.]]})
    with pytest.raises(ValueError, match="left.*unreachable"):
        planner.plan(HOME, BODY, spec, threading.Event())

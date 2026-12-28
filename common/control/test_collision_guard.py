"""A supported takeoff may consume only the payload-to-top safety margin."""

import numpy as np
import pytest

from common.control.collision_guard import (
    CapsuleSpec, CollisionGuard, ContactableObject, HeldObjectSpec, StaticObstacle,
)


TABLE = StaticObstacle("table", (0, 0, -.02), (.3, .3, .02))
YAW = np.array([[.6, -.8, 0.], [.8, .6, 0.], [0., 0., 1.]])
PANELS = tuple(StaticObstacle(f"panel_{i}", YAW @ (x, 0., -.02), (.1, .2, .02), YAW)
               for i, x in enumerate((.095, -.105)))
BOTTLE = HeldObjectSpec("left", (0, 0, 0), .11575, .032, shape="cylinder")
LIFT = [[0.], [.10]]  # The L1 bound inserts one midpoint.


def make_guard(boxes=(TABLE,), *, start=.004, middle=.034, end=.064,
               tilt=0., mid_tilt=None, drift=0., link=None, contact=()):
    def fk(q):
        i = round(q[0] * 20)
        angle = np.deg2rad(mid_tilt if i == 1 and mid_tilt is not None else tilt)
        c, s = np.cos(angle), np.sin(angle)
        tcp = np.eye(4)
        tcp[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
        tcp[:3, 3] = (drift if i == 1 else 0., 0., BOTTLE.half_length + (start, middle, end)[i])
        arm = np.eye(4)
        arm[:3, 3] = link if i == 0 and link else (.2, 0., .4)
        return {"left_tcp": tcp, "arm": arm}

    arm = CapsuleSpec("arm", (0, 0, 0), (0, 0, 0), .01)
    return CollisionGuard([arm], fk, static_obstacles=boxes, contactable=contact)


@pytest.mark.parametrize("boxes, tilt", [((TABLE,), 0), (PANELS[:1], 2), (PANELS, 180)])
def test_only_trajectory_can_lift_from_a_supported_top(boxes, tilt):
    guard = make_guard(boxes, tilt=tilt, drift=.0059)
    before = guard.check_pose(LIFT[0], holding=BOTTLE)
    assert not before.safe and before.kind == "held_object_collision"
    assert not guard.check_trajectory(LIFT[:1], holding=BOTTLE).safe
    assert guard.check_pose(LIFT[-1], holding=BOTTLE).safe
    assert guard.check_trajectory(LIFT, holding=BOTTLE).safe
    assert guard.held_object is None
    guard.set_holding(BOTTLE)
    assert guard.check_trajectory(LIFT).safe
    assert guard.check_pose(LIFT[0]) == before
    capsule = HeldObjectSpec("left", (0, 0, 0), .11575, .032)
    assert not guard.check_trajectory(LIFT, holding=capsule).safe


@pytest.mark.parametrize("params, step", [
    ({"start": 0.}, 0), ({"start": 5e-11}, 0), ({"start": -.001}, 0),
    ({"start": .001, "tilt": -2.9}, 0),  # Lower rim penetrates though cap centre clears.
    ({"middle": 0.}, 1), ({"middle": .0029}, 1),
    ({"middle": .004, "mid_tilt": 2.9}, 1),  # Rim falls >1 mm without centre motion.
    ({"drift": .0061, "middle": .010}, 1), ({"mid_tilt": -3.1}, 1), ({"mid_tilt": 180}, 1),
    ({"middle": .01, "end": .015}, 2), ({"middle": .07}, 2),
])
def test_lift_bounds_apply_to_every_sample(params, step):
    result = make_guard(**params).check_trajectory(LIFT, holding=BOTTLE, max_step_rad=1.)
    assert not result.safe and result.violating_step == step


@pytest.mark.parametrize("extra", [
    {"link": (.2, 0, .02)},  # Arm inside the same table margin.
    {"link": (.04, 0, .1)},  # Cylinder intersects robot.
    {"contact": [ContactableObject("item", (.049, 0, .01), (.01, .01, .005))]},
    {"boxes": (TABLE, StaticObstacle("table", (.054, 0, .01), (.01, .2, .005)))},
    {"boxes": (TABLE, StaticObstacle("edge", (.14, 0, -.02), (.1, .2, .02)))},
    {"boxes": (TABLE, StaticObstacle("step", (.11, 0, -.025), (.1, .2, .02)))},
    {"boxes": (TABLE, StaticObstacle("table_wing_left", (.11, 0, -.02), (.1, .2, .02)))},
])
def test_worst_table_gap_cannot_hide_a_second_collision(extra):
    guard = make_guard(**extra)
    assert guard.check_pose(LIFT[0], holding=BOTTLE).closest_pair == ("held_object", "table")
    assert guard.check_pose(LIFT[-1], holding=BOTTLE).safe
    result = guard.check_trajectory(LIFT, holding=BOTTLE)
    assert not result.safe and result.violating_step == 0


def test_side_and_underside_are_not_supports():
    ceiling = StaticObstacle("ceiling", (0, 0, .255), (.3, .3, .01))
    post = StaticObstacle("post", (0, 0, -.2), (.01, .01, .2))
    for box in (PANELS[1], ceiling, post):
        guard = make_guard([box], end=.29)
        assert guard.check_pose(LIFT[-1], holding=BOTTLE).safe
        result = guard.check_trajectory(LIFT, holding=BOTTLE)
        assert not result.safe and result.violating_step == 0


def test_overhead_marble_is_not_waived_by_table_lift():
    marble = StaticObstacle("marble_overhang_12", (0, 0, .275), (.3, .3, .01))
    guard = make_guard([TABLE, marble], end=.31)
    assert guard.check_pose(LIFT[0], holding=BOTTLE).closest_pair == ("held_object", "table")
    assert guard.check_pose(LIFT[-1], holding=BOTTLE).safe
    result = guard.check_trajectory(LIFT, holding=BOTTLE)
    assert not result.safe and result.violating_step == 1
    assert result.closest_pair == ("held_object", marble.name)


def test_wall_first_reached_mid_lift_is_not_waived():
    # Nearest side gap is 18 mm at either endpoint but 13 mm at the midpoint.
    wall = StaticObstacle("front_wall", (.06, 0, .15), (.01, .2, .2))
    guard = make_guard([TABLE, wall], drift=.005)
    result = guard.check_trajectory(LIFT, holding=BOTTLE)
    assert not result.safe and result.violating_step == 1


def test_intrusion_during_lift_still_stops_at_its_sample():
    guard = make_guard()
    reports = iter((False, True, False))
    guard.dynamic_intrusion_provider = lambda: {
        "source": "sensor", "intruded": next(reports), "min_distance_m": 0.,
    }
    result = guard.check_trajectory(LIFT, holding=BOTTLE)
    assert not result.safe and result.kind == "dynamic_intrusion" and result.violating_step == 1

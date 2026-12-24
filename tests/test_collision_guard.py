"""Analytic geometry, actuator admission, and fail-closed retreat without ROS."""

from types import SimpleNamespace

import numpy as np
import pytest

from common.control import (
    CapsuleSpec, CollisionGuard, ContactableObject, HeldObjectSpec,
    SafeBreadcrumbRetractor, StaticObstacle, Verdict,
)
from common.control.collision_guard import segment_box_distance, segment_segment_distance
from test_control_sink import FakeClock, Recorder, descriptor_dict, make_sink, message


def test_segment_pairs_skew_parallel_degenerate_and_clamped():
    start = np.zeros((5, 3))
    end = np.array([[1, 0, 0]] * 4 + [[0, 0, 0]])
    other = np.array([[.5, -1, 2], [.25, 1, 0], [2, 1, 0], [2, 3, 4], [1, 2, 2]])
    last = np.array([[.5, 1, 2], [.75, 1, 0], [2, -1, 0], [2, 3, 4], [1, 2, 2]])
    expected = [2, 1, 1, np.sqrt(26), 3]
    np.testing.assert_allclose(segment_segment_distance(start, end, other, last), expected)
    np.testing.assert_allclose(segment_segment_distance(last, other, end, start), expected)


def test_exact_corner_distance_rotated_box_intersection_and_point():
    # Closest point (1.5, 1.5, 2) is interior to the segment, beyond three faces.
    start = np.array([[0., 3, 2], [-2, 0, 0], [2, 2, 2]])
    end = np.array([[3., 0, 2], [2, 0, 0], [2, 2, 2]])
    expected = [np.sqrt(1.5), 0, np.sqrt(3)]
    half = np.ones(3)
    np.testing.assert_allclose(segment_box_distance(start, end, np.zeros(3), half), expected)
    rot = np.array([[.6, -.8, 0], [.8, .6, 0], [0, 0, 1.]])
    center = np.array([1., 3, 5])
    result = segment_box_distance(start @ rot.T + center, end @ rot.T + center, center, half, rot)
    np.testing.assert_allclose(result, expected, atol=1e-12)


def fk(q):
    tool = np.eye(4)
    tool[:3, 3] = (q[0], 0, q[1])
    return {"tool": tool, "left_tcp": tool, "torso": np.eye(4)}


def guard(tip=False, **kwargs):
    tool = CapsuleSpec("tool", (0, 0, 0), (0, .01, 0), .01, is_finger_tip=tip)
    return CollisionGuard([tool], fk, **kwargs)


def test_only_fingertips_can_touch_and_never_override_static_geometry():
    bottle = ContactableObject("bottle", (0, 0, 0), (.02, .12))
    hand = guard(tip=True, contactable=[bottle])
    result = hand.check_pose([0, 0])
    assert result.safe and result.in_contactable_approach
    assert result.recommended_speed_scale == .35 and result.max_gripper_force == 40
    assert type(result.max_gripper_force) is int
    approach = hand.check_trajectory([[0, 0], [.01, 0]])
    assert type(approach.max_gripper_force) is int and approach.max_gripper_force == 40
    for invalid in (40.0, True, 0):
        with pytest.raises(ValueError):
            ContactableObject("bad", (0, 0, 0), (.02, .12), max_gripper_force=invalid)
    assert guard(contactable=[bottle]).check_pose([0, 0]).kind == "external_collision"
    lip = StaticObstacle("lip", (0, 0, 0), (.01, .01, .01))
    fixed = guard(tip=True, contactable=[bottle], static_obstacles=[lip])
    assert fixed.check_pose([0, 0]).kind == "external_collision"
    assert all(fixed.check_pose([x, 0]).safe for x in (-.2, .2))
    swept = fixed.check_trajectory([[-.2, 0], [.2, 0]])
    assert swept.kind == "external_collision" and swept.violating_step > 0


def test_contactable_margin_is_non_tip_only_and_survives_broad_phase():
    objects = [ContactableObject("water", (0, 0, 0), (.02, .12))]
    wrist = guard(contactable=objects)
    result = wrist.check_pose([.039, 0])
    assert result.kind == "external_collision" and result.closest_pair == ("tool", "water")
    assert result.min_clearance_m == pytest.approx(-.001)
    assert wrist.check_pose([.041, 0]).safe
    tip = guard(tip=True, contactable=objects)
    assert tip.check_pose([.079, 0]).in_contactable_approach
    assert not tip.check_pose([.081, 0]).in_contactable_approach

    # 65 mm raw clearance would be culled by the 60 mm self gap without the margin.
    torso = CapsuleSpec("torso", (.175, 0, 0), (.175, .01, 0), .01)
    hand = CollisionGuard([*wrist.capsules, torso], fk, contactable=objects)
    assert hand.check_pose([.095, 0]).min_clearance_m == pytest.approx(.055)


_FLOOR = StaticObstacle("floor", (0, 0, -.01), (.3, .3, .01))


def _retreat(*gaps_mm):
    # The tool capsule has radius 10 mm; the top face is at z=0.
    return [(0., .01 + gap / 1000) for gap in gaps_mm]


def test_unloaded_retreat_slows_only_the_trajectory_and_keeps_pose_strict():
    hand = guard(static_obstacles=[_FLOOR])
    path = _retreat(.7, 9.2, 17, 35)
    before = hand.check_pose(path[0])
    assert not before.safe and not hand.check_trajectory(path[:1]).safe
    result = hand.check_trajectory(path)
    assert result.safe and 0 < result.recommended_speed_scale <= .35
    assert not result.in_contactable_approach and result.max_gripper_force is None
    assert hand.check_pose(path[0]) == before
    assert hand.check_trajectory(_retreat(.101, 9.2, 8.7, 17)).safe
    assert hand.check_trajectory(_retreat(.7, .6, 17)).safe
    assert hand.check_trajectory(_retreat(17, 35)).recommended_speed_scale == 1.


@pytest.mark.parametrize("gaps, step", [
    ((-.5, 35), 0), ((0, 35), 0), ((.05, 35), 0), ((.1, 35), 0),
    ((.15, .09, 35), 1), ((.7, .59, 35), 1),
    ((.7, 9.2, 8.9, 8.6, 35), 3),  # Peak, not previous sample.
    ((.7, 14.9), 1), ((17, 14.9, 35), 1),
])
def test_retreat_rejects_contact_deepening_or_uncleared_paths(gaps, step):
    result = guard(static_obstacles=[_FLOOR]).check_trajectory(_retreat(*gaps))
    assert not result.safe and result.violating_step == step


@pytest.mark.parametrize("margin", [0., .00002])
def test_retreat_requires_physical_clearance_even_with_tiny_margin(margin):
    floor = StaticObstacle("floor", _FLOOR.center, _FLOOR.half_extents, margin_m=margin)
    hand = guard(static_obstacles=[floor])
    path = _retreat(.05, 35)
    assert hand.check_pose(path[0]).safe and hand.check_trajectory(path[:1]).safe
    hit = hand.check_trajectory(path)
    assert not hit.safe and hit.violating_step == 0
    clear = hand.check_trajectory(_retreat(.101, 35))
    assert clear.safe and clear.recommended_speed_scale == 1.


def test_retreat_retires_culled_pairs_and_rejects_new_contacts():
    # A 50 µm self clearance culls the floor at 17 mm; wall stays active or clears.
    wall = StaticObstacle("wall", (-.01, 0, 0), (.01, .3, .3))
    fixed = [CapsuleSpec(name, (x, 1, 1), (x, 1, 1), .01)
             for name, x in (("a", 1.), ("b", 1.02005))]

    def frames(q):
        return {**fk(q), "a": np.eye(4), "b": np.eye(4)}

    hand = CollisionGuard([*guard().capsules, *fixed], frames, static_obstacles=[_FLOOR, wall])
    for side in (.02, .03):
        path = [(.0107, .0107), (side, .027), (side, .0249), (.04, .045)]
        result = hand.check_trajectory(path)
        assert not result.safe and result.violating_step == 2
        assert result.closest_pair == ("tool", "floor")
        assert result.recommended_speed_scale <= .35
    # A new entrant is not an escape; neither is a hidden 80 µm raw gap.
    entered = hand.check_trajectory([(.03, .0107), (.0249, .02), (.04, .04)])
    assert not entered.safe and entered.violating_step == 1
    lip = StaticObstacle("lip", (0, 0, -.00938), (.3, .3, .01), margin_m=0.)
    masked = CollisionGuard(hand.capsules, frames, static_obstacles=[_FLOOR, lip])
    assert not masked.check_trajectory(_retreat(.7, 35)).safe


def test_retreat_never_exempts_payload_self_or_contactable_collisions():
    path = _retreat(.7, 9.2, 17, 35)
    hand = guard(static_obstacles=[_FLOOR])
    held = HeldObjectSpec("left", (0, 0, .2), .03, .02, shape="cylinder")
    assert not hand.check_trajectory(path, holding=held).safe
    hand.set_holding(held)
    assert not hand.check_trajectory(path).safe
    assert not hand.check_trajectory(path, holding=False).safe
    torso = CapsuleSpec("torso", (.012, 0, .0255), (.012, 0, .0255), .01)
    blocked = CollisionGuard([*hand.capsules, torso], fk, static_obstacles=[_FLOOR])
    assert blocked.check_pose(path[-1]).safe
    hit = blocked.check_trajectory(path)
    assert not hit.safe and hit.violating_step == 0
    item = ContactableObject("item", (.022, 0, .011), (.005, .005, .005), .2, 18)
    scene = dict(static_obstacles=[_FLOOR], contactable=[item])
    assert not guard(**scene).check_trajectory(path).safe
    result = guard(tip=True, **scene).check_trajectory(path)
    assert result.safe and result.in_contactable_approach
    assert result.recommended_speed_scale == .2 and result.max_gripper_force == 18


def test_l1_sweep_detects_diagonal_crossing_even_for_large_requested_step():
    obstacle = StaticObstacle("edge", (0, 0, 0), (.002,) * 3, margin_m=0)
    hand = guard(static_obstacles=[obstacle])
    path = [[-.02, -.02], [.02, .02]]
    assert all(hand.check_pose(q).safe for q in path)
    result = hand.check_trajectory(path, max_step_rad=1.)
    assert result.kind == "external_collision" and result.violating_step == 1


def test_l1_budget_counts_initial_and_repeated_samples_before_fk():
    hand = guard()
    seen = []
    hand.fk = lambda q: seen.append(tuple(q)) or fk(q)
    single = [[0., 0.]]
    assert hand.check_trajectory(single).safe and len(seen) == 1
    seen.clear()
    path = single * 7998 + [[.03, -.03]]  # initial + 7997 repeats + two steps
    assert hand.check_trajectory(path).safe and len(seen) == 8000
    assert seen[-2:] == [(.015, -.015), (.03, -.03)]
    seen.clear()
    for too_many in (single + path, single * 8001, [[0., 0.], [200., -200.]],
                     [[1e308, 0.], [-1e308, 0.]]):
        with pytest.raises(ValueError, match="budget"):
            hand.check_trajectory(too_many)
    assert not seen


@pytest.mark.parametrize("shape", [None, True, False, [], "", "Cylinder", "box", "capsule "])
def test_held_shape_is_strict(shape):
    with pytest.raises(ValueError):
        HeldObjectSpec("left", (0, 0, 0), .11575, .032, shape=shape)


@pytest.mark.parametrize("bottom,margin", [(.016, .015), (.014, .015), (0., 0.)])
def test_flat_bottom_plane_margin_and_default_capsule(bottom, margin):
    plane = StaticObstacle("table", (0, 0, -.01), (.5, .5, .01), margin_m=margin)
    far = CapsuleSpec("torso", (1, 0, 0), (1, 0, 1), .02)
    hand = CollisionGuard([far], fk, static_obstacles=[plane])
    args = ("left", (0, 0, 0), .11575, .032)
    q = (0, .11575 + bottom)
    cylinder = hand.check_pose(q, holding=HeldObjectSpec(*args, shape="cylinder"))
    assert cylinder.kind == ("safe" if bottom > margin else "held_object_collision")
    assert cylinder.min_clearance_m == pytest.approx(bottom - margin, abs=1e-7)
    legacy = hand.check_pose(q, holding=HeldObjectSpec(*args))
    assert legacy == hand.check_pose(q, holding=HeldObjectSpec(*args, shape="capsule"))
    assert legacy.min_clearance_m == pytest.approx(bottom - margin - .032)


@pytest.mark.parametrize("name, row, col, invalid", [
    ("tool", 0, 0, -1.), ("tool", 1, 0, .1),
    ("left_tcp", 0, 3, np.nan), ("left_tcp", 3, 1, .1),
])
def test_external_fk_revalidates_reused_frames(name, row, col, invalid):
    frames = {"tool": np.eye(4), "left_tcp": np.eye(4)}
    frames["left_tcp"][0, 3] = .3
    hand = CollisionGuard([CapsuleSpec("tool", (0, 0, 0), (0, .01, 0), .01)], lambda q: frames)
    hand.set_holding(HeldObjectSpec("left", (0, 0, 0), .11575, .032, shape="cylinder"))
    assert hand.check_pose([0.]).safe
    frames[name][row, col] = invalid
    with pytest.raises(ValueError):
        hand.check_pose([0.])


def _fallen_bottle(*extra):
    def frames(q):
        x, gap, yaw, tilt = q
        c, s = np.cos(yaw), np.sin(yaw)
        a, b = np.cos(tilt), np.sin(tilt)
        tcp = np.eye(4)
        tcp[:3, :3] = [[c * a, -s, -c * b], [s * a, c, -s * b], [b, 0, a]]
        tcp[:3, 3] = (x, 0, .032 + gap)
        return {"torso": np.eye(4), "left_tcp": tcp}

    torso = CapsuleSpec("torso", (1, 0, 0), (1, 0, 1), .02)
    table = StaticObstacle("table", (-.16, 0, -.01), (.2, .3, .01))
    hand = CollisionGuard([torso], frames, static_obstacles=[table, *extra])
    hand.set_holding(HeldObjectSpec("left", (0, 0, 0), .11575, .032, (1, 0, 0), "cylinder"))
    return hand


def test_horizontal_lift_only_waives_the_supporting_trajectory():
    hand = _fallen_bottle()
    start, end = (0, .0005, 0, 0), (0, .045, 0, 0)
    assert not hand.check_pose(start).safe
    assert not hand.check_trajectory([start]).safe
    assert hand.check_trajectory([start, end]).safe
    assert not hand.check_trajectory([end, start]).safe
    assert not hand.check_pose(start).safe


@pytest.mark.parametrize("path", [
    [(0, 0, 0, 0), (0, .045, 0, 0)],
    [(0, -.0001, 0, 0), (0, .045, 0, 0)],
    [(0, .010, 0, .07), (0, .045, 0, .07)],  # Fixed off-horizontal tilt.
    [(0, .005, 0, .035), (0, .012, 0, .07), (0, .045, 0, .07)],  # Small turn, excessive tilt.
    [(0, .0005, 0, 0), (0, .010, .054, 0), (0, .045, 0, 0)],
    [(0, .0005, 0, 0), (.0061, .010, 0, 0), (0, .045, 0, 0)],
    [(0, .0005, 0, 0), (0, .010, 0, 0), (0, .0089, 0, 0), (0, .045, 0, 0)],
    [(0, .0005, 0, 0), (0, .015, 0, 0)],
])
def test_horizontal_lift_rejects_unsafe_paths(path):
    assert not _fallen_bottle().check_trajectory(path).safe


@pytest.mark.parametrize("name, offset, safe", [
    ("panel", .020, True), ("panel", .033, False),
    ("table_wing_left", .020, False), ("front_wall", .020, False),
])
def test_horizontal_seam_requires_segment_overlap(name, offset, safe):
    # The tile spans x=.04 to .08, clear of both endpoints and the centre.
    tile = StaticObstacle(name, (.06, offset + .05, -.01), (.02, .05, .01))
    hand = _fallen_bottle(tile)
    # Even 33 mm off the axis, the tile lies inside the 15 mm safety margin.
    assert np.hypot(offset, .0325) - .032 < tile.margin_m
    result = hand.check_trajectory([(0, .0005, 0, 0), (0, .045, 0, 0)])
    assert result.safe == safe


def test_cylinder_rounded_box_finite_face_clearance():
    # The reported rotation is rounded: the face normal is not its first column.
    shear = 8e-7
    rotation = [[1., shear, 0.], [0., 1., 0.], [0., 0., 1.]]
    wall = StaticObstacle("wall", (.5470002, 0., 0.), (.5, .5, .2), rotation)
    hand = guard(static_obstacles=[wall], held_ignore_links={"left": {"tool"}})
    held = HeldObjectSpec("left", (0., 0., 0.), .11575, .032, shape="cylinder")
    result = hand.check_pose([0., 0.], holding=held)
    expected = .0470002 / np.hypot(1., shear) - .032 - .015
    assert result.safe and result.min_clearance_m == pytest.approx(expected, abs=1e-9)


def test_rounded_box_rotation_does_not_prune_cylinder_contact():
    # Wall overlaps the rim by 225 nm; a +20 nm link gap must not hide it.
    wall = StaticObstacle("wall", (.532, 0, 0), (.5, .2, .2), np.diag([1.00000045, 1, 1]), margin_m=0.)
    torso = CapsuleSpec("torso", (-.04200002, 0, 0), (-.04200002, 0, .01), .01)
    hand = CollisionGuard([torso], fk, static_obstacles=[wall])
    held = HeldObjectSpec("left", (0, 0, 0), .11575, .032, shape="cylinder")
    hit = hand.check_pose((0, 0), holding=held)
    assert hit.kind == "held_object_collision" and hit.closest_pair == ("held_object", "wall")


def test_cylinder_contactable_margin_and_ignored_links():
    # A fingertip exemption does not make the object in its grasp a fingertip.
    tip = CapsuleSpec("tool", (0, 0, 0), (0, 0, .01), .01, is_finger_tip=True)
    box = ContactableObject("other", (0, 0, 0), (.01, .01, .01))
    hand = CollisionGuard([tip], fk, contactable=[box], held_ignore_links={"left": ["tool"]})
    held = HeldObjectSpec("left", (0, 0, 0), .11575, .032, shape="cylinder")
    hit = hand.check_pose((.051, 0), holding=held)
    assert hit.kind == "held_object_collision" and hit.closest_pair == ("held_object", "other")
    assert hit.min_clearance_m == pytest.approx(-.001, abs=1e-7)
    assert hand.check_pose((.053, 0), holding=held).safe
    assert CollisionGuard([tip], fk).check_pose((.053, 0), holding=held).kind == "held_object_collision"


@pytest.mark.parametrize("target", ["obb", "link"])
@pytest.mark.parametrize("gap", [-.0001, 0., .0001])
def test_tilted_cylinder_rim_against_corner_or_segment(target, gap):
    # Rotate the TCP, then use a non-default local axis and an offset centre.
    tcp = np.array([[.8, 0, .6, .3], [0, 1, 0, -.2], [-.6, 0, .8, .1], [0, 0, 0, 1.]])
    held = HeldObjectSpec("left", (.04, .01, -.02), .11575, .032, (.6, .8, 0), "cylinder")
    axis, u, v = np.array([.48, .8, -.36]), np.array([-.64, .6, .48]), np.array([.6, 0, .8])
    cap = np.array([.32, -.19, .06]) + .11575 * axis
    radial = np.cos(.37) * u + np.sin(.37) * v
    rim = cap + .032 * radial
    # Both solids have supporting planes normal to this direction. Their
    # separation is attained at the rim and corner (or segment interior).
    normal = .6 * axis + .8 * radial
    nearest = rim + (.015 + gap) * normal
    angles = np.arange(8192)[:, None] * (2 * np.pi / 8192)
    samples = cap + .032 * (np.cos(angles) * u + np.sin(angles) * v)
    if target == "obb":
        rot = np.array([[.6, -.8, 0], [.8, .6, 0], [0, 0, 1.]])
        half = np.array([.01, .02, .03])
        center = nearest + rot @ (np.sign(rot.T @ normal) * half)
        boxes = [StaticObstacle("corner", center, half, rot)]
        link = CapsuleSpec("torso", (1, 0, 0), (1, 0, .1), .02)
        distances = np.linalg.norm(np.maximum(abs((samples - center) @ rot) - half, 0), axis=1)
    else:
        tangent = np.cross(axis, radial)
        link = CapsuleSpec("torso", nearest - .03 * tangent, nearest + .03 * tangent, .015)
        boxes = []
        relative = samples - nearest
        distances = np.linalg.norm(relative - np.outer(relative @ tangent, tangent), axis=1)
    frames = {"left_tcp": tcp, "torso": np.eye(4)}
    hand = CollisionGuard([link], lambda q: frames, static_obstacles=boxes)
    result = hand.check_pose([0], holding=held)
    assert result.kind == ("safe" if gap > 0 else "held_object_collision")
    assert result.min_clearance_m == pytest.approx(gap, abs=1e-6)
    assert result.min_clearance_m <= distances.min() - .015 + 1e-9


def test_held_capsule_can_hit_torso_when_links_are_clear():
    torso = CapsuleSpec("torso", (0, 0, 0), (0, 0, .1), .04)
    hand = CollisionGuard([torso], fk)
    hand.set_holding(HeldObjectSpec("left", (0, 0, 0), .08, .03))
    assert hand.check_pose([0, .15], holding=False).safe
    assert hand.check_pose([0, .15]).kind == "held_object_collision"


def test_held_axis_override_applies_before_and_after_release():
    args = ("left", (0, 0, 0), .06, .02)
    for invalid in ((0, 0), (0, 0, 0), (1, 1, 0), (np.nan, 0, 0), (np.inf, 0, 0), (True, 0, 0)):
        with pytest.raises(ValueError):
            HeldObjectSpec(*args, axis_in_tcp=invalid)

    # The payload extends towards the torso only with the local X override.
    torso = CapsuleSpec("torso", (0, 0, 0), (0, 0, 0), .01)
    probe = CollisionGuard([torso], fk, held_axis_in_tcp=(0, 1, 0))
    assert probe.check_pose((0, .07), holding=HeldObjectSpec(*args)).safe
    wrist = CapsuleSpec("tool", (.15, 0, 0), (.15, .01, 0), .01)
    hand = CollisionGuard([wrist], fk, held_axis_in_tcp=(0, 1, 0))
    for held, blocked in ((HeldObjectSpec(*args), False),
                          (HeldObjectSpec(*args, axis_in_tcp=(1, 0, 0)), True)):
        assert probe.check_pose((.07, 0), holding=held).safe is not blocked
        hand.set_holding(held)
        # The returning wrist passes 70 mm to the side of the placed centre.
        plan = SafeBreadcrumbRetractor().plan_retract(
            (.2, .2), True, hand, (.12, .1), lambda q: (.2, .1))
        assert plan.manual_unload_required is blocked
        assert ("open_gripper" in [s.action for s in plan.steps]) is not blocked


def test_sink_checks_clamped_candidate_after_limits_no_latch_except_force():
    clock, motor, aborted = FakeClock(), Recorder(), []
    box = StaticObstacle("edge", (.1, 0, 0), (.01, .01, .01))
    sink = make_sink(clock, motor, descriptor_dict(force_torque=[1, 1]),
                     collision_guard=guard(static_obstacles=[box]), on_collision_abort=aborted.append)
    assert sink.submit(message(clock, [2, 0])).verdict == Verdict.REJECTED
    assert sink.submit(message(clock, [0, 0], seq=2)).applied
    result = sink.submit(message(clock, [.8, 0], seq=3))
    assert result.verdict == Verdict.ABORTED and not sink.aborted
    assert result.collision == aborted[0].to_dict()
    assert result.collision["kind"] == "external_collision"
    assert set(result.collision["closest_pair"]) == {"tool", "edge"}
    assert result.collision["min_clearance_m"] < 0 and len(motor.calls) == 1
    assert sink.submit(message(clock, [-.1, 0], seq=4)).applied
    assert sink.force_torque([2, 0]).verdict == Verdict.ABORTED and sink.aborted
    assert not sink.submit(message(clock, [-.2, 0], seq=5)).applied
    assert len(motor.calls) == 2 and len(aborted) == 1


def test_dynamic_hold_drops_command_then_resumes_without_replay():
    clock, motor, events = FakeClock(), Recorder(), []
    state = dict(intruded=True, source="scan", min_distance_m=.01)
    sink = make_sink(clock, motor, collision_guard=guard(dynamic_intrusion_provider=lambda: state),
                     on_watchdog=lambda: events.append("hold"), on_collision_abort=events.append)
    cmd = message(clock, [0, 0])
    assert sink.submit(cmd).verdict == Verdict.DROPPED
    assert sink.holding and not sink.aborted and events == ["hold"] and not motor.calls
    state["intruded"] = False
    assert not sink.submit(cmd).applied
    assert sink.submit(message(clock, [0, 0], seq=2)).applied
    assert not sink.holding and len(motor.calls) == 1


def test_guard_fault_and_guard_latency_cannot_reach_motor():
    clock, motor = FakeClock(), Recorder()

    def slow(q):
        clock.advance(101)
        return SimpleNamespace(safe=True, kind="safe")

    for check in (slow, None):
        sink = make_sink(clock, motor, collision_guard=SimpleNamespace(check_pose=check))
        assert not sink.submit(message(clock, [0, 0])).applied
    assert not motor.calls


def test_release_requires_supported_vertical_descent_and_clear_lift():
    history = SafeBreadcrumbRetractor(max_points=1)
    history.record((.9, .2), True)
    pose = [.2, .2]
    history.record(pose, True)
    pose[0] = .21
    history.record(pose, True)
    assert len(history) == 1
    hand = guard(tip=True, held_ignore_links={"left": ["tool"]})
    hand.set_holding(HeldObjectSpec("left", (0, 0, 0), .06, .02))
    args = ((.3, .2), True, hand, (0, .2))
    plan = history.plan_retract(*args, lambda q: (.2, .1) if q == (.2, .2) else None)
    assert not plan.manual_unload_required
    assert [s.action for s in plan.steps] == [
        "move", "lower_to_release", "open_gripper", "lift", "move_to_safe_home",
    ]
    assert plan.steps[1].q == plan.steps[2].q == (.2, .1)
    assert plan.steps[0].q == plan.steps[3].q == (.2, .2)
    for callback in (None, lambda q: None, lambda q: (.4, .1), lambda q: (q[0], .3)):
        plan = history.plan_retract(*args, callback)
        assert plan.manual_unload_required and plan.steps[-1].q == (0, .2)
        assert all(s.action in {"move", "move_to_safe_home"} for s in plan.steps)

    original = hand.check_trajectory
    hand.check_trajectory = lambda path, holding: (
        SimpleNamespace(safe=False, kind="external_collision") if not holding
        else original(path, holding=holding)
    )
    plan = history.plan_retract(*args, lambda q: (q[0], .1))
    assert plan.manual_unload_required and all(s.action != "open_gripper" for s in plan.steps)


def test_retract_checks_wrist_against_placed_payload_without_mutating_guard():
    # The wrist ends at the placed bottle center on the otherwise clear path home.
    wrist = CapsuleSpec("tool", (.15, 0, 0), (.15, .01, 0), .01)
    hand = CollisionGuard([wrist], fk)
    held = HeldObjectSpec("left", (0, 0, 0), .06, .02)
    hand.set_holding(held)
    hover, lower, home = (.2, .2), (.2, .1), (.05, .1)
    assert hand.check_trajectory([hover, home], holding=False).safe
    plan = SafeBreadcrumbRetractor().plan_retract(hover, True, hand, home, lambda q: lower)
    assert plan.manual_unload_required and [s.action for s in plan.steps] == ["move_to_safe_home"]
    assert hand.held_object is held and hand.contactable == ()


def test_expired_collision_holds_without_starting_recovery():
    clock, motor, events = FakeClock(), Recorder(), []
    hand = guard(static_obstacles=[StaticObstacle("edge", (0, 0, 0), (.01, .01, .01))])

    def slow(q):
        clock.advance(101)
        return hand.check_pose(q)

    sink = make_sink(clock, motor, collision_guard=SimpleNamespace(check_pose=slow),
                     on_watchdog=lambda: events.append("hold"), on_collision_abort=events.append)
    outcome = sink.submit(message(clock, [0, 0]))
    assert outcome.verdict == Verdict.DROPPED and sink.holding and not sink.aborted
    assert events == ["hold"] and not motor.calls


def test_no_partial_retraction_when_home_path_unverified():
    history = SafeBreadcrumbRetractor()
    history.record((.2, 0))
    block = StaticObstacle("wall", (0, 0, 0), (.01, .01, .01))
    hand = guard(static_obstacles=[block])
    assert not history.plan_retract((.3, 0), False, hand, (-.2, 0)).steps
    assert not history.plan_retract((.3, 0), True, hand, (.2, 0)).steps
    with pytest.raises(ValueError):
        history.record([float("nan"), 0])


def test_ignore_pair_is_symmetric_and_only_masks_self_collisions():
    tool = CapsuleSpec("tool", (0, 0, 0), (0, .01, 0), .01)
    torso = CapsuleSpec("torso", (0, 0, 0), (0, 0, .1), .04)
    links = [tool, torso]
    assert CollisionGuard(links, fk).check_pose([0, 0]).kind == "self_collision"
    ignored = [("torso", "tool")]
    assert CollisionGuard(links, fk, ignore_pairs=ignored).check_pose([0, 0]).safe
    box = StaticObstacle("wall", (0, 0, 0), (.1, .1, .1))
    system = CollisionGuard(links, fk, ignore_pairs=ignored, static_obstacles=[box])
    assert system.check_pose([0, 0]).kind == "external_collision"


def test_dynamic_intrusion_blocks_recovery_even_with_home_shortcut():
    r = SafeBreadcrumbRetractor()
    r.record((.2, 0))
    hand = guard(dynamic_intrusion_provider=lambda: {})  # provider unavailable
    plan = r.plan_retract((.3, 0), False, hand, (.4, 0))
    assert not plan.steps and "intrusion" in plan.reason

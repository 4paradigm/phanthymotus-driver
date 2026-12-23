"""Offline tip-guard regressions. No hardware or ROS imports."""
import numpy as np
import pytest

from agilex.piper.teleop_kinematics import (
    _guard_workspace, _PiperKinematics, _soft_bounds_rad, workspace_margins,
)


SITE = dict(z_min_m=.05, r_min_m=.15, r_max_m=.54)
DEMO = dict(z_min_m=.05, r_min_m=.15, base_top_m=.2, r_max_m=None)


@pytest.mark.parametrize('start, direction, min_progress', [
    ([66, 120, -168, -85, 68, 85], [0, 0, -1], 0),  # J3/J5 locked: stop rather than arc
    ([0, 101.8, -162.7, 0, 67.9, 0], [0, 0, -1], .4),
    ([0, 80, -75, 0, 40, 0], [0, 0, -1], .2),
    ([0, 80, -75, 0, 40, 0], [1, 0, 0], .1),
    ([0, 80, -75, 0, 40, 0], [0, 1, 0], .1),
    ([0, 80, -75, 0, 40, 0], [1, 1, -1], .1),
])
def test_preview_keeps_original_line_or_stops(start, direction, min_progress):
    kin = _PiperKinematics()
    lo, hi = _soft_bounds_rad([(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-120, 120)], 2)
    q = np.radians(start)
    origin, rot, _ = kin.fk_and_jacobian(q)
    target = origin
    axis = direction / np.linalg.norm(direction)
    progress = 0.
    for _ in range(300):
        q, tip, _, target, rot, applied, guards, *_ = kin.step(
            q, target, rot, (*(.08 * axis), 0, 0, 0), .02, lo, hi, **DEMO)
        if any(g in ('floor_guard', 'base_guard', 'reach_guard') for g in guards):
            assert min(workspace_margins(tip, **DEMO).values()) >= -1e-9
            break
        along = (tip - origin) @ axis
        assert along >= progress - 1e-10
        assert np.linalg.norm(tip - origin - along * axis) <= .0005
        progress = along
    assert progress >= min_progress
    if not min_progress:
        assert 'path_guard' in guards and not any(applied)


def test_preview_cap_blocks_side_and_top_but_not_overhead():
    for pos, velocity, blocked in [
        ((.151, 0, .1), (-.05, 0, 0), True),
        ((.1, 0, .201), (0, 0, -.05), True),
        ((.1, 0, .2), (0, 0, .05), False),
        ((.05, .01, .44), (0, -.05, 0), False),
    ]:
        result, guards = _guard_workspace(np.array(pos), (*velocity, 0, 0, 0), .05, **DEMO)
        assert ('base_guard' in guards) == blocked
        assert result[:3] == ((0, 0, 0) if blocked else velocity)


@pytest.mark.parametrize('start, velocity', [
    ([139.57549, 9.88198, -66.04195, -45.51239, 67.9614, 72.2332], [0, -.05, 0]),
    ([0, 80, -75, 0, 40, 0], [.05, 0, 0]),
])
def test_preview_crosses_center_or_old_sphere(start, velocity):
    kin = _PiperKinematics()
    lo, hi = _soft_bounds_rad([(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-120, 120)], 2)
    q = np.radians(start)
    target, rotation, _ = kin.fk_and_jacobian(q)
    for _ in range(150):
        q, tip, _, target, rotation, _, guards, _, _ = kin.step(
            q, target, rotation, (*velocity, 0, 0, 0), .02, lo, hi, **DEMO)
        assert np.all(lo <= q) and np.all(q <= hi)
        assert min(workspace_margins(tip, **DEMO).values()) >= -1e-9
        assert 'reach_guard' not in guards
    if velocity[1]:
        assert tip[1] < 0
    else:
        assert workspace_margins(tip, **SITE)['reach_guard'] < -.03


@pytest.mark.parametrize('pos, velocity, guard', [
    ([.3, 0, .051], [0, .02, -.05], 'floor_guard'),
    ([.151, 0, .3], [-.05, 0, .02], 'base_guard'),
    ([.539, 0, .123], [.05, 0, .02], 'reach_guard'),
])
def test_next_tick_preserves_tangent_and_allows_retreat(pos, velocity, guard):
    pos = np.array(pos)
    twist = (*velocity, 0, 0, 0)
    projected, guards = _guard_workspace(pos, twist, .05, **SITE)
    assert guard in guards
    assert np.linalg.norm(projected[:3]) == pytest.approx(.02)
    assert workspace_margins(pos + .05 * np.array(projected[:3]), **SITE)[guard] >= 0
    reverse = tuple(-v for v in twist)
    assert _guard_workspace(pos, reverse, .05, **SITE) == (reverse, [])


@pytest.mark.parametrize('pose', [
    [7.65, 34.48, -55.95, 5.43, 64.4, 8.52],
    [9.18, 35.1, -55.95, 3.99, 63.52, 9.99],
    [-9.39, 11.92, -42.29, .97, 41.9, -3.23],
    [-9.054, 6.818, -69.107, .578, 33.446, -2.832],
])
def test_tip_margins_across_axes_and_reversals(pose):
    kin = _PiperKinematics()
    lo, hi = _soft_bounds_rad([(-149.995, 149.995), (0, 179.909), (-169.997, 0),
                               (-99.981, 99.981), (-69.901, 69.901), (-120, 120)], 2)
    directions = list(np.eye(6)) + [np.array([1, 1, 0, 0, 0, 0]), np.array([1, 0, -1, 0, 0, 0])]
    for axis in directions:
        for sign in (-1, 1):
            q = np.radians(pose)
            tip, rotation, _ = kin.fk_and_jacobian(q)
            target = tip
            twist = axis * sign * np.array([.05]*3 + [.3]*3)
            for tick in range(48):
                if tick == 40:
                    twist = -twist
                old = workspace_margins(tip, **SITE)
                q, tip, _, target, rotation, *_ = kin.step(q, target, rotation, twist, .05, lo, hi, **SITE)
                assert np.all(lo <= q) and np.all(q <= hi)
                for name, margin in workspace_margins(tip, **SITE).items():
                    assert margin >= min(0., old[name]) - 1e-9, (name, axis, sign, tick)


def test_direction_change_reanchors_instead_of_path_guard_deadlock():
    kin = _PiperKinematics()
    lo, hi = _soft_bounds_rad([(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-120, 120)], 2)
    q = np.radians([0, 80, -75, 0, 40, 0])
    pos, rot, _ = kin.fk_and_jacobian(q)
    stale_target = pos + np.array([0.0, 0.0008, 0.0])  # 0.8 mm off-axis from previous Y motion
    q, tip, _, tgt, _, applied, guards, *_ = kin.step(
        q, stale_target, rot, (0.05, 0.0, 0.0, 0.0, 0.0, 0.0), 0.05, lo, hi, **SITE)
    assert 'path_guard' not in guards
    assert applied[0] > 0.04 and tip[0] > pos[0] + 0.001


def test_diagonal_push_on_base_wall_slides_tangentially_without_path_guard():
    kin = _PiperKinematics()
    lo, hi = _soft_bounds_rad([(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-120, 120)], 2)
    q = np.radians([-17.65, 11.45, -42.02, -16.05, 40.49, 12.03])
    pos, rot, _ = kin.fk_and_jacobian(q)
    target = pos.copy()
    start = pos.copy()
    for _ in range(5):
        old_margin = workspace_margins(pos, **SITE)['base_guard']
        q, pos, rot, target, _, applied, guards, *_ = kin.step(
            q, target, rot, (-0.02, 0.05, 0.0, 0.0, 0.0, 0.0), 0.05, lo, hi, **SITE)
        assert 'base_guard' in guards and 'path_guard' not in guards
        assert np.linalg.norm(applied[:3]) > 0.02
        assert workspace_margins(pos, **SITE)['base_guard'] >= min(0.0, old_margin) - 1e-9
    assert np.linalg.norm(pos - start) > 0.005

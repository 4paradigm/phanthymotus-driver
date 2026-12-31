"""Offline tip-guard regressions. No hardware or ROS imports."""
import numpy as np
import pytest

from agilex.piper.teleop_kinematics import (
    _guard_workspace, _PiperKinematics, _soft_bounds_rad, path_reference, workspace_margins,
)


SITE = dict(z_min_m=.05, r_min_m=.15, r_max_m=.54)
DEMO = dict(z_min_m=.05, r_min_m=.15, base_top_m=.2, r_max_m=None)


def test_jacobian_matches_finite_differences_for_each_joint():
    kin = _PiperKinematics()
    q = np.radians([18, 16.5, -45.8, -52.2, 26.1, 47.7])
    p, rotation, jac = kin.fk_and_jacobian(q)
    for i, dq in enumerate(np.eye(6) * 1e-6):
        plus, rp, _ = kin.fk_and_jacobian(q + dq)
        minus, rm, _ = kin.fk_and_jacobian(q - dq)
        omega = (rp - rm) @ rotation.T / 2e-6
        np.testing.assert_allclose(jac[:3, i], (plus - minus) / 2e-6, atol=1e-8)
        np.testing.assert_allclose(jac[3:, i], omega[[2, 0, 1], [1, 2, 0]], atol=1e-8)
    with pytest.raises(ValueError):
        kin.fk_and_jacobian(q[:-1])
    with np.errstate(all='raise'):
        assert path_reference(p, p, p, np.zeros(3), .05) is None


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


@pytest.mark.parametrize('start', [
    [7.65, 34.48, -55.95, 5.43, 64.4, 8.52],
    [0, 65, -55, 0, 20, 0],
])
def test_pure_rotation_keeps_reference_through_retries_and_reversals(start):
    from agilex.piper.teleop_kinematics import CROSS_TRACK_M, _log_so3

    kin = _PiperKinematics()
    lo, hi = _soft_bounds_rad([(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-120, 120)], 2)
    q = np.radians(start)
    pivot, initial, _ = kin.fk_and_jacobian(q)
    target, rotation = pivot.copy(), initial
    for sign in (1, -1):
        for _ in range(40):
            q, tip, actual, target, rotation, *_ = kin.step(
                q, target, rotation, (0, 0, 0, 0, 0, .15 * sign), .05, lo, hi, **SITE)
            assert np.linalg.norm(tip - pivot) <= CROSS_TRACK_M
            np.testing.assert_allclose(target, pivot, atol=1e-12)
        if start[0] == 0 and sign == 1:
            assert _log_so3(actual @ initial.T)[2] > .2


def test_preview_cap_blocks_side_and_top_but_not_overhead():
    for pos, velocity, blocked, expected in [
        ((.151, 0, .1), (-.05, 0, 0), True, (0, 0, 0)),
        ((.1, 0, .201), (0, 0, -.05), True, (0, 0, 0)),
        ((.1, 0, .2), (-.05, 0, -.02), True, (-.05, 0, 0)),
        ((.1, 0, .2), (0, 0, .05), False, (0, 0, .05)),
        ((.05, .01, .44), (0, -.05, 0), False, (0, -.05, 0)),
    ]:
        result, guards = _guard_workspace(np.array(pos), (*velocity, 0, 0, 0), .05, **DEMO)
        assert ('base_guard' in guards) == blocked
        assert result[:3] == expected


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


def test_clik_vertical_precision_and_position_priority_limit_yield():
    def slew(current, target, dt, lin_accel=0.60, ang_accel=2.00):
        out = []
        for i, (cur, tgt) in enumerate(zip(current, target)):
            limit = (lin_accel if i < 3 else ang_accel) * dt
            out.append(cur + max(-limit, min(limit, tgt - cur)))
        return tuple(out)

    kin = _PiperKinematics()
    lo, hi = _soft_bounds_rad([(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-120, 120)], 2)
    q = np.radians([0.0, 80.0, -75.0, 0.0, 40.0, 0.0])
    target, rot, _ = kin.fk_and_jacobian(q)
    tip = target
    applied = (0.0,) * 6
    x0, y0 = tip[0] * 1000.0, tip[1] * 1000.0
    dt = 0.02

    # Rise past J5=+68 deg soft limit: active-set projection locks J5, yields wrist pitch,
    # and keeps climbing straight along (x0, y0) until the 540 mm reach sphere instead of stalling early.
    saw_j5_yield = False
    for _ in range(180):
        slewed = slew(applied, (0.0, 0.0, 0.08, 0.0, 0.0, 0.0), dt)
        q, tip, rot, target, _, applied, guards, limited, _ = kin.step(q, target, rot, slewed, dt, lo, hi, **SITE)
        if 'joint_limit_guard' in guards and 'J5' in limited:
            saw_j5_yield = True
        if 'reach_guard' in guards:
            break
    assert saw_j5_yield
    assert tip[2] * 1000.0 > 450.0
    assert abs(tip[0] * 1000.0 - x0) < 1.5
    assert abs(tip[1] * 1000.0 - y0) < 1.5

    # Drop straight down >400 mm to the 50 mm floor; J5 releases immediately with zero windup.
    # Allow a brief slew reversal from the reach sphere tangent, then verify <0.5 mm straightness.
    for _ in range(8):
        slewed = slew(applied, (0.0, 0.0, -0.08, 0.0, 0.0, 0.0), dt)
        q, tip, rot, target, _, applied, guards, limited, _ = kin.step(q, target, rot, slewed, dt, lo, hi, **SITE)
    x_line, y_line = tip[0] * 1000.0, tip[1] * 1000.0
    max_xy = 0.0
    for _ in range(320):
        slewed = slew(applied, (0.0, 0.0, -0.08, 0.0, 0.0, 0.0), dt)
        q, tip, rot, target, _, applied, guards, limited, _ = kin.step(q, target, rot, slewed, dt, lo, hi, **SITE)
        xy = ((tip[0] * 1000.0 - x_line) ** 2 + (tip[1] * 1000.0 - y_line) ** 2) ** 0.5
        max_xy = max(max_xy, xy)
        if 'floor_guard' in guards:
            break
    assert 'floor_guard' in guards
    assert tip[2] * 1000.0 >= 50.0
    assert not any(applied)
    assert max_xy < 0.5
    assert limited == []

    # Lifting back up (+Z) must work immediately with zero rebound.
    z_floor = tip[2] * 1000.0
    for _ in range(15):
        slewed = slew(applied, (0.0, 0.0, 0.08, 0.0, 0.0, 0.0), dt)
        q, tip, rot, target, _, applied, guards, limited, _ = kin.step(q, target, rot, slewed, dt, lo, hi, **SITE)
    assert tip[2] * 1000.0 > z_floor + 8.0
    assert 'floor_guard' not in guards

    # Push straight outward (+X) until hitting reach sphere; retracting must work.
    for _ in range(160):
        slewed = slew(applied, (0.08, 0.0, 0.0, 0.0, 0.0, 0.0), dt)
        q, tip, rot, target, _, applied, guards, limited, _ = kin.step(q, target, rot, slewed, dt, lo, hi, **SITE)
    assert 'reach_guard' in guards
    x_wall = tip[0] * 1000.0
    for _ in range(15):
        slewed = slew(applied, (-0.08, 0.0, 0.0, 0.0, 0.0, 0.0), dt)
        q, tip, rot, target, _, applied, guards, limited, _ = kin.step(q, target, rot, slewed, dt, lo, hi, **SITE)
    assert tip[0] * 1000.0 < x_wall - 8.0


def test_kinematics_reuses_user_motion_rotation_and_euler():
    from agilex.piper import teleop_kinematics as tk
    from agilex.piper.user_motion import euler, rotation

    assert not hasattr(tk, '_rot_rpy')
    assert not hasattr(tk, '_mat_to_rpy_deg')
    # Nominal and near-gimbal-lock round-trips use user_motion's convention.
    for rpy_deg in ((15.0, -30.0, 45.0), (0.0, 90.0, 0.0), (0.0, -90.0, 0.0)):
        mat = np.asarray(rotation(rpy_deg), dtype=float)
        rebuilt = np.asarray(rotation(euler(mat)), dtype=float)
        assert np.allclose(mat, rebuilt, atol=1e-9)
    kin = _PiperKinematics()
    _, rot, _ = kin.fk_and_jacobian(np.radians([0.0, 80.0, -75.0, 0.0, 40.0, 0.0]))
    assert np.allclose(rot, np.asarray(rotation(euler(rot)), dtype=float), atol=1e-9)


def test_blocked_pure_rotation_reports_actual_guard_without_path_guard(monkeypatch):
    kin = _PiperKinematics()
    lo, hi = _soft_bounds_rad([(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-120, 120)], 2)

    # (a) Real pose where pure pitch is suppressed by floor_guard in _step.
    q_ws = np.radians([1.8, 140.18, -119.03, 52.68, 3.49, -82.82])
    pos_ws, rot_ws, _ = kin.fk_and_jacobian(q_ws)
    ws = dict(z_min_m=0.154528, r_min_m=0.15, r_max_m=0.65)
    *_, applied, guards, _, _ = kin.step(q_ws, pos_ws, rot_ws, (0.0, 0.0, 0.0, 0.0, 0.35, 0.0), 0.05, lo, hi, **ws)
    assert not any(applied)
    assert 'floor_guard' in guards and 'path_guard' not in guards

    # (b) Real pose with J4/J5/J6 at upper soft limits: pure roll reports joint_limit_guard without path_guard.
    q_jl = np.radians([0.0, 80.0, -75.0, 98.0, 68.0, 118.0])
    pos_jl, rot_jl, _ = kin.fk_and_jacobian(q_jl)
    *_, applied, guards, limited, _ = kin.step(q_jl, pos_jl, rot_jl, (0.0, 0.0, 0.0, 0.35, 0.0, 0.0), 0.05, lo, hi, **SITE)
    assert not any(applied)
    assert 'joint_limit_guard' in guards and 'path_guard' not in guards
    assert limited

    # (c) When _step suppresses pure rotation due to ik_residual, keep that guard.
    def fake_step(q_rad, tgt_pos, tgt_rot, twist, dt, lo_r, hi_r, pos, rot, jac, smin, workspace):
        return q_rad, pos, rot, pos.copy(), rot.copy(), (0.0,) * 6, ['ik_residual'], [], smin

    monkeypatch.setattr(kin, '_step', fake_step)
    *_, applied, guards, _, _ = kin.step(q_ws, pos_ws, rot_ws, (0.0, 0.0, 0.0, 0.0, 0.0, 0.15), 0.05, lo, hi, **SITE)
    assert not any(applied)
    assert 'ik_residual' in guards and 'path_guard' not in guards
    monkeypatch.undo()

    # (d) Real pose where _step returns a nonzero rotation candidate rejected by follows_pivot -> still path_guard.
    q_pivot = np.radians([7.65, 34.48, -55.95, 5.43, 64.4, 8.52])
    pos_p, rot_p, _ = kin.fk_and_jacobian(q_pivot)
    *_, applied, guards, _, _ = kin.step(q_pivot, pos_p, rot_p, (0.0, 0.0, 0.0, 0.0, 0.0, 0.15), 0.05, lo, hi, **SITE)
    assert not any(applied)
    assert 'path_guard' in guards


@pytest.mark.parametrize('ry,blocked', [(0., True), (.25, False)])
def test_pure_rotation_at_joint_limit_must_follow_requested_axis(ry, blocked):
    import math
    from agilex.piper.teleop_control import _arm_request, _slew_twist
    from agilex.piper.teleop_kinematics import CROSS_TRACK_M, MAX_ORIENT_TIP_SPEED_M_S, _log_so3

    kin = _PiperKinematics()
    lo, hi = _soft_bounds_rad([(-150, 150), (0, 180), (-170, 0), (-100, 100), (-69.901, 69.901), (-120, 120)], 2)
    q_deg = (-20.5, 35.7, -25.1, -98.0, -18.7, 94.4)
    q = np.radians(q_deg)
    pivot, rot, _ = kin.fk_and_jacobian(q)
    request = _arm_request((0.0, 0.0, 0.0, 0.0, ry * .35, 0.35), q_deg[0], 0.35)
    vel = _slew_twist((0.0,) * 6, request, 0.05, 0.6, 2.0, vector_rotation=True)
    # Fixed fingertip pivot (base/Roll/trim contract): reject off-axis motion when J4 locks.
    _, tip, after, _, _, applied, guards, limited, _ = kin.step(
        q, pivot, rot, vel, 0.05, lo, hi, tool_tilt=False, max_step_rad=math.radians(1.5), **SITE)
    assert 'joint_limit_guard' in guards and 'J4' in limited
    if blocked:
        assert 'path_guard' in guards and not any(applied)
        np.testing.assert_array_equal(after, rot)
    else:
        assert 'path_guard' not in guards
        assert np.linalg.norm(tip - pivot) <= CROSS_TRACK_M
        req_w = np.asarray(vel[3:])
        assert float(_log_so3(after @ rot.T) @ req_w) > 0.0
        assert float(np.linalg.norm(applied[3:])) <= float(np.linalg.norm(req_w)) + 1e-6

    # Wrist-anchored orientation priority (tool_tilt=True): stays on axis with bounded tip sweep.
    _, tip_t, after_t, _, _, applied_t, guards_t, limited_t, _ = kin.step(
        q, pivot, rot, vel, 0.05, lo, hi, tool_tilt=True, max_step_rad=math.radians(1.5), **SITE)
    assert 'joint_limit_guard' in guards_t and 'J4' in limited_t and 'path_guard' not in guards_t
    assert np.linalg.norm(tip_t - pivot) <= MAX_ORIENT_TIP_SPEED_M_S * 0.05 + 5e-4
    req_w = np.asarray(vel[3:])
    delta_t = _log_so3(after_t @ rot.T)
    req_dir = req_w / float(np.linalg.norm(req_w))
    travel_t = float(delta_t @ req_dir)
    assert travel_t > 0.0
    assert math.degrees(math.atan2(float(np.linalg.norm(delta_t - travel_t * req_dir)), travel_t)) < 1.0
    assert float(np.linalg.norm(applied_t[3:])) <= float(np.linalg.norm(req_w)) + 1e-6


@pytest.mark.parametrize('sign', [-1, 1])
def test_soft_margin_does_not_snap_or_deepen_and_can_retreat(sign):
    from agilex.piper.teleop_control import _arm_request, _coordinated_target

    kin = _PiperKinematics()
    bounds = [(-150, 150), (0, 180), (-170, 0), (-100, 100), (-69.901, 69.901), (-120, 120)]
    lo, hi = _soft_bounds_rad(bounds, 2)
    q = (6.13, 16.03, -46.91, 2.69, 69.49 * sign, 15.35)
    pivot, rot, _ = kin.fk_and_jacobian(np.radians(q))
    ws = dict(z_min_m=.01, r_min_m=.15, r_max_m=.56, base_top_m=.22)
    for direction in (0, -1, 1):
        req = _arm_request((0., 0., 0., 0., direction * sign * .1, 0.), q[0], .35)
        result = kin.step(np.radians(q), pivot, rot, req, .05, lo, hi,
                          tool_tilt=True, max_step_rad=np.radians(1.5), **ws)
        target, _ = _coordinated_target(np.degrees(result[0]), q, q, bounds, 1.5, 4.)
        assert 0 <= sign * (q[4] - target[4]) <= 1.5
        assert np.max(np.abs(np.degrees(result[0]) - q)) <= 1.5 + 1e-8
        if not direction:
            assert target == q
        if direction == 1:
            assert sign * target[4] < 69.49
    assert np.degrees(hi[4]) == pytest.approx(67.901)
    assert np.degrees(lo[4]) == pytest.approx(-67.901)


def test_simultaneous_reach_and_arm_tilt_reaches_vertical_down_without_path_guard():
    import math
    from agilex.piper.teleop_control import _arm_request, _coordinated_target, _slew_twist

    kin = _PiperKinematics()
    bounds = [(-150, 150), (0, 180), (-170, 0), (-100, 100), (-69.901, 69.901), (-120, 120)]
    lo, hi = _soft_bounds_rad(bounds, 2.0)
    ws = dict(z_min_m=0.01, r_min_m=0.15, r_max_m=0.56, base_top_m=0.22)
    cap_rad = math.radians(1.5)
    q = (-3.98, 7.98, -29.39, -30.46, 63.45, -27.42)
    p, r, _ = kin.fk_and_jacobian(np.radians(q))
    ref, rot = p.copy(), r.copy()
    v = (0.0,) * 6
    for tk in range(140):
        p, r, _ = kin.fk_and_jacobian(np.radians(q))
        bm = workspace_margins(p, **ws)
        j1r = math.radians(q[0])
        u_r = np.array([math.cos(j1r), math.sin(j1r), 0.0])
        u_t = np.array([-u_r[1], u_r[0], 0.0])
        vx = 0.06 if p[0] < 0.27 else 0.0
        vz = -0.06 if p[2] > 0.08 else 0.0
        # Pull RY down (-1) while reaching; after reaching, level lateral J4 roll with RX.
        ry = -1.0 if float(r[:, 2] @ u_r) > 0.02 else 0.0
        rx = max(-1.0, min(1.0, float(r[:, 2] @ u_t) * 4.0)) if tk >= 80 else 0.0
        req = _arm_request((vx, 0.0, vz, 0.0, ry * 0.35, rx * 0.35), q[0], 0.35)
        vel = _slew_twist(v, req, 0.05, 0.6, 2.0, vector_rotation=True)
        tgt, _, _, ref2, rot2, app, guards, _, _ = kin.step(
            np.radians(q), ref, rot, vel, 0.05, lo, hi, tool_tilt=True, max_step_rad=cap_rad, **ws)
        assert 'path_guard' not in guards
        nxt, scale = _coordinated_target(np.degrees(tgt), q, q, bounds, 1.5, 4.0)
        pos, r_next, _ = kin.fk_and_jacobian(np.radians(nxt))
        assert np.all(lo - 1e-4 <= np.radians(nxt)) and np.all(np.radians(nxt) <= hi + 1e-4)
        for name, margin in workspace_margins(pos, **ws).items():
            assert margin >= min(0.0, bm[name]) - 1e-5
        v = tuple(float(x * scale) for x in app)
        q, ref, rot = nxt, ref2, r_next if scale < 1 else rot2
    _, r_end, _ = kin.fk_and_jacobian(np.radians(q))
    tilt_end = math.degrees(math.acos(float(np.clip(-r_end[2, 2], -1.0, 1.0))))
    assert tilt_end < 5.0


def test_arm_orientation_priority_avoids_wrist_counter_spin_and_recruits_arm_at_j5_limit():
    import math
    from agilex.piper.teleop_control import _arm_request, _coordinated_target, _slew_twist
    from agilex.piper.teleop_kinematics import _log_so3

    kin = _PiperKinematics()
    bounds = [(-150, 150), (0, 180), (-170, 0), (-100, 100), (-69.901, 69.901), (-120, 120)]
    lo, hi = _soft_bounds_rad(bounds, 2.0)
    ws = dict(z_min_m=0.01, r_min_m=0.15, r_max_m=0.56, base_top_m=0.22)
    cap_rad = math.radians(1.5)

    def rollout(q0, ry, ticks, vx=0.0):
        q = q0
        p0, r0, _ = kin.fk_and_jacobian(np.radians(q0))
        ref, rot = p0.copy(), r0.copy()
        v = (0.0,) * 6
        max_tip_speed = 0.0
        min_tilt = 180.0
        for _ in range(ticks):
            p, r, _ = kin.fk_and_jacobian(np.radians(q))
            bm = workspace_margins(p, **ws)
            req = _arm_request((vx, 0.0, 0.0, 0.0, ry * 0.35, 0.0), q[0], 0.35)
            vel = _slew_twist(v, req, 0.05, 0.6, 2.0, vector_rotation=True)
            tool_tilt = (vx == 0.0)
            tgt, pn, _, ref2, rot2, app, guards, _, _ = kin.step(
                np.radians(q), ref, rot, vel, 0.05, lo, hi,
                tool_tilt=tool_tilt, max_step_rad=cap_rad, **ws)
            assert 'path_guard' not in guards
            if tool_tilt:
                assert np.allclose(ref2, pn)
            nxt, scale = _coordinated_target(np.degrees(tgt), q, q, bounds, 1.5, 4.0)
            pos, r_next, _ = kin.fk_and_jacobian(np.radians(nxt))
            assert np.all(lo - 1e-4 <= np.radians(nxt)) and np.all(np.radians(nxt) <= hi + 1e-4)
            for name, margin in workspace_margins(pos, **ws).items():
                assert margin >= min(0.0, bm[name]) - 1e-5
            max_tip_speed = max(max_tip_speed, float(np.linalg.norm(pos - p)) / 0.05)
            min_tilt = min(min_tilt, math.degrees(math.acos(float(np.clip(-r_next[2, 2], -1.0, 1.0)))))
            v = tuple(float(x * scale) for x in app)
            q, ref, rot = nxt, pos.copy() if tool_tilt else ref2, r_next if scale < 1 else rot2
        p_end, r_end, _ = kin.fk_and_jacobian(np.radians(q))
        return q, p0, r0, p_end, r_end, max_tip_speed, min_tilt, ref

    # (a) #018 09:41:19 pose near J5 singularity: RY=+1 rotates >50 deg without J4/J6 counter-spin.
    q0_a = (-3.9, 67.3, -42.6, 29.7, 16.1, -32.6)
    qa, _, r0_a, _, re_a, vmax_a, _, _ = rollout(q0_a, 1.0, 60)
    assert math.degrees(float(np.linalg.norm(_log_so3(re_a @ r0_a.T)))) > 50.0
    assert abs(qa[3] - q0_a[3]) + abs(qa[5] - q0_a[5]) < 30.0
    assert vmax_a <= 0.205

    # (b) #018 09:41:10 pose at J5=+67.8 deg limit: RY=-1 recruits J2/J3 and crosses vertical down
    # in the J1 arm plane (z.u_r crosses 0; remaining ~7.9 deg is the untouched lateral u_t offset).
    q0_b = (-3.9, 87.6, -79.6, 8.7, 67.8, -7.2)
    qb, _, r0_b, _, re_b, _, min_tilt_b, _ = rollout(q0_b, -1.0, 40)
    j1r_b = math.radians(q0_b[0])
    u_r_b = np.array([math.cos(j1r_b), math.sin(j1r_b), 0.0])
    assert float(r0_b[:, 2] @ u_r_b) > 0.30 and float(re_b[:, 2] @ u_r_b) < -0.25
    assert min_tilt_b < 8.5
    assert abs(qb[1] - q0_b[1]) > 5.0 and abs(qb[2] - q0_b[2]) > 5.0

    # (c) Right-stick -> left-stick handoff: zero snap-back after wrist-anchored tilt.
    qc, _, _, pc, _, _, _, ref_c = rollout(q0_a, 1.0, 20)
    assert np.allclose(ref_c, pc)
    _, _, _, pc2, _, _, _, _ = rollout(qc, 0.0, 10, vx=0.06)
    assert pc2[0] - pc[0] > 0.02


def test_arm_orientation_priority_tip_speed_cap_and_floor_guard():
    import math
    from agilex.piper.teleop_control import _arm_request
    from agilex.piper.teleop_kinematics import MAX_ORIENT_TIP_SPEED_M_S, MAX_STEP_RAD

    kin = _PiperKinematics()
    bounds = [(-150, 150), (0, 180), (-170, 0), (-100, 100), (-69.901, 69.901), (-120, 120)]
    lo, hi = _soft_bounds_rad(bounds, 2.0)

    # (a) Boosted pure right-stick rotation hits MAX_ORIENT_TIP_SPEED_M_S shrink cap without path_guard.
    q_a = np.radians((-3.9, 67.3, -42.6, 29.7, 16.1, -32.6))
    p0_a, r0_a, _ = kin.fk_and_jacobian(q_a)
    ws_a = dict(z_min_m=0.01, r_min_m=0.15, r_max_m=0.56, base_top_m=0.22)
    req_a = _arm_request((0.0, 0.0, 0.0, 0.0, 1.0, 0.0), -3.9, 1.0)
    _, pn_a, _, _, _, app_a, guards_a, _, _ = kin.step(
        q_a, p0_a, r0_a, req_a, 0.05, lo, hi, tool_tilt=True, max_step_rad=MAX_STEP_RAD, **ws_a)
    assert any(app_a) and 'path_guard' not in guards_a
    assert float(np.linalg.norm(pn_a - p0_a)) / 0.05 <= MAX_ORIENT_TIP_SPEED_M_S + 0.005

    # (b) Pure tool_tilt pitching down into floor_guard blocks without misreporting path_guard.
    q_b = np.radians((0.0, 80.0, -75.0, 0.0, 40.0, 0.0))
    p0_b, r0_b, _ = kin.fk_and_jacobian(q_b)
    ws_b = dict(z_min_m=float(p0_b[2]) - 1e-4, r_min_m=0.15, r_max_m=0.65)
    req_b = _arm_request((0.0, 0.0, 0.0, 0.0, -0.35, 0.0), 0.0, 0.35)
    _, _, _, _, _, app_b, guards_b, _, _ = kin.step(
        q_b, p0_b, r0_b, req_b, 0.05, lo, hi, tool_tilt=True, max_step_rad=math.radians(1.5), **ws_b)
    assert not any(app_b)
    assert 'floor_guard' in guards_b and 'path_guard' not in guards_b

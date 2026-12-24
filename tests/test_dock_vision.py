"""Unit tests for the V-guide-block line fitting (numpy-free).

Synthetic V-shaped point sets verify RANSAC two-line fit, vertex and bisector,
plus sanity filters. On-robot reference constants are pinned for the controller.
"""

import math

import pytest

from rokae.helios_home import dock_vision as dv


class P:
    __slots__ = ("x", "y", "z")

    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z


def make_v(vertex_x=-0.76, vertex_y=-0.05, half_angle_deg=20, length=0.25,
           noise=0.0, seed=0):
    """V opening toward +x (toward base); vertex at (vx, vy).

    Upper face runs up-right (~+half_angle from +x), lower face down-right.
    Matches on-robot faces ~71 deg and ~112 deg, bisector ~92 deg.
    """
    import random
    rng = random.Random(seed)
    pts = []
    for sign in (+1, -1):
        ang = math.radians(sign * half_angle_deg)  # +/- from +x axis
        dx, dy = math.cos(ang), sign * abs(math.sin(ang))
        for t_i in range(1, 21):
            t = length * t_i / 20.0
            px = vertex_x + dx * t
            py = vertex_y + dy * t
            pz = 0.3
            if noise:
                px += rng.gauss(0, noise)
                py += rng.gauss(0, noise)
            pts.append((px, py, pz))
    return pts

def test_fit_symmetric_v_vertex_and_bisector():
    pts = make_v(vertex_x=-0.76, vertex_y=-0.05, half_angle_deg=20, noise=0.002)
    f = dv.compute_features([P(*p) for p in pts])
    assert f["apex_x"] is not None
    assert abs(f["apex_x"] - (-0.76)) < 0.04
    assert abs(f["apex_y"] - (-0.05)) < 0.03
    assert f["bis"] is not None
    # included angle ~2*half_angle = 40 deg
    assert abs(f["inc"] - 40.0) < 8.0


def test_fit_is_noise_robust():
    for seed in range(5):
        pts = make_v(vertex_y=0.0, half_angle_deg=20, noise=0.006, seed=seed)
        f = dv.compute_features([P(*p) for p in pts])
        assert f["apex_y"] is not None
        assert abs(f["apex_y"] - 0.0) < 0.04
        assert f["bis"] is not None


def test_floor_points_below_roi_are_ignored():
    pts = make_v(vertex_y=0.0, half_angle_deg=20, noise=0.001)
    floor = [(x, 0.6, 0.02) for x in (-0.6, -0.65, -0.7)]
    f = dv.compute_features([P(*p) for p in pts + floor])
    assert f["apex_y"] is not None and abs(f["apex_y"]) < 0.04


def test_too_few_points_returns_none():
    f = dv.compute_features([P(-0.6, 0.0, 0.3), P(-0.7, 0.1, 0.3)])
    assert f["apex_y"] is None


def test_atomic_write(tmp_path):
    path = str(tmp_path / "vision.json")
    dv._atomic_write(path, {"apex_y": -0.046, "bis": 92.8})
    import json
    assert json.load(open(path))["apex_y"] == -0.046
    assert not (tmp_path / "vision.json.tmp").exists()


def test_onrobot_references_pinned():
    assert -0.08 < dv.APEX_Y_REF < -0.01
    assert 88.0 < dv.BISECTOR_REF < 98.0


def test_bisector_tracks_rotation():
    """Rotating the V by ~10 deg shifts the fitted bisector by ~10 deg."""
    p0 = make_v(noise=0.001, seed=1)
    # Rotate all points about vertex by 10 degrees
    import math as _m
    vx, vy = -0.76, -0.05
    a = _m.radians(10)
    p1 = []
    for x, y, z in p0:
        rx = vx + (x - vx) * _m.cos(a) - (y - vy) * _m.sin(a)
        ry = vy + (x - vx) * _m.sin(a) + (y - vy) * _m.cos(a)
        p1.append((rx, ry, z))
    f0 = dv.compute_features([P(*q) for q in p0])
    f1 = dv.compute_features([P(*q) for q in p1])
    if f0["bis"] is not None and f1["bis"] is not None:
        d = abs(f1["bis"] - f0["bis"]) % 180
        d = min(d, 180 - d)
        assert 5.0 < d < 15.0


def test_main_installs_logsafe_before_sdk_import():
    """dock_vision is a spawned child with inherited stderr; it must install
    the atomic log writer before importing the vendor SDK (review finding)."""
    import inspect
    src = inspect.getsource(dv.main)
    log_pos = src.find("logsafe.install()")
    sdk_pos = src.find("import py_client_common")
    assert log_pos != -1, "main() must call logsafe.install()"
    assert sdk_pos != -1
    assert log_pos < sdk_pos, "logsafe.install() must precede SDK import"


def make_wide_v(apex=(-0.80, -0.046), rays=(70, -70), length=0.25, noise=0.003,
                seed=0):
    """On-robot geometry: faces at ~70/110 deg (acute line angle ~40 deg)."""
    import random
    rng = random.Random(seed)
    pts = []
    for a in rays:
        a = math.radians(a)
        for i in range(1, 80):
            t = length * i / 80
            pts.append((apex[0] + math.cos(a) * t + rng.gauss(0, noise),
                        apex[1] + math.sin(a) * t + rng.gauss(0, noise),
                        rng.uniform(0.15, 0.45)))
    return pts


def make_wall(x=-1.0, noise=0.003, seed=1):
    import random
    rng = random.Random(seed)
    return [(x + rng.gauss(0, noise), -0.39 + 0.68 * i / 150, rng.uniform(0.15, 0.45))
            for i in range(150)]


def test_wide_v_vertex_is_unbiased():
    """Vertex refit removes the near-apex bias of sequential RANSAC."""
    ys = []
    for seed in range(10):
        f = dv.compute_features([P(*p) for p in make_wide_v(noise=0.003, seed=seed)])
        assert f["valid"]
        ys.append(f["apex_y"])
    mean = sum(ys) / len(ys)
    assert abs(mean - (-0.046)) < 0.002
    assert max(ys) - min(ys) < 0.015


def test_wall_behind_dock_does_not_capture_fit():
    pts = make_wide_v(apex=(-1.2, 0.0)) + make_wall(x=-1.32)
    f = dv.compute_features([P(*p) for p in pts])
    assert f["valid"]
    assert abs(f["apex_x"] - (-1.2)) < 0.01
    assert abs(f["apex_y"]) < 0.01


def test_wall_or_clutter_alone_is_rejected():
    import random
    rng = random.Random(4)
    clutter = [(rng.uniform(-1.3, -0.5), rng.uniform(-0.35, 0.25), 0.3)
               for _ in range(300)]
    for pts in (make_wall(), clutter):
        f = dv.compute_features([P(*p) for p in pts])
        assert f["valid"] is False
        assert f["apex_y"] is None
        assert f["reject"]


def test_wrong_included_angle_is_rejected():
    # Two faces meeting at 90 deg (e.g. a box corner) are not the dock.
    f = dv.compute_features([P(*p) for p in make_wide_v(rays=(45, -45))])
    assert f["valid"] is False


def test_filter_requires_agreeing_frames():
    filt = dv.FeatureFilter()
    good = {"valid": True, "apex_x": -0.8, "apex_y": -0.046, "bis": 92.8}
    bad = {"valid": False, "reject": "no_v_shape"}
    assert filt.update(good)["stable"] is False          # 1 frame
    filt.update(good)
    assert filt.update(good)["stable"] is True           # 3 agreeing frames
    # One outlier frame is absorbed by the robust (MAD) check ...
    jump = dict(good, apex_y=0.05)
    assert filt.update(jump)["stable"] is True
    # ... but a window that genuinely disagrees is not stable.
    filt3 = dv.FeatureFilter()
    for y in (-0.10, 0.0, -0.10, 0.0, -0.05):
        out = filt3.update(dict(good, apex_y=y))
    assert out["stable"] is False
    # Mostly invalid frames -> not stable.
    filt2 = dv.FeatureFilter()
    for f in (good, bad, bad, good, bad):
        out = filt2.update(f)
    assert out["stable"] is False


def test_roi_env_override(monkeypatch):
    saved = (dv.VX_LO, dv.VX_HI, dv.VY_LO, dv.VY_HI, dv.VZ_LO, dv.VZ_HI)
    try:
        monkeypatch.setenv("HELIOS_DOCK_ROI", "-1.0,-0.5,-0.3,0.3,0.1,0.4")
        dv._apply_roi_env()
        assert (dv.VX_LO, dv.VX_HI) == (-1.0, -0.5)
        monkeypatch.setenv("HELIOS_DOCK_ROI", "garbage")
        dv._apply_roi_env()
        assert (dv.VX_LO, dv.VX_HI) == (-1.0, -0.5)
    finally:
        dv.VX_LO, dv.VX_HI, dv.VY_LO, dv.VY_HI, dv.VZ_LO, dv.VZ_HI = saved


def test_v_found_in_heavy_clutter():
    import random
    rng = random.Random(0)
    pts = []
    for k in range(4):
        pts += make_wide_v(apex=(-1.0, 0.0), seed=k)
    pts += make_wall(x=-1.12) * 3
    pts += [(rng.uniform(-2, 0), rng.uniform(-1, 1), rng.uniform(-0.1, 1))
            for _ in range(20000)]
    f = dv.compute_features([P(*p) for p in pts])
    assert f["valid"]
    assert abs(f["apex_x"] - (-1.0)) < 0.02
    assert abs(f["apex_y"]) < 0.015


def test_filter_stays_stable_while_base_moves():
    """On-robot regression: strafing moves the apex ~5 mm/frame; the old
    max-min gate (15 mm) rejected every window and the dock went blind."""
    filt = dv.FeatureFilter()
    out = None
    for k in range(10):
        out = filt.update({"valid": True, "apex_x": -0.8,
                           "apex_y": -0.09 + 0.005 * k, "bis": 96.0 - 0.4 * k})
    assert out["stable"] is True
    assert abs(out["apex_y"] - (-0.09 + 0.005 * 7)) < 0.006   # median lags 2 frames


@pytest.mark.parametrize("apex", [(-1.45, 0.30), (-1.45, -0.35), (-0.95, 0.35),
                                  (-1.15, -0.30)])
def test_dock_moved_by_hand_stays_inside_roi(apex):
    """A dock moved ~0.3 m sideways / along the axis is still fitted (the old
    -0.40..0.30 m lateral window lost it)."""
    pts = make_wide_v(apex=apex, rays=(71, -71), length=0.29)
    f = dv.compute_features([P(*p) for p in pts])
    assert f["valid"], f
    assert abs(f["apex_x"] - apex[0]) < 0.015
    assert abs(f["apex_y"] - apex[1]) < 0.015


def test_face_colinear_with_far_panel_is_still_a_v():
    """One face's extension lines up with a panel 0.5 m away (seen on the
    recorded clouds once the ROI was widened): the unbounded RANSAC line
    used to cross the vertex and be rejected as an X/T junction."""
    apex = (-1.13, 0.27)
    pts = make_wide_v(apex=apex, rays=(79, -68), length=0.29)
    a = math.radians(79)
    pts += [(apex[0] - math.cos(a) * t, apex[1] - math.sin(a) * t, 0.3)
            for t in [0.45 + 0.4 * i / 120 for i in range(120)]]
    f = dv.compute_features([P(*p) for p in pts])
    assert f["valid"], f
    assert abs(f["apex_x"] - apex[0]) < 0.015
    assert abs(f["apex_y"] - apex[1]) < 0.015


def test_x_junction_at_vertex_still_rejected():
    """Lines that really cross at the vertex are not a V."""
    pts = make_wide_v(apex=(-1.0, 0.0), rays=(70, -70, 250, -250), length=0.25)
    f = dv.compute_features([P(*p) for p in pts])
    assert not f["valid"]


def test_frame_clock_measures_queue_backlog_despite_clock_offset():
    """SDK stamps are ~17 s off the container clock; the lag is the excess
    over the best observed arrival, so a growing SDK queue is measured."""
    clk = dv.FrameClock()
    offset = 17.3          # VMR clock ahead of ours
    # fresh frames: 15 Hz, 60 ms transport
    for i in range(10):
        stamp = 100.0 + i / 15.0
        lag = clk.lag(int((stamp + offset) * 1e9), stamp + 0.06)
        assert lag < 0.01
    # backlog: arrival 2 s after capture
    stamp = 101.0
    assert abs(clk.lag(int((stamp + offset) * 1e9), stamp + 2.06) - 2.0) < 0.01
    assert clk.lag(None, 5.0) is None


def test_frame_clock_floor_follows_clock_step():
    clk = dv.FrameClock(window=20)
    for i in range(20):
        clk.lag(int((50.0 + i) * 1e9), 10.0 + i)          # offset -40
    for i in range(25):                                    # clock stepped +1 s
        lag = clk.lag(int((80.0 + i) * 1e9), 39.0 + i)     # offset -41
    assert lag < 0.01


def test_restart_policy_constants():
    """Queue delay grows ~0.55 s/s on the robot; restart well before the
    worker's tracker window (4 s) would be exceeded."""
    assert 0.5 < dv.RESTART_LAG_S < 3.0
    assert dv.RESTART_EXIT == 75

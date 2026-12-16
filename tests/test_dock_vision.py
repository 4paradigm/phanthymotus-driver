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

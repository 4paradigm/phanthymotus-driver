"""Unit tests for the standalone rear-dock perception features.

No numpy / no robot: synthetic point sets in the calibrated windows verify the
feature extraction, plus the on-robot-observed reference values are pinned as
regression constants for the纠偏 controller.
"""

import math

import pytest

from rokae.helios_home import dock_vision as dv


class P:
    __slots__ = ("x", "y", "z")

    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z


def test_y_median_tracks_lateral_offset():
    # A vertical slab of points at y=+0.05 vs y=-0.05 in the narrow window.
    def slab(y0):
        return [P(x, y0 + (0.01 if i % 2 else -0.01), 0.2)
                for x in (-0.8, -0.7, -0.6) for i in range(20)]

    base = dv.compute_features(slab(0.0))["y_median"]
    right = dv.compute_features(slab(0.05))["y_median"]
    left = dv.compute_features(slab(-0.05))["y_median"]
    assert base is not None
    assert right > base + 0.03
    assert left < base - 0.03


def test_principal_angle_detects_rotation():
    # Charger face is a WIDE band along Y (narrow in X) -> principal axis ~90 deg.
    flat = [P(-0.7 + (i % 5) * 0.01, y, 0.2)
            for y in (-0.7, -0.4, -0.1, 0.2, 0.5) for i in range(10)]
    a_flat = dv.compute_features(flat)["main_angle"]
    assert a_flat is not None and abs(a_flat - 90.0) < 5.0

    # Tilted band -> angle shifts away from 90 by a clear amount.
    tilted = [P(-0.7 - y * 0.5 + (i % 5) * 0.01, y, 0.2)
              for y in (-0.7, -0.4, -0.1, 0.2, 0.5) for i in range(10)]
    a_tilt = dv.compute_features(tilted)["main_angle"]
    assert a_tilt is not None and abs(a_tilt - a_flat) > 5.0


def test_windows_ignore_far_and_high_points():
    pts = [P(-3.0, 0.0, 0.2), P(-0.7, 0.0, 3.0), P(-0.7, 3.0, 0.2)]
    f = dv.compute_features(pts)
    # None of those points are in the calibrated rear-corridor windows.
    assert f["y_median"] is None
    assert f["main_angle"] is None


def test_atomic_write(tmp_path):
    path = str(tmp_path / "vision.json")
    dv._atomic_write(path, {"y_median": -0.07, "main_angle": 90.2})
    import json
    assert json.load(open(path))["y_median"] == -0.07
    assert not (tmp_path / "vision.json.tmp").exists()


def test_onrobot_references_pinned():
    """Aligned reference constants used by the纠偏 controller."""
    # From 5-frame on-robot capture at perfect dock.
    assert -0.09 < dv.Y_REF < -0.05
    assert 88.0 < dv.ANGLE_REF < 92.0

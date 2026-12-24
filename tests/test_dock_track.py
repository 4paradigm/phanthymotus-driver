"""Map-frame dock tracker: fusion, gating, reset, occlusion hold."""

import math
import random

from rokae.helios_home import dock_track as dt


def test_base_map_roundtrip():
    pose = (1.2, -0.4, math.radians(37))
    mx, my, phi = dt.base_to_map(pose, -0.8, 0.03, 93.0)
    ax, ay, bis = dt.map_to_base(pose, mx, my, phi)
    assert abs(ax + 0.8) < 1e-9 and abs(ay - 0.03) < 1e-9 and abs(bis - 93.0) < 1e-9


def test_detections_from_moving_base_coincide_in_map():
    """The same static dock seen from different poses fuses to one point."""
    dock = (0.0, 0.0, math.radians(92.8))
    tr = dt.DockTracker()
    for k in range(10):
        pose = (1.3 - 0.03 * k, 0.02 * math.sin(k), math.radians(2 * math.cos(k)))
        ax, ay, bis = dt.map_to_base(pose, *dock)
        tr.add(k * 0.1, *dt.base_to_map(pose, ax, ay, bis))
    est = tr.estimate(1.0)
    assert est is not None and est["n"] == 10
    assert math.hypot(est["x"], est["y"]) < 1e-6


def test_fusion_reduces_noise():
    rng = random.Random(1)
    tr = dt.DockTracker()
    errs_single = []
    for k in range(25):
        x, y = rng.gauss(0, 0.005), rng.gauss(0, 0.005)
        errs_single.append(abs(y))
        tr.add(k * 0.06, x, y, math.radians(92.8) + rng.gauss(0, 0.008))
    est = tr.estimate(25 * 0.06)
    assert est is not None
    assert abs(est["y"]) < 0.0025          # ~sigma/sqrt(n) * 1.25
    assert est["std_m"] < 0.003


def test_outlier_rejected_then_consistent_shift_resets():
    tr = dt.DockTracker(reset_after=5)
    for k in range(10):
        tr.add(k * 0.1, 0.0, 0.0, 1.6)
    assert tr.add(1.05, 0.2, 0.0, 1.6) is False          # single outlier
    assert abs(tr.estimate(1.1)["x"]) < 1e-9
    for k in range(5):                                    # localization jump
        tr.add(1.2 + 0.1 * k, 0.06, 0.0, 1.6)
    assert tr.resets == 1
    tr.add(1.8, 0.06, 0.0, 1.6)
    tr.add(1.9, 0.06, 0.0, 1.6)
    assert abs(tr.estimate(1.9)["x"] - 0.06) < 1e-9


def test_hold_through_occlusion_then_expire():
    tr = dt.DockTracker(hold_s=2.0)
    for k in range(6):
        tr.add(k * 0.1, 0.0, 0.0, 1.6)
    assert tr.estimate(0.5 + 1.5) is not None             # occluded 1.5 s
    assert tr.estimate(0.5 + 2.5) is None                 # too long


def test_disagreeing_detections_are_not_confident():
    rng = random.Random(3)
    tr = dt.DockTracker(gate_m=1.0, gate_deg=90)
    for k in range(12):
        tr.add(k * 0.1, rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05), 1.6)
    assert tr.estimate(1.2) is None

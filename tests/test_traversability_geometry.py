import math
import zlib

import numpy as np
import pytest

from common.traversability.geometry import analyze_depth, decode_depth


K = dict(fx=420.0, fy=420.0, cx=319.5, cy=239.5, width=640, height=480)
CAMERA_ORIGIN = (0.0, 0.0, 0.85)
UP = (0.0, 0.0, 1.0)


def encode(depth):
    return zlib.compress(np.rint(depth * 1000).astype("<u2").tobytes(), 1)


def scene(kind, seed=0):
    """Ray intersections with surveyed near and far surfaces in base coordinates."""
    rng = np.random.default_rng(seed)
    u, v = np.meshgrid(np.arange(640), np.arange(480), sparse=True)
    forward = (v - K["cy"]) / K["fy"] * -0.5 + math.sqrt(0.75)
    left = -(u - K["cx"]) / K["fx"]
    down = 0.5 + (v - K["cy"]) / K["fy"] * math.sqrt(0.75)
    depth = np.broadcast_to(0.85 / np.maximum(down, 0.01), (480, 640)).copy()
    x = depth * forward
    y = depth * left
    front = 1.24 + rng.uniform(-0.07, 0.1)
    center = 0.15 + rng.uniform(-0.10, 0.10)
    zone = (x >= front) & (abs(y - center) < 0.15)
    if kind == "pit":
        depth[zone & (x < front + 0.25)] = 0
    elif kind == "edge":
        # Open sector bounded by two rays through the measured frontier.
        edge_depth = front * math.sqrt(0.75) + 0.85 * 0.5
        depth[(x >= front) & (abs(left * edge_depth - center) < 0.15)] = 0
    elif kind in ("drop", "step"):
        difference = 0.25 if kind == "drop" else 0.12
        lower_depth = (0.85 + difference) / np.maximum(down, 0.01)
        visible = zone & ((x < front + 0.014) if kind == "drop" else True)
        depth[zone] = 0
        depth[visible] = np.broadcast_to(lower_depth, depth.shape)[visible]
    depth = np.where(depth > 0, depth + rng.normal(0, 0.0007, depth.shape), depth)
    return encode(depth), front, center


# Columns are the optical right, down and forward axes expressed in base_link.
ROTATION = ((0.0, -0.5, math.sqrt(0.75)),
            (-1.0, 0.0, 0.0),
            (0.0, -math.sqrt(0.75), -0.5))


def scan(payload, **overrides):
    params = dict(intrinsics=K, camera_to_output=(ROTATION, CAMERA_ORIGIN),
                  up=UP, frame="base_link", stamp=42.0)
    return analyze_depth(payload, **(params | overrides))


def test_flat_ground_and_strict_zlib_contract():
    payload, _, _ = scene("flat")
    assert decode_depth(payload).shape == (480, 640)
    result = scan(payload)
    assert result["ok"] and result["stamp"] == 42.0
    assert result["ground"]["height_m"] == pytest.approx(0, abs=0.002)
    assert result["slope"]["max_deg"] < 0.1
    assert result["hazards"] == result["traversable"] == []
    for bad in (payload[:-1], payload + b"tail", b"invalid",
                zlib.compress(bytes(614399)), zlib.compress(bytes(614401))):
        assert scan(bad) == {"ok": False, "reason": "bad_depth_format"}


@pytest.mark.parametrize("kind", ["flat", "pit", "drop", "edge", "step"])
def test_surveyed_scenes(kind):
    hits = false_alarms = 0
    for seed in range(10):
        payload, front, center = scene(kind, seed)
        result = scan(payload)
        assert result["ok"], result
        if kind == "flat":
            false_alarms += bool(result["hazards"])
            assert seed or not result["hazards"]
            continue
        bearing = math.degrees(math.atan2(center, front))
        distance = math.hypot(front, center)
        matches = [event for event in result["hazards"] if event["kind"] == kind]
        good = [event for event in matches
                if abs(event["bearing_deg"] - bearing) < (0.2 * abs(bearing) if bearing else 2)
                and abs(event["range_m"] - distance) < 0.2 * distance]
        if seed == 0:
            assert good, result
        hits += bool(good)
        for event in good:
            assert 0 < event["confidence"] <= 1
            if kind in ("pit", "edge"):
                assert event["height_delta_m"] is None
                assert event["width_m"] == pytest.approx(0.30, rel=0.2)
            else:
                assert event["height_delta_m"] == pytest.approx(
                    0.25 if kind == "drop" else 0.12, abs=0.015)
    if kind == "flat":
        assert false_alarms <= 1
    else:
        assert hits >= 9


def test_ground_and_calibration_failures_return_only_reason():
    payload, _, _ = scene("flat")
    assert scan(payload, intrinsics=None) == {"ok": False, "reason": "no_intrinsics"}
    assert scan(payload, up=None) == {"ok": False, "reason": "no_ground_reference"}
    assert scan(payload, up=(1, 0, 0)) == {"ok": False, "reason": "no_ground_reference"}
    assert scan(encode(np.zeros((480, 640)))) == {"ok": False, "reason": "no_ground_reference"}
    assert scan(encode(np.full((480, 640), 4.1))) == {"ok": False, "reason": "too_far"}


def test_slope_from_a_measured_incline():
    angle = math.radians(8)
    v = np.arange(480)[:, None]
    down = 0.5 + (v - K["cy"]) / K["fy"] * math.sqrt(0.75)
    forward = math.sqrt(0.75) - 0.5 * (v - K["cy"]) / K["fy"]
    axial = 0.85 / np.maximum(down + math.tan(angle) * forward, 0.02)
    result = scan(encode(np.broadcast_to(axial, (480, 640))))
    assert result["ok"], result
    assert result["ground"]["pitch_deg"] == pytest.approx(8, abs=0.1)
    assert result["slope"]["max_deg"] == pytest.approx(8, abs=0.1)
    assert result["slope"]["at_bearing_deg"] == pytest.approx(0, abs=0.1)
    assert result["hazards"] == []


def test_camera_relative_fallback_uses_camera_origin_and_supplied_up():
    payload, _, _ = scene("flat")
    result = scan(payload, frame="camera_link", camera_to_output=None,
                  up=(-0.5, 0.0, math.sqrt(0.75)))
    assert result["ok"] and result["frame"] == "camera_link"
    assert result["ground"]["height_m"] == pytest.approx(-0.85 / math.sqrt(0.75), abs=0.002)
    assert scan(payload, camera_to_output=None) == {
        "ok": False, "reason": "no_ground_reference"}


def test_out_of_range_returns_do_not_count_as_missing_ground():
    payload, _, _ = scene("pit")
    depth = decode_depth(payload)
    depth[depth == 0] = 4.1
    result = scan(encode(depth))
    assert result["ok"] and not result["hazards"]


def test_no_return_terminal_distinguishes_edge_from_closed_pit():
    pit, _, _ = scene("pit")
    edge, _, _ = scene("edge")
    assert [event["kind"] for event in scan(pit)["hazards"]] == ["pit"]
    assert [event["kind"] for event in scan(edge)["hazards"]] == ["edge"]

    # Keep the zero run inside the calibrated range but add a nonzero return
    # at its far end, outside the ROI. It is neither an open edge nor a pit.
    depth = decode_depth(edge)
    flat, _, _ = scene("flat")
    beyond_range = decode_depth(flat) > 4.0
    depth[beyond_range & (depth == 0)] = 4.5
    assert scan(encode(depth))["hazards"] == []

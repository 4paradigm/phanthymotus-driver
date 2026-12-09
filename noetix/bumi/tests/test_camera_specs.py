"""Unit tests for Bumi's Navi-facing `motus.camera/1` and static `body_mount`."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]
for p in (str(ROOT), str(REPO)):
    if p not in sys.path:
        sys.path.insert(0, p)

import camera_specs


def test_declare_includes_static_ground_projected_body_mount_for_navi():
    decls = camera_specs.declare(
        "depth", "/bumi/camera/depth", "image/depth-zlib",
        namespace="bumi", epoch="e-test",
    )
    assert len(decls) == 1
    vendor = decls[0]["vendor"]
    assert vendor["frame_id"] == "bumi_rgb_optical"
    assert vendor["clock_id"] == "host_realtime"
    assert vendor["timestamp_semantics"] == "source_capture_mapped"
    assert vendor["clock_reference"] == {
        "domain_id": "bumi",
        "clock_id": "host_realtime",
        "timestamp_basis": "host_realtime",
    }

    mount = vendor["body_mount"]
    assert mount["schema"] == "motus.camera_mount/1"
    assert mount["mode"] == "static"
    assert mount["parent_frame"] == "base_link"
    assert mount["origin"] == "ground_projected"
    assert mount["child_frame"] == "bumi_rgb_optical"
    assert mount["length_unit"] == "m"
    assert mount["transform_direction"] == "body_from_camera"
    assert mount["epoch"] == "e-test"
    assert mount["version"] == "configured_mount_v1"
    assert mount["status"] == "available"
    assert mount["accuracy_validated"] is False

    mat = mount["matrix"]
    assert len(mat) == 4 and all(len(r) == 4 for r in mat)
    assert math.isclose(mat[2][3], 0.9, abs_tol=1e-9)
    # Optical +Z maps to [cos(10 deg), 0, -sin(10 deg)]
    assert math.isclose(mat[0][2], math.cos(math.radians(10.0)), abs_tol=1e-5)
    assert math.isclose(mat[1][2], 0.0, abs_tol=1e-5)
    assert math.isclose(mat[2][2], -math.sin(math.radians(10.0)), abs_tol=1e-5)


def test_custom_body_frame_does_not_claim_ground_projected_origin():
    decls = camera_specs.declare(
        "depth", "/bumi/camera/depth", "image/depth-zlib",
        namespace="bumi", body_frame="pelvis",
    )
    mount = decls[0]["vendor"]["body_mount"]
    assert mount["parent_frame"] == "pelvis"
    assert "origin" not in mount


def test_invalid_mount_config_omits_body_mount_without_crashing():
    for bad_pose in (
        {"translation": [0.0, 0.0], "quaternion": [0, 0, 0, 1]},
        {"translation": [0.0, 0.0, 0.9], "quaternion": [0.0, 0.0, 0.0, 2.0]},
        {"translation": [0.0, 0.0, 0.9], "quaternion": [float("nan"), 0.0, 0.0, 1.0]},
        {"translation": [0.0, float("inf"), 0.9], "quaternion": [0.0, 0.0, 0.0, 1.0]},
    ):
        decls = camera_specs.declare(
            "depth", "/bumi/camera/depth", "image/depth-zlib",
            namespace="bumi", mount_config=bad_pose,
        )
        assert len(decls) == 1
        assert "body_mount" not in decls[0]["vendor"]


def test_map_frame_stamp_ns_maps_realsense_source_capture_time():
    import types
    from visual_odometry_contract import ClockMap

    cmap = ClockMap()
    base_ns = 1_796_788_000_000_000_000

    f1 = types.SimpleNamespace(
        get_timestamp=lambda: 1000.0,
        get_frame_timestamp_domain=lambda: "timestamp_domain.hardware_clock",
    )
    f2 = types.SimpleNamespace(
        get_timestamp=lambda: 1033.333,
        get_frame_timestamp_domain=lambda: "timestamp_domain.hardware_clock",
    )
    # First frame establishes hardware_clock -> host_realtime offset; second frame
    # advances strictly by source delta (33.333 ms), even if arrival is jittered.
    s1 = camera_specs.map_frame_stamp_ns(f1, cmap, base_ns)
    s2 = camera_specs.map_frame_stamp_ns(f2, cmap, base_ns + 45_000_000)
    assert s1 == base_ns
    assert s2 == base_ns + 33_333_000


def test_map_frame_stamp_ns_rejects_unmappable_frames_instead_of_substituting_arrival():
    import types
    from visual_odometry_contract import ClockMap

    cmap = ClockMap()
    base_ns = 1_796_788_000_000_000_000

    bad_domain = types.SimpleNamespace(
        get_timestamp=lambda: 1000.0,
        get_frame_timestamp_domain=lambda: "timestamp_domain.unknown_clock",
    )
    bad_nan = types.SimpleNamespace(
        get_timestamp=lambda: float("nan"),
        get_frame_timestamp_domain=lambda: "timestamp_domain.hardware_clock",
    )
    assert camera_specs.map_frame_stamp_ns(bad_domain, cmap, base_ns) is None
    assert camera_specs.map_frame_stamp_ns(bad_nan, cmap, base_ns) is None


def test_map_frame_stamp_ns_drops_duplicate_and_decreasing_source_stamps():
    import types
    from visual_odometry_contract import ClockMap

    cmap = ClockMap()
    base_ns = 1_796_788_000_000_000_000
    make_frame = lambda ts: types.SimpleNamespace(
        get_timestamp=lambda: ts,
        get_frame_timestamp_domain=lambda: "timestamp_domain.hardware_clock",
    )

    assert camera_specs.map_frame_stamp_ns(make_frame(1000.0), cmap, base_ns) == base_ns
    # Duplicate and out-of-order source timestamps must be dropped, never remapped to received_ns.
    assert camera_specs.map_frame_stamp_ns(make_frame(1000.0), cmap, base_ns + 20_000_000) is None
    assert camera_specs.map_frame_stamp_ns(make_frame(990.0), cmap, base_ns + 30_000_000) is None
    # Next strictly advancing frame still maps cleanly against the original offset.
    assert (
        camera_specs.map_frame_stamp_ns(make_frame(1033.333), cmap, base_ns + 40_000_000)
        == base_ns + 33_333_000
    )




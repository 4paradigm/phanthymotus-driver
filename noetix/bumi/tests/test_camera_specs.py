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
    decls = camera_specs.declare(
        "depth", "/bumi/camera/depth", "image/depth-zlib",
        namespace="bumi", mount_config={"translation": [0.0, 0.0], "quaternion": [0, 0, 0, 1]},
    )
    assert len(decls) == 1
    assert "body_mount" not in decls[0]["vendor"]

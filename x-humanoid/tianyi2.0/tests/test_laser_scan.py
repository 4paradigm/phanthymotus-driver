"""Unit tests for Tianyi 2.0 LaserScanPlugin (motus.scan/1 + sensor/pointcloud)."""

import math
import struct
import types

from test_camera_lifecycle import _Ros2, device as DEV


def test_laser_scan_plugin_prefix_unknown_action_and_lifecycle():
    assert DEV.LaserScanPlugin.PREFIX == "laser_scan"
    slamtec = types.SimpleNamespace(get_laser_scan=lambda: None)
    plugin = DEV.LaserScanPlugin({}, "nvidia_desktop", _Ros2(), slamtec)

    tool = plugin.get_tool()
    assert tool["multiInstance"] is False
    assert [t["format"] for t in tool["topic_out"]] == ["sensor/pointcloud"]
    assert tool["topic_out"][0]["topic"] == "/nvidia_desktop/state/laser_scan/points"

    packed = plugin._pack_pointcloud([
        {"angle": 0.0, "distance": 2.0, "valid": True},
        {"angle": math.pi / 2, "distance": 1.5, "valid": True},
        {"angle": 0.5, "distance": 1.0, "valid": False},
    ])
    step, count = struct.unpack_from("<II", packed, 0)
    assert (step, count) == (12, 2)
    x0, y0, z0 = struct.unpack_from("<fff", packed, 8)
    x1, y1, z1 = struct.unpack_from("<fff", packed, 20)
    assert math.isclose(x0, 2.0, abs_tol=1e-5) and math.isclose(y0, 0.0, abs_tol=1e-5)
    assert z0 == 0.0
    assert math.isclose(x1, 0.0, abs_tol=1e-5) and math.isclose(y1, 1.5, abs_tol=1e-5)
    assert z1 == 0.0

    assert plugin.dispatch("unknown_verb", {}) is None
    info = plugin.dispatch("info", {})
    assert info["state"] == "idle"
    assert [t["format"] for t in info["topic_out"]] == ["sensor/pointcloud"]
    # Without explicit mount_to_base config, default must fail closed as unverified.
    assert info["scan_interface"]["mount_to_base"]["source"] == "unverified"
    assert "stamp_source" not in info["scan_interface"]
    assert plugin.dispatch("start", {})["state"] == "running"
    assert plugin.dispatch("stop", {})["state"] == "idle"


def test_laser_scan_plugin_applies_nonzero_mount_once_and_advertises_identity_residual():
    slamtec = types.SimpleNamespace(get_laser_scan=lambda: None)
    configured = DEV.LaserScanPlugin(
        {"mount_to_base": {"x": 0.15, "y": -0.05, "yaw": math.pi / 2, "source": "measured"}},
        "nvidia_desktop", _Ros2(), slamtec,
    )
    packed = configured._pack_pointcloud([
        {"angle": 0.0, "distance": 1.0, "valid": True},
    ])
    step, count = struct.unpack_from("<II", packed, 0)
    assert (step, count) == (12, 1)
    x, y, z = struct.unpack_from("<fff", packed, 8)
    # angle=0 + yaw=pi/2 => (0, 1.0) + (0.15, -0.05) = (0.15, 0.95) in base_link.
    assert math.isclose(x, 0.15, abs_tol=1e-5)
    assert math.isclose(y, 0.95, abs_tol=1e-5)
    assert z == 0.0

    iface = configured.dispatch("info", {})["scan_interface"]
    assert iface["frame_id"] == "base_link"
    # Published points are already in base_link; residual mount must be identity
    # so consumers never apply a non-zero transform twice, while preserving provenance.
    assert iface["mount_to_base"] == {"x": 0.0, "y": 0.0, "yaw": 0.0, "source": "measured"}

import io
import math
import struct
from types import SimpleNamespace
from unittest.mock import Mock
from zipfile import ZipFile

import pytest

from rokae.helios.spatial_cloud import XYZ, mapping_frame, read_map
from rokae.helios.spatial_map_worker import MappingScan


def test_saved_native_xyz_matches_core_wire_format():
    data = io.BytesIO()
    with ZipFile(data, "w") as z:
        header = b"FIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\nPOINTS 2\nDATA binary\n"
        records = struct.pack("<fffIfffI", 1, 2, 3, 0, -1, -2, -3, 123)
        z.writestr("lidmap/lab/map.pcd", header + records)
    kind, points = read_map(data, "lab")
    assert kind == "pcd"
    frame = mapping_frame(points, {"x": 1, "y": -3, "theta": 0.5}, [])
    assert struct.unpack_from("<fffBI", frame) == (1, -3, -0.5, 3, 2)
    assert list(XYZ.iter_unpack(frame[17:])) == [(1, 2, 3), (-1, -2, -3)]


def test_v2_tag_markers_fit_the_core_point_budget():
    points = XYZ.pack(1, 2, 3) * 80000
    frame = mapping_frame(points, None, [{"x": 4, "y": 5, "yaw": math.pi / 2}])
    assert struct.unpack_from("<fffBI", frame) == (0, 0, 0, 3, 80000)
    assert len(frame) == 17 + 80000 * XYZ.size
    assert XYZ.unpack_from(frame, 17) == (1, 2, 3)
    assert XYZ.unpack_from(frame, -XYZ.size) == pytest.approx((4, 5.36, .12))


def test_grid_only_archive_uses_yaml_origin_and_occupied_cell_centres():
    data = io.BytesIO()
    with ZipFile(data, "w") as archive:
        archive.writestr("1.yaml", "%YAML:1.0\nimage: 1.pgm\nresolution: 0.5\n"
                        f"origin: [10, -2, {math.pi/2}]\nnegate: 0\noccupied_thresh: 0.65\n")
        archive.writestr("1.pgm", b"P5\n2 2\n255\n" + bytes([255, 0, 205, 255]))
    kind, points = read_map(data, "1")
    assert kind == "grid"
    assert XYZ.unpack(points) == pytest.approx((9.25, -1.25, 0))


def test_building_scan_uses_synchronized_pose_and_real_height():
    pose = Mock()
    pose.fresh.return_value = {"theta": math.pi/2, "x": 1, "y": 3, "timestamp_ns": "2000000000"}
    scans = MappingScan(pose)
    scans.enabled = True
    cloud = SimpleNamespace(timestamp_ns=100, location=1, points=[SimpleNamespace(x=2, y=0, z=-.25)])
    scans.receive(cloud)
    assert not scans.frames
    cloud.timestamp_ns = 2000000000
    scans.receive(cloud)
    assert XYZ.unpack(scans.frames[1][1]) == pytest.approx((1, 5, -.25))

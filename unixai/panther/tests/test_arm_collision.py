"""Continuous sweep cases with known geometry and controller progress."""

import math
import struct
from pathlib import Path

import pytest
import yaml

from unixai.panther import arm_collision
from unixai.panther.arm_collision import ArmCollision, _convex


def _arm(suffix, x):
    return f'''
    <link name="pivot_{suffix}"/>
    <link name="tip_{suffix}"><collision><geometry><sphere radius="0.04"/></geometry>
    </collision></link>
    <joint name="joint_{suffix}0" type="revolute">
        <parent link="base_link"/><child link="pivot_{suffix}"/>
        <origin xyz="{x} 0 0"/><axis xyz="0 0 1"/>
    </joint>
    <joint name="mount_{suffix}" type="fixed">
        <parent link="pivot_{suffix}"/><child link="tip_{suffix}"/>
        <origin xyz="0.5 0 0"/>
    </joint>'''


@pytest.fixture
def detector():
    return ArmCollision(f'<robot name="test"><link name="base_link"/>'
                        f'{_arm("la", 0)}{_arm("ra", 1)}</robot>')


def test_cross_arm_midpoint_with_clear_endpoints(detector):
    start = {"joint_la0": -1.0, "joint_ra0": math.pi}
    end = {**start, "joint_la0": 1.0}
    assert detector.collision(start, {}) is None
    assert detector.collision(end, {}) is None
    assert detector.collision(start, end) == ("tip_la", "tip_ra")


def test_independent_progress_catches_staggered_crossing(detector):
    start = {"joint_la0": -1.0, "joint_ra0": math.pi}
    end = {"joint_la0": 1.0, "joint_ra0": math.pi + 2.0}
    assert detector.collision(start, {}) is None
    assert detector.collision(end, {}) is None
    assert all(detector.collision({name: start[name] + (end[name] - start[name]) * i / 50
                                  for name in start}, {}) is None for i in range(51))
    assert detector.collision(start, end) == ("tip_la", "tip_ra")


def test_clear_sweep(detector):
    start = {"joint_la0": -1.0, "joint_ra0": 0.0}
    assert detector.collision(start, {"joint_la0": 1.0}) is None


def test_base_footprint_root_preserves_base_link_transform():
    detector = ArmCollision(f'''
      <robot name="test">
        <link name="base_footprint"/><link name="base_link"/>
        <joint name="base_mount" type="fixed">
          <parent link="base_footprint"/><child link="base_link"/>
          <origin xyz="0.2 0.3 0.4"/>
        </joint>
        {_arm("la", 0)}{_arm("ra", 1)}
      </robot>''')
    start = {"joint_la0": 0.0, "joint_ra0": math.pi}
    objects = detector._objects(start, range(len(detector.shapes)))
    assert objects[0][0] == pytest.approx([0.7, 0.3, 0.4])
    assert detector.collision(start, {}) == ("tip_la", "tip_ra")


def test_convex_geometry_contains_input_vertices():
    import fcl
    import numpy as np

    points = np.array([[x, y, z] for x in (-1., 1.) for y in (-1., 1.) for z in (-1., 1.)])
    geometry, _, _ = _convex(points)
    first = fcl.CollisionObject(geometry)
    second = fcl.CollisionObject(fcl.Sphere(0.1), fcl.Transform(np.array([1.105, 0., 0.])))
    distance = fcl.distance(first, second, fcl.DistanceRequest(), fcl.DistanceResult())
    assert distance == pytest.approx(0.005, abs=1e-5)


@pytest.mark.parametrize("uri,relative", [
    ("package://pmm_urdf/meshes/arm.STL", "pmm_urdf/meshes/arm.STL"),
    ("package://mh3_description/meshes/mh3_left_arm/arm.STL", "mh3_description/meshes/mh3_left_arm/arm.STL"),
    ("file:///opt/ros/humble/share/mh3_description/meshes/mh3_left_arm/arm.STL",
     "mh3_description/meshes/mh3_left_arm/arm.STL"),
])
def test_load_collision_mesh_from_service_mount(tmp_path, monkeypatch, uri, relative):
    service = Path(__file__).resolve().parents[1] / "deploy/service.yml"
    volumes = yaml.safe_load(service.read_text())["unixai-panther"]["volumes"]
    destination = str(arm_collision.MESH_ROOT)
    assert f"/opt/ros/humble/share:{destination}:ro" in volumes
    monkeypatch.setattr(arm_collision, "MESH_ROOT", tmp_path)
    mesh = tmp_path / relative
    mesh.parent.mkdir(parents=True)
    vertices = [(0., 0., 0.), (0.01, 0., 0.), (0., 0.01, 0.), (0., 0., 0.01)]
    facets = [(0, 1, 2), (0, 2, 3), (0, 3, 1), (1, 3, 2)]
    mesh.write_bytes(bytes(80) + struct.pack("<I", len(facets)) + b"".join(
        struct.pack("<12fH", 0., 0., 0., *(v for i in facet for v in vertices[i]), 0)
        for facet in facets
    ))
    arm = _arm("la", 0).replace('<sphere radius="0.04"/>', f'<mesh filename="{uri}"/>')
    detector = ArmCollision(f'<robot name="test"><link name="base_link"/>{arm}{_arm("ra", 1)}</robot>')
    assert detector.collision({"joint_la0": 0., "joint_ra0": 0.}, {}) is None

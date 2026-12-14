"""Continuous sweep cases with known geometry and controller progress."""

import math

import pytest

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


def test_convex_geometry_contains_input_vertices():
    import fcl
    import numpy as np

    points = np.array([[x, y, z] for x in (-1., 1.) for y in (-1., 1.) for z in (-1., 1.)])
    geometry, _, _ = _convex(points)
    first = fcl.CollisionObject(geometry)
    second = fcl.CollisionObject(fcl.Sphere(0.1), fcl.Transform(np.array([1.105, 0., 0.])))
    distance = fcl.distance(first, second, fcl.DistanceRequest(), fcl.DistanceResult())
    assert distance == pytest.approx(0.005, abs=1e-5)

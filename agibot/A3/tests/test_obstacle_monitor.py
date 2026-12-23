"""Offline geometry and fail-closed behavior, without ROS or robot traffic."""

from types import SimpleNamespace as NS
import time

import numpy as np
import pytest

from agibot.A3 import obstacle_monitor as monitor, obstacle_source as source


def clouds(point):
    return {k: (np.array([0.0, 0.0, 1.0]), np.array([point], float)) for k in ("415", "457", "lidar")}


@pytest.mark.parametrize("j,action", [(0, "check_lie_down"), (1, "check_stand_up")])
def test_real_masks_and_partial_observation(j, action):
    model = monitor.load_model(j)
    empty = np.zeros(monitor.SHAPE, bool)
    hit = empty.copy()
    masks = model["sweep"] & ~model["body"]
    index = tuple(np.argwhere(masks[3])[0])
    hit[index] = True
    for full, expected in ((False, "unknown"), (True, "blocked")):
        free = np.full_like(hit, full)
        result = monitor.evaluate(action, {}, model, (free, hit, free[:, :, 0], empty[:, :, 0]))
        assert result["status"] == expected
        assert len(result["phases"]) == 7
        assert result["phases"][3]["hazard_cells"] == 1
        assert result["required"] == masks.any(axis=0).sum()


def test_ground_drop_obstacle_and_missing():
    model = monitor.load_model(0)
    args = dict(x=0.625, y=0.025, width=0.05, length=0.05)
    for z, expected in [(0.0, "clear"), (-0.09, "blocked"), (0.08, "blocked")]:
        data = clouds([1.5, 0.5, 0.5])
        data["lidar"] = (np.zeros(3), np.array([[0.625, 0.025, z]]))
        evidence = monitor.observe(data, model, 0)
        result = monitor.evaluate("check_ground", args, model, evidence)
        assert result["status"] == expected and result["required"] == 1
        assert monitor.evaluate("check_ground", {}, model, evidence)["status"] == "unknown"
    for field, value in (("width", 0), ("x", 3), ("y", np.nan)):
        with pytest.raises(ValueError):
            monitor.evaluate("check_ground", {field: value}, model, evidence)


def test_low_rear_hit_and_occlusion():
    model = monitor.load_model(0)
    evidence = monitor.observe(clouds([-0.825, 0.025, 0.075]), model, 0)
    assert not evidence[0][40, 60, 1]
    result = monitor.evaluate("scan", {}, model, evidence)
    assert result["status"] == "unknown"
    assert result["directions"]["back"]["nearest_m"] == pytest.approx(0.825, abs=0.001)
    assert result["directions"]["front"]["nearest_m"] is None


def test_no_live_correction_of_disputed_depth():
    model = monitor.load_model(0)
    data = clouds([1.5, 0.1, 0.5])
    data["415"] = (np.zeros(3), np.array([[0.625, 0.025, -0.042]]))
    assert not monitor.observe(data, model, 0)[2][72, 60]
    assert monitor.observe(data, model, 0, sensitivity=True)[2][72, 60]
    assert not monitor.observe(data, model, 1, sensitivity=True)[2][72, 60]


def test_floor_registration_and_stamps():
    x, y = np.mgrid[-1:1:20j, -1:1:20j].reshape(2, -1)
    xyz = np.column_stack((x, y, 0.01 * x - 0.005 * y - 1.075))
    assert source.fit_floor(xyz) == pytest.approx([0.01, -0.005, -1.075])
    with pytest.raises(ValueError):
        source.fit_floor(xyz[:10])
    assert source.synchronized([9.91, 9.99], 10)
    for times in ([9, 9], [9.7, 10], [10, 10.1]):
        assert not source.synchronized(times, 10)


def test_pose_mismatch_rejected():
    model = monitor.load_model(1)
    msgs = {k: NS(name=[], position=[], velocity=[]) for k in source.JOINTS}
    msgs["arm"] = NS(name=model["names"], position=model["pose"], velocity=np.zeros(31))
    msgs["imu"] = NS(
        orientation=NS(x=0, y=0, z=0, w=1),
        angular_velocity=NS(x=0, y=0, z=0),
        orientation_covariance=[0],
        angular_velocity_covariance=[0],
    )
    with pytest.raises(ValueError, match="pose_mismatch"):
        source.verify_pose(msgs, model)


def test_dispatch_no_robot(monkeypatch):
    plugin = monitor.ObstacleMonitorPlugin(NS(robot=NS(context=None)))
    assert plugin.get_tool()["type"] == "sensor"
    for action in ("stand", "lie_down", "move"):
        with pytest.raises(ValueError):
            plugin.dispatch(action, {})
    for stamp in (time.time() - 3, time.time()):
        monkeypatch.setattr(source, "capture", lambda *args: (clouds([0.5, 0.3, 0.1]), stamp))
        result = plugin.dispatch("check_lie_down", {})
        assert result["status"] == "unknown" and result["motion_allowed"] is False
        assert result["reason"] == (
            "stale_or_stopped" if stamp < time.time() - 1 else "incomplete_coverage"
        )

    def missing(*args):
        raise TimeoutError("missing_sensor_data")

    monkeypatch.setattr(source, "capture", missing)
    assert "missing_sensor_data" in plugin.dispatch("scan", {})["reason"]
    plugin.stop()
    assert plugin.dispatch("scan", {})["reason"] == "stopped_or_busy"


def test_decode_supine_without_standing_plane():
    """Synthetic ROS payloads exercise sensor formats and historical registration."""
    from scipy.spatial.transform import Rotation

    model = monitor.load_model(1)
    q = Rotation.from_matrix(model["rotation"]).as_quat()
    msgs = {k: NS(name=[], position=[], velocity=[]) for k in source.JOINTS}
    msgs["arm"] = NS(name=model["names"], position=model["pose"], velocity=np.zeros(31))
    msgs["imu"] = NS(
        orientation=NS(**dict(zip("xyzw", q))),
        angular_velocity=NS(x=0, y=0, z=0),
        orientation_covariance=[0],
        angular_velocity_covariance=[0],
    )
    msgs["lidar"] = NS(
        header=NS(frame_id="livox_frame"),
        height=1,
        width=1,
        fields=[NS(name=k, datatype=7, offset=i * 4) for i, k in enumerate("xyz")],
        is_bigendian=False,
        point_step=12,
        row_step=12,
        data=np.array([1, 0, 0], dtype="<f4").tobytes(),
    )
    poses = {key: np.eye(4) for key in source.SENSORS}
    params = {}
    for key in monitor.CAMERAS:
        msgs[key] = NS(
            encoding="16UC1",
            height=720,
            width=1280,
            step=2560,
            is_bigendian=False,
            data=np.full((720, 1280), 1000, dtype="<u2").tobytes(),
        )
        params[key] = dict(
            depth_intrinsics=dict(width=1280, height=720, fx=900, fy=900, ppx=0, ppy=0),
            depth_to_color=dict(translation=[10, 0, 0], rotation=np.eye(3).ravel()),
        )
    pairs = source.decode(msgs, poses, np.zeros(3), params, model, 1)
    assert pairs["lidar"][1][0] == pytest.approx(model["root"] + model["rotation"][:, 0])
    assert pairs["415"][1][0] == pytest.approx(model["root"] + model["rotation"] @ [0.01, 0, 1])
    msgs["leg"].velocity = [0.2]
    with pytest.raises(ValueError):
        source.decode(msgs, poses, np.zeros(3), params, model, 1)


def test_disputed_depth_vetoes_lidar_floor():
    data = clouds([0.625, 0.025, 0.0])
    data["415"] = (np.zeros(3), np.array([[0.625, 0.025, -0.042]]))
    free, _, floor, _ = monitor.observe(data, monitor.load_model(0), 0)
    assert not floor[72, 60]
    assert not free[72, 60, :3].any()


def test_tf_composition_and_cycle_detection():
    def transform(x, parent):
        return NS(
            header=NS(frame_id=parent, stamp=NS(sec=42, nanosec=0)),
            transform=NS(translation=NS(x=x, y=0, z=0), rotation=NS(x=0, y=0, z=0, w=1)),
        )

    tf = {
        "torso": transform(0.1, "pelvis_link"),
        "left_ankle_roll_Link": transform(0.05, "pelvis_link"),
        "right_ankle_roll_Link": transform(-0.05, "pelvis_link"),
    }
    mounts = {
        name: dict(ref_frame="torso", q=dict(q_x=0, q_y=0, q_z=0, q_w=1), t=dict(t_x=0.2, t_y=0, t_z=0))
        for name in source.SENSORS.values()
    }
    poses, ankle, stamps = source.transforms(tf, mounts)
    assert poses["457"][0, 3] == pytest.approx(0.3)
    assert ankle == pytest.approx([0, 0, 0])
    assert stamps == [42] * 5
    tf["torso"].header.frame_id = "torso"
    with pytest.raises(ValueError, match="tf_cycle"):
        source.transforms(tf, mounts)

"""Monitor cards in the production S10 Pro bundle, exercised without hardware."""

import json
import math
import xml.etree.ElementTree as ET

import pytest

from deep_robotics.s10_pro.reader import DEFAULT_SOURCES
from test_s10_monitor_runtime import pro_bundle, s10_ros


MONITORS = {
    "battery": "data/json",
    "joints": "sensor/skeleton",
    "lidar_cloud": "sensor/pointcloud",
    "imu": "data/json",
}


def test_pro_catalog_preserves_the_four_monitor_tools_and_ports(pro_bundle):
    tools = {tool["name"]: tool for tool in pro_bundle.bundle.get_all_tools()}
    for name, format_ in MONITORS.items():
        assert tools[name]["type"] == "sensor"
        expected = [{"topic": f"/test/{name}", "format": format_}]
        if name == "imu":
            expected[0]["topic"] = "/test/state/imu"
            expected.append({"name": "camera_imu", "topic": "/test/camera/rgbd/imu",
                             "format": "sensor/imu", "desc": "机身 IMU 六轴数据，供后续视觉惯性里程计开发使用"})
        assert tools[name]["topic_out"] == expected
    assert "imu_legacy" not in tools
    assert all(port["topic"] != "/test/imu" for tool in tools.values()
               for port in tool.get("topic_out") or [])
    assert tools["model"]["type"] == "resource"
    assert tools["joint_state"]["topic_out"] == [{"topic": "/test/joint_state", "format": "data/json"}]


def test_monitor_cards_start_and_stop_through_the_bundle(pro_bundle):
    bundle, nodes = pro_bundle.bundle, pro_bundle.nodes
    subscriptions = dict(nodes.robot.subscriptions)
    tools = {tool["name"]: tool for tool in bundle.get_all_tools()}
    for name in MONITORS:
        assert tools[name]["inputSchema"]["properties"] == {}
        for _ in range(2):
            assert bundle.dispatch(name, {"action": "start"}) == {
                "state": "running", "topic_out": tools[name]["topic_out"],
            }
        assert bundle.dispatch(name, {"action": "stop"}) == {
            "state": "idle", "topic_out": tools[name]["topic_out"],
        }
    assert nodes.robot.subscriptions == subscriptions


def test_standalone_reader_catalog_is_limited_to_monitor_subscriptions():
    assert set(DEFAULT_SOURCES) == {"battery", "joints", "imu", "lidar"}


def test_skeleton_marks_the_fixed_mechanical_front_without_changing_dof(pro_bundle):
    device = pro_bundle.device
    root = ET.fromstring(pro_bundle.bundle.dispatch("model", {})["urdf"])
    movable = [joint.get("name") for joint in root.findall("joint") if joint.get("type") != "fixed"]
    assert len(movable) == 16 and set(movable) == set(device.JOINT_NAMES)
    markers = [root.find(f"joint[@name='front_marker_{name}_joint']")
               for name in ("tip", "left", "right", "close")]
    assert all(marker is not None and marker.get("type") == "fixed" for marker in markers)
    assert markers[0].find("parent").get("link") == "front_lidar_link"

    joints = [{"q": (reference - math.radians(offset)) / direction}
              for reference, offset, direction in zip(device.MODEL_REFERENCE_ANGLES,
                                                       device.JOINT_OFFSETS_DEG,
                                                       device.JOINT_DIRECTIONS)]
    pro_bundle.nodes.robot.subscriptions["/JOINTS_DATA_10HZ"]({"data": {"joints_data": joints}})
    skeleton = json.loads(pro_bundle.nodes.publishers["joints"].messages[-1].data)
    assert [joint["name"] for joint in skeleton["joints"]] == list(device.JOINT_NAMES)
    assert [joint["q"] for joint in skeleton["joints"]] == pytest.approx([0.] * 16)


def test_readable_battery_and_imu_payloads(pro_bundle):
    nodes = pro_bundle.nodes
    battery = {"battery_level": 72, "current": -1.25, "voltage": 51.4,
               "battery_temperature": [31., 32.], "cycles": 18}
    nodes.robot.subscriptions["/BATTERY_DATA"]({"data": [battery]})
    assert json.loads(nodes.publishers["battery"].messages[-1].data) == {"battery_0": battery}

    nodes.robot.subscriptions["/IMU"]({
        "header": {"stamp": {"sec": 1793343577, "nanosec": 638000000}},
        "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.},
        "angular_velocity": {"x": .1, "y": .2, "z": .3},
        "linear_acceleration": {"x": 0., "y": 0., "z": 9.8},
    })
    preview = json.loads(nodes.publishers["imu"].messages[-1].data)
    assert list(preview) == ["available", "timestamp_ms", "linear_acceleration", "angular_velocity"]
    assert preview == {
        "available": True, "timestamp_ms": 1793343577638,
        "linear_acceleration": {"x": 0., "y": 0., "z": 9.8},
        "angular_velocity": {"x": .1, "y": .2, "z": .3},
    }


def test_original_imu_topic_keeps_flat_fields_and_covariances(pro_bundle):
    nodes = pro_bundle.nodes
    assert nodes.topics["imu_legacy"] == {"topic": "/test/imu", "format": "data/json"}
    assert not nodes.publishers["imu_legacy"].queue_settings
    covariance = [1., 0., 0., 0., 2., 0., 0., 0., 3.]
    nodes.robot.subscriptions["/IMU"]({
        "header": {"stamp": {"sec": 17, "nanosec": 42}, "frame_id": "body"},
        "orientation": {"w": 1., "x": 0., "y": 0., "z": 0.},
        "angular_velocity": {"x": .1, "y": .2, "z": .3},
        "linear_acceleration": {"x": 0., "y": 0., "z": 9.8},
        "orientation_covariance": covariance, "angular_velocity_covariance": [-1.] + [0.] * 8,
        "linear_acceleration_covariance": [0.] * 9, "temperature": 32.,
    })
    expected = {
        "orientation_x": 0., "orientation_y": 0., "orientation_z": 0., "orientation_w": 1.,
        "angular_velocity_x": .1, "angular_velocity_y": .2, "angular_velocity_z": .3,
        "linear_acceleration_x": 0., "linear_acceleration_y": 0., "linear_acceleration_z": 9.8,
        "sec": 17, "nanosec": 42,
        "orientation_covariance": covariance, "angular_velocity_covariance": [-1.] + [0.] * 8,
        "linear_acceleration_covariance": [0.] * 9, "temperature": 32.,
    }
    assert nodes.publishers["imu_legacy"].messages[-1].data == json.dumps(expected, separators=(",", ":"))
    assert "angular_velocity" not in json.loads(nodes.publishers["imu"].messages[-1].data)
    assert not nodes.publishers["imu_camera"].messages


@pytest.mark.parametrize("stamp, expected", [
    ({"sec": 0, "nanosec": 0}, {"sec": 0, "nanosec": 0}),
    ({"sec": -1, "nanosec": 999999999}, {"sec": -1, "nanosec": 999999999}),
    (None, {}), ({"sec": 1}, {}), ({"sec": True, "nanosec": 0}, {}),
    ({"sec": 1, "nanosec": 1000000000}, {}),
])
def test_imu_preview_receipt_time_never_becomes_a_measurement(pro_bundle, stamp, expected, monkeypatch):
    nodes = pro_bundle.nodes
    monkeypatch.setattr(pro_bundle.device.time, "time", lambda: 1234.25)
    nodes.robot.subscriptions["/IMU"]({"header": {"stamp": stamp},
                                      "linear_acceleration": {"x": 0., "y": 0., "z": 9.8},
                                      "angular_velocity": {"x": .1, "y": .2, "z": .3}})
    flat = json.loads(nodes.publishers["imu_legacy"].messages[-1].data)
    assert {k: flat[k] for k in ("sec", "nanosec") if k in flat} == expected
    assert json.loads(nodes.publishers["imu"].messages[-1].data)["timestamp_ms"] == 1_234_250
    assert not nodes.publishers["imu_camera"].messages
    assert nodes.camera_imu.status()["reason"] == "invalid_measurement_stamp"

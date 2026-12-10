"""Exercise the real plugin factory and DriverBundle without a physical ROS installation."""
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path[:0] = [str(ROOT), str(DRIVER)]
import device
from common.vendor_runtime import DriverBundle


@pytest.fixture
def make(monkeypatch):
    def build(pro):
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        if pro:
            config["model_variant"] = "pro"
            config["topics"]["imu"] = "sensors/imu"
        robot = Mock()
        robot.get_topic_names_and_types.return_value = [("/demo/sensors/imu", ["sensor_msgs/msg/Imu"])]
        robot.get_node_names_and_namespaces.return_value = [("sensor", "/demo")]
        def expand(topic, *, only_expand):
            assert only_expand
            return topic if topic.startswith("/") else "/demo/" + topic
        robot.resolve_topic_name.side_effect = expand
        keys = ["motion_info", "imu", "lidar", "lidar_rear", "hard_estop", "charge_status", "gps", "joints"]
        if pro:
            keys.append("odometry")
        streams = {k: {"topic": "/host/lynx_m20/"+k, "format": "data/json",
                       "robot_topic": config["topics"][k]} for k in keys}
        nodes = SimpleNamespace(robot=robot, core=Mock(), native=Mock(), is_pro=pro, close=Mock(),
            streams=streams, motion_event_topic="/host/lynx_m20/motion_events",
            rtsp_streams={k:{"url":"rtsp://127.0.0.1/"+k,"format":"video/h265"} for k in ("camera_front","camera_rear")})
        monkeypatch.setattr(device, "M20Nodes", lambda *_: nodes)
        return DriverBundle(device.build_plugins(config, "host", object())), nodes
    return build


def test_standard_keeps_existing_marketplace_and_snapshot(make):
    bundle, nodes = make(False)
    tools = bundle.get_all_tools()
    expected = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))["cards"]
    assert sorted((t["name"], t["type"]) for t in tools) == sorted((t["name"], t["type"]) for t in expected)
    assert "topic_out" not in next(t for t in tools if t["name"] == "ros_graph")
    assert bundle.dispatch("ros_graph", {})["nodes"] == [("sensor", "/demo")]
    nodes.robot.resolve_topic_name.assert_not_called()


def test_pro_exposes_one_source_and_two_processors_with_canvas_info(make):
    bundle, nodes = make(True)
    tools = bundle.get_all_tools()
    by_name = {t["name"]:t for t in tools}
    assert len(tools) == len(by_name)
    assert {t["name"] for t in tools if t["type"] == "processor"} == {"graph_sdk_contract", "graph_topic_changes"}
    source = "/host/lynx_m20/ros_graph"
    assert bundle.dispatch("ros_graph", {"action":"info"})["topic_out"] == [{"topic":source,"format":"data/json"}]
    assert bundle.dispatch("ros_graph", {}) == bundle.dispatch("ros_graph", {"action":"read"})
    for name in ("graph_sdk_contract","graph_topic_changes"):
        info = bundle.dispatch(name, {"action":"info","input_topic":source,"instance_id":"canvas-1"})
        assert info["topic_out"] == [{"topic":source+"/"+name, "format":"data/json"}]
        assert by_name[name]["topic_in"][0]["format"] == "data/json"
    assert nodes.robot.resolve_topic_name.call_count == 4
    nodes.core.create_timer.assert_not_called()
    nodes.core.create_subscription.assert_not_called()
    bundle.stop_all()
    nodes.close.assert_called_once_with()

"""Exercise the actual YAML parser and the common TCP, UDP and heartbeat gate."""

import threading
from unittest.mock import Mock

import pytest
import yaml

from deep_robotics.lynx_m20.basic_server import BasicServerClient
from test_lynx_m20_driver import m20


@pytest.mark.parametrize("scalar", [
    "false", '"false"', '"0"', "0", "null", '"off"', '"true"', "1", "[false]", "{enabled: false}",
])
def test_invalid_or_disabled_service_never_opens_a_transport(scalar):
    config = yaml.safe_load(f"basic_server:\n  enabled: {scalar}\n")
    native = BasicServerClient(config)
    native._tcp, native._udp = Mock(), Mock()
    try:
        assert native.snapshot()["enabled"] is False
        native.start()
        assert native._thread is None
        assert native.request(1007, 1) == {"state": "disabled"}
        assert native.submit_navigation_goal({"Value": 0}) == {"state": "disabled"}
        assert native.send_velocity(25, {}) == {"state": "disabled"}
        native._tcp.sendall.assert_not_called()
        native._udp.sendto.assert_not_called()
    finally:
        native.close()


@pytest.mark.parametrize("document", ["{}", "basic_server: {}", "basic_server: {enabled: true}"])
def test_existing_defaults_and_boolean_true_still_enable_service(document):
    native = BasicServerClient(yaml.safe_load(document))
    assert native.enabled is True


@pytest.fixture
def disabled_nodes():
    nodes = object.__new__(m20.M20Nodes)
    nodes.native = BasicServerClient({"basic_server": {"enabled": False}})
    nodes.native._udp, nodes.native._tcp = Mock(), Mock()
    nodes.config = {"topics": {"nav_cmd": "/NAV_CMD"}}
    nodes._motion_condition = threading.Condition()
    nodes._motion_command = nodes._active_motion = None
    nodes._motion_shutdown = False
    nodes.native_velocity_command = 25
    nodes.publish_motion_event = Mock()
    nodes._publish_nav_cmd = Mock()
    yield nodes
    nodes.native._udp.sendto.assert_not_called()
    nodes.native._tcp.sendall.assert_not_called()
    nodes.native.close()


@pytest.mark.parametrize("action", ["axis", "velocity", "stand", "lie", "soft_estop", "gait"])
def test_no_false_motion_acceptance_when_disabled(disabled_nodes, action):
    nodes = disabled_nodes
    plugin = m20.M20MotionPlugin(nodes)
    with pytest.raises(ValueError, match="basic_server"):
        plugin.dispatch(action, {"transport": "native", "x": .1, "duration": 0, "gait": "basic"})
    assert nodes._motion_command is None and nodes._active_motion is None
    assert nodes.native_velocity_command == 25
    assert [c.args[0] for c in nodes.publish_motion_event.call_args_list] == [
        "motion_requested", "motion_command_failed",
    ]
    nodes._publish_nav_cmd.assert_not_called()


@pytest.mark.parametrize("transport", ["native", "nativ", None])
def test_rejected_command_preserves_ros_stream_and_stop(disabled_nodes, transport):
    nodes = disabled_nodes
    plugin = m20.M20MotionPlugin(nodes)
    plugin.dispatch("velocity", {"transport": "ros2", "x": .1, "duration": 1})
    active = nodes._motion_command
    assert active["transport"] == "ros2"
    with pytest.raises(ValueError):
        plugin.dispatch("velocity", {"transport": transport, "x": .2, "duration": 0})
    assert nodes._motion_command is active
    nodes._publish_nav_cmd.assert_called_once_with((.1, 0., 0.))
    assert plugin.dispatch("stopmotion", {}) == {"state": "stopped"}
    assert nodes._motion_command is None
    assert [c.args[0] for c in nodes._publish_nav_cmd.call_args_list[1:]] == [(0., 0., 0.)] * 3

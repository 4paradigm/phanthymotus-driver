"""Unit tests for common.control.LatchedUrdfPublisher."""

from __future__ import annotations

import sys
import types

from common.control import LatchedUrdfPublisher
from common.control.urdf_topic import qos_latched


class _FakePub:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg.data)


class _FakeNode:
    def __init__(self):
        self.publishers = []

    def create_publisher(self, msg_type, topic, qos):
        pub = _FakePub()
        self.publishers.append(pub)
        return pub


def _install_fake_ros(monkeypatch):
    mod_pkg = types.ModuleType("std_msgs")
    mod_msg = types.ModuleType("std_msgs.msg")

    class _String:
        def __init__(self, data=""):
            self.data = data

    mod_msg.String = _String
    mod_pkg.msg = mod_msg
    monkeypatch.setitem(sys.modules, "std_msgs", mod_pkg)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", mod_msg)

    rclpy_pkg = types.ModuleType("rclpy")
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL="TRANSIENT_LOCAL")
    rclpy_qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST="KEEP_LAST")
    rclpy_qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE="RELIABLE")
    rclpy_qos.QoSProfile = lambda **kw: types.SimpleNamespace(**kw)
    rclpy_pkg.qos = rclpy_qos
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_pkg)
    monkeypatch.setitem(sys.modules, "rclpy.qos", rclpy_qos)


def test_latched_urdf_publisher_publishes_runtime_urdf(monkeypatch):
    _install_fake_ros(monkeypatch)
    node = _FakeNode()
    pub = LatchedUrdfPublisher(
        "/demo/servo/urdf",
        urdf_getter=lambda: "<robot name='runtime'/>",
    )
    assert pub.ensure_published(node) is True
    assert pub.published is True
    assert len(node.publishers) == 1
    assert node.publishers[0].messages == ["<robot name='runtime'/>"]

    # Calling again with identical content is idempotent
    assert pub.ensure_published(node) is True
    assert len(node.publishers[0].messages) == 1


def test_latched_urdf_publisher_handles_missing_node_or_urdf(monkeypatch):
    _install_fake_ros(monkeypatch)
    pub = LatchedUrdfPublisher("/demo/servo/urdf", urdf_getter=lambda: "")
    assert pub.ensure_published(None) is False
    assert pub.ensure_published(_FakeNode()) is False
    assert pub.published is False
    assert qos_latched().durability == "TRANSIENT_LOCAL"


def test_latched_urdf_publisher_republishes_on_content_change(monkeypatch):
    _install_fake_ros(monkeypatch)
    current = ["<robot name='v1'/>"]
    node = _FakeNode()
    pub = LatchedUrdfPublisher("/demo/servo/urdf", urdf_getter=lambda: current[0])
    assert pub.ensure_published(node) is True
    assert node.publishers[0].messages == ["<robot name='v1'/>"]

    # Same content -> idempotent
    assert pub.ensure_published(node) is True
    assert len(node.publishers[0].messages) == 1

    # Updated runtime URDF -> republishes on the existing latched publisher
    current[0] = "<robot name='v2'/>"
    assert pub.ensure_published(node) is True
    assert node.publishers[0].messages == ["<robot name='v1'/>", "<robot name='v2'/>"]

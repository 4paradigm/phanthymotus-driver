"""Offline unit tests for common.control.urdf_topic.LatchedUrdfPublisher."""

from __future__ import annotations

import sys
import types

from common.control import LatchedUrdfPublisher
from common.control.urdf_topic import qos_latched


class _FakeString:
    def __init__(self):
        self.data = ""


class _FakePublisher:
    def __init__(self, topic: str, qos):
        self.topic = topic
        self.qos = qos
        self.messages: list[str] = []

    def publish(self, msg):
        self.messages.append(msg.data)


class _FakeNode:
    def __init__(self):
        self.publishers: list[_FakePublisher] = []

    def create_publisher(self, msg_type, topic: str, qos):
        pub = _FakePublisher(topic, qos)
        self.publishers.append(pub)
        return pub


def _install_fake_std_msgs(monkeypatch):
    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    std_msgs_msg.String = _FakeString
    std_msgs.msg = std_msgs_msg
    monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs_msg)


def test_latched_urdf_publisher_prefers_getter_and_publishes_once(monkeypatch, tmp_path):
    _install_fake_std_msgs(monkeypatch)
    urdf_file = tmp_path / "fallback.urdf"
    urdf_file.write_text("<robot name='fallback'/>", encoding="utf-8")

    node = _FakeNode()
    pub = LatchedUrdfPublisher(
        "/demo/arm_servo/urdf",
        urdf_path=urdf_file,
        urdf_getter=lambda: "<robot name='runtime'/>",
    )
    assert pub.ensure_published(node) is True
    assert pub.published is True
    assert len(node.publishers) == 1
    assert node.publishers[0].topic == "/demo/arm_servo/urdf"
    assert node.publishers[0].messages == ["<robot name='runtime'/>"]

    # Calling again is idempotent (no duplicate publish)
    assert pub.ensure_published(node) is True
    assert len(node.publishers[0].messages) == 1


def test_latched_urdf_publisher_falls_back_to_file(monkeypatch, tmp_path):
    _install_fake_std_msgs(monkeypatch)
    urdf_file = tmp_path / "robot.urdf"
    urdf_file.write_text("<robot name='file_model'/>", encoding="utf-8")

    node = _FakeNode()
    pub = LatchedUrdfPublisher(
        "/demo/servo/urdf",
        urdf_path=urdf_file,
        urdf_getter=lambda: "",
    )
    assert pub.ensure_published(node) is True
    assert node.publishers[0].messages == ["<robot name='file_model'/>"]


def test_latched_urdf_publisher_handles_missing_node_or_urdf():
    pub = LatchedUrdfPublisher("/demo/servo/urdf", urdf_getter=lambda: "")
    assert pub.ensure_published(None) is False
    assert pub.ensure_published(_FakeNode()) is False
    assert pub.published is False
    assert qos_latched() is not None


def test_latched_urdf_publisher_republishes_on_content_change(monkeypatch):
    _install_fake_std_msgs(monkeypatch)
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

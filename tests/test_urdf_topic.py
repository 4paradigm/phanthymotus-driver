"""Offline unit tests for common.control.urdf_topic.LatchedUrdfPublisher."""

from __future__ import annotations

import sys
import types

import pytest

from common.control import LatchedUrdfPublisher
from common.control.urdf_topic import qos_latched


class _FakeString:
    def __init__(self):
        self.data = ""


class _FakePolicy:
    RELIABLE = "reliable"
    KEEP_LAST = "keep_last"
    TRANSIENT_LOCAL = "transient_local"


class _FakeQoS:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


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


def _install_fake_ros(monkeypatch):
    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    std_msgs_msg.String = _FakeString
    std_msgs.msg = std_msgs_msg
    rclpy = types.ModuleType("rclpy")
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = _FakeQoS
    rclpy_qos.ReliabilityPolicy = _FakePolicy
    rclpy_qos.HistoryPolicy = _FakePolicy
    rclpy_qos.DurabilityPolicy = _FakePolicy
    rclpy.qos = rclpy_qos
    monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs_msg)
    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.qos", rclpy_qos)


def test_latched_urdf_publisher_prefers_getter_and_publishes_once(monkeypatch, tmp_path):
    _install_fake_ros(monkeypatch)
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
    assert node.publishers[0].qos.durability == _FakePolicy.TRANSIENT_LOCAL
    assert node.publishers[0].messages == ["<robot name='runtime'/>"]

    # Calling again is idempotent (no duplicate publish)
    assert pub.ensure_published(node) is True
    assert len(node.publishers[0].messages) == 1

    # reset() clears published state so a subsequent node republishes cleanly
    pub.reset()
    assert pub.published is False
    node2 = _FakeNode()
    assert pub.ensure_published(node2) is True
    assert len(node2.publishers) == 1


def test_latched_urdf_publisher_falls_back_to_file(monkeypatch, tmp_path):
    _install_fake_ros(monkeypatch)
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


def test_latched_urdf_publisher_fails_closed_without_latched_qos(monkeypatch, tmp_path):
    urdf_file = tmp_path / "robot.urdf"
    urdf_file.write_text("<robot name='file_model'/>", encoding="utf-8")
    pub = LatchedUrdfPublisher("/demo/servo/urdf", urdf_getter=lambda: "")
    assert pub.ensure_published(None) is False
    assert pub.ensure_published(_FakeNode()) is False
    assert pub.published is False

    # Missing rclpy.qos must raise rather than silently degrading to volatile depth-1
    monkeypatch.setitem(sys.modules, "rclpy.qos", None)
    with pytest.raises(RuntimeError):
        qos_latched()
    pub2 = LatchedUrdfPublisher("/demo/servo/urdf", urdf_path=urdf_file)
    assert pub2.ensure_published(_FakeNode()) is False
    assert pub2.published is False


def test_latched_urdf_publisher_retries_when_bridged_publish_returns_false(monkeypatch, tmp_path):
    _install_fake_ros(monkeypatch)
    urdf_file = tmp_path / "robot.urdf"
    urdf_file.write_text("<robot name='bridge_retry'/>", encoding="utf-8")

    class _FlakyBridgedPub(_FakePublisher):
        def __init__(self, topic, qos):
            super().__init__(topic, qos)
            self.fail_next = True

        def publish(self, msg):
            if self.fail_next:
                self.fail_next = False
                return False
            self.messages.append(msg.data)
            return True

    class _FlakyNode:
        def __init__(self):
            self.pub = None

        def create_publisher(self, msg_type, topic, qos):
            self.pub = _FlakyBridgedPub(topic, qos)
            return self.pub

    node = _FlakyNode()
    pub = LatchedUrdfPublisher("/demo/arm_servo/urdf", urdf_path=urdf_file)

    # First attempt: bridge socket not ready -> returns False, MUST NOT latch published=True
    assert pub.ensure_published(node) is False
    assert pub.published is False
    assert node.pub.messages == []

    # Second attempt: bridge socket connected -> retries and latches published=True
    assert pub.ensure_published(node) is True
    assert pub.published is True
    assert node.pub.messages == ["<robot name='bridge_retry'/>"]

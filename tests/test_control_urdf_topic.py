"""Offline unit tests for ``common.control.LatchedUrdfPublisher``."""

from __future__ import annotations

from pathlib import Path
import sys

DRIVER_ROOT = Path(__file__).resolve().parents[1]
if str(DRIVER_ROOT) not in sys.path:
    sys.path.insert(0, str(DRIVER_ROOT))

from common.control.urdf_topic import LatchedUrdfPublisher


class _FakePub:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg.data)


class _FakeNode:
    def __init__(self):
        self.pubs = {}

    def create_publisher(self, msg_type, topic, qos):
        pub = _FakePub()
        self.pubs[topic] = pub
        return pub


def test_empty_urdf_does_not_publish():
    node = _FakeNode()
    pub = LatchedUrdfPublisher("/bot/urdf", urdf_getter=lambda: "")
    assert pub.ensure_published(node) is False
    assert pub.published is False
    assert node.pubs == {}


def test_node_without_create_publisher_fails_safely():
    pub = LatchedUrdfPublisher("/bot/urdf", urdf_getter=lambda: "<robot name='x'/>")
    assert pub.ensure_published(object()) is False
    assert pub.published is False


def test_republishes_only_when_urdf_hash_changes(monkeypatch):
    import common.control.urdf_topic as urdf_mod

    monkeypatch.setattr(urdf_mod, "_qos_latched", lambda: 1)
    node = _FakeNode()
    xmls = ["<robot name='v1'/>", "<robot name='v1'/>", "<robot name='v2'/>"]
    idx = {"i": 0}

    def _get():
        val = xmls[min(idx["i"], len(xmls) - 1)]
        idx["i"] += 1
        return val

    pub = LatchedUrdfPublisher("/bot/urdf", urdf_getter=_get)
    # Stub std_msgs.msg.String if rclpy/std_msgs is not installed on host
    if "std_msgs.msg" not in sys.modules:
        import types
        std_msgs = types.ModuleType("std_msgs")
        std_msgs_msg = types.ModuleType("std_msgs.msg")

        class _String:
            def __init__(self):
                self.data = ""

        std_msgs_msg.String = _String
        std_msgs.msg = std_msgs_msg
        monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
        monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs_msg)

    assert pub.ensure_published(node) is True
    assert pub.published is True
    assert len(node.pubs["/bot/urdf"].messages) == 1
    # Same XML hash -> no duplicate publish
    assert pub.ensure_published(node) is True
    assert len(node.pubs["/bot/urdf"].messages) == 1
    # Updated XML hash -> republishes once
    assert pub.ensure_published(node) is True
    assert len(node.pubs["/bot/urdf"].messages) == 2
    assert node.pubs["/bot/urdf"].messages[-1] == "<robot name='v2'/>"

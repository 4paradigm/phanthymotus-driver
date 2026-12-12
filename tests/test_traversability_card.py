"""Exercise the real processor and card through fake ROS subscriptions."""

import json
from pathlib import Path
import runpy
import sys
from types import ModuleType, SimpleNamespace

import pytest

from common.traversability.plugin import TraversabilityPlugin


geometry = runpy.run_path(str(Path(__file__).with_name("test_traversability_geometry.py")))


class FakeNode:
    def __init__(self, name):
        self.subscriptions = {}
        self.timers = []
        self.messages = []
        self.destroyed = False

    def create_subscription(self, message_type, topic, callback, qos):
        self.subscriptions[topic] = (callback, qos)

    def create_publisher(self, message_type, topic, qos):
        assert topic == "/as2w/traversability/last"
        return SimpleNamespace(publish=lambda msg: self.messages.append(json.loads(msg.data)))

    def create_timer(self, interval, callback):
        timer = SimpleNamespace(interval=interval, callback=callback)
        self.timers.append(timer)
        return timer

    def destroy_timer(self, timer):
        self.timers.remove(timer)

    def destroy_node(self):
        self.destroyed = True


class FakeExecutor:
    def __init__(self):
        self.nodes = []

    def add_node(self, node):
        self.nodes.append(node)

    def remove_node(self, node):
        self.nodes.remove(node)


@pytest.fixture
def card(monkeypatch):
    children = {
        "rclpy.node": {"Node": FakeNode},
        "rclpy.qos": {"QoSProfile": SimpleNamespace,
                      "ReliabilityPolicy": SimpleNamespace(BEST_EFFORT="best_effort")},
        "sensor_msgs.msg": {"CompressedImage": SimpleNamespace, "CameraInfo": SimpleNamespace},
        "std_msgs.msg": {"String": SimpleNamespace},
    }
    for name in ("rclpy", "sensor_msgs", "std_msgs"):
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    for name, values in children.items():
        module = ModuleType(name)
        vars(module).update(values)
        monkeypatch.setitem(sys.modules, name, module)
    clock = SimpleNamespace(now=0.0)
    executor = FakeExecutor()
    reference = lambda *args: ("base_link", (geometry["ROTATION"], geometry["CAMERA_ORIGIN"]), geometry["UP"])
    plugin = TraversabilityPlugin({"enabled": True}, "as2w", executor,
                                  clock=lambda: clock.now, reference_factory=lambda node: reference)
    assert plugin.dispatch("scan", {}) == {"ok": False, "reason": "not_running"}
    plugin.start()
    yield plugin, executor, executor.nodes[0], clock
    plugin.stop()
    assert executor.nodes == []


def image(data, stamp, fmt="16UC1; compressedDepth zlib"):
    return SimpleNamespace(data=data, format=fmt, header=header(stamp))


def header(stamp, frame="depth_optical"):
    return SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=stamp, nanosec=0))


def calibration(node, stamp=0, frame="depth_optical"):
    k = geometry["K"]
    camera = SimpleNamespace(width=640, height=480, header=header(stamp, frame), d=[],
                             k=[k["fx"], 0, k["cx"], 0, k["fy"], k["cy"], 0, 0, 1])
    node.subscriptions["/as2w/camera/depth/camera_info"][0](camera)


def receive(node, data, stamp, **kwargs):
    node.subscriptions["/as2w/camera/depth"][0](image(data, stamp, **kwargs))


def test_scan_calibration_qos_and_lifecycle(card):
    plugin, executor, node, clock = card
    assert {qos.reliability for _, qos in node.subscriptions.values()} == {"best_effort"}
    tool = plugin.get_tool()
    assert tool["name"] == "traversability"
    assert tool["type"] == "actuator"
    assert plugin.dispatch("start", {}) == {"state": "ready"}
    assert plugin.dispatch("info", {})["state"] == "ready"
    assert plugin.dispatch("stop", {})["state"] == "idle"
    assert "grid_res_m" not in tool["configSchema"]["properties"]
    assert "grid_res_m" not in plugin.dispatch("status", {})["config"]
    schema = tool["inputSchema"]
    action_params = schema["x-action-params"]
    assert set(action_params) == set(schema["properties"]["action"]["enum"])
    assert {action: spec["params"] for action, spec in action_params.items()} == {
        "scan": [], "watch": ["interval_ms"], "stop": [], "status": [],
    }
    assert plugin.dispatch("scan", {})["reason"] == "no_depth"
    flat, _, _ = geometry["scene"]("flat")
    receive(node, flat, 1)
    calibration(node, frame="rgb_optical")
    assert plugin.dispatch("scan", {})["reason"] == "no_intrinsics"
    calibration(node)
    assert plugin.dispatch("scan", {})["ground"]["valid"]
    clock.now = 2
    assert plugin.dispatch("scan", {})["reason"] == "stale_stream"
    plugin.stop()
    assert node.destroyed and not executor.nodes
    assert plugin.dispatch("status", {})["health"] == "stopped"


def test_watch_counts_only_new_frames_and_stop_cancels_queued_callback(card):
    plugin, _, node, clock = card
    calibration(node)
    pit, _, _ = geometry["scene"]("pit")
    flat, _, _ = geometry["scene"]("flat")
    assert plugin.dispatch("watch", {})["interval_ms"] == 500
    tick = node.timers[0].callback
    tick()
    assert node.messages[-1] == {"ok": False, "reason": "no_depth"}
    for stamp in (1, 2, 3):
        receive(node, pit, stamp)
        tick()
        assert bool(node.messages[-1]["hazards"]) == (stamp == 3)
        count = len(node.messages)
        receive(node, flat, stamp)  # Duplicate acquisition stamp is ignored.
        tick()
        assert len(node.messages) == count
    for stamp in range(4, 9):
        receive(node, flat, stamp)
        tick()
        assert bool(node.messages[-1]["hazards"]) == (stamp < 8)
    clock.now = 2
    tick()
    assert node.messages[-1] == {"ok": False, "reason": "stale_stream"}

    assert plugin.dispatch("watch", {"interval_ms": 200})["watching"]
    assert len(node.timers) == 1 and node.timers[0].interval == 0.2
    second_tick = node.timers[0].callback
    assert plugin.dispatch("stop", {})["watching"] is False
    count = len(node.messages)
    tick()
    second_tick()
    assert len(node.messages) == count and not node.timers
    assert plugin.dispatch("status", {})["running"]


def test_error_results_and_watch_reset(card):
    plugin, _, node, _ = card
    calibration(node)
    pit, _, _ = geometry["scene"]("pit")
    import numpy as np
    empty = geometry["encode"](np.zeros((480, 640)))
    plugin.dispatch("watch", {})
    tick = node.timers[0].callback
    for stamp, data in enumerate((pit, pit, geometry["encode"](np.zeros((10, 10))),
                                  pit, pit, empty), start=1):
        receive(node, data, stamp)
        tick()
        result = node.messages[-1]
        if stamp in (3, 6):
            reason = "bad_depth_format" if stamp == 3 else "no_ground_reference"
            assert result == {"ok": False, "reason": reason}
            assert plugin.dispatch("status", {})["reason"] == reason
        else:
            assert result["ok"] and not result["hazards"]


def test_rejects_wrong_transport_and_arguments(card):
    plugin, _, node, _ = card
    receive(node, b"payload", 1, fmt="jpeg")
    assert plugin.dispatch("scan", {}) == {"ok": False, "reason": "bad_depth_format"}
    for invalid in (True, -1, 0, 1.5, "10", 10**30):
        assert "error" in plugin.dispatch("watch", {"interval_ms": invalid})
    assert "error" in plugin.dispatch("scan", {"interval_ms": 10})
    assert "error" in plugin.dispatch("fly", {})


def test_camera_declarations_require_both_fovs_and_match_depth_source():
    from common.traversability.processor import declared_intrinsics, depth_declarations

    entry = dict(schema="motus.camera/1", id="test/depth",
                 topic="/as2w/camera/depth", format="image/depth-zlib",
                 frame_id="optical", width=640, height=480, source="measured",
                 distortion_model="pinhole", rectified=True, centered=True,
                 half_fov_rad=0.6, half_fov_v_rad=0.5)

    def resolve(candidate, frame="optical"):
        return declared_intrinsics(depth_declarations([candidate], entry["topic"]), frame)

    assert resolve(entry, "rgb") is None
    for invalid in (
        {"schema": None}, {"id": ""}, {"format": "image/jpeg"},
        {"source": "unknown"}, {"distortion_model": "fisheye"},
        {"D": [0.1]}, {"topic": "/as2w/another_depth"}, {"width": 320},
        {"half_fov_v_rad": None}, {"rectified": False}, {"frame_id": ""},
    ):
        assert resolve(entry | invalid) is None
    intrinsics = resolve(entry)
    assert intrinsics["cx"] == 319.5 and intrinsics["cy"] == 239.5
    assert intrinsics["fx"] > intrinsics["fy"] > 0

    matrix = [420, 0, 319.5, 0, 420, 239.5, 0, 0, 1]
    assert resolve(entry | {"K": matrix})["fx"] == 420
    assert resolve(entry | {"K": matrix[:6]}) is None


def test_capture_reference_uses_exact_stamp_and_optical_fallback(monkeypatch):
    from common.traversability._ros_lifecycle import CaptureReference

    calls = []
    stamp = header(42).stamp
    transform = SimpleNamespace(
        rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
    )

    class TransformException(Exception):
        pass

    class Buffer:
        def lookup_transform(self, target, source, at):
            calls.append((target, source, at))
            if target == "base_link":
                raise TransformException()
            return SimpleNamespace(transform=transform)

    tf = ModuleType("tf2_ros")
    tf.Buffer = Buffer
    tf.TransformException = TransformException
    tf.TransformListener = lambda buffer, node, spin_thread: None
    time = ModuleType("rclpy.time")
    time.Time = SimpleNamespace(from_msg=lambda msg: msg)
    monkeypatch.setitem(sys.modules, "tf2_ros", tf)
    monkeypatch.setitem(sys.modules, "rclpy.time", time)

    resolve = CaptureReference(None, "gravity")
    frame, _, up = resolve("optical", stamp)
    assert frame == "camera_link" and up == (1.0, -0.0, -0.0)
    assert calls == [("base_link", "optical", stamp), ("optical", "gravity", stamp)]
    assert resolve("optical", header(0).stamp) == ("camera_link", None, None)
    assert len(calls) == 2

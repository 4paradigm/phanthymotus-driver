"""Offline front-scanner wire, registration and callback regression tests."""

from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import json
import struct
import threading
from types import SimpleNamespace

import pytest

from test_lynx_m20_driver import m20, registered_nodes
import m20_pointcloud as pointcloud
from common.vendor_runtime import DriverBundle


def cloud(points, *, bigendian=False, datatype=7, width=None, padding=0):
    """Noncontiguous XYZ, an extra field and optional padded organized rows."""
    scalar = "f" if datatype == 7 else "d"
    size = struct.calcsize(scalar)
    offsets = {"x": 4 + size * 2, "y": 4, "z": 4 + size}
    step = 4 + size * 3
    width = len(points) if width is None else width
    height = len(points) // width if width else 1
    row_step = width * step + padding
    data = bytearray(row_step * height)
    for index, (x, y, z) in enumerate(points):
        row, col = divmod(index, width)
        offset = row * row_step + col * step
        for axis, value in zip(("x", "y", "z"), (x, y, z)):
            struct.pack_into((">" if bigendian else "<") + scalar, data,
                             offset + offsets[axis], value)
    return SimpleNamespace(
        fields=[SimpleNamespace(name=axis, offset=offsets[axis], datatype=datatype, count=1)
                for axis in ("z", "x", "y")],
        width=width, height=height, point_step=step, row_step=row_step,
        is_bigendian=bigendian, data=bytes(data),
        header=SimpleNamespace(frame_id="front_lidar", stamp=SimpleNamespace(sec=12, nanosec=34)),
    )


def unpack(packet):
    step, count = struct.unpack_from("<II", packet)
    assert step == 12
    assert len(packet) == 8 + count * step
    return list(struct.iter_unpack("<fff", packet[8:]))


@pytest.fixture
def nodes():
    with registered_nodes("pro") as instance:
        yield instance


def publisher(nodes):
    return nodes.core.publishers["/host/lynx_m20/lidar"]


def deliver(nodes, message):
    nodes.robot.subscriptions["/LIDAR/POINTS"].callback(message)


@pytest.mark.parametrize("variant", ["standard", "pro"])
def test_real_node_registration_matches_front_wire_type_and_keeps_rear_raw(variant):
    with registered_nodes(variant) as nodes:
        tools = {tool["name"]: tool for tool in m20.M20StatePlugin(nodes).get_tools()}
        front, rear = nodes.streams["lidar"], nodes.streams["lidar_rear"]
        assert tools["lidar"]["topic_out"] == [
            {"topic": front["topic"], "format": "sensor/pointcloud"}]
        assert tools["lidar_rear"]["topic_out"] == [
            {"topic": rear["topic"], "format": "pointcloud/ros2"}]
        assert front["robot_topic"] == "/LIDAR/POINTS"
        assert rear["robot_topic"] == "/LIDAR/POINTS2"
        assert nodes.robot.subscriptions["/LIDAR/POINTS"].message_type.__name__ == "PointCloud2"
        assert publisher(nodes).message_type.__name__ == "UInt8MultiArray"
        rear_pub = nodes.core.publishers[rear["topic"]]
        assert rear_pub.message_type.__name__ == "PointCloud2"
        assert nodes.robot.subscriptions["/LIDAR/POINTS"].qos.reliability == "best_effort"
        assert nodes.robot.subscriptions["/LIDAR/POINTS2"].qos == 10
        message = cloud([(1, 2, 3)])
        nodes.robot.subscriptions["/LIDAR/POINTS2"].callback(message)
        assert rear_pub.messages == [message]
        assert rear_pub.messages[0] is message
        assert not publisher(nodes).messages


@pytest.mark.parametrize("bigendian", [False, True])
@pytest.mark.parametrize("datatype", [7, 8])
def test_xyz_offsets_row_padding_endianness_and_canvas_binary(bigendian, datatype):
    points = [(1, 2, 3), (-4, 0.5, 6), (7, -8, 9), (10, 11, -12)]
    packet, metadata = pointcloud.convert_pointcloud(
        cloud(points, bigendian=bigendian, datatype=datatype, width=2, padding=8))
    assert packet[:8] == struct.pack("<II", 12, len(points))
    assert unpack(packet) == points
    assert metadata["output_count"] == metadata["valid_count"] == 4
    assert metadata["invalid_count"] == 0
    assert metadata["frame_id"] == "front_lidar"
    assert metadata["stamp"] == {"sec": 12, "nanosec": 34}


def test_actual_front_callback_publishes_encoded_uint8_payload(nodes):
    deliver(nodes, cloud([(1, 2, 3), (-4, 5, -6)]))
    outputs = publisher(nodes).messages
    assert len(outputs) == 1
    assert type(outputs[0]) is publisher(nodes).message_type
    assert unpack(bytes(outputs[0].data)) == [(1, 2, 3), (-4, 5, -6)]
    state = nodes.values["lidar"]
    assert state["received"] and state["output_count"] == 2
    assert state["format"] == "sensor/pointcloud"
    json.dumps(state, allow_nan=False)


def test_zero_width_cloud_publishes_valid_empty_packet(nodes):
    empty = cloud([])
    empty.point_step = empty.row_step = 0
    empty.fields = []
    deliver(nodes, empty)
    assert bytes(publisher(nodes).messages[0].data) == struct.pack("<II", 12, 0)
    assert nodes.values["lidar"]["output_count"] == 0
    assert nodes.values["lidar"]["last_error"] is None


def test_nan_inf_and_float32_overflow_points_are_filtered(nodes):
    deliver(nodes, cloud([(float("nan"), 1, 2), (1, float("inf"), 2),
                          (1, 2, -float("inf")), (1e39, 0, 0), (3, 4, 5)], datatype=8))
    assert unpack(bytes(publisher(nodes).messages[0].data)) == [(3, 4, 5)]
    assert nodes.values["lidar"]["invalid_count"] == 4
    assert nodes.values["lidar"]["valid_count"] == 1


def test_all_nonfinite_points_produce_empty_packet(nodes):
    deliver(nodes, cloud([(float("nan"), 0, 0)]))
    assert bytes(publisher(nodes).messages[0].data) == struct.pack("<II", 12, 0)


@pytest.mark.parametrize("changes", [
    {"data": b""}, {"data": b"\0"}, {"data": 10},
    {"point_step": 0}, {"point_step": -1}, {"point_step": True}, {"point_step": 1.5},
    {"point_step": 4}, {"row_step": 4}, {"fields": []}, {"fields": None},
    {"width": -1}, {"is_bigendian": "false"},
], ids=["empty-data", "truncated", "numeric-data", "zero-step", "negative-step", "bool-step",
        "fractional-step", "short-step", "short-row", "missing-xyz", "null-fields", "bad-width", "bad-endian"])
def test_bad_layout_is_dropped_and_next_good_frame_recovers(nodes, changes):
    message = cloud([(1, 2, 3)])
    for key, value in changes.items():
        setattr(message, key, value)
    with pytest.raises(ValueError):
        pointcloud.convert_pointcloud(message)
    deliver(nodes, message)
    assert publisher(nodes).messages == []
    assert nodes.values["lidar"]["last_error"]
    deliver(nodes, cloud([(4, 5, 6)]))
    assert unpack(bytes(publisher(nodes).messages[0].data)) == [(4, 5, 6)]
    assert nodes.values["lidar"]["last_error"] is None


@pytest.mark.parametrize("malformation", ["missing", "offset", "negative-offset", "datatype", "count", "duplicate"])
def test_malformed_fields_do_not_escape_real_callback(nodes, malformation):
    message = cloud([(1, 2, 3)])
    if malformation == "missing":
        message.fields.pop()
    elif malformation == "duplicate":
        message.fields.append(deepcopy(message.fields[0]))
    else:
        key, value = {"offset": ("offset", 1000), "negative-offset": ("offset", -1),
                      "datatype": ("datatype", 99), "count": ("count", 0)}[malformation]
        setattr(message.fields[0], key, value)
    deliver(nodes, message)
    assert publisher(nodes).messages == []
    assert nodes.values["lidar"]["state"] == "error"


def test_missing_message_attributes_do_not_escape_real_callback(nodes):
    deliver(nodes, SimpleNamespace())
    assert publisher(nodes).messages == []
    assert nodes.values["lidar"]["last_error"]


def test_output_budget_samples_across_whole_cloud():
    source = cloud([(float(i), 0, 0) for i in range(40001)])
    packet, metadata = pointcloud.convert_pointcloud(source)
    points = unpack(packet)
    assert metadata["output_count"] == len(points) == 40000
    assert points[0] == (0, 0, 0) and points[-1] == (40000, 0, 0)
    assert len(packet) == 480008


@pytest.mark.parametrize("action", ["info", "start", "stop", "read", "lidar", "unknown"])
def test_front_dispatch_branches_return_plain_dicts_with_matching_format(nodes, action):
    plugin = m20.M20StatePlugin(nodes)
    result = DriverBundle([plugin]).dispatch("lidar", {"action": action})
    assert type(result) is dict
    assert "content" not in result
    json.dumps(result, allow_nan=False)
    if action == "unknown":
        assert result["state"] == "error"
    else:
        assert result["format"] == "sensor/pointcloud"
        assert result["topic_out"] == [{"topic": "/host/lynx_m20/lidar", "format": "sensor/pointcloud"}]


def test_front_stop_is_idempotent_and_restart_only_publishes_new_frames(nodes):
    plugin = m20.M20StatePlugin(nodes)
    args = {"_tool_name": "lidar"}
    deliver(nodes, cloud([(1, 2, 3)]))
    for _ in range(2):
        assert plugin.dispatch("stop", args)["state"] == "idle"
    deliver(nodes, cloud([(4, 5, 6)]))
    assert len(publisher(nodes).messages) == 1
    assert plugin.dispatch("start", args)["received"] is False
    assert len(publisher(nodes).messages) == 1
    deliver(nodes, cloud([(7, 8, 9)]))
    assert unpack(bytes(publisher(nodes).messages[-1].data)) == [(7, 8, 9)]


@pytest.mark.parametrize("action", ["info", "start", "stop", "read"])
def test_front_no_argument_lifecycle_accepts_none(nodes, action):
    assert type(nodes.front_lidar.dispatch(action, None)) is dict
    assert nodes.front_lidar.dispatch(action, [])["state"] == "error"


def test_unexpected_conversion_and_publication_errors_do_not_escape_callback(nodes, monkeypatch):
    for target, name in ((pointcloud, "convert_pointcloud"), (publisher(nodes), "publish")):
        with monkeypatch.context() as patcher:
            def fail(*args):
                raise RuntimeError("injected failure")
            patcher.setattr(target, name, fail)
            deliver(nodes, cloud([(1, 2, 3)]))
            assert nodes.values["lidar"]["last_error"] == "injected failure"
        deliver(nodes, cloud([(4, 5, 6)]))
        assert nodes.values["lidar"]["last_error"] is None


def test_stop_cancels_conversion_without_holding_state_lock(nodes, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    convert = pointcloud.convert_pointcloud

    def blocked(message):
        entered.set()
        assert release.wait(2)
        return convert(message)

    monkeypatch.setattr(pointcloud, "convert_pointcloud", blocked)
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(deliver, nodes, cloud([(1, 2, 3)]))
        try:
            assert entered.wait(1)
            assert nodes.front_lidar.dispatch("stop", {})["state"] == "idle"
        finally:
            release.set()
        future.result(timeout=1)
    assert publisher(nodes).messages == []


def test_publication_does_not_hold_front_state_lock(nodes, monkeypatch):
    entered, release = threading.Event(), threading.Event()

    def blocked(output):
        entered.set()
        assert release.wait(2)

    monkeypatch.setattr(publisher(nodes), "publish", blocked)
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(deliver, nodes, cloud([(1, 2, 3)]))
        try:
            assert entered.wait(1)
            acquired = nodes.front_lidar._lock.acquire(timeout=0.5)
            assert acquired
            nodes.front_lidar._lock.release()
        finally:
            release.set()
        future.result(timeout=1)

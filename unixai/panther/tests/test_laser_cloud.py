"""Check geometry and transport for a planar Panther lidar frame."""
import math
import struct
import sys
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core_bridge import encode_bridge_payload, output_topics
from device import PantherDevice, project_laser_scan
from plugins import build_plugins
from spatial_inputs import filter_laser_speckles


def test_laser_card_publishes_xyz_and_preserves_scan_header_for_ros():
    device = object.__new__(PantherDevice)
    device._topics = output_topics("test")
    device._lock = threading.RLock()
    device._cache = {}
    device._last_card_publish = {}
    device._laser_cloud_type = SimpleNamespace
    device._laser_cloud_fields = object()
    device._laser_cloud_pub = Mock()
    device._bridge = Mock()
    header = SimpleNamespace(frame_id="base_link", stamp=object())
    device._on_laser(SimpleNamespace(
        header=header, angle_min=-math.pi / 2, angle_increment=math.pi / 2,
        range_min=0.1, range_max=8.0,
        ranges=[2.0, float("nan"), 3.0, float("inf"), 9.0, 0.01],
    ))

    spec = build_plugins({"plugins": {"laser_scan": {"enabled": True}}}, "test", device)[0].get_tool()
    assert spec["topic_out"] == [{"topic": "/test/panther/laser_scan/points", "format": "sensor/pointcloud"}]
    card, raw = device._bridge.publish.call_args.args
    cloud, = device._laser_cloud_pub.publish.call_args.args
    assert cloud.header is header
    assert (cloud.width, cloud.height, cloud.point_step, cloud.row_step) == (2, 1, 12, 24)
    assert bytes(cloud.data) == raw
    wire = encode_bridge_payload(card, raw)["data"]
    assert struct.unpack_from("<II", wire) == (12, 2)
    assert [tuple(round(v, 6) for v in point) for point in struct.iter_unpack("<fff", wire[8:])] == [
        (0.0, -2.0, 0.0), (0.0, 3.0, 0.0)
    ]


MOUNT = ((.22584, 0., .26558), (0., 0., 0.))


def _front_scan(ms, echo=True):
    # Reproduce the isolated 222 mm return at beam 1597 on the front scanner.
    ranges = [math.inf] * 1800
    ranges[900] = 1.2
    ranges[1700] = .163
    if echo:
        ranges[1597] = .222
    stamp = SimpleNamespace(sec=ms // 1000, nanosec=ms % 1000 * 1_000_000)
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="link_front_radar", stamp=stamp),
        angle_min=-math.pi, angle_max=math.pi, angle_increment=math.pi / 900,
        range_min=.1, range_max=50., ranges=ranges)


def _device():
    device = object.__new__(PantherDevice)
    device._lock = threading.RLock()
    device._laser_lock = threading.Lock()
    device._laser_topics = ("/scan", "/lidar_front/scan")
    device._laser_seen = {}
    device._laser_mounts = {"link_front_radar": MOUNT}
    device._laser_filter_enabled = True
    device._cache = {}
    device._callback_errors = {}
    device._last_card_publish = {}
    device._laser_cloud_type = SimpleNamespace
    device._laser_cloud_fields = object()
    device._laser_cloud_pub = Mock()
    device._bridge = Mock()
    return device


def test_filter_uses_unthrottled_scans_and_keeps_raw_diagnostics():
    device = _device()
    with patch("device.time.monotonic") as clock:
        for ms in (1000, 1090, 1190, 1290):
            clock.return_value = ms / 1000
            msg = _front_scan(ms, echo=ms == 1290)
            device._on_laser_topic(msg, "/lidar_front/scan")
        assert device._bridge.publish.call_count == 2
        expected = project_laser_scan(_front_scan(1290, False), MOUNT)
        device._bridge.publish.assert_called_with("laser_scan", expected)
        cloud = device._laser_cloud_pub.publish.call_args.args[0]
        assert bytes(cloud.data) == expected and cloud.header.stamp is msg.header.stamp
        assert msg.ranges[1597] == .222
        info = device.sensor_info("laser_scan")
        assert info["last_cloud_filter"] == {"stamp_ns": 1290000000, "removed": 1, "removed_total": 1}
        assert info["ranges"][1597 // 5] == .222
        # A new single-beam object first seen on an unpublished scan is
        # already confirmed by the next publication.
        for ms in (1380, 1480, 1580):
            clock.return_value = ms / 1000
            device._on_laser_topic(_front_scan(ms, echo=ms >= 1480), "/lidar_front/scan")
        device._bridge.publish.assert_called_with("laser_scan", project_laser_scan(msg, MOUNT))
        assert device.sensor_info("laser_scan")["last_cloud_filter"]["removed"] == 0


def test_filter_disabled_preserves_isolated_return():
    device = _device()
    device._laser_filter_enabled = False
    with patch("device.time.monotonic", side_effect=[1., 1.3]):
        device._on_laser(_front_scan(1000, False))
        msg = _front_scan(1100)
        device._on_laser(msg)
    device._bridge.publish.assert_called_with("laser_scan", project_laser_scan(msg, MOUNT))


@pytest.mark.parametrize("ms,topic", [(1100, "/scan"), (0, "/lidar_front/scan"),
                                      (990, "/lidar_front/scan"), (1000, "/lidar_front/scan"),
                                      (1250, "/lidar_front/scan")])
def test_filter_passes_source_change_or_discontinuous_stamp(ms, topic):
    device = _device()
    with patch("device.time.monotonic", side_effect=[1., 1., 1.3, 1.3]):
        device._on_laser_topic(_front_scan(1000, False), "/lidar_front/scan")
        msg = _front_scan(ms)
        device._on_laser_topic(msg, topic)
    device._bridge.publish.assert_called_with("laser_scan", project_laser_scan(msg, MOUNT))


def test_filter_keeps_supported_points_and_obstacles_outside_the_edge():
    def cloud(*pairs):
        return b"".join(struct.pack("<fff", x, y, .26) for x, y in pairs)

    background = cloud((1., 0.))
    edge = cloud((.057, .144))
    assert filter_laser_speckles(background + edge, background) == background
    assert filter_laser_speckles(edge, background) == edge
    assert filter_laser_speckles(background + edge, b"") == background + edge
    moved = background + cloud((.10, .18))
    assert filter_laser_speckles(background + edge, moved) == background + edge
    for returns in (edge + cloud((.055, .145)), cloud((.057, .16)), cloud((.39, 0.)),
                    cloud((.057, -.13)), cloud((-.3, .1))):
        assert filter_laser_speckles(background + returns, background) == background + returns

"""Regression checks for the Helios lidar wire format and SDK lifecycle."""

import asyncio
import os
import socket
import struct
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios import lidar
from rokae.helios.sdk_lidar_worker import HEADER, MAGIC, XYZ, pack_points


def test_unknown_lidar_action_returns_none():
    plugin = lidar.HeliosLidar({}, "rokae_helios", None)
    bundle = DriverBundle([plugin])
    assert bundle.dispatch("lidar_cloud", {"action": "unknown"}) is None


def test_cloud_registration_without_sdk(monkeypatch, tmp_path):
    monkeypatch.setenv("HELIOS_LIDAR_SDK_PYTHON", str(tmp_path / "python"))
    plugin = lidar.HeliosLidar({}, "rokae_helios", None)

    plugin.start()  # Other Helios cards can still start when this SDK is absent.
    status = plugin.dispatch("status", {})

    assert status["state"] == "idle"
    assert not status["sdk_installed"]
    with pytest.raises(ValueError, match="bundled Python and VMR SDK"):
        plugin.dispatch("start", {})
    assert status["preview_sources"] == []
    assert {source["available"] for source in status["sources"].values()} == {False}
    preview = [{"topic": "/rokae_helios/lidar/preview", "format": "sensor/pointcloud"}]
    assert plugin.get_tool()["name"] == "lidar_cloud"
    assert status["topic_out"] == plugin.get_tool()["topic_out"] == preview
    info = plugin.dispatch("info", {})
    assert info["topic_out"] == preview
    assert info["native_topics"] == [
        {"topic": "/rokae_helios/lidar/left_front/points", "message_type": "sensor_msgs/msg/PointCloud2"},
        {"topic": "/rokae_helios/lidar/right_rear/points", "message_type": "sensor_msgs/msg/PointCloud2"},
    ]
    for port in info["native_topics"]:
        assert port["topic"] in info["description"]
        assert port["message_type"] in info["description"]


@pytest.fixture
def lidar_with_ros(monkeypatch):
    node_type = Mock(side_effect=lambda *args, **kwargs: Mock())
    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(Node=node_type))
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(
        qos_profile_sensor_data=SimpleNamespace(reliability=1), QoSProfile=Mock()))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(PointCloud2=Mock(), PointField=Mock()))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(UInt8MultiArray=Mock()))
    executor = Mock()
    client = Mock(installed=True)
    client.snapshot.return_value = {}
    plugin = lidar.HeliosLidar({}, "rokae_helios", SimpleNamespace(ctx_core=None, executor_core=executor), client)
    return plugin, executor, client


def test_card_stop_releases_sdk_and_publishers_and_start_recreates_them(lidar_with_ros):
    plugin, executor, client = lidar_with_ros
    plugin.start()  # Driver startup also serves native ROS subscribers.
    started = plugin.dispatch("start", {})
    assert started["state"] == "running" and started["sdk_installed"]
    assert started["topic_out"] == plugin.get_tool()["topic_out"]
    client.start.assert_called_once_with()
    first = executor.add_node.call_args.args[0]
    assert first.create_publisher.call_count == 3
    old_tick = first.create_timer.call_args.args[1]

    for _ in range(2):
        assert plugin.dispatch("stop", {}) == {"state": "idle", "topic_out": started["topic_out"]}
    client.stop.assert_called_once_with()
    executor.remove_node.assert_called_once_with(first)
    first.destroy_node.assert_called_once_with()
    assert plugin.dispatch("status", {})["state"] == "idle"

    assert plugin.dispatch("start", {})["state"] == "running"
    second = executor.add_node.call_args.args[0]
    assert second is not first and second.create_publisher.call_count == 3
    assert client.start.call_args_list == [call(), call()]
    # A queued timer from the stopped generation must not touch its destroyed publishers.
    client.snapshot.reset_mock()
    old_tick()
    client.snapshot.assert_not_called()
    second.create_timer.call_args.args[1]()
    client.snapshot.assert_called_once_with()
    plugin.stop()


def test_stop_can_be_retried_after_worker_shutdown_failure(lidar_with_ros):
    plugin, executor, client = lidar_with_ros
    plugin.start()
    client.stop.side_effect = [RuntimeError("worker still alive"), None]
    with pytest.raises(RuntimeError, match="worker still alive"):
        plugin.dispatch("stop", {})
    executor.remove_node.assert_not_called()
    assert plugin.dispatch("stop", {})["state"] == "idle"
    executor.remove_node.assert_called_once()


def test_failed_client_start_releases_ros_node_before_retry(lidar_with_ros):
    plugin, executor, client = lidar_with_ros
    client.start.side_effect = [RuntimeError("cannot launch worker"), None]
    with pytest.raises(RuntimeError, match="cannot launch worker"):
        plugin.dispatch("start", {})
    first = executor.add_node.call_args.args[0]
    first.destroy_node.assert_called_once_with()
    executor.remove_node.assert_called_once_with(first)
    assert plugin.dispatch("status", {})["state"] == "idle"
    assert plugin.dispatch("start", {})["state"] == "running"
    plugin.stop()


def test_native_publishers_follow_their_own_subscribers(lidar_with_ros):
    plugin, _, client = lidar_with_ros
    preview, left, right = Mock(), Mock(), Mock()
    publishers = {
        "/rokae_helios/lidar/preview": preview,
        "/rokae_helios/lidar/left_front/points": left,
        "/rokae_helios/lidar/right_rear/points": right,
    }
    node = Mock()
    node.create_publisher.side_effect = lambda kind, topic, qos: publishers[topic]
    sys.modules["rclpy.node"].Node.side_effect = lambda *args, **kwargs: node
    point_cloud = sys.modules["sensor_msgs.msg"].PointCloud2
    point_cloud.side_effect = lambda **kwargs: SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace()), **kwargs)
    point_field = sys.modules["sensor_msgs.msg"].PointField
    point_field.FLOAT32 = 7
    point_field.side_effect = SimpleNamespace

    left_cloud = lidar.Cloud(2_000_000_123, 2, XYZ.pack(1, 2, 3) + XYZ.pack(-4, 5, 6), 1)
    right_cloud = lidar.Cloud(2_010_000_456, 1, XYZ.pack(7, 8, 9), 1)
    client.snapshot.return_value = {-4: left_cloud, -8: right_cloud}
    preview.get_subscription_count.return_value = 1
    left.get_subscription_count.return_value = right.get_subscription_count.return_value = 0
    plugin.start()
    tick = node.create_timer.call_args.args[1]
    tick()
    preview.publish.assert_called_once()
    point_cloud.assert_not_called()

    left.get_subscription_count.return_value = 1
    tick()
    left.publish.assert_called_once()
    right.publish.assert_not_called()
    assert point_cloud.call_count == 1
    msg = left.publish.call_args.args[0]
    assert (msg.height, msg.width, msg.point_step, msg.row_step) == (1, 2, 12, 24)
    assert [(f.name, f.offset, f.datatype, f.count) for f in msg.fields] == [
        ("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1),
    ]
    assert msg.header.frame_id == "rokae_helios/chassis_cloud"
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (2, 123)
    assert bytes(msg.data) == left_cloud.xyz

    left.get_subscription_count.return_value = 0
    right.get_subscription_count.return_value = 1
    client.snapshot.return_value[-4] = lidar.Cloud(2_020_000_000, 1, XYZ.pack(10, 11, 12), 2)
    tick()
    tick()
    left.publish.assert_called_once()
    right.publish.assert_called_once()
    assert bytes(right.publish.call_args.args[0].data) == right_cloud.xyz
    assert point_cloud.call_count == 2


def test_preview_sampling_and_timestamp_alignment():
    left = lidar.Cloud(2_000_000_000, 4_000, XYZ.pack(1.0, 2.0, -3.0) * 4_000, 0)
    right = lidar.Cloud(2_200_000_000, 4_000, XYZ.pack(4.0, 5.0, 6.0) * 4_000, 0)

    pair = lidar.preview_frames({-8: right, -4: left})
    preview = lidar.pack_preview(tuple(pair.values()))

    assert tuple(pair) == (-4, -8)
    assert struct.unpack_from("<II", preview) == (12, 6_000)
    assert len(preview) == 8 + 6_000 * 12
    assert XYZ.unpack_from(preview, 8) == (-1.0, -2.0, -3.0)
    assert XYZ.unpack_from(preview, 8 + 3_000 * 12) == (-4.0, -5.0, 6.0)
    outside_window = lidar.Cloud(1_900_000_000, left.count, left.xyz, 0)
    assert lidar.preview_frames({-4: outside_window, -8: right}) == {-8: right}


def test_worker_emits_only_finite_xyz():
    valid = SimpleNamespace(x=1.0, y=-2.0, z=3.0)
    invalid = SimpleNamespace(x=float("inf"), y=0.0, z=0.0)

    assert pack_points([invalid, valid]).tobytes() == XYZ.pack(1.0, -2.0, 3.0)


def test_read_cloud_rejects_truncated_payload():
    async def read():
        stream = asyncio.StreamReader()
        stream.feed_data(HEADER.pack(MAGIC, -4, 1, 2) + XYZ.pack(1, 2, 3))
        stream.feed_eof()
        with pytest.raises(asyncio.IncompleteReadError):
            await lidar.read_cloud(stream)

    asyncio.run(read())


def test_short_subscription_preserves_latest_complete_cloud(monkeypatch):
    client = lidar.SdkLidarClient({})
    monkeypatch.setattr(lidar, "SDK_SUBSCRIPTION_WINDOW_S", .03)
    started = []
    reaped = []

    class Worker:
        def __init__(self, sender):
            self.sender = sender

        def kill(self):
            self.sender.close()

        async def wait(self):
            reaped.append(self)

    async def spawn(*args, **kwargs):
        fd = int(args[-1])
        assert kwargs["pass_fds"] == (fd,)
        assert "stdout" not in kwargs and "stderr" not in kwargs
        # Simulate inheriting the socket independently of the parent's reference.
        borrowed = socket.socket(fileno=fd)
        try:
            worker = Worker(borrowed.dup())
        finally:
            borrowed.detach()
        started.append(worker)
        if len(started) == 1:
            packet = HEADER.pack(MAGIC, -4, 1, 1) + XYZ.pack(1, 2, 3)
            incomplete = HEADER.pack(MAGIC, -4, 2, 1) + b"\x00"
            worker.sender.sendall(packet + incomplete)
        else:
            clouds = client.snapshot()
            assert clouds[-4].stamp_ns == 1
            assert clouds[-4].xyz == XYZ.pack(1, 2, 3)
            client._stop.set()
        return worker

    monkeypatch.setattr(asyncio, "create_subprocess_exec", spawn)

    async def run():
        await asyncio.wait_for(client._run(), timeout=1)

    asyncio.run(run())
    assert len(started) == 2
    assert reaped == started
    assert client.snapshot() == {}


@pytest.mark.skipif(os.name != "posix", reason="the SDK runs on Linux and inherits a POSIX fd")
def test_worker_keeps_native_diagnostics_out_of_clouds(tmp_path):
    (tmp_path / "py_client_common.py").write_text(
        "class ClientConfig: pass\ndef init_client(config): return True\n"
    )
    (tmp_path / "point_cloud.py").write_text(
        "import os\nfrom types import SimpleNamespace as Obj\n"
        "def has_point_cloud_dev(): return True\n"
        "def point_cloud_pub(callback):\n"
        "    os.write(1, b'sdk stdout\\n')\n"
        "    os.write(2, b'sdk stderr\\n')\n"
        "    callback(Obj(location=-8, timestamp_ns=2, points=[Obj(x=4, y=5, z=6)]))\n"
        "    os._exit(0)\n"
    )
    worker = Path(lidar.__file__).with_name("sdk_lidar_worker.py")
    env = dict(os.environ, PYTHONPATH=os.pathsep.join((str(worker.parents[2]), str(tmp_path))))
    receiver, sender = socket.socketpair()
    with receiver, sender:
        fd = sender.fileno()
        process = subprocess.run(
            [sys.executable, str(worker), "127.0.0.1", "9003", str(fd)],
            env=env, pass_fds=(fd,), capture_output=True, check=True, timeout=10,
        )
        sender.close()
        with receiver.makefile("rb") as frames:
            assert frames.read() == HEADER.pack(MAGIC, -8, 2, 1) + XYZ.pack(4, 5, 6)
    assert process.stdout == b"sdk stdout\n"
    assert process.stderr == b"sdk stderr\n"

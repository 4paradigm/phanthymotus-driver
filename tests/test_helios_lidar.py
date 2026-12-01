"""Regression checks for the Helios lidar wire format and SDK lifecycle."""

import asyncio
import os
import socket
import struct
import subprocess
import time
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from rokae.helios import lidar
from rokae.helios.sdk_lidar_worker import HEADER, MAGIC, XYZ, pack_points


def test_cloud_registration_without_sdk(monkeypatch, tmp_path):
    monkeypatch.setenv("HELIOS_LIDAR_SDK_PYTHON", str(tmp_path / "python"))
    plugin = lidar.HeliosLidar({}, "rokae_helios", None)

    plugin.start()  # Other Helios cards can still start when this SDK is absent.
    status = plugin.dispatch("status", {})

    assert status["state"] == "idle"
    assert not status["sdk_installed"]
    with pytest.raises(ValueError, match="VMR SDK mounts"):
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
    plugin.start()  # Driver startup opens nothing; the card starts acquisition.
    executor.add_node.assert_not_called()
    client.start.assert_not_called()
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
    plugin.dispatch("start", {})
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


def test_clouds_are_serialized_only_for_subscribers(lidar_with_ros):
    plugin, executor, client = lidar_with_ros
    plugin.dispatch("start", {})
    node = executor.add_node.call_args.args[0]
    publisher = node.create_publisher.return_value
    tick = node.create_timer.call_args.args[1]
    client.snapshot.return_value = {-4: lidar.Cloud(1, 1, XYZ.pack(1, 2, 3), time.monotonic())}
    publisher.get_subscription_count.return_value = 0
    tick()
    publisher.publish.assert_not_called()
    publisher.get_subscription_count.return_value = 1
    tick()
    assert publisher.publish.call_count == 2  # The native cloud and the preview.
    plugin.stop()


def test_preview_sampling_and_timestamp_alignment():
    left = lidar.Cloud(2_000_000_000, 4_000, XYZ.pack(1.0, 2.0, -3.0) * 4_000, 0)
    right = lidar.Cloud(2_200_000_000, 4_000, XYZ.pack(4.0, 5.0, 6.0) * 4_000, 0)

    pair = lidar.preview_frames({-8: right, -4: left})
    preview = lidar.pack_preview(tuple(pair.values()))

    assert tuple(pair) == (-4, -8)
    assert preview[:8] == struct.pack("<II", XYZ.size, 6_000)
    assert len(preview) == 8 + 6_000 * XYZ.size
    # Rotated about X for the renderer's default axes, never mirrored.
    assert XYZ.unpack_from(preview, 8) == (1.0, -2.0, 3.0)
    assert XYZ.unpack_from(preview, 8 + 3_000 * XYZ.size) == (4.0, -5.0, -6.0)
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


class _Worker:
    def __init__(self, sender):
        self.sender = sender

    def kill(self):
        self.sender.close()

    async def wait(self):
        pass


def _adopt(fd):
    # Simulate inheriting the socket independently of the parent's reference.
    borrowed = socket.socket(fileno=fd)
    try:
        return _Worker(borrowed.dup())
    finally:
        borrowed.detach()


def test_one_worker_streams_clouds_and_is_replaced_when_it_breaks(monkeypatch):
    client = lidar.SdkLidarClient({})
    started, stored = [], []

    async def spawn(*args, **kwargs):
        fd = int(args[-1])
        assert kwargs["pass_fds"] == (fd,)
        assert "stdout" not in kwargs and "stderr" not in kwargs
        worker = _adopt(fd)
        started.append(worker)
        if len(started) == 1:
            async def stream():
                for stamp in (1, 2):
                    worker.sender.sendall(HEADER.pack(MAGIC, -4, stamp, 1) + XYZ.pack(1, 2, stamp))
                    while client.snapshot().get(-4, lidar.Cloud(0, 0, b"", 0)).stamp_ns != stamp:
                        await asyncio.sleep(.01)
                    stored.append(stamp)
                # A cut-off frame and EOF: the worker died mid-frame.
                worker.sender.sendall(HEADER.pack(MAGIC, -4, 3, 1) + b"\x00")
                worker.sender.close()
            asyncio.ensure_future(stream())
        else:
            assert client.snapshot() == {}  # A broken worker's clouds are not kept.
            client._stop.set()
        return worker

    real_sleep = asyncio.sleep
    monkeypatch.setattr(asyncio, "create_subprocess_exec", spawn)
    monkeypatch.setattr(lidar.asyncio, "sleep", lambda seconds: real_sleep(min(seconds, .01)))
    asyncio.run(asyncio.wait_for(client._run(), timeout=2))
    assert stored == [1, 2]  # One worker delivered successive clouds without being restarted.
    assert len(started) == 2


def test_stop_is_prompt_while_waiting_for_a_frame(monkeypatch, tmp_path):
    client = lidar.SdkLidarClient({})
    client._python, client._lib = Path(sys.executable), tmp_path
    workers = []

    async def spawn(*args, **kwargs):
        workers.append(_adopt(int(args[-1])))  # Sends nothing.
        return workers[-1]

    monkeypatch.setattr(asyncio, "create_subprocess_exec", spawn)
    client.start()
    deadline = time.monotonic() + 2
    while not workers and time.monotonic() < deadline:
        time.sleep(.01)
    began = time.monotonic()
    client.stop()
    assert workers and time.monotonic() - began < 1


@pytest.mark.skipif(os.name != "posix", reason="the SDK runs on Linux and inherits a POSIX fd")
def test_worker_keeps_native_diagnostics_out_of_clouds(tmp_path):
    (tmp_path / "py_client_common.py").write_text(
        "class ClientConfig: pass\ndef init_client(config): return True\n"
    )
    (tmp_path / "point_cloud.py").write_text(
        "import os\nfrom types import SimpleNamespace as Obj\n"
        "def has_point_cloud_dev(): return True\n"
        "import threading, time\n"
        "def deliver(callback):\n"
        "    os.write(1, b'sdk stdout\\n')\n"
        "    os.write(2, b'sdk stderr\\n')\n"
        "    callback(Obj(location=-8, timestamp_ns=2, points=[Obj(x=4, y=5, z=6)]))\n"
        "    time.sleep(.5)\n"
        "    os._exit(0)\n"
        "def point_cloud_pub(callback):\n"
        "    threading.Thread(target=deliver, args=(callback,)).start()\n"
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

"""Publish the chassis web preview and the two full-resolution VMR lidar streams."""

import asyncio
import os
import socket
import struct
import threading
import time
from array import array
from contextlib import asynccontextmanager
from pathlib import Path

from common.vendor_runtime import tool
from .sdk_lidar_worker import HEADER, MAGIC, MAX_POINTS, MAX_STAMP_NS, SOURCES, XYZ
from .web_lidar import Cloud, WebLidarClient

STALE_S = 2
SDK_SUBSCRIPTION_WINDOW_S = 1.48
PREVIEW_POINTS = 6000
PREVIEW_MAX_SKEW_NS = 250_000_000


async def read_cloud(stream):
    magic, location, stamp, count = HEADER.unpack(await stream.readexactly(HEADER.size))
    if (magic != MAGIC or location not in SOURCES or not 0 < stamp <= MAX_STAMP_NS
            or not 0 < count <= MAX_POINTS):
        raise ValueError("invalid Helios lidar frame header")
    xyz = await stream.readexactly(count * XYZ.size)
    return location, Cloud(stamp, count, xyz, time.monotonic())


def preview_frames(clouds):
    if not clouds:
        return {}
    newest = max(cloud.stamp_ns for cloud in clouds.values())
    return {source: clouds[source] for source in SOURCES
            if source in clouds and newest - clouds[source].stamp_ns <= PREVIEW_MAX_SKEW_NS}


def pack_preview(clouds):
    budget = PREVIEW_POINTS // len(clouds)
    counts = [min(cloud.count, budget) for cloud in clouds]
    point_count = sum(counts)
    data = bytearray(8 + point_count * XYZ.size)
    struct.pack_into("<II", data, 0, XYZ.size, point_count)
    offset = 8
    for cloud, count in zip(clouds, counts):
        for index in range(count):
            point = index * cloud.count // count
            x, y, z = XYZ.unpack_from(cloud.xyz, point * XYZ.size)
            # Core's default scene axes (Y, -Z, -X) should display web points as (-y, -z, x).
            XYZ.pack_into(data, offset, -x, -y, z)
            offset += XYZ.size
    return data


class SdkLidarClient:
    def __init__(self, config):
        self._python = Path(os.getenv("HELIOS_LIDAR_SDK_PYTHON", "/opt/sdk-python/bin/python3.12"))
        self._lib = Path(os.getenv("HELIOS_LIDAR_SDK_LIB", "/opt/vmr-sdk/lib"))
        self._host = config.get("lidar_sdk_host", "192.168.0.100")
        self._port = str(config.get("lidar_sdk_port", 9003))
        self._latest = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._requested = threading.Event()
        self._requested.set()
        self._thread = None

    @property
    def installed(self):
        return self._python.is_file() and self._lib.is_dir()

    def start(self):
        if self.installed and (self._thread is None or not self._thread.is_alive()):
            self._stop.clear()
            self._thread = threading.Thread(target=lambda: asyncio.run(self._run()),
                                            name="helios-lidar-sdk", daemon=True)
            self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=7)
            if self._thread.is_alive():
                raise RuntimeError("Helios lidar SDK worker did not stop in time")
            self._thread = None
        with self._lock:
            self._latest.clear()

    def snapshot(self):
        if self._stop.is_set() or not self._requested.is_set():
            return {}
        with self._lock:
            now = time.monotonic()
            return {source: cloud for source, cloud in self._latest.items()
                    if now - cloud.received_s <= STALE_S}

    def request_native(self, requested):
        if requested:
            self._requested.set()
            self.start()
        elif self._requested.is_set():
            with self._lock:
                self._requested.clear()
                self._latest.clear()

    @asynccontextmanager
    async def _worker_stream(self):
        worker = Path(__file__).with_name("sdk_lidar_worker.py")
        env = dict(os.environ, PYTHONPATH=os.pathsep.join((str(worker.parents[2]), str(self._lib))),
                   PYTHONUNBUFFERED="1")
        env["LD_LIBRARY_PATH"] = os.pathsep.join(
            part for part in (str(self._lib), env.get("LD_LIBRARY_PATH")) if part)
        receiver, sender = socket.socketpair()
        with receiver, sender:
            reader, writer = await asyncio.open_connection(sock=receiver)
            try:
                fd = sender.fileno()
                process = await asyncio.create_subprocess_exec(
                    str(self._python), "-P", str(worker), self._host, self._port, str(fd),
                    env=env, pass_fds=(fd,),
                )
                sender.close()  # The worker owns the sending end for this subscription.
                try:
                    yield reader
                finally:
                    try:
                        process.kill()
                    except ProcessLookupError:
                        pass
                    await process.wait()
            finally:
                writer.close()
                await writer.wait_closed()

    async def _run(self):
        loop = asyncio.get_running_loop()
        while not self._stop.is_set():
            if not self._requested.is_set():
                await asyncio.sleep(0.1)
                continue
            failed = updated = False
            deadline = loop.time() + SDK_SUBSCRIPTION_WINDOW_S
            try:
                async with self._worker_stream() as stream:
                    while not self._stop.is_set() and self._requested.is_set():
                        # A fresh SDK subscription starts near the newest published frame.
                        remaining = max(0.0, deadline - loop.time())
                        source, cloud = await asyncio.wait_for(read_cloud(stream), remaining)
                        with self._lock:
                            if not self._requested.is_set():
                                break
                            previous = self._latest.get(source)
                            if (previous is None or cloud.stamp_ns > previous.stamp_ns
                                    or (cloud.stamp_ns != previous.stamp_ns
                                        and cloud.received_s - previous.received_s > STALE_S)):
                                self._latest[source] = cloud
                                updated = True
            except asyncio.TimeoutError:
                # Keep recent native clouds available across normal SDK rotations.
                pass
            except (OSError, EOFError, ValueError):
                failed = True
            finally:
                if failed or self._stop.is_set():
                    with self._lock:
                        self._latest.clear()
            if not self._stop.is_set() and (failed or not updated):
                await asyncio.sleep(1)


class HeliosLidar:
    NAME = "lidar_cloud"
    PREFIX = NAME

    def __init__(self, config, namespace, ros2, client=None, web_client=None):
        self._ros2 = ros2
        self._lifecycle_lock = threading.RLock()
        self._node = None
        self._client = client if client is not None else SdkLidarClient(config)
        self._web = web_client if web_client is not None else WebLidarClient(config)
        self._namespace = namespace
        self._frame_id = f"{namespace}/chassis_cloud"
        self._preview = {"topic": f"/{namespace}/lidar/preview", "format": "sensor/pointcloud"}
        self._native_topics = {
            source: f"/{namespace}/lidar/{name}/points"
            for source, name in SOURCES.items()
        }

    def get_tool(self):
        return tool(
            self.NAME, "sensor",
            "Helios 左前与右后雷达三维点云。厂家网页点云用于拼接预览，VMR 全量 XYZ 供下游订阅，单位为米。",
            topic_out=[self._preview],
        )

    def start(self):
        with self._lifecycle_lock:
            if self._node is not None:
                return
            node = self._create_node()
            try:
                self._ros2.executor_core.add_node(node)
            except Exception:
                node.destroy_node()
                raise
            self._node = node
            try:
                self._web.start()
            except Exception:
                self.stop()
                raise

    def _create_node(self):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data, QoSProfile
        from sensor_msgs.msg import PointCloud2, PointField
        from std_msgs.msg import UInt8MultiArray

        qos = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability)
        fields = [PointField(name=axis, offset=offset, datatype=PointField.FLOAT32, count=1)
                  for axis, offset in zip("xyz", (0, 4, 8))]
        node = Node("helios_lidar", namespace=self._namespace, context=self._ros2.ctx_core)
        try:
            preview = node.create_publisher(UInt8MultiArray, self._preview["topic"], qos)
            native = {source: node.create_publisher(PointCloud2, topic, qos)
                      for source, topic in self._native_topics.items()}
            last_sent = {}
            displayed = ()

            def publish():
                nonlocal displayed
                demand = {source for source, pub in native.items() if pub.get_subscription_count() > 0}
                self._client.request_native(bool(demand))
                clouds = self._client.snapshot() if demand else {}
                for source, cloud in clouds.items():
                    publisher = native[source]
                    if last_sent.get(source) == cloud.stamp_ns or source not in demand:
                        continue
                    msg = PointCloud2(height=1, width=cloud.count, fields=fields, is_dense=True,
                                      point_step=XYZ.size, row_step=len(cloud.xyz))
                    msg.header.frame_id = self._frame_id
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(cloud.stamp_ns, 1_000_000_000)
                    msg.data = array("B", cloud.xyz)
                    publisher.publish(msg)
                    last_sent[source] = cloud.stamp_ns
                frames = preview_frames(self._web.snapshot()) if preview.get_subscription_count() else {}
                frame_ids = tuple((source, cloud.received_s) for source, cloud in frames.items())
                if frames and frame_ids != displayed:
                    data = pack_preview(tuple(frames.values()))
                    preview.publish(UInt8MultiArray(data=array("B", data)))
                displayed = frame_ids

            def publish_if_active():
                # An executor may already have queued an old node's timer at stop.
                with self._lifecycle_lock:
                    if self._node is node:
                        publish()

            node.create_timer(0.05, publish_if_active)
        except Exception:
            node.destroy_node()
            raise
        return node

    def stop(self):
        with self._lifecycle_lock:
            if self._node is None:
                return
            self._web.stop()
            self._client.stop()
            self._ros2.executor_core.remove_node(self._node)
            self._node.destroy_node()
            self._node = None

    def dispatch(self, action, args):
        spec = self.get_tool()
        ports = spec["topic_out"]
        if action == "info":
            message_type = "sensor_msgs/msg/PointCloud2"
            description = spec["description"] + (
                f" 原生 ROS 2 输出使用 {message_type}，话题为 "
                + " 和 ".join(self._native_topics.values())
                + "。"
            )
            return {
                **spec,
                "description": description,
                "frame_id": self._frame_id,
                "position_unit": "m",
                "preview_source": "chassis_web_pcloud",
                "native_source": "vmr_sdk",
                "native_topics": [
                    {"topic": topic, "message_type": message_type}
                    for topic in self._native_topics.values()
                ],
            }
        if action == "stop":
            self.stop()
            return {"state": "idle", "topic_out": ports}
        if action in (self.NAME, "read", "status", "start", "config"):
            with self._lifecycle_lock:
                if action == "start":
                    self.start()
                clouds = self._web.snapshot() if self._node is not None else {}
                state = "running" if self._node is not None else "idle"
            now = time.monotonic()
            return {"state": state, "sdk_installed": self._client.installed, "topic_out": ports,
                    "preview_source": "chassis_web_pcloud", "native_source": "vmr_sdk",
                    "web_stream": self._web.transport_status(),
                    "preview_sources": [SOURCES[source] for source in preview_frames(clouds)], "sources": {
                name: {"location": source, "available": source in clouds,
                       **({"points": clouds[source].count, "age_ms": round(
                           1000 * (now - clouds[source].received_s))} if source in clouds else {})}
                for source, name in SOURCES.items()
            }}
        return None

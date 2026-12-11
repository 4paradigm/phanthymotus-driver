"""Publish Core DDS samples in a process with its own FastDDS profile."""

from __future__ import annotations

import multiprocessing
import os
from copy import copy
from pathlib import Path
from queue import Empty, Full
from types import SimpleNamespace


class CoreBridge:
    def __init__(self, profile, domain, clock):
        if not Path(profile).is_file():
            raise RuntimeError(f"Missing Agent Core FastDDS profile: {profile}")
        self._profile = profile
        self._domain = domain
        self._clock = clock
        self._context = multiprocessing.get_context("spawn")
        self._stop = self._context.Event()
        self._lanes = []
        self._worker = None

    def get_clock(self):
        return self._clock

    def create_publisher(self, msg_type, topic, depth, *, latest_only=True):
        from rclpy.serialization import serialize_message

        queue_depth = 1 if latest_only else depth
        if queue_depth < 1:
            raise ValueError("Core DDS queue depth must be positive")
        pending = self._context.Queue(maxsize=queue_depth)
        package = msg_type.__module__.split(".", 1)[0]
        event_depth = None if latest_only else depth
        self._lanes.append((pending, str(topic), f"{package}/msg/{msg_type.__name__}", event_depth))

        def publish(message):
            if self._stop.is_set():
                return
            encoded = serialize_message(message)
            try:
                pending.put_nowait(encoded)
            except Full:
                if not latest_only:
                    # Preserve queued events without blocking the robot callback.
                    return
                try:
                    pending.get_nowait()
                    pending.put_nowait(encoded)
                except (Empty, Full):
                    pass
            except ValueError:
                if not self._stop.is_set():
                    raise

        return SimpleNamespace(publish=publish)

    def start(self):
        ready = self._context.Event()
        self._worker = self._context.Process(
            target=_publish_core,
            args=(self._profile, self._domain, self._lanes, self._stop, ready),
            name="lynx-m20-core-dds",
            daemon=True,
        )
        self._worker.start()
        if not ready.wait(10):
            self.destroy_node()
            raise RuntimeError("Agent Core DDS publisher did not start")

    def destroy_node(self):
        if self._stop.is_set():
            return
        self._stop.set()
        if self._worker is not None:
            self._worker.join(timeout=2)
            if self._worker.is_alive():
                self._worker.terminate()
                self._worker.join(timeout=1)
        for pending, _, _, _ in self._lanes:
            pending.cancel_join_thread()
            pending.close()


def _publish_core(profile, domain, lanes, stop, ready):
    from common import logsafe

    logsafe.install()
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    os.environ["ROS_DOMAIN_ID"] = str(domain)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    rclpy.init(domain_id=domain)
    node = Node("lynx_m20_driver_core")
    try:
        publishers = []
        for pending, topic, type_name, event_depth in lanes:
            msg_type = get_message(type_name)
            qos = qos_profile_sensor_data
            if event_depth is not None:
                qos = copy(qos)
                qos.depth = event_depth
            publishers.append((pending, msg_type, node.create_publisher(msg_type, topic, qos)))
        ready.set()
        while not stop.is_set():
            for pending, msg_type, publisher in publishers:
                try:
                    data = pending.get_nowait()
                except Empty:
                    continue
                publisher.publish(deserialize_message(data, msg_type))
            stop.wait(0.005)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

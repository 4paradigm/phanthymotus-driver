"""Publish Core DDS samples in a process with its own FastDDS profile."""

from __future__ import annotations

import multiprocessing
from pathlib import Path
from queue import Empty
from types import SimpleNamespace

from common.fastdds import core_publisher_node, put_latest


class CoreBridge:
    def __init__(self, profile, domain):
        if not Path(profile).is_file():
            raise RuntimeError(f"Missing Agent Core FastDDS profile: {profile}")
        self._profile = profile
        self._domain = domain
        self._context = multiprocessing.get_context("spawn")
        self._stop = self._context.Event()
        self._lanes = []
        self._worker = None

    def create_publisher(self, msg_type, topic, depth):
        from rclpy.serialization import serialize_message

        pending = self._context.Queue(maxsize=1)
        package = msg_type.__module__.split(".", 1)[0]
        self._lanes.append((pending, topic, f"{package}/msg/{msg_type.__name__}", depth))

        def publish(message):
            if self._stop.is_set():
                return
            encoded = serialize_message(message)
            try:
                put_latest(pending, encoded)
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
    with core_publisher_node(profile, domain, "lynx_m20_driver_core") as node:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message

        publishers = []
        for pending, topic, type_name, depth in lanes:
            msg_type = get_message(type_name)
            publishers.append((pending, msg_type, node.create_publisher(msg_type, topic, depth)))
        ready.set()
        while not stop.is_set():
            for pending, msg_type, publisher in publishers:
                try:
                    data = pending.get_nowait()
                except Empty:
                    continue
                publisher.publish(deserialize_message(data, msg_type))
            stop.wait(0.005)

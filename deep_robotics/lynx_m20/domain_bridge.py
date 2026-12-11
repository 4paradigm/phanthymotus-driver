"""Publish to Agent Core using a separate loopback-only Fast DDS profile."""

import multiprocessing
import os
from contextlib import suppress
from queue import Empty, Full
from types import SimpleNamespace


class CoreBridge:
    def __init__(self, profile, domain):
        self.context = multiprocessing.get_context("spawn")
        self.stop = self.context.Event()
        self.ready = self.context.Event()
        self.lanes = []
        self.worker = self.context.Process(
            target=_publish_core, args=(profile, domain, self.lanes, self.stop, self.ready), daemon=True,
        )

    def create_publisher(self, msg_type, topic, depth):
        pending = self.context.Queue(maxsize=depth)
        self.lanes.append((pending, msg_type, topic, depth))

        def publish(message):
            if self.stop.is_set():
                return
            with suppress(ValueError):
                try:
                    pending.put_nowait(message)
                except Full:
                    with suppress(Empty):
                        pending.get_nowait()
                    with suppress(Full):
                        pending.put_nowait(message)

        return SimpleNamespace(publish=publish)

    def start(self):
        self.worker.start()
        if not self.ready.wait(5):
            self.destroy_node()
            raise RuntimeError("Agent Core DDS publishers did not start")

    def destroy_node(self):
        if self.stop.is_set():
            return
        self.stop.set()
        self.worker.join(timeout=1)
        if self.worker.is_alive():
            self.worker.kill()
            self.worker.join(timeout=1)
        for pending, *_ in self.lanes:
            pending.cancel_join_thread()
            pending.close()


def _publish_core(profile, domain, lanes, stop, ready):
    from common import logsafe
    import rclpy
    from rclpy.node import Node

    logsafe.install()
    os.environ.pop("FASTDDS_DEFAULT_PROFILES_FILE", None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    rclpy.init(domain_id=domain)
    node = Node("lynx_m20_driver_core")
    try:
        publishers = [(pending, node.create_publisher(cls, topic, depth))
                      for pending, cls, topic, depth in lanes]
        ready.set()
        while not stop.wait(0.005):
            for pending, publisher in publishers:
                with suppress(Empty):
                    publisher.publish(pending.get_nowait())
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

"""Publish to Agent Core using a separate loopback-only Fast DDS profile."""

import multiprocessing
import os
import signal
from contextlib import suppress
from queue import Empty, Full
from types import SimpleNamespace


class CoreBridge:
    def __init__(self, profile, domain):
        if not os.path.isfile(profile):
            raise RuntimeError(f"Missing Agent Core DDS profile: {profile}")
        self.context = multiprocessing.get_context("spawn")
        self.stop, self.ready = self.context.Event(), self.context.Event()
        self.lanes = []
        self.closing = False
        self.worker = self.context.Process(target=_publish_core, daemon=True,
                                           args=(profile, domain, self.lanes, self.stop, self.ready))

    def create_publisher(self, msg_type, topic, depth):
        pending = self.context.Queue(maxsize=depth)
        pending.cancel_join_thread()  # A stopped reader may leave a full pipe at shutdown.
        failed = self.context.RawValue("b", False)
        self.lanes.append((pending, msg_type, topic, depth, failed))

        def publish(message):
            if self.closing or self.worker.exitcode is not None:
                return
            with suppress(Full, ValueError):  # A concurrent read or shutdown can change the queue.
                if pending.full():
                    with suppress(Empty):
                        pending.get_nowait()
                pending.put_nowait(message)
        return SimpleNamespace(publish=publish)

    def start(self):
        self.worker.start()
        if not self.ready.wait(5) or not self.worker.is_alive():
            self.destroy_node()
            raise RuntimeError("Agent Core DDS publishers did not start")

    def errors(self):
        dead = self.worker.exitcode is not None
        return {topic: "worker_exited" if dead else "publish_failed"
                for _, _, topic, _, failed in self.lanes if dead or failed.value}

    def check_worker(self):
        # A dead reader may leave broken queues. Let Compose restart the cleanly stopped driver.
        if not self.closing and self.worker.exitcode is not None:
            self.closing = True
            self.ready.clear()
            print(f"[dds] Core publisher exited ({self.worker.exitcode}), stopping driver", flush=True)
            signal.raise_signal(signal.SIGTERM)

    def destroy_node(self):
        self.closing = True
        if self.worker.is_alive():
            self.stop.set()
        self.worker.join(timeout=1)
        if self.worker.is_alive():
            self.worker.kill()
            self.worker.join(timeout=1)
        for pending, *_ in self.lanes:
            pending.close()


def _publish_core(profile, domain, lanes, stop, ready):
    from common import logsafe
    logsafe.install()
    os.environ.pop("FASTDDS_DEFAULT_PROFILES_FILE", None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    import rclpy
    from rclpy.node import Node
    rclpy.init(domain_id=domain)
    node = Node("lynx_m20_driver_core")
    try:
        publishers = [(pending, node.create_publisher(cls, topic, depth), topic, failed)
                      for pending, cls, topic, depth, failed in lanes]
        ready.set()
        while not stop.wait(0.005):
            for pending, publisher, topic, failed in publishers:
                try:
                    message = pending.get_nowait()
                except Empty:
                    continue
                try:
                    publisher.publish(message)
                    failed.value = False
                except Exception as exc:
                    if not failed.value:
                        print(f"[dds] {topic} publish failed ({type(exc).__name__})", flush=True)
                    failed.value = True
    finally:
        ready.clear()
        node.destroy_node()
        rclpy.try_shutdown()

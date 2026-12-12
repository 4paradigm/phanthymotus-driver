"""Process-isolated Core DDS publisher.

Adapted from the existing Lynx M20 dual-domain bridge in company PR #797
and the company dual-domain publisher pattern. Only telemetry crosses this bounded IPC boundary.
"""
from __future__ import annotations

import multiprocessing
import os
import signal
import threading
from pathlib import Path
from queue import Empty, Full
from types import SimpleNamespace


class CoreBridge:
    def __init__(self, profile, domain, clock):
        if not Path(profile).is_file():
            raise RuntimeError("Missing Agent Core FastDDS profile")
        self._profile = str(profile)
        self._domain = int(domain)
        if self._domain != 42:
            raise ValueError("Agent Core domain must be 42")
        self._clock = clock
        self._context = multiprocessing.get_context("spawn")
        self._stop = self._context.Event()
        self._lanes = []
        self._worker = None

    def get_clock(self):
        return self._clock

    def create_publisher(self, msg_type, topic, depth):
        from rclpy.serialization import serialize_message

        if self._worker is not None:
            raise RuntimeError("Cannot add a lane after bridge startup")
        depth = int(depth)
        # Preserve event bursts; continuous telemetry only needs the latest frame.
        pending = self._context.Queue(maxsize=depth if topic.endswith("/motion_events") else 1)
        package = msg_type.__module__.split(".", 1)[0]
        self._lanes.append((pending, str(topic), f"{package}/msg/{msg_type.__name__}", depth))

        def publish(message):
            if self._stop.is_set():
                return
            if self._worker is not None and not self._worker.is_alive():
                raise RuntimeError("Core DDS bridge worker unavailable")
            encoded = serialize_message(message)
            try:
                pending.put_nowait(encoded)
            except Full:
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
        if self._worker is not None:
            raise RuntimeError("Core bridge already started")
        ready = self._context.Event()
        self._worker = self._context.Process(
            target=_publish_core,
            args=(self._profile, self._domain, self._lanes, self._stop, ready),
            name="lynx-m20-core-dds", daemon=True,
        )
        self._worker.start()
        if not ready.wait(10):
            self.destroy_node()
            raise RuntimeError("Agent Core DDS publisher did not start")
        threading.Thread(target=self._monitor_worker, daemon=True,
                         name="lynx-m20-core-watchdog").start()

    def _monitor_worker(self):
        # Use the existing Driver shutdown/restart lifecycle, rather than keep
        # registering a healthy HTTP endpoint after all Core telemetry stopped.
        while not self._stop.wait(0.25):
            if self._worker is not None and not self._worker.is_alive():
                os.kill(os.getpid(), signal.SIGTERM)
                return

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
    # The spawned child must select its own profile before any ROS participant.
    for key in ("FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS",
                "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        os.environ.pop(key, None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    from common import logsafe
    logsafe.install(check_fd=False)

    import rclpy
    from rclpy.node import Node
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    rclpy.init(domain_id=domain)
    node = Node("lynx_m20_driver_core")
    try:
        publishers = []
        for pending, topic, type_name, depth in lanes:
            msg_type = get_message(type_name)
            # Keep the existing integer-depth (reliable) ROS publisher QoS.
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
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

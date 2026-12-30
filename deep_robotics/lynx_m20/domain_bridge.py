"""Process-isolated Core DDS publishing with bounded per-topic queues."""
from __future__ import annotations

import multiprocessing
import os
import signal
import threading
import time
from pathlib import Path
from queue import Empty, Full
from types import SimpleNamespace

# Linux CLOCK_MONOTONIC is shared by the parent and child.
# Estimate: five 40 ms capture chunks. Verify queue age on the deployed Core.
AUDIO_IPC_MAX_AGE_MS = 200


def enqueue_sample(pending, sample, *, latest_only):
    """Keep newest continuous samples; never evict an accepted ordered event."""
    try:
        pending.put_nowait(sample)
        return True
    except Full:
        if not latest_only:
            return False
    try:
        pending.get_nowait()
    except Empty:
        pass
    try:
        pending.put_nowait(sample)
        return True
    except Full:
        return False


CORE_DOMAIN = 42


class CoreBridge:
    def __init__(self, profile):
        if not Path(profile).is_file():
            raise RuntimeError(f"Missing Agent Core FastDDS profile: {profile}")
        self._profile = str(profile)
        self._context = multiprocessing.get_context("spawn")
        self._stop = self._context.Event()
        self._lanes = []
        self._worker = None

    def create_publisher(self, msg_type, topic, depth, *, latest_only=None, ordered_audio=False):
        from rclpy.serialization import serialize_message

        if self._worker is not None or self._stop.is_set():
            raise RuntimeError("Register Core publishers before bridge startup")
        depth = int(depth)
        if depth < 1 or any(lane[1] == str(topic) for lane in self._lanes):
            raise ValueError("Invalid queue depth or duplicate Core topic")
        if ordered_audio and latest_only is True:
            raise ValueError("audio requires an ordered queue")
        # Only the parent writes the epoch. The child owns the queue metrics
        # during capture. Status reads must not wait on a crashed child.
        generation = SimpleNamespace(epoch=self._context.RawValue("L", 0),
                                     publishing=self._context.Lock(),
                                     expired=self._context.RawValue("L", 0),
                                     max_wait_ms=self._context.RawValue("L", 0)) if ordered_audio else None
        if latest_only is None:
            latest_only = not ordered_audio and not str(topic).endswith("/motion_events")
        pending = self._context.Queue(maxsize=1 if latest_only else depth)
        package = msg_type.__module__.split(".", 1)[0]
        failed = self._context.RawValue("b", False)
        self._lanes.append((pending, str(topic), f"{package}/msg/{msg_type.__name__}", depth,
                            generation, failed))
        dropped = max_lock_wait_ms = 0
        lock = threading.Lock()

        def publish(message):
            nonlocal dropped
            if self._stop.is_set() or (self._worker is not None and not self._worker.is_alive()):
                # The watchdog initiates safe shutdown; telemetry failures must
                # not prevent the existing motion-stop and resource cleanup.
                return False if generation is not None else None
            encoded = serialize_message(message)
            with lock:
                try:
                    if generation is not None:
                        if generation.epoch.value % 2 == 0:
                            return False
                        encoded = (generation.epoch.value, time.monotonic(), encoded)
                    accepted = enqueue_sample(pending, encoded, latest_only=latest_only)
                except ValueError:
                    if self._stop.is_set():
                        return False if generation is not None else None
                    raise
                if not accepted:
                    dropped += 1
                    if dropped == 1 or dropped % 100 == 0:
                        print(f"[dds-bridge] dropped samples topic={topic!r} count={dropped}", flush=True)
                if generation is not None:
                    return accepted

        if generation is None:
            return SimpleNamespace(publish=publish)

        def set_active(active):
            nonlocal dropped, max_lock_wait_ms
            with lock:
                # Invalidate queued frames before waiting for the in-flight
                # publish. A dead DDS child may never release this semaphore.
                if not active and generation.epoch.value % 2:
                    generation.epoch.value += 1
                # Estimated fail-safe allowance, not a measured DDS deadline.
                started = time.monotonic()
                acquired = generation.publishing.acquire(timeout=0.5)
                waited = round((time.monotonic() - started) * 1000)
                max_lock_wait_ms = max(max_lock_wait_ms, waited)
                if not acquired:
                    return False
                try:
                    if active and generation.epoch.value % 2 == 0:
                        dropped = generation.expired.value = generation.max_wait_ms.value = 0
                        max_lock_wait_ms = waited
                        generation.epoch.value += 1
                    return True
                finally:
                    generation.publishing.release()

        return SimpleNamespace(publish=publish, set_active=set_active,
                               dropped=lambda: dropped + generation.expired.value,
                               expired=lambda: generation.expired.value,
                               max_wait_ms=lambda: generation.max_wait_ms.value,
                               max_lock_wait_ms=lambda: max_lock_wait_ms)

    def start(self):
        if self._worker is not None or self._stop.is_set():
            raise RuntimeError("Core bridge already started or stopped")
        ready = self._context.Event()
        self._worker = self._context.Process(
            target=_publish_core,
            args=(self._profile, CORE_DOMAIN, self._lanes, self._stop, ready),
            name="lynx-m20-core-dds", daemon=True,
        )
        try:
            self._worker.start()
            for _ in range(100):
                if ready.wait(0.1) and self._worker.is_alive():
                    break
                if not self._worker.is_alive():
                    raise RuntimeError("Agent Core DDS publisher exited during startup")
            else:
                raise RuntimeError("Agent Core DDS publisher did not start")
        except BaseException:
            self.destroy_node()
            raise
        threading.Thread(target=self._monitor_worker, daemon=True,
                         name="lynx-m20-core-watchdog").start()

    def errors(self):
        dead = self._worker is not None and not self._worker.is_alive()
        return {topic: "worker_exited" if dead else "publish_failed"
                for _, topic, _, _, _, failed in self._lanes if dead or failed.value}

    def _monitor_worker(self):
        # Reuse the existing Driver shutdown/restart lifecycle, rather than
        # keep an HTTP endpoint registered after all Core telemetry stops.
        while not self._stop.wait(0.25):
            if self._worker is not None and not self._worker.is_alive():
                if not self._stop.is_set():
                    os.kill(os.getpid(), signal.SIGTERM)
                return

    def destroy_node(self):
        if self._stop.is_set():
            return
        self._stop.set()
        if self._worker is not None and self._worker.pid is not None:
            self._worker.join(timeout=2)
            if self._worker.is_alive():
                self._worker.terminate()
                self._worker.join(timeout=1)
            if self._worker.is_alive():
                self._worker.kill()
                self._worker.join(timeout=1)
        for pending, *_ in self._lanes:
            pending.cancel_join_thread()
            pending.close()


def _publish_core(profile, domain, lanes, stop, ready):
    from common import logsafe
    logsafe.install(check_fd=False)

    # A spawned child selects its own profile before any ROS participant.
    for key in ("FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS",
                "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        os.environ.pop(key, None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_LOCALHOST_ONLY"] = "0"

    import rclpy
    from rclpy.node import Node
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    rclpy.init(domain_id=domain)
    node = Node("lynx_m20_driver_core")
    try:
        publishers = []
        for pending, topic, type_name, depth, generation, failed in lanes:
            msg_type = get_message(type_name)
            # Preserve the existing integer-depth (reliable) publisher QoS.
            publishers.append((pending, msg_type, node.create_publisher(msg_type, topic, depth),
                               topic, generation, failed))
        ready.set()
        while not stop.is_set():
            for pending, msg_type, publisher, topic, generation, failed in publishers:
                try:
                    data = pending.get_nowait()
                except Empty:
                    continue
                try:
                    if generation is None:
                        publisher.publish(deserialize_message(data, msg_type))
                    else:
                        token, queued_at, encoded = data
                        with generation.publishing:
                            age_ms = (time.monotonic() - queued_at) * 1000
                            if generation.epoch.value != token:
                                continue
                            generation.max_wait_ms.value = max(generation.max_wait_ms.value, round(age_ms))
                            if age_ms > AUDIO_IPC_MAX_AGE_MS:
                                generation.expired.value += 1
                                continue
                            publisher.publish(deserialize_message(encoded, msg_type))
                    failed.value = False
                except Exception as exc:
                    if not failed.value:
                        print(f"[dds-bridge] {topic} publish failed ({type(exc).__name__})", flush=True)
                    failed.value = True
            stop.wait(0.005)
    finally:
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()

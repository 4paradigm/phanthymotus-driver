"""Process-isolated Core DDS publishing with bounded per-topic queues."""
from __future__ import annotations

import multiprocessing
import os
import signal
import time
import threading
import time
from pathlib import Path
from queue import Empty, Full
from types import SimpleNamespace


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

    def create_publisher(self, msg_type, topic, depth, *, latest_only=None, drainable=False):
        from rclpy.serialization import serialize_message

        if self._worker is not None or self._stop.is_set():
            raise RuntimeError("Register Core publishers before bridge startup")
        depth = int(depth)
        if depth < 1 or any(lane[1] == str(topic) for lane in self._lanes):
            raise ValueError("Invalid queue depth or duplicate Core topic")
        audio = msg_type.__name__ == "AudioChunk" and msg_type.__module__.split(".", 1)[0] == "audio_msgs"
        generation = SimpleNamespace(epoch=self._context.Value("q", 0),
                                     dropped=self._context.Value("L", 0),
                                     max_wait_ms=self._context.Value("L", 0)) if audio else None
        if audio and latest_only is True:
            raise ValueError("audio requires an ordered queue")
        if latest_only is None:
            latest_only = not audio and not str(topic).endswith("/motion_events")
        pending = self._context.Queue(maxsize=1 if latest_only else depth)
        package = msg_type.__module__.split(".", 1)[0]
        drained = self._context.Event() if drainable else None
        if generation is not None:
            generation.drained = drained
        control = generation if generation is not None else drained
        self._lanes.append((pending, str(topic), f"{package}/msg/{msg_type.__name__}", depth, control))
        fence_pending = False
        dropped = 0
        lock = threading.Lock()

        def publish(message):
            nonlocal dropped
            if self._stop.is_set() or (self._worker is not None and not self._worker.is_alive()):
                # The watchdog initiates safe shutdown; telemetry failures must
                # not prevent the existing motion-stop and resource cleanup.
                return
            encoded = serialize_message(message)
            with lock:
                try:
                    if generation is not None:
                        with generation.epoch.get_lock():
                            if generation.epoch.value % 2 == 0:
                                return
                            encoded = (generation.epoch.value, time.monotonic(), encoded)
                    accepted = enqueue_sample(pending, encoded, latest_only=latest_only)
                except ValueError:
                    if self._stop.is_set():
                        return
                    raise
                if not accepted:
                    dropped += 1
                    if generation is not None:
                        with generation.dropped.get_lock():
                            generation.dropped.value += 1
                    if dropped == 1 or dropped % 100 == 0:
                        print(f"[dds-bridge] dropped samples topic={topic!r} count={dropped}", flush=True)

        def fence():
            """Wait until the child has processed all queued messages on this lane."""
            nonlocal fence_pending
            deadline = time.monotonic() + 1
            with lock:
                if self._worker is None or not self._worker.is_alive() or self._stop.is_set():
                    raise RuntimeError("Core DDS worker unavailable")
                if not fence_pending:
                    drained.clear()
                    try:
                        pending.put(None, timeout=max(0, deadline - time.monotonic()))
                    except Full as exc:
                        raise TimeoutError("Core DDS queue drain timed out") from exc
                    fence_pending = True
                if not drained.wait(max(0, deadline - time.monotonic())):
                    raise TimeoutError("Core DDS queue drain timed out")
                fence_pending = False

        if generation is None:
            return SimpleNamespace(publish=publish, fence=fence) if drainable else SimpleNamespace(publish=publish)

        def set_active(active):
            with generation.epoch.get_lock():
                if bool(generation.epoch.value % 2) != active:
                    generation.epoch.value += 1

        result = SimpleNamespace(publish=publish, set_active=set_active,
                                 dropped=lambda: generation.dropped.value,
                                 max_wait_ms=lambda: generation.max_wait_ms.value)
        if drainable:
            result.fence = fence
        return result

    def start(self):
        if self._worker is not None or self._stop.is_set():
            raise RuntimeError("Core bridge already started or stopped")
        ready = self._context.Event()
        self._worker = self._context.Process(
            target=_publish_core,
            args=(self._profile, self._domain, self._lanes, self._stop, ready),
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
    # A spawned child selects its own profile before any ROS participant.
    for key in ("FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS",
                "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        os.environ.pop(key, None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_LOCALHOST_ONLY"] = "0"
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
        for pending, topic, type_name, depth, control in lanes:
            generation = control if isinstance(control, SimpleNamespace) else None
            drained = generation.drained if generation is not None else control
            msg_type = get_message(type_name)
            # Preserve the existing integer-depth (reliable) publisher QoS.
            publishers.append((pending, msg_type, node.create_publisher(msg_type, topic, depth), drained, generation))
        ready.set()
        while not stop.is_set():
            for pending, msg_type, publisher, drained, generation in publishers:
                try:
                    data = pending.get_nowait()
                except Empty:
                    continue
                if data is None and drained is not None:
                    drained.set()
                elif generation is None:
                    publisher.publish(deserialize_message(data, msg_type))
                else:
                    token, queued_at, encoded = data
                    with generation.epoch.get_lock():
                        age_ms = round((time.monotonic() - queued_at) * 1000)
                        if generation.epoch.value == token and age_ms <= 200:
                            generation.max_wait_ms.value = max(generation.max_wait_ms.value, age_ms)
                            publisher.publish(deserialize_message(encoded, msg_type))
                        else:
                            with generation.dropped.get_lock():
                                generation.dropped.value += 1
            stop.wait(0.005)
    finally:
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()

"""Process-isolated bidirectional Core DDS with bounded per-topic queues."""
from __future__ import annotations

import multiprocessing
import os
import signal
import re
import time
import threading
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
        self._commands = self._context.Queue(maxsize=4)
        self._replies = self._context.Queue(maxsize=4)
        self._audio_in = self._context.Queue(maxsize=32)
        self._sub_lock = threading.RLock()
        self._subscription = None
        self._serial = 0
        self._rx_thread = None
        self._sub_fault = False
        self._audio_in_dropped = self._context.Value("L", 0)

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

    def _command(self, operation, token, topic="", depth=10):
        if self._worker is None or not self._worker.is_alive() or self._stop.is_set():
            raise RuntimeError("Core DDS bridge unavailable")
        if self._sub_fault:
            raise RuntimeError("Core audio subscription state unresolved")
        try:
            self._commands.put((operation, token, topic, depth), timeout=1)
            reply = self._replies.get(timeout=2)
            if reply != (operation, token, True):
                raise RuntimeError("Core audio subscription rejected")
        except (Empty, Full, RuntimeError):
            self._sub_fault = True
            raise RuntimeError("Core audio subscription not confirmed") from None

    def create_subscription(self, msg_type, topic, callback, depth):
        # The only inbound lane is the existing Core audio message contract.
        # Never bridge robot command types or arbitrary DDS subscriptions.
        if (msg_type.__module__.split(".", 1)[0] != "audio_msgs"
                or msg_type.__name__ != "AudioChunk"
                or not isinstance(topic, str)
                or not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", topic)
                or "//" in topic or topic.endswith("/")
                or not callable(callback) or not 1 <= int(depth) <= 32):
            raise ValueError("invalid Core audio subscription")
        with self._sub_lock:
            if self._subscription is not None:
                raise RuntimeError("Core audio subscription already active")
            # Load generated type support before the first TTS burst, while
            # there is no subscriber feeding the bounded IPC queue yet.
            from rclpy.serialization import serialize_message, deserialize_message
            deserialize_message(serialize_message(msg_type()), msg_type)
            self._serial += 1
            token = self._serial
            self._command("subscribe", token, topic, int(depth))
            self._subscription = (token, msg_type, callback)
            return token

    def destroy_subscription(self, token):
        with self._sub_lock:
            if self._subscription is None or self._subscription[0] != token:
                return False
            # Remove callback first: late frames from the old generation are dropped.
            self._subscription = None
            self._command("unsubscribe", token)
            return True

    def _receive_audio(self):
        from rclpy.serialization import deserialize_message

        while not self._stop.is_set():
            try:
                token, queued_at, encoded = self._audio_in.get(timeout=.1)
            except Empty:
                continue
            except (OSError, ValueError):
                return
            with self._sub_lock:
                item = self._subscription
                if item is None or item[0] != token:
                    continue
                if time.monotonic() - queued_at > 0.2:
                    with self._audio_in_dropped.get_lock():
                        self._audio_in_dropped.value += 1
                    continue
                try:
                    item[2](deserialize_message(encoded, item[1]))
                except Exception:
                    with self._audio_in_dropped.get_lock():
                        self._audio_in_dropped.value += 1

    def audio_in_dropped(self):
        return self._audio_in_dropped.value

    def start(self):
        if self._worker is not None or self._stop.is_set():
            raise RuntimeError("Core bridge already started or stopped")
        ready = self._context.Event()
        self._worker = self._context.Process(
            target=_publish_core,
            args=(self._profile, self._domain, self._lanes, self._stop, ready,
                  self._commands, self._replies, self._audio_in, self._audio_in_dropped),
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
        self._rx_thread = threading.Thread(target=self._receive_audio, daemon=True,
                                           name="lynx-m20-core-audio-rx")
        self._rx_thread.start()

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
        if self._rx_thread is not None:
            self._rx_thread.join(timeout=1)
        for ipc in (self._commands, self._replies, self._audio_in):
            ipc.cancel_join_thread()
            ipc.close()
        for pending, *_ in self._lanes:
            pending.cancel_join_thread()
            pending.close()


def _publish_core(profile, domain, lanes, stop, ready,
                  commands=None, replies=None, audio_in=None, audio_in_dropped=None):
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
        subscription = None
        active_token = None
        ready.set()
        while not stop.is_set():
            if commands is not None:
                try:
                    operation, token, topic, depth = commands.get_nowait()
                except Empty:
                    pass
                else:
                    success = False
                    try:
                        if operation == "subscribe" and subscription is None:
                            from rclpy.serialization import serialize_message
                            from audio_msgs.msg import AudioChunk
                            from rclpy.qos import QoSProfile, ReliabilityPolicy
                            def forward(message, generation=token):
                                if len(message.data) <= 6400:
                                    try:
                                        audio_in.put_nowait((generation, time.monotonic(), serialize_message(message)))
                                        return
                                    except Full:
                                        pass
                                if audio_in_dropped is not None:
                                    with audio_in_dropped.get_lock():
                                        audio_in_dropped.value += 1

                            qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT)
                            subscription = node.create_subscription(AudioChunk, topic, forward, qos)
                            active_token = token
                            success = True
                        elif operation == "unsubscribe" and token == active_token:
                            success = bool(node.destroy_subscription(subscription))
                            if success:
                                subscription = None
                                active_token = None
                    except Exception:
                        success = False
                    try:
                        replies.put_nowait((operation, token, success))
                    except Full:
                        pass
                if subscription is not None:
                    rclpy.spin_once(node, timeout_sec=0.0)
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

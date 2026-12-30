"""Process-isolated bidirectional Core DDS with bounded per-topic queues."""
from __future__ import annotations

import logging
import multiprocessing
import os
import re
import signal
import threading
import time
from pathlib import Path
from queue import Empty, Full
from types import SimpleNamespace

# Estimate: two 100 ms TTS chunks. Verify queue age on the deployed Core.
AUDIO_IPC_MAX_AGE_MS = 200


def _log_audio_drop(count, reason):
    if count == 1 or count % 100 == 0:
        logging.getLogger(__name__).warning("[dds-bridge] audio input drop reason=%s count=%d", reason, count)


def valid_audio_topic(topic):
    return isinstance(topic, str) and re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", topic) is not None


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
        self._commands = self._replies = self._audio_in = None
        # Serialize subscription changes with delivery, including the bounded
        # child handshake. Recheck generation and age after acquiring the lock.
        self._sub_lock = threading.RLock()
        self._subscription = None
        self._serial = 0
        self._rx_thread = None
        self._sub_fault = False
        # One counter per writer keeps status independent of child locks.
        self._audio_in_dropped = None
        self._input_rejected = 0
        self._input_stats_lock = threading.Lock()

    def prepare_audio_input(self):
        """Allocate playback IPC only for the enabled speaker, before spawn."""
        if self._worker is not None or self._stop.is_set() or self._commands is not None:
            raise RuntimeError("Core audio input must be prepared once before startup")
        self._commands, self._replies, self._audio_in, self._audio_in_dropped = (
            self._context.Queue(maxsize=4), self._context.Queue(maxsize=4),
            self._context.Queue(maxsize=32), self._context.RawValue("L", 0)
        )

    def create_publisher(self, msg_type, topic, depth, *, latest_only=None):
        from rclpy.serialization import serialize_message

        if self._worker is not None or self._stop.is_set():
            raise RuntimeError("Register Core publishers before bridge startup")
        depth = int(depth)
        if depth < 1 or any(lane[1] == str(topic) for lane in self._lanes):
            raise ValueError("Invalid queue depth or duplicate Core topic")
        if latest_only is None:
            latest_only = not str(topic).endswith("/motion_events")
        pending = self._context.Queue(maxsize=1 if latest_only else depth)
        package = msg_type.__module__.split(".", 1)[0]
        failed = self._context.RawValue("b", False)
        self._lanes.append((pending, str(topic), f"{package}/msg/{msg_type.__name__}", depth, failed))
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
                    accepted = enqueue_sample(pending, encoded, latest_only=latest_only)
                except ValueError:
                    if self._stop.is_set():
                        return
                    raise
                if not accepted:
                    dropped += 1
                    if dropped == 1 or dropped % 100 == 0:
                        print(f"[dds-bridge] dropped samples topic={topic!r} count={dropped}", flush=True)

        return SimpleNamespace(publish=publish)

    def _command(self, operation, token, topic="", depth=10):
        if self._commands is None or self._worker is None or not self._worker.is_alive() or self._stop.is_set():
            raise RuntimeError("Core DDS bridge unavailable")
        if self._sub_fault:
            raise RuntimeError("Core audio subscription state unresolved; restart Driver")
        try:
            self._commands.put((operation, token, topic, depth), timeout=1)
            reply = self._replies.get(timeout=2)
        except (Empty, Full, EOFError, OSError, ValueError, RuntimeError):
            reply = None
        if reply == (operation, token, True):
            return
        if operation == "subscribe" and reply == (operation, token, False):
            # A confirmed refusal created no subscription. A new token is safe.
            from deep_robotics.lynx_m20.audio_common import AudioDeviceError
            raise AudioDeviceError("Core audio subscription rejected")
        # A late reply or an unconfirmed removal makes the child state unknown.
        self._sub_fault = True
        raise RuntimeError("Core audio subscription not confirmed; restart Driver")

    def audio_subscription_fault(self):
        return self._sub_fault

    def create_subscription(self, msg_type, topic, callback, depth):
        from audio_msgs.msg import AudioChunk
        if (msg_type is not AudioChunk or not valid_audio_topic(topic)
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
            except (EOFError, OSError, ValueError):
                return
            with self._sub_lock:
                item = self._subscription
                age_ms = (time.monotonic() - queued_at) * 1000
                if item is None or item[0] != token:
                    reason = "stale_subscription"
                elif age_ms > AUDIO_IPC_MAX_AGE_MS:
                    reason = "expired"
                else:
                    try:
                        item[2](deserialize_message(encoded, item[1]))
                        continue
                    except Exception:
                        reason = "delivery_failed"
            with self._input_stats_lock:
                self._input_rejected += 1
                count = self._input_rejected
            _log_audio_drop(count, reason)

    def audio_in_dropped(self):
        # Status must not block on _sub_lock during a DDS subscription handshake.
        with self._input_stats_lock:
            return self._audio_in_dropped.value + self._input_rejected if self._audio_in_dropped is not None else 0

    def start(self):
        if self._worker is not None or self._stop.is_set():
            raise RuntimeError("Core bridge already started or stopped")
        ready = self._context.Event()
        self._worker = self._context.Process(
            target=_publish_core,
            args=(self._profile, CORE_DOMAIN, self._lanes, self._stop, ready,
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
        if self._audio_in is not None:
            self._rx_thread = threading.Thread(target=self._receive_audio, daemon=True,
                                               name="lynx-m20-core-audio-rx")
            self._rx_thread.start()

    def errors(self):
        dead = self._worker is not None and not self._worker.is_alive()
        return {topic: "worker_exited" if dead else "publish_failed"
                for _, topic, _, _, failed in self._lanes if dead or failed.value}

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
            if ipc is not None:
                ipc.cancel_join_thread()
                ipc.close()
        for pending, *_ in self._lanes:
            pending.cancel_join_thread()
            pending.close()


def _audio_command(node, active, command, audio_in, dropped):
    """Child process only. Keep the subscription and its generation together."""
    operation, token, topic, depth = command
    if operation == "unsubscribe":
        if active and active[0] == token and node.destroy_subscription(active[1]):
            return None, True
        return active, False
    if operation != "subscribe" or active is not None:
        return active, None

    from audio_msgs.msg import AudioChunk
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.serialization import serialize_message

    def forward(message):
        if len(message.data) > 6400:
            reason = "oversize"
        else:
            sample = (token, time.monotonic(), serialize_message(message))
            if enqueue_sample(audio_in, sample, latest_only=False):
                return
            reason = "queue_full"
        dropped.value += 1
        _log_audio_drop(dropped.value, reason)

    qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT)
    handle = node.create_subscription(AudioChunk, topic, forward, qos)
    return (None, False) if handle is None else ((token, handle), True)


def _publish_core(profile, domain, lanes, stop, ready,
                  commands=None, replies=None, audio_in=None, audio_in_dropped=None):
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
    executor = None
    try:
        publishers = []
        for pending, topic, type_name, depth, failed in lanes:
            msg_type = get_message(type_name)
            # Preserve the existing integer-depth (reliable) publisher QoS.
            publishers.append((pending, msg_type, node.create_publisher(msg_type, topic, depth), topic, failed))
        active = None
        if commands is not None:
            # This spawned child owns its Core context and its single-threaded executor.
            executor = rclpy.get_global_executor()
            executor.add_node(node)
        ready.set()
        while not stop.is_set():
            if commands is not None:
                try:
                    command = commands.get_nowait()
                except Empty:
                    pass
                else:
                    try:
                        active, ok = _audio_command(node, active, command, audio_in, audio_in_dropped)
                    except Exception:
                        ok = None  # No confirmation. Parent must stop and require restart.
                    enqueue_sample(replies, (*command[:2], ok), latest_only=False)
                if active is not None:
                    executor.spin_once(timeout_sec=0.005)
            for pending, msg_type, publisher, topic, failed in publishers:
                try:
                    data = pending.get_nowait()
                except Empty:
                    continue
                try:
                    publisher.publish(deserialize_message(data, msg_type))
                    failed.value = False
                except Exception as exc:
                    if not failed.value:
                        print(f"[dds-bridge] {topic} publish failed ({type(exc).__name__})", flush=True)
                    failed.value = True
            if active is None:
                stop.wait(0.005)
    finally:
        try:
            if executor is not None:
                executor.remove_node(node)
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()

"""Process-isolated Core DDS publisher.

Adapted from the existing Lynx M20 dual-domain bridge in company PR #797
and the company dual-domain publisher pattern. Only telemetry crosses this bounded IPC boundary.
"""
from __future__ import annotations

import multiprocessing
import os
import signal
import re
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
        self._commands = self._context.Queue(maxsize=4)
        self._replies = self._context.Queue(maxsize=4)
        self._audio_in = self._context.Queue(maxsize=32)
        self._sub_lock = threading.RLock()
        self._subscription = None
        self._serial = 0
        self._rx_thread = None
        self._sub_fault = False

    def get_clock(self):
        return self._clock

    def create_publisher(self, msg_type, topic, depth):
        from rclpy.serialization import serialize_message

        if self._worker is not None:
            raise RuntimeError("Cannot add a lane after bridge startup")
        depth = int(depth)
        # Preserve event bursts; continuous telemetry only needs the latest frame.
        pending = self._context.Queue(maxsize=depth if topic.endswith("/motion_events") or msg_type.__name__ == "AudioChunk" else 1)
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
                or not re.fullmatch(r"/[A-Za-z_][A-Za-z0-9_/]*", topic)
                or "//" in topic or topic.endswith("/")
                or not callable(callback) or not 1 <= int(depth) <= 32):
            raise ValueError("invalid Core audio subscription")
        with self._sub_lock:
            if self._subscription is not None:
                raise RuntimeError("Core audio subscription already active")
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
                token, encoded = self._audio_in.get(timeout=.1)
            except Empty:
                continue
            except (OSError, ValueError):
                return
            with self._sub_lock:
                item = self._subscription
            if item is None or item[0] != token:
                continue
            try:
                item[2](deserialize_message(encoded, item[1]))
            except Exception:
                # Drop malformed data; never log audio or untrusted content.
                continue

    def start(self):
        if self._worker is not None:
            raise RuntimeError("Core bridge already started")
        ready = self._context.Event()
        self._worker = self._context.Process(
            target=_publish_core,
            args=(self._profile, self._domain, self._lanes, self._stop, ready,
                  self._commands, self._replies, self._audio_in),
            name="lynx-m20-core-dds", daemon=True,
        )
        self._worker.start()
        if not ready.wait(10):
            self.destroy_node()
            raise RuntimeError("Agent Core DDS publisher did not start")
        threading.Thread(target=self._monitor_worker, daemon=True,
                         name="lynx-m20-core-watchdog").start()
        self._rx_thread = threading.Thread(target=self._receive_audio, daemon=True,
                                           name="lynx-m20-core-audio-rx")
        self._rx_thread.start()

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
        if self._rx_thread is not None:
            self._rx_thread.join(timeout=1)
        for q in (self._commands, self._replies, self._audio_in):
            q.cancel_join_thread()
            q.close()
        for pending, _, _, _ in self._lanes:
            pending.cancel_join_thread()
            pending.close()


def _publish_core(profile, domain, lanes, stop, ready, commands=None, replies=None, audio_in=None):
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
                            def forward(message, generation=token):
                                if len(message.data) > 6400:
                                    return
                                try:
                                    audio_in.put_nowait((generation, serialize_message(message)))
                                except Full:
                                    pass
                            subscription = node.create_subscription(AudioChunk, topic, forward, depth)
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

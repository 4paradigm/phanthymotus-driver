"""Process-isolated FastDDS domain-42 publisher for the Lynx S10 driver."""

from __future__ import annotations

import multiprocessing as mp
import os
import queue
import threading


_TYPE_NAMES = {
    "String": "std_msgs/msg/String",
    "UInt8MultiArray": "std_msgs/msg/UInt8MultiArray",
    "CompressedImage": "sensor_msgs/msg/CompressedImage",
    "AudioChunk": "audio_msgs/msg/AudioChunk",
}


def _should_log_failure(count: int) -> bool:
    return count == 1 or count % 100 == 0


def _safe_topic(topic, limit: int = 120) -> str:
    value = str(topic).encode("unicode_escape").decode("ascii")
    if len(value) > limit:
        return value[:limit - 3] + "..."
    return value


class CoreBridge:
    """Publish serialized robot-domain samples from loopback-only processes."""

    def __init__(self, profile: str, domain: int = 42):
        self._ctx = mp.get_context("spawn")
        self._profile = profile
        self._domain = int(domain)
        self._queues = {}
        self._processes = {}
        self._counts = {}
        self._dropped = {}
        self._errors = {}
        self._last_error = {}
        self._queue_locks = {}
        self._queue_depths = {}
        self._latest_only = {}
        self._lock = threading.Lock()
        # In-process consumers of published messages (vision_capture records
        # from them). Copy-on-write tuples: publish reads without locking.
        self._taps = {}
        self._taps_lock = threading.Lock()
        self._tap_failures = {}

    def create_publisher(self, lane: str, topic: str, msg_type, *, queue_depth=1, latest_only=True):
        from rclpy.serialization import serialize_message

        if lane not in self._queues:
            # Keep only the newest sample. Historical camera/lidar frames add
            # visible latency; _put_latest replaces them without blocking ROS.
            messages = self._ctx.Queue(maxsize=int(queue_depth))
            process = self._ctx.Process(
                target=_run_publisher,
                args=(messages, self._profile, self._domain, lane, int(queue_depth)),
                name=f"s10-pro-domain42-{lane}", daemon=True,
            )
            process.start()
            self._queues[lane] = messages
            self._processes[lane] = process
            self._counts[lane] = 0
            self._dropped[lane] = 0
            self._errors[lane] = 0
            self._last_error[lane] = None
            self._queue_locks[lane] = threading.Lock()
            self._queue_depths[lane] = int(queue_depth)
            self._latest_only[lane] = bool(latest_only)
        elif (self._queue_depths[lane], self._latest_only[lane]) != (int(queue_depth), bool(latest_only)):
            raise ValueError(f"bridge lane {lane!r} was created with different queue settings")
        return _BridgePublisher(self, lane, topic, msg_type, serialize_message)

    def add_tap(self, lane, callback):
        """Hand every message published on *lane* to *callback*, in-process.

        The callback runs on the publishing thread before the message is queued
        for DDS, so it sees every sample even when the latest-only DDS queue
        drops one. It must return quickly; an exception is logged and ignored.
        """
        with self._taps_lock:
            self._taps[lane] = self._taps.get(lane, ()) + (callback,)

    def remove_tap(self, lane, callback):
        with self._taps_lock:
            remaining = tuple(tap for tap in self._taps.get(lane, ()) if tap != callback)
            if remaining:
                self._taps[lane] = remaining
            else:
                self._taps.pop(lane, None)
            # The key holds the callback, and through it whatever the callback
            # closes over, so the count of a removed tap must not outlive it.
            self._tap_failures.pop((lane, callback), None)

    def _run_taps(self, lane, message):
        for tap in self._taps.get(lane, ()):
            key = (lane, tap)
            try:
                tap(message)
            except Exception as exc:
                with self._taps_lock:
                    count = self._tap_failures.get(key, 0) + 1
                    self._tap_failures[key] = count
                if _should_log_failure(count):
                    print(f"[dds-bridge] tap failed lane={lane} count={count}: {exc!r}", flush=True)
            else:
                # A recovery resets the failing tap's own count, so a healthy
                # sibling on the same lane neither erases it (which would log
                # every failure again) nor inherits it.
                if self._tap_failures.get(key):
                    with self._taps_lock:
                        self._tap_failures.pop(key, None)

    def publish(self, lane, topic, msg_type, serialize_message, message) -> bool:
        """Report local queue acceptance. DDS delivery happens in a separate process."""
        if self._taps:
            self._run_taps(lane, message)
        try:
            item = (topic, _TYPE_NAMES[msg_type.__name__], serialize_message(message))
            process = self._processes.get(lane)
            if process is None or not process.is_alive():
                self._restart_lane(lane)
            messages = self._queues[lane]
            with self._queue_locks[lane]:
                try:
                    if self._latest_only[lane]:
                        accepted = _put_latest(messages, item)
                    else:
                        messages.put_nowait(item)
                        accepted = True
                except queue.Full:
                    accepted = False
                if not accepted:
                    self._dropped[lane] += 1
                    return False
            self._counts[lane] += 1
            return True
        except Exception as exc:
            self._errors[lane] = self._errors.get(lane, 0) + 1
            count = self._errors[lane]
            self._last_error[lane] = repr(exc)
            if count == 1 or count % 100 == 0:
                print(f"[dds-bridge] enqueue failed lane={lane} topic={_safe_topic(topic)} "
                      f"count={count}: {exc!r}", flush=True)
            return False

    def _restart_lane(self, lane):
        with self._lock:
            process = self._processes.get(lane)
            if process is not None and process.is_alive():
                return
            old_queue = self._queues.get(lane)
            if old_queue is not None:
                try:
                    old_queue.close()
                except Exception:
                    pass
            depth = self._queue_depths[lane]
            messages = self._ctx.Queue(maxsize=depth)
            process = self._ctx.Process(
                target=_run_publisher,
                args=(messages, self._profile, self._domain, lane, depth),
                name=f"s10-pro-domain42-{lane}", daemon=True,
            )
            process.start()
            self._queues[lane] = messages
            self._processes[lane] = process
            print(f"[dds-bridge] restarted lane={lane} pid={process.pid}", flush=True)

    def stats(self, lane):
        return {"enqueued": self._counts.get(lane, 0),
                "dropped": self._dropped.get(lane, 0),
                "errors": self._errors.get(lane, 0),
                "last_error": self._last_error.get(lane),
                "alive": bool(self._processes.get(lane) and self._processes[lane].is_alive())}

    def stop(self):
        for messages in self._queues.values():
            try:
                messages.put_nowait(None)
            except queue.Full:
                try:
                    messages.get_nowait()
                    messages.put_nowait(None)
                except queue.Empty:
                    pass
        for process in self._processes.values():
            process.join(timeout=2)
            if process.is_alive():
                process.terminate()
                process.join(timeout=1)
        self._processes.clear()
        self._queues.clear()
        self._ctx = None


class CoreSubscriber:
    """Receive one Core-domain String stream in a loopback-only process."""

    def __init__(self, profile: str, topic: str, domain: int = 42):
        self._ctx = mp.get_context("spawn")
        self._messages = self._ctx.Queue(maxsize=1)
        ready, notify = self._ctx.Pipe(duplex=False)
        self._process = self._ctx.Process(
            target=_run_subscriber, args=(self._messages, profile, topic, int(domain), notify),
            name="s10-pro-domain42-control", daemon=True)
        try:
            try:
                self._process.start()
            finally:
                notify.close()
            if not ready.poll(10):
                raise RuntimeError("Core velocity subscription startup timed out")
            ready.recv_bytes()
        except Exception as exc:
            self.stop()
            raise RuntimeError(f"Core velocity subscription did not start: {exc}") from exc
        finally:
            ready.close()
        self._dropped = 0

    def latest(self):
        item = None
        while True:
            try:
                item = self._messages.get_nowait()
            except queue.Empty:
                return item

    def stop(self):
        if self._process.pid is not None:
            if self._process.is_alive():
                self._process.terminate()
            self._process.join(timeout=1)
            if self._process.is_alive():
                self._process.kill()
                self._process.join()
        self._messages.close()


class CoreAudioSubscriber:
    """Receive ordered PCM frames from Core domain in an isolated process."""

    def __init__(self, profile: str, topic: str, domain: int = 42, queue_depth: int = 32):
        self._ctx = mp.get_context("spawn")
        self._messages = self._ctx.Queue(maxsize=int(queue_depth))
        self._process = self._ctx.Process(
            target=_run_audio_subscriber, args=(self._messages, profile, topic, int(domain)),
            name="s10-pro-domain42-audio", daemon=True)
        self._process.start()

    def get(self, timeout=0.1):
        try:
            return self._messages.get(timeout=timeout)
        except queue.Empty:
            return None

    def is_alive(self):
        return self._process.is_alive()

    def stop(self):
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=1)
        self._messages.close()


def _run_audio_subscriber(messages, profile, topic, domain):
    from common import logsafe
    logsafe.install(check_fd=False)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from audio_msgs.msg import AudioChunk

    rclpy.init(domain_id=domain)
    node = Node("s10_pro_core_speaker")
    qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)

    def receive(message):
        item = (str(message.format), bytes(message.data))
        try:
            messages.put_nowait(item)
        except queue.Full:
            try:
                messages.get_nowait()
            except queue.Empty:
                pass
            try:
                messages.put_nowait(item)
            except queue.Full:
                pass

    node.create_subscription(AudioChunk, topic, receive, qos)
    try:
        rclpy.spin(node)
    except Exception as exc:
        from rclpy.executors import ExternalShutdownException
        if not isinstance(exc, ExternalShutdownException):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _run_subscriber(messages, profile, topic, domain, ready):
    from common import logsafe
    logsafe.install(check_fd=False)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init(domain_id=domain)
    node = Node("s10_pro_core_control")
    def receive(message):
        _put_latest(messages, message.data)
    node.create_subscription(String, topic, receive, 1)
    ready.send_bytes(b"ready")
    ready.close()
    try:
        rclpy.spin(node)
    except Exception as exc:
        from rclpy.executors import ExternalShutdownException
        if not isinstance(exc, ExternalShutdownException):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class _BridgePublisher:
    def __init__(self, bridge, lane, topic, msg_type, serialize_message):
        self._bridge = bridge
        self._lane = lane
        self.topic = topic
        self._msg_type = msg_type
        self._serialize = serialize_message

    def publish(self, message):
        return self._bridge.publish(self._lane, self.topic, self._msg_type,
                                    self._serialize, message)


def _run_publisher(messages, profile, domain, lane, queue_depth=1):
    try:
        from common import logsafe
        logsafe.install()
    except ImportError:
        pass
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String, UInt8MultiArray
    from audio_msgs.msg import AudioChunk

    types = {"std_msgs/msg/String": String,
             "std_msgs/msg/UInt8MultiArray": UInt8MultiArray,
             "sensor_msgs/msg/CompressedImage": CompressedImage,
             "audio_msgs/msg/AudioChunk": AudioChunk}
    rclpy.init(domain_id=domain)
    node = Node(f"s10_pro_core_{lane}")
    qos = QoSProfile(depth=max(1, int(queue_depth)), reliability=ReliabilityPolicy.BEST_EFFORT)
    publishers = {}
    counts = {}
    failures = {}
    try:
        # The child must remain alive even when the parent executor has no
        # work temporarily.  Its lifetime is controlled by the queue sentinel,
        # not by a separate rclpy context inherited from the parent.
        while True:
            try:
                item = messages.get(timeout=0.1)
            except queue.Empty:
                continue
            if item is None:
                break
            topic, type_name, payload = item
            msg_type = types.get(type_name)
            if msg_type is None:
                print(f"[dds-bridge] unsupported type={type_name} topic={_safe_topic(topic)}", flush=True)
                continue
            publisher = publishers.get(topic)
            if publisher is None:
                publisher = node.create_publisher(msg_type, topic, qos)
                publishers[topic] = publisher
                print(f"[dds-bridge] publisher created domain={domain} topic={_safe_topic(topic)} type={type_name}", flush=True)
            try:
                publisher.publish(deserialize_message(payload, msg_type))
                failures[topic] = 0
                counts[topic] = counts.get(topic, 0) + 1
                if counts[topic] == 1:
                    print(f"[dds-bridge] first sample published domain={domain} topic={_safe_topic(topic)}", flush=True)
            except Exception as exc:
                failures[topic] = failures.get(topic, 0) + 1
                count = failures[topic]
                if _should_log_failure(count):
                    print(f"[dds-bridge] publish failed topic={_safe_topic(topic)} count={count}: {exc}", flush=True)
    finally:
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


def _put_latest(messages, item):
    """Keep the newest sample in a bounded lane without blocking callbacks."""
    try:
        messages.put_nowait(item)
        return True
    except queue.Full:
        pass
    try:
        messages.get_nowait()
    except queue.Empty:
        # The consumer may have taken the previous item while the queue's
        # capacity semaphore is still being released by its feeder thread.
        pass
    try:
        messages.put_nowait(item)
        return True
    except queue.Full:
        return False

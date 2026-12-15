"""Publish M20 Core DDS topics from a fresh, loopback-only Fast DDS process."""

import multiprocessing as mp
import os
import threading
from collections import deque
from dataclasses import dataclass, field
from itertools import count
from multiprocessing.connection import wait
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree


CORE_DOMAIN = 42
CORE_PROFILE = "/opt/phanthy-motus/dds-local.xml"
PROFILE_VARS = ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE")
_XML_NS = "{http://www.eprosima.com}"


def read_loopback_profile(path):
    """Accept the fleet UDPv4 loopback profile before Fast DDS can load it."""
    def children(element, *names):
        tags = [_XML_NS + name for name in names]
        if sorted(child.tag for child in element) != sorted(tags):
            raise ValueError(f"unexpected elements in {element.tag}")
        return [element.find(tag) for tag in tags]

    try:
        data = Path(path).read_bytes()
        root = ElementTree.fromstring(data)
        if root.tag != _XML_NS + "dds":
            raise ValueError("expected a Fast DDS profile")
        profiles, = children(root, "profiles")
        descriptors, participant = children(profiles, "transport_descriptors", "participant")
        transport, = children(descriptors, "transport_descriptor")
        transport_id, kind, whitelist = children(transport, "transport_id", "type", "interfaceWhiteList")
        address, = children(whitelist, "address")
        rtps, = children(participant, "rtps")
        transports, builtin = children(rtps, "userTransports", "useBuiltinTransports")
        selected, = children(transports, "transport_id")
        if any(node.attrib for node in root.iter() if node is not participant):
            raise ValueError("unexpected Fast DDS profile attributes")
        if any(len(node) for node in (transport_id, kind, address, selected, builtin)):
            raise ValueError("expected scalar Fast DDS transport fields")
        if (set(participant.attrib) != {"profile_name", "is_default_profile"}
                or not participant.get("profile_name", "").strip()
                or participant.get("is_default_profile") != "true"
                or not (transport_id.text or "").strip()
                or selected.text != transport_id.text
                or (kind.text, address.text, builtin.text) != ("UDPv4", "127.0.0.1", "false")):
            raise ValueError("expected one default loopback UDPv4 transport with builtins disabled")
        # Serialize the validated tree without a DTD or other parser directives.
        for node in root.iter():
            node.tag = node.tag.removeprefix(_XML_NS)
        root.set("xmlns", _XML_NS[1:-1])
        return ElementTree.tostring(root, encoding="utf-8", xml_declaration=True)
    except (OSError, ElementTree.ParseError, ValueError) as exc:
        raise ValueError(f"invalid Core Fast DDS profile {path}: {exc}") from exc


def _run_core(commands, frames, profile, domain):
    from common import logsafe

    logsafe.install()

    for name in PROFILE_VARS:
        os.environ[name] = profile
    os.environ.update(RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_LOCALHOST_ONLY="0",
                      SKIP_DEFAULT_XML="1", ROS_DOMAIN_ID=str(domain))
    os.environ.pop("FASTDDS_BUILTIN_TRANSPORTS", None)
    import rclpy
    from rclpy.node import Node

    rclpy.init(domain_id=domain)
    node = None
    try:
        node = Node("lynx_m20_driver_core")
        publishers = {}
        commands.send((True, None))
        while rclpy.ok():
            ready = wait((commands, frames), timeout=0.05)
            if commands in ready:
                request = commands.recv()
                if request is None:
                    break
                operation, topic, *args = request
                try:
                    result = None
                    if operation == "create":
                        msg_type, depth, generation = args
                        publishers[topic] = (node.create_publisher(msg_type, topic, depth), generation)
                    elif operation == "destroy":
                        publisher, _ = publishers.pop(topic)
                        result = node.destroy_publisher(publisher)
                    elif operation == "count":
                        publisher, _ = publishers[topic]
                        result = publisher.get_subscription_count()
                    elif operation == "fence":
                        publisher, _ = publishers[topic]
                        generation, = args
                        publishers[topic] = (publisher, generation)
                    else:
                        raise ValueError(f"unknown Core operation: {operation}")
                    commands.send((True, result))
                except Exception as exc:
                    commands.send((False, str(exc)))
            if frames in ready:
                topic, generation, payload = frames.recv()
                entry = publishers.get(topic)
                if entry is not None and entry[1] == generation:
                    # Humble forwards serialized CDR bytes via publish_raw().
                    entry[0].publish(payload)
            rclpy.spin_once(node, timeout_sec=0)
    except EOFError:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        commands.close()
        frames.close()


class CoreBridgeError(RuntimeError):
    pass


@dataclass
class _TopicBuffer:
    generation: int
    event_capacity: int
    pending: deque = field(default_factory=deque)
    dropped: int = 0


class CorePublisher:
    def __init__(self, bridge, topic):
        self.bridge = bridge
        self.topic = topic

    def publish(self, message):
        from rclpy.serialization import serialize_message

        self.bridge.publish(self.topic, serialize_message(message))

    def get_subscription_count(self):
        try:
            return self.bridge.request("count", self.topic)
        except CoreBridgeError:
            return None

    def fence(self):
        self.bridge.fence(self.topic)


class CoreBridge:
    """Own one Core worker with bounded, round-robin CDR buffers."""

    def __init__(self, timer_node, profile=CORE_PROFILE, *, domain=CORE_DOMAIN):
        data = read_loopback_profile(profile)
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

        self._timer_node = timer_node
        self._timer_group = MutuallyExclusiveCallbackGroup()
        self._lock = threading.Lock()
        self._publish_ready = threading.Condition()
        self._closed = threading.Event()
        self._failure = None
        self._awaiting_response = False
        self._topics = {}
        self._ready = {}
        self._generations = count()
        self._sender = None
        self._profile_dir = TemporaryDirectory(prefix="m20-core-dds-")
        worker_profile = Path(self._profile_dir.name) / "dds-local.xml"
        ctx = mp.get_context("spawn")
        self._commands, child_commands = ctx.Pipe()
        child_frames, self._frames = ctx.Pipe(duplex=False)
        self._process = ctx.Process(
            target=_run_core, args=(child_commands, child_frames, str(worker_profile), domain),
            name="m20-core-dds", daemon=True,
        )
        try:
            try:
                worker_profile.write_bytes(data)
                self._process.start()
            finally:
                child_commands.close()
                child_frames.close()
            try:
                self._response(timeout=8)
            except (EOFError, OSError) as exc:
                raise self._failed("Core DDS worker exited before startup completed") from exc
            self._sender = threading.Thread(target=self._send_frames, name="m20-core-ipc", daemon=True)
            self._sender.start()
        except BaseException:
            self.close()
            raise

    def _failed(self, reason):
        if self._failure is None and not self._closed.is_set():
            self._failure = reason
            print(f"[m20-core-dds] {reason}", flush=True)
        return CoreBridgeError(self._failure or reason)

    def _check_worker(self):
        if self._closed.is_set():
            raise CoreBridgeError("Core DDS bridge is closed")
        if self._failure or not self._process.is_alive():
            raise self._failed("Core DDS worker exited")

    def _response(self, timeout, *, discard=False):
        if not self._commands.poll(timeout):
            raise CoreBridgeError("Core DDS worker did not respond")
        ok, result = self._commands.recv()
        self._awaiting_response = False
        if not ok and not discard:
            raise CoreBridgeError(f"Core DDS operation failed: {result}")
        return result

    def request(self, *args):
        with self._lock:
            self._check_worker()
            try:
                # Drain a late reply before issuing another command. A timeout
                # must neither poison the data path nor confirm the next call.
                if self._awaiting_response:
                    self._response(timeout=0, discard=True)
                self._commands.send(args)
                self._awaiting_response = True
                return self._response(timeout=3)
            except (EOFError, OSError) as exc:
                raise self._failed("Core DDS command channel closed") from exc

    def create_publisher(self, msg_type, topic, depth, *, ordered=False):
        with self._publish_ready:
            generation = next(self._generations)
        self.request("create", topic, msg_type, depth, generation)
        with self._publish_ready:
            self._check_worker()
            self._topics[topic] = _TopicBuffer(generation, depth if ordered else 0)
        return CorePublisher(self, topic)

    def destroy_publisher(self, publisher):
        with self._publish_ready:
            self._ready.pop(publisher.topic, None)
            self._topics.pop(publisher.topic, None)
        try:
            return self.request("destroy", publisher.topic)
        except CoreBridgeError:
            return False

    def create_timer(self, interval, callback, *, clock):
        return self._timer_node.create_timer(interval, callback, clock=clock, callback_group=self._timer_group)

    def destroy_timer(self, timer):
        return self._timer_node.destroy_timer(timer)

    def publish(self, topic, payload):
        with self._publish_ready:
            self._check_worker()
            lane = self._topics.get(topic)
            if lane is None:
                raise CoreBridgeError(f"Core DDS publisher is unavailable: {topic}")
            if lane.event_capacity:
                if len(lane.pending) >= lane.event_capacity:
                    lane.dropped += 1
                    raise CoreBridgeError(f"Core DDS event queue is full: {topic}")
            elif lane.pending:
                lane.pending.popleft()
                lane.dropped += 1
            lane.pending.append(payload)
            self._ready[topic] = lane
            self._publish_ready.notify()

    def drop_counts(self):
        with self._publish_ready:
            return {topic: lane.dropped for topic, lane in self._topics.items()}

    def fence(self, topic):
        with self._publish_ready:
            lane = self._topics.get(topic)
            if lane is None:
                raise CoreBridgeError(f"Core DDS publisher is unavailable: {topic}")
            lane.dropped += len(lane.pending)
            lane.pending.clear()
            self._ready.pop(topic, None)
            generation = lane.generation = next(self._generations)
        # An ack means the worker will reject any old frame still in the pipe.
        self.request("fence", topic, generation)

    def _next_frame(self):
        with self._publish_ready:
            self._publish_ready.wait_for(lambda: self._ready or self._closed.is_set())
            if self._closed.is_set():
                return None
            topic = next(iter(self._ready))
            lane = self._ready.pop(topic)
            payload = lane.pending.popleft()
            if lane.pending:
                self._ready[topic] = lane
            return topic, lane.generation, payload

    def _send_frames(self):
        while (frame := self._next_frame()) is not None:
            try:
                self._frames.send(frame)
            except OSError:
                self._failed("Core DDS data channel closed")
                return

    def close(self):
        with self._lock:
            if self._closed.is_set():
                return
            with self._publish_ready:
                self._closed.set()
                self._ready.clear()
                self._topics.clear()
                self._publish_ready.notify_all()
            if self._process.pid is not None:
                try:
                    self._commands.send(None)
                except OSError:
                    pass
                self._process.join(timeout=2)
                if self._process.is_alive():
                    self._process.terminate()
                    self._process.join(timeout=1)
                if self._process.is_alive():
                    self._process.kill()
                    self._process.join()
            if self._sender is not None and self._sender.ident is not None:
                self._sender.join()
            self._commands.close()
            self._frames.close()
            self._process.close()
            self._profile_dir.cleanup()

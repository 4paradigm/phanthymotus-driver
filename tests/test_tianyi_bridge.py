"""The Tianyi socket bridge — specifically the inbound direction.

The bridge exists because the main driver process cannot use domain 42 directly:
its participant runs under the vendor DDS profile so the body link on
192.168.41.x stays up, and that participant is invisible to agent-core. For a
long time the bridge only carried *publishers*, which was enough while every
card only reported outward. `servo` was the first card that needed to receive a
command stream, and it started cleanly, reported running, and never heard
anything.

What these pin down:

  routing     which topics cross the bridge, in each direction — the publisher
              side is a whitelist and got `/nvidia_desktop/servo/state` wrong,
              the subscription side cannot be one
  protocol    the metadata frame the bridge dispatches on, including the QoS
              that has to match whatever is publishing on domain 42
  framing     length-prefixed messages arriving in the callback, including the
              case that matters most — a message split across recv boundaries
  teardown    a destroyed subscription stops its thread and closes its socket,
              because the canvas does start/stop/start within seconds

No robot, no ROS: `rclpy` is stubbed. The socket, however, is a real Unix
socket — the framing is the thing under test and a faked transport would be
testing the fake.

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tianyi_bridge.py -q
"""

from __future__ import annotations

import json
import os
import shutil
import socket
import struct
import sys
import tempfile
import threading
import time
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "x-humanoid" / "tianyi2.0"


def _stub_rclpy():
    """Only what bridged_publisher.py imports at module level."""
    rclpy = types.ModuleType("rclpy")

    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = type("Node", (), {})

    publisher_mod = types.ModuleType("rclpy.publisher")
    publisher_mod.Publisher = type("Publisher", (), {})

    qos_mod = types.ModuleType("rclpy.qos")

    class ReliabilityPolicy:
        RELIABLE = "reliable"
        BEST_EFFORT = "best_effort"

    class QoSProfile:
        def __init__(self, reliability=ReliabilityPolicy.BEST_EFFORT, depth=1,
                     **kwargs):
            self.reliability = reliability
            self.depth = depth

    qos_mod.QoSProfile = QoSProfile
    qos_mod.ReliabilityPolicy = ReliabilityPolicy

    # Identity (de)serialization: the framing is under test, not CDR.
    ser_mod = types.ModuleType("rclpy.serialization")
    ser_mod.serialize_message = lambda msg: msg
    ser_mod.deserialize_message = lambda payload, msg_type: payload

    for name, module in (("rclpy", rclpy), ("rclpy.node", node_mod),
                         ("rclpy.publisher", publisher_mod),
                         ("rclpy.qos", qos_mod),
                         ("rclpy.serialization", ser_mod)):
        sys.modules.setdefault(name, module)
    return qos_mod


QOS = _stub_rclpy()
sys.path.insert(0, str(DRIVER))

import bridged_publisher as bp  # noqa: E402


class FakeMsg:
    """Stands in for a ROS message class; only __module__/__name__ are read."""


FakeMsg.__module__ = "std_msgs.msg"


# ── routing ──────────────────────────────────────────────────────────────────

def test_the_servo_state_topic_is_bridged():
    """It was not, and the reason is a trap worth keeping a test on.

    `/nvidia_desktop/servo/state` does not contain `"/state/"` — the segment is
    last, so there is no trailing slash — and the whitelist matches substrings.
    It published onto the invisible participant and agent-core never saw it.
    """
    assert bp.should_use_bridge("/nvidia_desktop/servo/state")


def test_body_controller_topics_are_never_bridged():
    """Domain-0 commands must go straight to the robot. Routing one of these
    through the bridge would put arm commands on the wrong domain entirely."""
    for topic in ("/arm/cmd_pos", "/inspire_hand/ctrl/left_hand", "/arm/status"):
        assert not bp.should_use_bridge(topic), topic


def test_subscriptions_are_bridged_unconditionally():
    """Not a whitelist, unlike publishers: a domain-42 subscription on the main
    process receives nothing at all, so a topic left off a list would fall back
    to silence rather than to a slower path."""
    for topic in ("/actucore/vla/cmd", "/anything/at/all", "/x"):
        assert bp.should_bridge_subscription(topic)


def test_outbound_publish_reports_when_bridge_is_unavailable(sock_dir, monkeypatch):
    monkeypatch.setattr(bp.BridgedPublisher, "SOCKET_DIR", str(sock_dir))
    publisher = bp.BridgedPublisher(
        node=types.SimpleNamespace(), msg_type=FakeMsg, topic="/depth",
        qos=QOS.QoSProfile())
    assert publisher.publish(b"frame") is False


def test_outbound_publish_reports_an_accepted_frame(sock_dir, monkeypatch):
    writes = []
    monkeypatch.setattr(bp.BridgedPublisher, "SOCKET_DIR", str(sock_dir))
    publisher = bp.BridgedPublisher(None, FakeMsg, "/depth", QOS.QoSProfile())
    publisher._connected = True
    publisher._socket = types.SimpleNamespace(sendall=writes.append)
    assert publisher.publish(b"frame") is True
    assert b"frame" in writes


def test_integer_qos_shorthand_is_normalized_for_bridge_metadata():
    """Several legacy cards pass create_publisher(..., 10), not QoSProfile."""
    assert bp._qos_metadata(10) == {
        "reliability": "best_effort",
        "depth": 10,
    }


# ── the protocol ─────────────────────────────────────────────────────────────

@pytest.fixture
def sock_dir():
    """A short temp dir. pytest's tmp_path is far past the ~104 character limit
    macOS puts on an AF_UNIX path, and the failure is an unhelpful OSError."""
    directory = tempfile.mkdtemp(prefix="brg", dir="/tmp")
    yield Path(directory)
    shutil.rmtree(directory, ignore_errors=True)


@pytest.fixture
def bridge(sock_dir, monkeypatch):
    """A real Unix socket standing in for socket_bridge.py."""
    monkeypatch.setattr(bp.BridgedPublisher, "SOCKET_DIR", str(sock_dir))
    monkeypatch.setattr(bp.BridgedSubscription, "SOCKET_DIR", str(sock_dir))
    monkeypatch.setattr(bp.BridgedSubscription, "RETRY_S", 0.01)
    path = sock_dir / bp.BridgedSubscription.MAIN_SOCKET

    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(str(path))
    server.listen(4)
    server.settimeout(5.0)

    state = {}

    def accept():
        conn, _ = server.accept()
        length = struct.unpack("<I", conn.recv(4))[0]
        state["metadata"] = json.loads(conn.recv(length).decode())
        state["conn"] = conn

    thread = threading.Thread(target=accept, daemon=True)
    thread.start()
    yield state, thread
    try:
        if "conn" in state:
            state["conn"].close()
        server.close()
    except OSError:
        pass


def _subscribe(callback, qos=None):
    return bp.BridgedSubscription(
        node=types.SimpleNamespace(__dict__={}), msg_type=FakeMsg,
        topic="/actucore/vla/cmd", callback=callback,
        qos=qos or QOS.QoSProfile(reliability=QOS.ReliabilityPolicy.BEST_EFFORT,
                                  depth=1))


def test_the_metadata_frame_says_inbound_and_carries_the_qos(bridge):
    """Direction is what the bridge dispatches on, and its absence means "out"
    so that every publisher written before this existed keeps working. QoS is
    sent rather than assumed: a mismatch against the domain-42 publisher moves
    no data while both ends look healthy."""
    state, thread = bridge
    subscription = _subscribe(lambda msg: None)
    thread.join(timeout=5)

    metadata = state["metadata"]
    assert metadata["direction"] == "in"
    assert metadata["topic"] == "/actucore/vla/cmd"
    assert metadata["msg_type"] == "std_msgs/msg/FakeMsg"
    assert metadata["qos"] == {"reliability": "best_effort", "depth": 1}
    subscription.destroy()


def test_outbound_metadata_preserves_the_requested_queue_depth(bridge):
    """camera_depth's depth=1 must survive the cross-domain hop."""
    state, thread = bridge
    publisher = bp.BridgedPublisher(
        node=types.SimpleNamespace(), msg_type=FakeMsg,
        topic="/nvidia_desktop/camera/head/depth",
        qos=QOS.QoSProfile(
            reliability=QOS.ReliabilityPolicy.BEST_EFFORT, depth=1),
    )
    thread.join(timeout=5)

    assert state["metadata"]["qos"] == {
        "reliability": "best_effort",
        "depth": 1,
    }
    publisher.destroy()


def test_a_forwarded_message_reaches_the_callback(bridge):
    state, thread = bridge
    got = []
    subscription = _subscribe(got.append)
    thread.join(timeout=5)

    payload = b"one command"
    state["conn"].sendall(struct.pack("<I", len(payload)) + payload)

    deadline = time.time() + 5
    while not got and time.time() < deadline:
        time.sleep(0.01)
    assert got == [payload]
    subscription.destroy()


def test_a_message_split_across_reads_is_reassembled(bridge):
    """The failure this prevents is not a dropped message but a corrupt one:
    a short read that was treated as complete would desynchronise the stream
    and every subsequent frame would be garbage."""
    state, thread = bridge
    got = []
    subscription = _subscribe(got.append)
    thread.join(timeout=5)

    payload = bytes(range(256)) * 40          # comfortably over one chunk
    conn = state["conn"]
    conn.sendall(struct.pack("<I", len(payload)))
    for offset in range(0, len(payload), 700):
        conn.sendall(payload[offset:offset + 700])
        time.sleep(0.002)

    deadline = time.time() + 5
    while not got and time.time() < deadline:
        time.sleep(0.01)
    assert got == [payload]
    subscription.destroy()


def test_a_raising_callback_does_not_kill_the_link(bridge):
    """One bad frame must not end the subscription for good — the card would go
    deaf with nothing in its own logs to say so."""
    state, thread = bridge
    seen = []

    def callback(msg):
        seen.append(msg)
        if len(seen) == 1:
            raise ValueError("boom")

    subscription = _subscribe(callback)
    thread.join(timeout=5)

    for payload in (b"first", b"second"):
        state["conn"].sendall(struct.pack("<I", len(payload)) + payload)

    deadline = time.time() + 5
    while len(seen) < 2 and time.time() < deadline:
        time.sleep(0.01)
    assert seen == [b"first", b"second"]
    subscription.destroy()


# ── the server side ──────────────────────────────────────────────────────────
#
# These exist because the first version of the inbound path shipped with
# `serialize_message` used but never imported, and the tests above did not catch
# it: they only ever exercised the client. The NameError surfaced on hardware,
# reported as "client gone", which is the wrong place to send the next person.

def _server_module():
    """socket_bridge.py with its ROS surface stubbed, importable on a laptop."""
    import importlib

    context_mod = types.ModuleType("rclpy.context")
    context_mod.Context = type("Context", (), {})
    executors_mod = types.ModuleType("rclpy.executors")
    executors_mod.MultiThreadedExecutor = type("MultiThreadedExecutor", (), {})
    utilities_mod = types.ModuleType("rosidl_runtime_py.utilities")
    utilities_mod.get_message = lambda name: FakeMsg
    runtime_pkg = types.ModuleType("rosidl_runtime_py")
    yaml_mod = types.ModuleType("yaml")
    yaml_mod.safe_load = lambda *a, **k: {}

    qos = sys.modules["rclpy.qos"]
    qos.HistoryPolicy = type("HistoryPolicy", (), {"KEEP_LAST": "keep_last"})
    qos.DurabilityPolicy = type("DurabilityPolicy", (), {"VOLATILE": "volatile"})

    for name, module in (("rclpy.context", context_mod),
                         ("rclpy.executors", executors_mod),
                         ("rosidl_runtime_py", runtime_pkg),
                         ("rosidl_runtime_py.utilities", utilities_mod),
                         ("yaml", yaml_mod)):
        sys.modules.setdefault(name, module)
    return importlib.import_module("socket_bridge")


class _ServerNode:
    """Small Node surface for exercising the outbound bridge handler."""

    published = None

    def __init__(self, *args, **kwargs):
        self.created_qos = None

    def create_publisher(self, msg_class, topic, qos):
        self.created_qos = qos
        messages = []
        self.published = messages
        return types.SimpleNamespace(publish=messages.append)


class _Executor:
    def add_node(self, node):
        self.node = node


@pytest.mark.parametrize("topic", [
    "/nvidia_desktop/camera/head/depth",
    "/nvidia_desktop/camera/head/depth/visual_depth",
    "/custom_namespace/camera/head/points_native",
    "/custom_namespace/camera/head/points_native/metadata",
])
def test_depth_and_native_pointcloud_preserve_newest_only_qos(bridge, monkeypatch, topic):
    server = _server_module()
    monkeypatch.setattr(server, "Node", _ServerNode)
    monkeypatch.setattr(
        server, "QoSProfile", lambda **kwargs: types.SimpleNamespace(**kwargs))
    state, thread = bridge
    publisher = bp.BridgedPublisher(None, FakeMsg, topic, QOS.QoSProfile(depth=1))
    thread.join(timeout=5)
    try:
        metadata = state["metadata"]
        handler = server.TopicHandler(
            metadata["topic"], metadata["msg_type"], object(), _Executor(), metadata["qos"])
    finally:
        publisher.destroy()
    payload = bytes(range(256)) * 1200

    handler.publish(payload)

    assert handler.node.published == [payload]
    assert handler.node.published[0] is payload
    assert handler.node.created_qos.depth == 1
    assert handler.node.created_qos.history == server.HistoryPolicy.KEEP_LAST
    assert handler.msg_count == 1
    assert handler.max_publish_ms >= 0


def test_other_outbound_topics_keep_the_historical_queue_depth(monkeypatch):
    server = _server_module()
    monkeypatch.setattr(server, "Node", _ServerNode)
    handler = server.TopicHandler(
        "/nvidia_desktop/state/odom", "std_msgs/msg/FakeMsg",
        object(), _Executor(), {"depth": 1},
    )
    assert handler.node.created_qos is server.BEST_EFFORT_QOS


def test_publish_error_does_not_log_raw_cdr_bytes(monkeypatch, capsys):
    server = _server_module()
    monkeypatch.setattr(server, "Node", _ServerNode)
    handler = server.TopicHandler(
        "/nvidia_desktop/state/odom", "std_msgs/msg/FakeMsg",
        object(), _Executor(), {"depth": 1},
    )
    payload = b"raw-cdr-content-must-not-be-logged"

    def fail_publish(_):
        raise ValueError("publish failed")

    handler.pub = types.SimpleNamespace(publish=fail_publish)
    handler.publish(payload)
    output = capsys.readouterr()
    assert "serialized length" in output.out
    assert payload.decode() not in output.out + output.err
    assert "first 100 bytes" not in output.out


def test_slow_warning_does_not_flag_intentionally_low_rate_topics(
        monkeypatch, capsys):
    server = _server_module()
    monkeypatch.setattr(server, "Node", _ServerNode)
    handler = server.TopicHandler(
        "/nvidia_desktop/state/battery", "std_msgs/msg/FakeMsg",
        object(), _Executor(), {"depth": 1},
    )
    handler._last_receive_ts = server.time.monotonic() - 1.0

    handler.publish(b"battery")

    assert "SLOW" not in capsys.readouterr().out


def test_slow_publish_logs_first_event_then_samples_until_recovery(monkeypatch, capsys):
    server = _server_module()
    monkeypatch.setattr(server, "Node", _ServerNode)
    clock = types.SimpleNamespace(now=100.0, duration=0.125)
    monkeypatch.setattr(server.time, "monotonic", lambda: clock.now)
    handler = server.TopicHandler(
        "/nvidia_desktop/state/odom", "std_msgs/msg/FakeMsg",
        object(), _Executor())

    def publish(payload):
        handler.node.published.append(payload)
        clock.now += clock.duration

    handler.pub.publish = publish
    for at, expected_logs in ((100.0, 1), (100.5, 0), (104.9, 0), (105.0, 1)):
        clock.now = at
        handler.publish(b"slow")
        assert capsys.readouterr().out.count("SLOW") == expected_logs
    clock.now, clock.duration = 105.2, 0.0
    handler.publish(b"recovered")
    assert "SLOW" not in capsys.readouterr().out
    clock.now, clock.duration = 105.3, 0.125
    handler.publish(b"slow-again")
    assert capsys.readouterr().out.count("SLOW") == 1
    assert handler.node.published == [b"slow"] * 4 + [b"recovered", b"slow-again"]
    assert handler.msg_count == 6 and handler.max_publish_ms == 125.0


def test_depth_receive_gap_warnings_are_throttled_per_topic(monkeypatch, capsys):
    server = _server_module()
    monkeypatch.setattr(server, "Node", _ServerNode)
    clock = types.SimpleNamespace(now=100.0)
    monkeypatch.setattr(server.time, "monotonic", lambda: clock.now)
    handlers = [server.TopicHandler(
        f"/{host}/camera/head/depth/visual_depth", "std_msgs/msg/FakeMsg",
        object(), _Executor()) for host in ("one", "two")]
    for handler in handlers:
        handler._last_receive_ts = 99.0
        handler.publish(b"depth")
        assert capsys.readouterr().out.count("SLOW") == 1
    for at, expected_logs in ((101.0, 0), (104.5, 0), (105.0, 1)):
        clock.now = at
        for handler in handlers:
            handler.publish(b"depth")
            assert capsys.readouterr().out.count("SLOW") == expected_logs
    assert all(handler.msg_count == 4 for handler in handlers)


def test_exact_reader_reassembles_split_header_and_large_payload():
    server = _server_module()
    left, right = socket.socketpair()
    payload = bytes(range(256)) * 1200

    def write_in_fragments():
        framed = struct.pack("<I", len(payload)) + payload
        for offset in range(0, len(framed), 997):
            left.sendall(framed[offset:offset + 997])
        left.close()

    writer = threading.Thread(target=write_in_fragments, daemon=True)
    writer.start()
    header = server._recv_exact(right, 4)
    assert struct.unpack("<I", header)[0] == len(payload)
    assert server._recv_exact(right, len(payload)) == payload
    writer.join(timeout=5)
    right.close()


def test_fastdds_async_mode_is_selected_before_participant_creation(
        monkeypatch):
    server = _server_module()
    monkeypatch.setenv("RMW_FASTRTPS_USE_QOS_FROM_XML", "1")
    monkeypatch.setenv("RMW_FASTRTPS_PUBLICATION_MODE", "SYNCHRONOUS")

    server._configure_fastdds_publication()

    assert os.environ["RMW_FASTRTPS_PUBLICATION_MODE"] == "ASYNCHRONOUS"
    assert "RMW_FASTRTPS_USE_QOS_FROM_XML" not in os.environ


def test_the_server_can_serialize_what_it_forwards():
    """The import that was missing. `_forward` is the only place the bridge
    serializes rather than deserializes, so nothing else would have caught it."""
    server = _server_module()

    assert hasattr(server, "serialize_message"), (
        "socket_bridge must import serialize_message — the inbound direction "
        "serializes on the way out, and its absence fails only at runtime")


def test_the_server_frames_a_forwarded_message_the_way_the_client_reads_it():
    """One test across both halves of the protocol: if the two ever disagree on
    framing, every inbound message is garbage and nothing says why."""
    server = _server_module()
    left, right = socket.socketpair()

    handler = server.SubscriptionHandler.__new__(server.SubscriptionHandler)
    handler.topic = "/actucore/vla/cmd"
    handler.conn = left
    handler.msg_count = 0
    handler.failed = False
    handler._send_lock = threading.Lock()

    handler._forward(b"a command")

    header = right.recv(4)
    assert struct.unpack("<I", header)[0] == len(b"a command")
    assert right.recv(len(b"a command")) == b"a command"
    assert not handler.failed
    left.close(); right.close()


def test_a_dead_client_is_reported_as_such_and_our_own_bugs_are_not():
    """"client gone" about a NameError is a lie that costs an afternoon."""
    server = _server_module()
    left, right = socket.socketpair()
    right.close()

    handler = server.SubscriptionHandler.__new__(server.SubscriptionHandler)
    handler.topic = "/actucore/vla/cmd"
    handler.conn = left
    handler.msg_count = 0
    handler.failed = False
    handler._send_lock = threading.Lock()

    handler._forward(b"x")          # peer is gone: an OSError path
    assert handler.failed
    left.close()


# ── teardown ─────────────────────────────────────────────────────────────────

def test_destroy_stops_the_reader_and_closes_the_socket(bridge):
    """Without this a stop leaves the thread alive, still delivering into a
    callback whose plugin believes it was torn down."""
    state, thread = bridge
    subscription = _subscribe(lambda msg: None)
    thread.join(timeout=5)

    subscription.destroy()

    deadline = time.time() + 5
    while subscription._thread.is_alive() and time.time() < deadline:
        time.sleep(0.01)
    assert not subscription._thread.is_alive()
    assert subscription._socket is None


def test_the_subscription_is_registered_for_node_teardown():
    """`create_bridged_subscription` records it on the node so the patched
    destroy_node can find it; rclpy knows nothing about these objects."""
    node = types.SimpleNamespace()
    node.__dict__["_bridged_subscriptions"] = []
    subscription = bp.create_bridged_subscription(
        node, FakeMsg, "/actucore/vla/cmd", lambda m: None,
        QOS.QoSProfile(depth=1))

    assert node.__dict__["_bridged_subscriptions"] == [subscription]
    subscription.destroy()


def test_a_missing_bridge_is_survivable(sock_dir, monkeypatch):
    """The bridge may be starting, restarting or gone. A card that died because
    a helper process blinked would be worse than one that waits for it."""
    monkeypatch.setattr(bp.BridgedSubscription, "SOCKET_DIR", str(sock_dir))
    monkeypatch.setattr(bp.BridgedSubscription, "RETRY_S", 0.01)
    assert not os.path.exists(sock_dir / bp.BridgedSubscription.MAIN_SOCKET)

    subscription = _subscribe(lambda msg: None)
    time.sleep(0.1)

    assert subscription._thread.is_alive()      # retrying, not dead
    subscription.destroy()


def test_full_mount_socket_returns_backpressure_without_waiting_for_reader(bridge, monkeypatch):
    state, server = bridge
    # The socket really connects and sends its metadata before the peer stalls.
    publisher = bp.BridgedPublisher(types.SimpleNamespace(), FakeMsg,
        "/nvidia_desktop/camera/rgbd/body_mount", QOS.QoSProfile())
    server.join(2)
    sock = publisher._socket
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
    previous_timeout = sock.gettimeout()
    sock.setblocking(False)
    while True:
        try:
            sock.send(bytes(4096))
        except BlockingIOError:
            break
    sock.settimeout(previous_timeout)
    monkeypatch.setattr(bp, "serialize_message", lambda data: data)
    done, results = threading.Event(), []
    def send():
        results.append(publisher.publish(b"measured mount"))
        done.set()
    sender = threading.Thread(target=send)
    sender.start()
    try:
        assert done.wait(.2)
        assert results == [False]
        assert publisher._connected
    finally:
        state["conn"].close()
        sender.join(3)
        publisher.destroy()


def test_mount_handshake_has_timeout_until_metadata_is_sent(bridge, monkeypatch):
    state, server = bridge
    connect, sendall = socket.socket.connect, socket.socket.sendall
    timeouts = []

    def record_connect(sock, path):
        timeouts.append(sock.gettimeout())
        return connect(sock, path)

    def record_sendall(sock, data):
        timeouts.append(sock.gettimeout())
        return sendall(sock, data)

    monkeypatch.setattr(socket.socket, "connect", record_connect)
    monkeypatch.setattr(socket.socket, "sendall", record_sendall)
    topic = "/nvidia_desktop/camera/rgbd/body_mount"
    publisher = bp.BridgedPublisher(None, FakeMsg, topic, QOS.QoSProfile())
    try:
        server.join(2)
        assert state["metadata"]["topic"] == topic
        assert len(timeouts) >= 2 and all(0 < t <= 0.5 for t in timeouts)
        assert publisher._socket.gettimeout() == 0
    finally:
        publisher.destroy()


@pytest.mark.parametrize("reader_stalls", [False, True])
def test_mount_short_write_uses_one_deadline(bridge, monkeypatch, reader_stalls):
    import select

    state, server = bridge
    publisher = bp.BridgedPublisher(None, FakeMsg, "/camera/rgbd/body_mount", 1)
    server.join(2)
    peer = state["conn"]
    peer.settimeout(1)
    send, select_ready = socket.socket.send, select.select
    writes = []
    waits = []

    def short_send(sock, data, flags=0):
        if len(writes) == 1:
            writes.append(0)
            raise BlockingIOError
        count = send(sock, data[:2], flags)
        writes.append(count)
        return count

    def wait(read, write, error, timeout):
        assert write == [publisher._socket]
        assert 0 < timeout <= 0.5
        waits.append(timeout)
        if reader_stalls and len(waits) == 2:
            return select_ready([], [], [], timeout)
        return select_ready(read, write, error, timeout)

    monkeypatch.setattr(socket.socket, "send", short_send)
    monkeypatch.setattr(select, "select", wait)
    monkeypatch.setattr(bp, "serialize_message", lambda data: data)
    frame = struct.pack("<I", 5) + b"mount"
    try:
        assert publisher.publish(b"mount") is (not reader_stalls)
        assert publisher._connected is (not reader_stalls)
        assert len(waits) >= 2 and waits[-1] < waits[0]
        expected = frame[:2] if reader_stalls else frame
        assert peer.recv(len(expected), socket.MSG_WAITALL) == expected
        if reader_stalls:
            assert peer.recv(1) == b""
    finally:
        publisher.destroy()


@pytest.mark.parametrize("topic", ["/test/camera/head", "/test/camera/head/depth",
                                   "/test/camera/head/points_native", "/test/camera/head/points_native/metadata",
                                   "/test/camera/head/points", "/test/state/imu", "/test/camera/rgbd/imu"])
def test_stalled_sensor_write_finishes_or_disconnects(bridge, topic):
    state, server = bridge
    publisher = bp.BridgedPublisher(types.SimpleNamespace(), FakeMsg, topic, QOS.QoSProfile())
    server.join(2)
    publisher._socket.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
    result = []
    sender = threading.Thread(target=lambda: result.append(publisher.publish(bytes(1024 * 1024))))
    sender.start()
    try:
        sender.join(1.5)
        assert not sender.is_alive()
        assert result == [False]
        assert not publisher._connected  # A partial old frame cannot prefix the next frame.
    finally:
        state["conn"].close()
        sender.join(2)
        publisher.destroy()

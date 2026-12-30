"""Offline MCP, session and publication regression. No SDK, DDS or arm connection."""

from concurrent.futures import ThreadPoolExecutor
import errno
from io import BytesIO
import json
from queue import Empty, Queue
import sys
import threading
import time
from types import SimpleNamespace
import zlib

from PIL import Image
import pytest

from common.vendor_runtime import DriverBundle, make_handler
from dobot.cra.camera import ExtCameraPlugin
from dobot.cra.camera_codec import RawFrame
from dobot.cra.hikrobot_camera import CameraError, Device


RGB = RawFrame(bytes([230, 10, 20]) * 16, 4, 4, "rgb8")
DEPTH = RawFrame(b"\x34\x12" * 12, 4, 3, "16UC1", depth_scale_m=.001)


def wait(check, timeout=2):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if check():
            return
        time.sleep(.005)
    assert check()


class Stream:
    def __init__(self, serial, channels):
        self.serial = serial
        self.channels = channels
        self.input = Queue()
        self.closed = 0
        self.reads = 0

    def read(self, timeout_ms):
        self.reads += 1
        try:
            item = self.input.get(timeout=min(.025, timeout_ms / 1000))
        except Empty:
            return {}
        if isinstance(item, Exception):
            raise item
        return item

    def send(self, **images):
        # A new subscriber must not see a frame already being fetched at start.
        n = self.reads
        self.input.put({})
        wait(lambda: self.reads > n)
        self.input.put(images)

    def close(self):
        self.closed += 1


class FakeSDK:
    def __init__(self):
        self.devices = [Device("A-1"), Device("B 2")]
        self.streams = []
        self.opens = []
        self.channels = {"rgb", "depth"}
        self.open_error = None

    def enumerate(self):
        return self.devices

    def open(self, serial):
        self.opens.append(serial)
        if self.open_error:
            raise self.open_error
        stream = Stream(serial, self.channels)
        self.streams.append(stream)
        return stream


class Publisher:
    def __init__(self, topic, channel, frame_id):
        self.topic, self.channel, self.frame_id = topic, channel, frame_id
        self.data = []
        self.closed = False

    def publish(self, data):
        assert not self.closed
        self.data.append(data)

    def close(self):
        self.closed = True


@pytest.fixture
def rig():
    sdk, pubs = FakeSDK(), []

    def publisher(*args):
        pubs.append(Publisher(*args))
        return pubs[-1]

    plugin = ExtCameraPlugin({}, "arm_1", None, sdk=sdk, publisher_factory=publisher, retry_s=.06)
    bundle = DriverBundle([plugin])
    bundle.start_all()

    def call(action="info", key="cam-a", **kwargs):
        return bundle.dispatch("ext_camera", {"action": action, "instance_id": key, **kwargs})

    try:
        yield SimpleNamespace(sdk=sdk, pubs=pubs, plugin=plugin, call=call, bundle=bundle)
    finally:
        bundle.stop_all()
        wait(lambda: all(p.closed for p in pubs))
        assert all(s.closed == 1 for s in sdk.streams)


def test_card_fields_binding_replay_and_no_open_on_save(rig):
    r = rig
    wait(lambda: len(r.call()["available_devices"]) == 2)
    tool, = r.bundle.get_all_tools()
    assert tool["multiInstance"] and tool["inputSchema"]["properties"] == {}
    assert not tool["topic_in"] and len(tool["topic_out"]) == 1
    fields = tool["configSchema"]["properties"]
    assert list(fields) == ["device_path", "channel"]
    assert fields["channel"]["enum"] == ["rgb", "depth"]
    assert fields["channel"]["default"] == "rgb"
    assert fields["device_path"]["oneOf"][1]["const"] == "hikrobot://B%202"
    args = {"channel": "depth", "device_path": "hikrobot://B%202"}
    for _ in range(2):
        result = r.call("config", **args)
        assert result["state"] == "idle"
        assert result["topic_out"] == [{"topic": "/arm_1/ext_camera/cam_a/depth",
                                       "format": "image/depth-zlib"}]
    assert not r.sdk.opens and not r.pubs
    assert r.call("info", "")["topic_out"][0]["topic"] == ""
    r.call("start")
    wait(lambda: len(r.sdk.streams) == 1)
    assert r.sdk.opens == ["B 2"]
    assert r.call("config", **args)["channel"] == "depth"
    with pytest.raises(ValueError):
        r.call("config", channel="rgb")
    assert r.call("stop")["device_path"] == args["device_path"]
    assert r.call("config", channel="rgb")["topic_out"][0]["format"] == "image/jpeg"
    assert r.call("start")["serial_number"] == "B 2"


@pytest.mark.parametrize("key", ["", "23cam", "a/b", "相机", "x\n", "_"+128*"x", 1, None, False])
def test_id_validation(rig, key):
    with pytest.raises(ValueError):
        rig.call("config", key)


def test_reject_bad_channel_device_and_normalized_collisions(rig):
    for values in [{"channel": "infrared"}, {"channel": ["depth"]}, {"device_path": "/dev/video0"},
                   {"device_path": "hikrobot://unknown"}, {"device_path": False}]:
        with pytest.raises(ValueError):
            rig.call("config", **values)
    rig.call("config", "_"+127*"x")
    rig.call("config")
    rig.call("stop")
    with pytest.raises(ValueError):
        rig.call("start", "cam_a")
    assert not rig.sdk.opens
    assert rig.call("capture") is None


def test_concurrent_idempotent_start_and_fanout_once(rig, monkeypatch):
    from dobot.cra import camera_session
    original = camera_session.encode_frame
    encoded = []

    def counted(ch, raw):
        encoded.append(ch)
        return original(ch, raw)

    monkeypatch.setattr(camera_session, "encode_frame", counted)
    with ThreadPoolExecutor(max_workers=8) as pool:
        replies = list(pool.map(lambda n: rig.call("start", f"cam-{n % 2}"), range(20)))
    assert all(r["state"] == "running" and r["readiness"] == "starting" and not r["fresh"]
               for r in replies)
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams
    assert len(rig.pubs) == 2
    assert len({p.topic for p in rig.pubs}) == 2 and len({p.frame_id for p in rig.pubs}) == 1
    stream.send(rgb=RGB, depth=DEPTH)
    wait(lambda: all(p.data for p in rig.pubs))
    assert encoded == ["rgb"] and rig.pubs[0].data[0] is rig.pubs[1].data[0]
    assert Image.open(BytesIO(rig.pubs[0].data[0])).size == (4, 4)
    assert rig.call("start", "cam-0")["frames_published"] == 1
    assert rig.call("stop", "cam-0")["state"] == "idle"
    stream.send(rgb=RGB)
    wait(lambda: rig.call(key="cam-1")["frames_published"] == 2)
    assert stream.closed == 0
    assert rig.call("stop", "cam-1")["active_instances"] == []
    rig.call("stop", "cam-1")
    assert stream.closed == 1 and len(rig.sdk.opens) == 1


def test_dual_stream_encoded_independently_and_invalid_frame_isolated(rig):
    rig.call("start")
    rig.call("start", "B", channel="depth")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams
    stream.send(rgb=RGB, depth=RawFrame(b"", 1, 1, "16UC1"))
    wait(lambda: rig.call()["fresh"] and rig.call(key="B")["error_code"] == "FRAME_INVALID")
    assert not rig.pubs[1].data
    stream.send(rgb=RGB, depth=DEPTH)
    wait(lambda: rig.call(key="B")["fresh"])
    b = rig.call(key="B")
    assert b["unit"] == "mm" and b["width"] == 640 and b["height"] == 480
    assert b["source_size"] == [4, 3] and b["depth_aligned_to_rgb"] is None
    assert b["hardware_capture_timestamp_available"] is None
    assert zlib.decompress(rig.pubs[1].data[-1]) == b"\x34\x12" * (640 * 480)
    rig.call("stop")
    stream.send(depth=DEPTH)
    wait(lambda: rig.call(key="B")["frames_published"] == 2)
    assert len(rig.sdk.opens) == 1 and not stream.closed


def test_mode_conflict_keeps_existing_route_and_count(rig):
    rig.sdk.channels = {"rgb"}
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream = rig.sdk.streams[0]
    stream.send(rgb=RGB)
    wait(lambda: rig.call()["fresh"])
    b = rig.call("start", "B", channel="depth")
    assert (b["state"], b["error_code"]) == ("error", "MODE_CONFLICT")
    assert b["active_instances"] == ["cam-a"]
    stream.send(rgb=RGB)
    wait(lambda: rig.call()["frames_published"] == 2)
    assert stream.closed == 0 and len(rig.sdk.opens) == 1


def test_timeout_stale_and_recovery_without_stale_replay(rig):
    now = [10.]
    rig.plugin._clock = lambda: now[0]
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    assert rig.call()["state"] == "starting" and rig.call()["last_frame_age_s"] is None
    now[0] += 10
    assert rig.call()["error_code"] == "FIRST_FRAME_TIMEOUT"
    stream = rig.sdk.streams[0]
    stream.send(rgb=RGB)
    wait(lambda: rig.call()["fresh"])
    now[0] += 3
    assert rig.call()["error_code"] == "STREAM_STALLED"
    assert len(rig.pubs[0].data) == 1
    stream.send(rgb=RGB)
    wait(lambda: rig.call()["frames_published"] == 2)
    assert rig.call()["fresh"]
    rig.call("stop")
    assert not rig.call("start")["fresh"] and rig.call()["frames_published"] == 0


def test_disconnect_retries_only_bound_device_and_other_device_keeps_running(rig):
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    rig.call("start", "B", device_path="hikrobot://B%202")
    wait(lambda: len(rig.sdk.streams) == 2)
    first, second = rig.sdk.streams
    first.input.put(CameraError("DEVICE_OFFLINE", "unplug"))
    wait(lambda: first.closed)
    second.send(rgb=RGB)
    wait(lambda: rig.call(key="B")["fresh"])
    wait(lambda: len(rig.sdk.streams) == 3)
    rig.sdk.streams[-1].send(rgb=RGB)
    wait(lambda: rig.call()["fresh"])
    assert rig.sdk.opens == ["A-1", "B 2", "A-1"] and second.closed == 0


def test_last_stop_cancels_reconnect_for_all_subscribers(rig):
    rig.plugin._retry_s = .2
    rig.call("start")
    rig.call("start", "B", channel="depth")
    wait(lambda: len(rig.sdk.streams) == 1)
    rig.sdk.streams[0].input.put(OSError(errno.ENODEV, "disconnected"))
    wait(lambda: rig.call()["error_code"] == "DEVICE_OFFLINE")
    rig.call("stop")
    assert rig.call(key="B")["error_code"] == "DEVICE_OFFLINE"
    rig.call("stop", "B")
    time.sleep(.24)
    assert rig.sdk.opens == ["A-1"]


@pytest.mark.parametrize("failure, code", [(OSError(errno.EBUSY, "busy"), "DEVICE_BUSY"),
                                           (PermissionError(), "ACCESS_DENIED")])
def test_open_errors_are_diagnostic_and_do_not_spin(rig, failure, code):
    rig.sdk.open_error = failure
    rig.call("start")
    wait(lambda: rig.call()["error_code"] == code)
    time.sleep(.1)
    assert len(rig.sdk.opens) == 1
    rig.call("stop")
    rig.sdk.open_error = None
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    rig.sdk.streams[0].send(rgb=RGB)
    wait(lambda: rig.call()["fresh"])


def test_no_sdk_no_device_and_enum_failure_do_not_break_listing(rig):
    for error, code in [(CameraError("SDK_MISSING", "missing"), "SDK_MISSING"),
                        (RuntimeError(), "ENUM_FAILED"), (None, "NO_DEVICE")]:
        def scan():
            if error:
                raise error
            return []
        rig.sdk.enumerate = scan
        rig.plugin._catalog._expires = 0
        assert rig.bundle.get_all_tools()[0]["name"] == "ext_camera"
        result = rig.call("start")
        assert result["state"] == "error" and result["error_code"] == code
        assert not rig.sdk.opens


def test_offline_selection_preserved_when_only_another_device_is_present(rig):
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    rig.call("stop")
    rig.sdk.devices = rig.sdk.devices[1:]
    rig.plugin._catalog._expires = 0
    assert rig.call("config", channel="depth")["device_path"] == "hikrobot://A-1"
    wait(lambda: len(rig.call()["available_devices"]) == 1)
    fields = rig.plugin.get_tools()[0]["configSchema"]["properties"]
    saved = next(d for d in fields["device_path"]["oneOf"] if d["const"] == "hikrobot://A-1")
    assert "离线" in saved["title"]
    assert rig.call("start")["error_code"] == "DEVICE_OFFLINE"
    assert rig.sdk.opens == ["A-1"]
    rig.call("config", device_path="hikrobot://B%202")
    assert rig.call("start")["serial_number"] == "B 2"


def test_slow_publisher_does_not_block_peer_or_accumulate_frames(rig):
    rig.call("start")
    rig.call("start", "B")
    wait(lambda: len(rig.sdk.streams) == 1)
    gate, entered = threading.Event(), threading.Event()
    first = rig.pubs[0]
    original = first.publish

    def slow(data):
        entered.set()
        gate.wait(2)
        original(data)

    first.publish = slow
    stream = rig.sdk.streams[0]
    try:
        for n in range(1, 5):
            stream.send(rgb=RGB)
            wait(lambda: rig.call(key="B")["frames_published"] == n)
            assert entered.is_set() or entered.wait(.2)
        assert not first.data
    finally:
        gate.set()
    wait(lambda: len(first.data) == 2)
    assert rig.call(key="B")["frames_published"] == 4


def test_blocked_encoder_keeps_latest_per_channel_while_camera_reads(rig, monkeypatch):
    from dobot.cra import camera_session
    entered, release = threading.Event(), threading.Event()
    encoded = []
    original = camera_session.encode_frame

    def slow(channel, frame):
        encoded.append((channel, frame.data[0]))
        if len(encoded) == 1:
            entered.set()
            release.wait(3)
        return original(channel, frame)

    monkeypatch.setattr(camera_session, "encode_frame", slow)
    rig.call("start")
    rig.call("start", "B", channel="depth")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams
    try:
        stream.send(rgb=RGB)
        assert entered.wait(1)
        stream.input.put({"rgb": RawFrame(bytes([2] * 48), 4, 4, "rgb8")})
        stream.input.put({"depth": DEPTH})
        stream.input.put({"rgb": RawFrame(bytes([3] * 48), 4, 4, "rgb8")})
        stream.input.put({})  # When read, the previous frames have been enqueued.
        wait(stream.input.empty)
        assert encoded == [("rgb", 230)]
    finally:
        release.set()
    wait(lambda: rig.call(key="B")["fresh"] and rig.call()["fresh"])
    assert sorted(encoded) == [("depth", 52), ("rgb", 3), ("rgb", 230)]


@pytest.mark.parametrize("late_error", [False, True])
def test_late_encoder_result_does_not_cross_reconnect(rig, monkeypatch, late_error):
    from dobot.cra import camera_session
    entered, release, next_frame, finish = (threading.Event() for _ in range(4))
    original = camera_session.encode_frame

    def delayed(channel, frame):
        if not entered.is_set():
            entered.set()
            release.wait(3)
            if late_error:
                raise ValueError("from old connection")
        else:
            next_frame.set()
            finish.wait(3)
        return original(channel, frame)

    rig.plugin._clock = lambda: 1.0  # Ordering must not depend on timestamp precision.
    monkeypatch.setattr(camera_session, "encode_frame", delayed)
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    old = rig.sdk.streams[0]
    try:
        old.send(rgb=RGB)
        assert entered.wait(1)
        old.input.put({"rgb": RGB})
        old.input.put(CameraError("DEVICE_OFFLINE", "unplug"))
        wait(lambda: len(rig.sdk.streams) == 2 and rig.sdk.streams[1].reads)
        rig.sdk.streams[1].send(rgb=RGB)
        release.set()
        assert next_frame.wait(1)
        assert rig.call()["state"] == "starting"
        assert not rig.pubs[0].data
    finally:
        release.set()
        finish.set()
    wait(lambda: rig.call()["fresh"])
    assert len(rig.pubs[0].data) == 1


def test_encoder_shutdown_participates_in_stop_timeout(rig, monkeypatch):
    from dobot.cra import camera_session
    entered, release = threading.Event(), threading.Event()
    original = camera_session.encode_frame

    def blocked(channel, frame):
        entered.set()
        release.wait(3)
        return original(channel, frame)

    monkeypatch.setattr(camera_session, "encode_frame", blocked)
    rig.plugin._stop_s = .05
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream = rig.sdk.streams[0]
    try:
        stream.send(rgb=RGB)
        assert entered.wait(1)
        assert rig.call("stop")["error_code"] == "STOP_TIMEOUT"
        wait(lambda: stream.closed == 1)
        assert rig.call("start", "B")["error_code"] == "STOPPING"
    finally:
        release.set()
    wait(lambda: rig.call()["state"] == "idle")
    assert not rig.pubs[0].data


def test_publish_error_from_old_connection_does_not_cancel_new_frame(rig):
    entered, release = threading.Event(), threading.Event()
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    pub, = rig.pubs
    publish = pub.publish

    def late_failure(data):
        entered.set()
        release.wait(3)
        raise RuntimeError("old publisher")

    pub.publish = late_failure
    try:
        rig.sdk.streams[0].send(rgb=RGB)
        assert entered.wait(1)
        rig.sdk.streams[0].input.put(CameraError("DEVICE_OFFLINE", "unplug"))
        wait(lambda: len(rig.sdk.streams) == 2 and rig.sdk.streams[1].reads)
        pub.publish = publish
        rig.sdk.streams[1].send(rgb=RGB)
        wait(lambda: rig.plugin._routes["cam-a"]._pending is not None)
    finally:
        release.set()
    wait(lambda: rig.call()["fresh"])
    assert len(pub.data) == 1


def test_slow_enumeration_never_blocks_list_info_or_stop(rig):
    entered, release = threading.Event(), threading.Event()

    def slow():
        entered.set()
        release.wait(3)
        return rig.sdk.devices

    rig.sdk.enumerate = slow
    rig.plugin._catalog._expires = 0
    with ThreadPoolExecutor() as pool:
        request = pool.submit(rig.call, "start")
        try:
            assert entered.wait(.5)
            assert rig.bundle.get_all_tools()[0]["name"] == "ext_camera"
            assert rig.call()["active_instances"] == []
            rig.call("stop", "")
        finally:
            release.set()
        with pytest.raises(ValueError):
            request.result()
    assert not rig.sdk.opens and not rig.pubs


@pytest.mark.parametrize("keys", [("cam-a", "cam_a"), ("cam-a", "cam-a")])
def test_concurrent_config_replay_and_normalization(monkeypatch, rig, keys):
    catalog = rig.plugin._catalog
    snapshot = catalog.snapshot
    barrier = threading.Barrier(2)

    def together(**kwargs):
        if kwargs.get("wait"):
            barrier.wait(timeout=2)
        return snapshot(**kwargs)

    monkeypatch.setattr(catalog, "snapshot", together)
    with ThreadPoolExecutor() as pool:
        calls = [pool.submit(rig.call, "config", key, device_path="hikrobot://A-1") for key in keys]
    assert sum(isinstance(f.exception(), ValueError) for f in calls) == int(keys[0] != keys[1])
    assert len(rig.plugin._configs) == 1


def test_timeout_during_close_prevents_reopen_and_reconfiguration(rig):
    rig.plugin._stop_s = .05
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams
    close, release = stream.close, threading.Event()

    def blocked_close():
        release.wait(2)
        close()

    stream.close = blocked_close
    try:
        assert rig.call("stop")["error_code"] == "STOP_TIMEOUT"
        with pytest.raises(ValueError):
            rig.call("config", channel="depth")
        assert rig.call("start", "B")["error_code"] == "STOPPING"
        assert len(rig.sdk.opens) == 1
    finally:
        release.set()
    wait(lambda: rig.call()["state"] == "idle")
    rig.call("config", channel="depth")
    assert rig.call("start")["channel"] == "depth"
    wait(lambda: len(rig.sdk.streams) == 2)


def test_late_open_is_closed_and_cannot_publish_after_stop(rig):
    enter, release = threading.Event(), threading.Event()
    original = rig.sdk.open

    def delay(sn):
        enter.set()
        release.wait(2)
        return original(sn)

    rig.sdk.open = delay
    rig.plugin._stop_s = .05
    rig.call("start")
    assert enter.wait(1)
    try:
        assert rig.call("stop")["state"] == "error"
    finally:
        release.set()
    wait(lambda: rig.call()["state"] == "idle")
    assert rig.sdk.streams[0].closed == 1 and rig.sdk.streams[0].reads == 0
    assert not rig.pubs[0].data


def test_reconnect_begins_new_first_frame_window(rig):
    now = [5.]
    rig.plugin._clock = lambda: now[0]
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    rig.sdk.streams[0].send(rgb=RGB)
    wait(lambda: rig.call()["fresh"])
    rig.sdk.streams[0].input.put(CameraError("DEVICE_OFFLINE", "unplug"))
    wait(lambda: len(rig.sdk.streams) == 2 and rig.sdk.streams[1].reads)
    status = rig.call()
    assert status["state"] == "starting" and status["frames_published"] == 0
    assert status["last_frame_age_s"] is None
    now[0] += 10
    assert rig.call()["error_code"] == "FIRST_FRAME_TIMEOUT"


def test_late_publisher_completion_does_not_claim_freshness(rig):
    now = [1.]
    rig.plugin._clock = lambda: now[0]
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    rig.pubs[0].publish = lambda data: now.__setitem__(0, 5.)
    rig.sdk.streams[0].send(rgb=RGB)
    wait(lambda: rig.call()["error_code"] == "STREAM_STALLED")
    assert not rig.call()["fresh"] and rig.call()["frames_published"] == 0


def test_real_rpc_to_compressed_image_with_fake_dds(monkeypatch):
    from http.server import ThreadingHTTPServer
    from urllib.request import Request, urlopen

    sdk = FakeSDK()
    published, destroyed = {}, []
    qos, context = object(), object()

    class Node:
        def __init__(self, name, **kwargs):
            self.name = name
            assert kwargs == {"context": context}

        def create_publisher(self, msg_type, topic, policy):
            assert msg_type is image and policy is qos
            published[topic] = []
            return SimpleNamespace(publish=published[topic].append)

        def get_clock(self):
            return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: "ros-clock"))

        def destroy_node(self):
            destroyed.append(self.name)

    def image():
        return SimpleNamespace(header=SimpleNamespace())

    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(Node=Node))
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(qos_profile_sensor_data=qos))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(CompressedImage=image))
    plugin = ExtCameraPlugin({}, "dobot_cra", SimpleNamespace(ctx_core=context), sdk=sdk)
    bundle = DriverBundle([plugin])
    bundle.start_all()
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(lambda: bundle, "cra", "dobot-cra-driver"))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()

    def invoke(key, action, **fields):
        body = {"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {
            "name": "ext_camera", "arguments": {"instance_id": key, "action": action, **fields}}}
        request = Request(f"http://127.0.0.1:{server.server_port}/mcp", data=json.dumps(body).encode(),
                          headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=2) as response:
            reply = json.load(response)
        return reply["error"] if "error" in reply else json.loads(reply["result"]["content"][0]["text"])

    try:
        assert invoke("a", "config", channel="infrared")["code"] == -32602
        for key, ch in [("a", "rgb"), ("b", "depth")]:
            assert invoke(key, "config", device_path="hikrobot://A-1", channel=ch)["state"] == "idle"
            assert invoke(key, "start")["state"] == "running"
        wait(lambda: len(sdk.streams) == 1)
        sdk.streams[0].send(rgb=RGB, depth=DEPTH)
        wait(lambda: all(published.values()))
        for key, ch, fmt in [("a", "rgb", "jpeg"), ("b", "depth", "16UC1; compressedDepth zlib")]:
            status = invoke(key, "info")
            msg, = published[f"/dobot_cra/ext_camera/{key}/{ch}"]
            assert msg.format == fmt and msg.header.stamp == "ros-clock"
            assert msg.data.typecode == "B"
            if ch == "rgb":
                assert Image.open(BytesIO(msg.data)).size == (4, 4)
            else:
                assert zlib.decompress(msg.data) == b"\x34\x12" * (640 * 480)
            assert msg.header.frame_id == status["frame_id"] == f"dobot_cra_hex_412d31_{ch}_optical"
            assert status["fresh"] and status["frames_published"] == 1
            assert invoke(key, "stop")["state"] == "idle"
        assert len(destroyed) == 2 and sdk.streams[0].closed == 1
    finally:
        server.shutdown()
        thread.join(2)
        server.server_close()
        bundle.stop_all()


def test_exclusive_device_can_still_be_shared_when_not_listed(rig):
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams
    stream.send(rgb=RGB)
    wait(lambda: rig.call()["fresh"])
    rig.sdk.devices = []
    rig.plugin._catalog._expires = 0
    rig.call("config", "other", device_path="hikrobot://A-1", channel="depth")
    assert rig.call("start", "other")["state"] == "running"
    stream.send(depth=DEPTH)
    wait(lambda: rig.call(key="other")["fresh"])
    assert rig.sdk.opens == ["A-1"] and stream.closed == 0


def test_stuck_discovery_is_single_flight_with_a_bounded_start(rig):
    started, release = threading.Event(), threading.Event()
    calls = []

    def scan():
        calls.append(1)
        started.set()
        release.wait(5)
        return rig.sdk.devices

    rig.sdk.enumerate = scan
    rig.plugin._catalog._expires = 0
    try:
        rig.plugin.get_tools()
        assert started.wait(1)
        for _ in range(5):
            rig.plugin.get_tools()
        assert rig.call("start")["error_code"] == "ENUM_TIMEOUT"
        assert calls == [1] and not rig.sdk.opens
    finally:
        release.set()


def test_disconnect_retry_does_not_publish_late_frame_on_a_replaced_subscription(rig, monkeypatch):
    from dobot.cra import camera_session
    entered, release = threading.Event(), threading.Event()
    original = camera_session.encode_frame

    def delay(ch, frame):
        entered.set()
        release.wait(2)
        return original(ch, frame)

    rig.call("start")
    rig.call("start", "B", channel="depth")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream = rig.sdk.streams[0]
    monkeypatch.setattr(camera_session, "encode_frame", delay)
    stream.send(rgb=RGB)
    try:
        assert entered.wait(1)
        rig.call("stop")
        rig.call("start")
    finally:
        release.set()
    stream.send(depth=DEPTH)
    wait(lambda: rig.call(key="B")["fresh"])
    assert not rig.pubs[0].data and not rig.pubs[-1].data
    stream.send(rgb=RGB)
    wait(lambda: rig.call()["fresh"])
    assert len(rig.pubs[-1].data) == 1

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

from common import camera_info
from common.camera_contract import stream_semantics
from common.vendor_runtime import DriverBundle, make_handler
from dobot.cra.camera import ExtCameraPlugin
from dobot.cra.camera_codec import RawFrame
from dobot.cra.hikrobot_camera import CameraError, Device


RGB = RawFrame(b"\xe6" * 16 + b"\x0a" * 16 + b"\x14" * 16, 4, 4, "rgb8_planar")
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
        self.scans = 0
        self.streams = []
        self.opens = []
        self.channels = {"rgb", "depth"}
        self.open_error = None

    def enumerate(self):
        self.scans += 1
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


def test_direct_dispatch_returns_plain_json_without_mcp_wrapping(rig):
    def invoke(action, **fields):
        result = rig.bundle.dispatch("ext_camera", {"action": action, "instance_id": "direct", **fields})
        assert isinstance(result, dict) and result["instance_id"] == "direct"
        assert "content" not in result and "jsonrpc" not in result
        assert json.loads(json.dumps(result, allow_nan=False)) == result
        return result

    assert invoke("config", channel="depth")["state"] == "idle"
    assert invoke("start")["state"] == "running"
    wait(lambda: len(rig.sdk.streams) == 1)
    rig.sdk.streams[0].send(depth=DEPTH)
    wait(lambda: invoke("info")["fresh"])
    assert_camera_contract(invoke("info"), "depth", (640, 480))
    assert invoke("stop")["state"] == "idle"


@pytest.mark.parametrize("config,expected", [
    ({}, {}),
    ({"ext_camera": None}, {}),  # YAML section with no body.
    ({"ext_camera": {}}, {}),
    ({"ext_camera": {"depth_scale_m": .001, "depth_invalid_values": [0]}},
     {"depth_scale_m": .001, "depth_invalid_values": [0]}),
])
def test_camera_settings_accept_empty_yaml_and_keep_explicit_profile(config, expected):
    plugin = ExtCameraPlugin(config, "arm", None)
    assert plugin._sdk.settings == expected


def test_usb_protocol_tracks_latest_enumeration_for_the_bound_serial(rig):
    def refresh(*devices):
        rig.sdk.devices = list(devices)
        rig.plugin._catalog._expires = 0
        rig.plugin.get_tools()
        rig.plugin._catalog.wait(1)
        return rig.call()

    a, b = Device("A-1", usb_type="2.0"), Device("B 2", usb_type="3.0")
    unbound = refresh(a, b)
    assert unbound["usb_type"] is None
    assert [d["usb_type"] for d in unbound["available_devices"]] == ["2.0", "3.0"]
    assert rig.call("config", device_path=a.path)["usb_type"] == "2.0"
    assert refresh(b)["usb_type"] is None
    assert refresh(b, Device("A-1", usb_type="3.0"))["usb_type"] == "3.0"
    assert rig.call("start")["usb_type"] == "3.0"
    wait(lambda: rig.sdk.opens == ["A-1"])
    assert rig.call("stop")["usb_type"] == "3.0"
    assert refresh(Device("A-1"))["usb_type"] == "unknown"


def test_card_fields_binding_replay_and_no_open_on_save(rig):
    r = rig
    wait(lambda: len(r.call()["available_devices"]) == 2)
    tool, = r.bundle.get_all_tools()
    assert tool["multiInstance"] and tool["inputSchema"]["properties"] == {}
    assert not tool["topic_in"] and len(tool["topic_out"]) == 1
    fields = tool["configSchema"]["properties"]
    assert list(fields) == ["device_path", "channel"]
    assert fields["channel"]["title"] == "channel"  # Match the RM75 gear dialog.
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


def assert_camera_contract(status, channel, size):
    output, = status["topic_out"]
    raw, = status["camera_info"]
    info = camera_info.parse(raw)
    assert info.topic == output["topic"]
    assert info.format == output["format"] == {"rgb": "image/jpeg", "depth": "image/depth-zlib"}[channel]
    assert info.id == f"hikrobot/MV-DB02SNU/{channel}"
    assert (info.width, info.height) == size
    assert info.pipeline and info.source == "unknown" and not info.known
    assert info.K is info.D is info.half_fov_rad is info.half_fov_v_rad is None
    assert "content_xywh" not in raw["vendor"]
    assert "preview_mapping" not in status
    expected = stream_semantics("arm_1", status["serial_number"], channel)
    assert {k: status[k] for k in expected} == expected
    if channel == "rgb":
        assert {"depth_unit", "invalid_depth_value", "depth_aligned_to_rgb"}.isdisjoint(status)


def assert_depth_payload(payload, rect, pixel):
    # Check the published little-endian buffer, including every zero border.
    left, top, width, height = rect
    row = bytes(2 * left) + pixel * width + bytes(2 * (640 - left - width))
    expected = bytes(1280 * top) + row * height + bytes(1280 * (480 - top - height))
    assert zlib.decompress(payload) == expected


@pytest.mark.parametrize("channel,source_size,rect", [
    ("rgb", (4, 4), None),
    ("depth", (4, 3), [0, 0, 640, 480]),
    ("depth", (1536, 1280), [32, 0, 576, 480]),
    ("depth", (16, 9), [0, 60, 640, 360]),
], ids=["rgb", "depth-full", "depth-jetson", "depth-wide"])
def test_camera_info_follows_output_before_first_frame_and_after_stop(rig, channel, source_size, rect):
    idle_size = (640, 480) if channel == "depth" else (None, None)
    size = (640, 480) if channel == "depth" else source_size
    configured = rig.call("config", channel=channel)
    assert configured["frame_id"] is None
    assert_camera_contract(configured, channel, idle_size)
    assert_camera_contract(rig.call(), channel, idle_size)
    assert not rig.sdk.opens
    assert_camera_contract(rig.call("start"), channel, idle_size)
    wait(lambda: len(rig.sdk.streams) == 1)
    w, h = source_size
    frame = RGB if channel == "rgb" else RawFrame(b"\x34\x12" * (w * h), w, h, "16UC1", depth_scale_m=.001)
    rig.sdk.streams[0].send(**{channel: frame})
    wait(lambda: rig.call()["fresh"])
    status = rig.call()
    assert status["fps"] is None  # One frame already establishes the output geometry.
    assert status["topic_out"][0]["topic"] == f"/arm_1/ext_camera/cam_a/{channel}"
    assert_camera_contract(status, channel, size)
    assert status["source_size"] == list(source_size)
    if rect:
        assert_depth_payload(rig.pubs[0].data[-1], rect, b"\x34\x12")
    assert_camera_contract(rig.call("stop"), channel, idle_size)


def test_camera_declarations_are_per_topic_and_model_not_per_serial(rig):
    assert rig.call("info", "")["camera_info"] == []
    first = rig.call("config", "one", device_path="hikrobot://A-1", channel="depth")
    second = rig.call("config", "two", device_path="hikrobot://B%202", channel="depth")
    assert first["frame_id"] != second["frame_id"]
    declarations = first["camera_info"] + second["camera_info"]
    assert declarations[0]["id"] == declarations[1]["id"] == "hikrobot/MV-DB02SNU/depth"
    assert declarations[0]["topic"] != declarations[1]["topic"]
    for view in (first, second):
        topic = view["topic_out"][0]["topic"]
        assert camera_info.for_topic(declarations, topic).raw == view["camera_info"][0]
    changed = rig.call("config", "one", channel="rgb")
    assert_camera_contract(changed, "rgb", (None, None))
    assert camera_info.for_topic(changed["camera_info"], declarations[0]["topic"]) is None
    assert rig.call("stop", "")["camera_info"] == []


def test_depth_output_size_stays_fixed_across_open_error_and_reconnect(rig):
    rig.sdk.open_error = PermissionError()
    rig.call("start", channel="depth")
    wait(lambda: rig.call()["error_code"] == "ACCESS_DENIED")
    assert_camera_contract(rig.call(), "depth", (640, 480))
    rig.call("stop")
    rig.sdk.open_error = None
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    rig.sdk.streams[0].send(depth=DEPTH)
    wait(lambda: rig.call()["fresh"])
    assert_camera_contract(rig.call(), "depth", (640, 480))
    publisher = rig.pubs[-1]
    assert_depth_payload(publisher.data[-1], (0, 0, 640, 480), b"\x34\x12")
    rig.sdk.streams[0].input.put(CameraError("DEVICE_OFFLINE", "unplug"))
    wait(lambda: len(rig.sdk.streams) == 2 and rig.call()["state"] == "starting")
    assert_camera_contract(rig.call(), "depth", (640, 480))
    rig.sdk.streams[1].send(depth=RawFrame(b"\x01\x00" * 30, 6, 5, "16UC1", depth_scale_m=.001))
    wait(lambda: rig.call()["fresh"])
    assert_camera_contract(rig.call(), "depth", (640, 480))
    assert_depth_payload(publisher.data[-1], (32, 0, 576, 480), b"\x01\x00")


@pytest.mark.parametrize("key", ["", "23cam", "a/b", "相机", "x\n", "_"+128*"x", 1, None, False])
def test_id_validation(rig, key):
    with pytest.raises(ValueError):
        rig.call("config", key)


def test_stop_unknown_ids_is_idle_and_does_not_create_instance_state(rig):
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    plugin = rig.plugin
    registries = (plugin._generation, plugin._configs, plugin._errors,
                  plugin._retiring, plugin._routes, plugin._sessions)
    before = [dict(registry) for registry in registries]
    for i in range(100):
        reply = rig.call("stop", f"removed-{i}")
        assert reply["state"] == "idle" and reply["error_code"] is None
        assert reply["active_instances"] == ["cam-a"]
    assert before == list(registries)
    assert not rig.sdk.streams[0].closed
    rig.sdk.streams[0].send(rgb=RGB)
    wait(lambda: rig.call()["fresh"])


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
    assert b["source_size"] == [4, 3] and b["depth_aligned_to_rgb"] is False
    assert b["hardware_capture_timestamp_available"] is False
    assert b["depth_unit"] == "mm" and b["invalid_depth_value"] == 0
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


@pytest.mark.parametrize("failure", ["open", "read"])
def test_reconnect_backoff_grows_without_a_valid_frame(monkeypatch, failure):
    from dobot.cra.camera_session import CameraSession

    sdk = FakeSDK()
    if failure == "open":
        sdk.open_error = CameraError("DEVICE_OFFLINE", "unplugged")
    else:
        original_open = sdk.open

        def open_then_fail(serial):
            stream = original_open(serial)
            stream.input.put(CameraError("READ_FAILED", "no frames"))
            return stream

        sdk.open = open_then_fail

    session = CameraSession(sdk, "A-1", time.monotonic, retry_s=2)
    delays = []

    def record_wait(seconds):
        delays.append(seconds)
        return len(delays) == 4

    monkeypatch.setattr(session._stop, "wait", record_wait)
    session._grab()
    assert delays == [2, 4, 8, 8]
    assert sdk.opens == ["A-1"] * 4
    assert all(stream.closed == 1 for stream in sdk.streams)


def test_open_logs_only_code_changes_and_confirmed_cleanup_failure(caplog):
    from dobot.cra.camera_session import CameraSession

    errors = iter([
        CameraError("DEVICE_OFFLINE", "hikrobot://A-1"),
        CameraError("DEVICE_OFFLINE", "another message"),
        CameraError("START_FAILED", "private connection details",
                    close_error=CameraError("CLOSE_FAILED", "private cleanup details")),
    ])

    def fail_open(serial):
        raise next(errors)

    session = CameraSession(SimpleNamespace(open=fail_open), "A-1", time.monotonic, retry_s=0)
    session._grab()
    assert caplog.messages == [
        "[ext_camera] open failed: DEVICE_OFFLINE",
        "[ext_camera] open failed: START_FAILED",
        "[ext_camera] close failed: CLOSE_FAILED",
    ]


def test_only_valid_frame_from_current_connection_resets_backoff(rig, monkeypatch, caplog):
    from dobot.cra import camera_session

    caplog.set_level("DEBUG", logger=camera_session.__name__)
    rig.plugin._retry_s = 2
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stop = rig.plugin._sessions["A-1"]._stop
    original_wait, original_encode = stop.wait, camera_session.encode_frame
    entered, release = threading.Event(), threading.Event()
    delays = []

    def skip_backoff(seconds):
        if seconds < 2:  # Preserve the idle read loop's short wait.
            return original_wait(seconds)
        delays.append(seconds)
        return False

    def delayed(channel, frame):
        entered.set()
        release.wait(2)
        return original_encode(channel, frame)

    monkeypatch.setattr(stop, "wait", skip_backoff)
    monkeypatch.setattr(camera_session, "encode_frame", delayed)

    def disconnect():
        count = len(rig.sdk.streams)
        rig.sdk.streams[-1].input.put(CameraError("DEVICE_OFFLINE", "unplugged"))
        wait(lambda: len(rig.sdk.streams) == count + 1)

    try:
        rig.sdk.streams[0].input.put({"rgb": RGB})
        assert entered.wait(1)
        disconnect()
        # The old encode completes after reconnect, ahead of the new bad frame.
        rig.sdk.streams[1].input.put({"rgb": RawFrame(b"", 4, 4, "rgb8_planar")})
    finally:
        release.set()
    wait(lambda: rig.call()["error_code"] == "FRAME_INVALID")
    assert not rig.pubs[0].data
    disconnect()
    rig.sdk.streams[2].input.put({"rgb": RGB})
    wait(lambda: rig.call()["fresh"])
    disconnect()
    disconnect()
    assert delays == [2, 4, 2, 4]
    assert caplog.messages == ["[ext_camera] read failed: DEVICE_OFFLINE"] * 2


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
        stream.input.put({"rgb": RawFrame(bytes([2] * 48), 4, 4, "rgb8_planar")})
        stream.input.put({"depth": DEPTH})
        stream.input.put({"rgb": RawFrame(bytes([3] * 48), 4, 4, "rgb8_planar")})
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
        pending = rig.call("stop")
        assert pending["error_code"] == "STOP_TIMEOUT" and pending["state"] == "stopping"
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


def test_tools_list_during_scan_keeps_cached_choices_until_scan_completes(rig):
    saved, other = rig.sdk.devices
    rig.call("config", device_path=saved.path)
    entered, release = threading.Event(), threading.Event()
    scans = []

    def scan():
        scans.append(1)
        entered.set()
        release.wait(5)
        return [other]

    def choices():
        tool, = rig.plugin.get_tools()
        options = tool["configSchema"]["properties"]["device_path"]["oneOf"]
        return {item["const"]: item["title"] for item in options}

    cached = choices()
    rig.sdk.enumerate = scan
    rig.plugin._catalog._expires = 0
    with ThreadPoolExecutor(max_workers=2) as pool:
        try:
            first = pool.submit(choices)
            assert entered.wait(1)
            second = pool.submit(choices)
            assert second.result(timeout=1) == first.result(timeout=1) == cached
            assert rig.call()["discovery_error"] == "DISCOVERING"
        finally:
            release.set()
    wait(lambda: rig.call()["available_devices"] == [other.describe()])
    updated = choices()
    assert updated[other.path] == cached[other.path]
    assert "离线" in updated[saved.path] and "离线" not in cached[saved.path]
    assert scans == [1] and not rig.sdk.opens


def test_start_rechecks_scan_started_by_tools_list_after_wait(rig, monkeypatch):
    catalog = rig.plugin._catalog
    waited, resume = threading.Event(), threading.Event()
    scanning, finish = threading.Event(), threading.Event()
    original_wait = catalog.wait

    def pause_after_wait(timeout):
        original_wait(timeout)
        waited.set()
        resume.wait(5)

    def scan():
        scanning.set()
        finish.wait(5)
        return rig.sdk.devices

    catalog._expires = float("inf")
    monkeypatch.setattr(catalog, "wait", pause_after_wait)
    with ThreadPoolExecutor() as pool:
        request = pool.submit(rig.call, "start")
        try:
            assert waited.wait(1)
            rig.sdk.enumerate = scan
            catalog._expires = 0
            rig.plugin.get_tools()
            assert scanning.wait(1)
            resume.set()
            assert request.result(timeout=1)["error_code"] == "ENUM_TIMEOUT"
            assert not rig.sdk.opens and not rig.pubs
        finally:
            resume.set()
            finish.set()
            original_wait(1)
    assert rig.call("start")["error_code"] is None
    wait(lambda: rig.sdk.opens == ["A-1"])


@pytest.mark.parametrize("poll", ["tools/list", "info"])
def test_expired_catalog_is_not_refreshed_by_polling_until_last_stop(rig, poll):
    rig.call("start")
    rig.call("start", "peer", channel="depth")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams
    stream.send(rgb=RGB, depth=DEPTH)
    wait(lambda: rig.call()["fresh"] and rig.call(key="peer")["fresh"])
    scans = rig.sdk.scans
    rig.sdk.devices = rig.sdk.devices[1:]
    catalog = rig.plugin._catalog
    catalog._expires = 0
    for key in ("cam-a", "peer"):
        for _ in range(3):
            if poll == "tools/list":
                assert rig.bundle.get_all_tools()[0]["name"] == "ext_camera"
            else:
                # DriverBundle.dispatch also reads get_tools() before each info call.
                assert rig.call(key=key)["fresh"]
        catalog.wait(1)  # Drain any scan accidentally queued by polling.
        assert rig.sdk.scans == scans and stream.closed == 0
        rig.call("stop", key)
    assert stream.closed == 1
    rig.bundle.get_all_tools()
    wait(lambda: rig.call()["available_devices"] == [rig.sdk.devices[0].describe()])
    assert rig.sdk.scans == scans + 1 and rig.sdk.opens == ["A-1"]


def test_slow_enumeration_never_blocks_list_info_or_stop(rig):
    entered, release = threading.Event(), threading.Event()

    def slow():
        entered.set()
        release.wait(3)
        return rig.sdk.devices

    rig.sdk.enumerate = slow
    rig.plugin._catalog._expires = 0
    with ThreadPoolExecutor() as pool:
        # Bypass the bundle's pre-dispatch tools/list. The scan must begin
        # after start has captured its generation for stop to invalidate.
        request = pool.submit(rig.plugin.dispatch, "start", {"instance_id": "cam-a"})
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
    wait_for_scan = catalog.wait
    barrier = threading.Barrier(2)

    def together(timeout):
        barrier.wait(timeout=2)
        wait_for_scan(timeout)

    monkeypatch.setattr(catalog, "wait", together)
    with ThreadPoolExecutor() as pool:
        calls = [pool.submit(rig.call, "config", key, device_path="hikrobot://A-1") for key in keys]
    assert sum(isinstance(f.exception(), ValueError) for f in calls) == int(keys[0] != keys[1])
    assert len(rig.plugin._configs) == 1


@pytest.mark.parametrize("stop_key", ["cam-a", ""])
@pytest.mark.parametrize("failed", [False, True])
def test_stop_handshake_polls_info_until_close_finishes(rig, stop_key, failed, caplog):
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams
    entered, release = threading.Event(), threading.Event()

    def slow_close():
        entered.set()
        release.wait(5)
        stream.closed += 1
        if failed:
            raise RuntimeError("close failed")

    stream.close = slow_close
    rig.plugin._stop_s = .3
    with ThreadPoolExecutor() as pool:
        stopping = pool.submit(rig.call, "stop", stop_key)
        try:
            assert entered.wait(1)
            for key in ("cam-a", ""):
                during = rig.call("info", key)
                assert during["state"] == during["readiness"] == "stopping"
                assert during["error_code"] == "STOPPING" and not during["fresh"]
            reply = stopping.result(timeout=1)
            for view in (reply, rig.call("info", stop_key), rig.call("info", "cam-a")):
                assert view["state"] == view["readiness"] == "stopping"
                assert view["error_code"] == "STOP_TIMEOUT" and view["message"]
                assert view["error"] is None and not view["active_instances"]
            # A rejected start is a failed action, not a successful start.
            for key in ("cam-a", "peer"):
                assert rig.call("start", key)["state"] == "error"
            assert rig.call()["state"] == "stopping" and rig.sdk.opens == ["A-1"]
            assert not caplog.messages
        finally:
            release.set()
    # Agent Core polls info after a pending stop, never sends a second stop.
    wait(lambda: rig.call("info", stop_key)["state"] != "stopping")
    for key in ("cam-a", ""):
        final = rig.call("info", key)
        assert final["state"] == final["readiness"] == ("error" if failed else "idle")
        assert final["error_code"] == ("CLOSE_FAILED" if failed else None)
        assert bool(final["error"]) == failed
    assert stream.closed == 1 and rig.pubs[0].closed
    assert caplog.messages == (["[ext_camera] close failed: CLOSE_FAILED"] if failed else [])


def test_stop_all_surfaces_confirmed_failure_while_another_camera_is_pending(rig):
    for dev, key in zip(rig.sdk.devices, ("cam-a", "peer")):
        rig.call("start", key, device_path=dev.path)
    wait(lambda: len(rig.sdk.streams) == 2)
    streams = {s.serial: s for s in rig.sdk.streams}
    release = threading.Event()

    def slow_close():
        release.wait(3)
        streams["A-1"].closed += 1

    def failed_close():
        streams["B 2"].closed += 1
        raise RuntimeError("close failed")

    streams["A-1"].close = slow_close
    streams["B 2"].close = failed_close
    rig.plugin._stop_s = .1
    try:
        rig.call("stop", "")
        wait(lambda: rig.call("info", "peer")["error_code"] == "CLOSE_FAILED")
        assert rig.call()["state"] == "stopping"
        assert rig.call("info", "")["error_code"] == "CLOSE_FAILED"
    finally:
        release.set()
    wait(lambda: rig.call()["state"] == "idle")
    assert rig.call("info", "")["state"] == "error"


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


def test_tools_list_reaps_timed_out_session_and_allows_restart(rig):
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams
    entered, release = threading.Event(), threading.Event()
    close = stream.close

    def blocked_close():
        entered.set()
        release.wait(5)
        close()

    stream.close = blocked_close
    scans = rig.sdk.scans
    plugin = rig.plugin
    timeout = plugin._stop_s
    plugin._stop_s = 0
    try:
        assert rig.call("stop")["error_code"] == "STOP_TIMEOUT"
        assert entered.wait(1)
        route, session = plugin._retiring["cam-a"]
        plugin._catalog._expires = 0
        plugin.get_tools()
        plugin._catalog.wait(1)
        assert rig.sdk.scans == scans and stream.closed == 0
    finally:
        plugin._stop_s = timeout
        release.set()
    for owner in (route, session):
        owner.thread.join(1)
        assert not owner.thread.is_alive()
    # No second stop or info call to clean up before the next tools/list.
    plugin.get_tools()
    assert not plugin._retiring and not plugin._sessions
    plugin._catalog.wait(1)
    assert rig.sdk.scans == scans + 1
    assert stream.closed == 1 and rig.pubs[0].closed
    assert rig.call("start")["error_code"] is None
    wait(lambda: len(rig.sdk.streams) == 2)
    rig.sdk.streams[1].send(rgb=RGB)
    wait(lambda: rig.call()["fresh"])
    assert rig.sdk.opens == ["A-1", "A-1"] and not rig.pubs[0].data


def test_failed_start_cleanup_prevents_automatic_retry_and_manual_reopen(rig):
    rig.sdk.open_error = CameraError("DEVICE_OFFLINE", "start failed",
                                     close_error=CameraError("CLOSE_FAILED", "close failed"))
    rig.call("start")
    wait(lambda: rig.call()["error_code"] == "DEVICE_OFFLINE" and not rig.plugin._sessions)
    rig.sdk.open_error = None
    assert rig.call("start", "peer", device_path="hikrobot://A-1")["error_code"] == "CLOSE_FAILED"
    assert len(rig.pubs) == 1
    assert rig.call()["error_code"] == "DEVICE_OFFLINE"
    assert rig.call("stop")["error_code"] == "CLOSE_FAILED"
    assert rig.call("start", "peer")["error_code"] == "CLOSE_FAILED"
    assert rig.sdk.opens == ["A-1"]
    assert rig.call("start", "auto")["serial_number"] == "B 2"
    wait(lambda: rig.sdk.opens == ["A-1", "B 2"])


@pytest.mark.parametrize("disconnect", [False, True])
def test_failed_close_isolates_serial_and_allows_discovery_and_reopen_of_peer(rig, disconnect):
    a, b = rig.sdk.devices
    rig.sdk.devices = [a]
    rig.plugin._catalog._expires = 0
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams

    def failed_close():
        stream.closed += 1
        raise RuntimeError("SDK did not confirm release")

    stream.close = failed_close
    if disconnect:
        stream.input.put(CameraError("DEVICE_OFFLINE", "unplug"))
        wait(lambda: rig.call()["error_code"] == "CLOSE_FAILED" and not rig.plugin._sessions)
    else:
        assert rig.call("stop")["error_code"] == "CLOSE_FAILED"
    assert rig.call()["available_devices"] == []
    unbound = rig.call("start", "auto")
    assert unbound["error_code"] == "NO_DEVICE" and not unbound["device_path"]
    # A can still be listed by the SDK. Only newly attached B may be selected.
    rig.sdk.devices = [a, b]
    scans = rig.sdk.scans
    rig.plugin._catalog._expires = 0
    rig.bundle.get_all_tools()
    rig.plugin._catalog.wait(1)
    assert rig.sdk.scans == scans + 1
    assert rig.call()["available_devices"] == [b.describe()]
    tool, = rig.bundle.get_all_tools()
    options = tool["configSchema"]["properties"]["device_path"]["oneOf"]
    assert options[0]["const"] == b.path
    assert options[1]["const"] == a.path and "关闭失败" in options[1]["title"]
    assert rig.call("start")["error_code"] == "CLOSE_FAILED"
    assert rig.call("start", "peer", device_path=a.path)["error_code"] == "CLOSE_FAILED"
    assert rig.sdk.opens == ["A-1"]
    assert stream.closed == 1 and len(rig.pubs) == 1

    assert rig.call("start", "auto")["device_path"] == b.path
    wait(lambda: len(rig.sdk.streams) == 2)
    assert rig.call("start", "depth", channel="depth")["device_path"] == b.path
    rig.sdk.streams[1].send(rgb=RGB, depth=DEPTH)
    wait(lambda: rig.call(key="auto")["fresh"] and rig.call(key="depth")["fresh"])
    assert rig.call("stop")["error_code"] == "CLOSE_FAILED"
    rig.plugin._catalog._expires = 0
    assert rig.call("stop", "auto")["state"] == "idle"
    rig.bundle.get_all_tools()
    assert rig.call(key="depth")["fresh"]
    rig.plugin._catalog.wait(1)
    assert rig.sdk.scans == scans + 1
    assert rig.call("stop", "depth")["state"] == "idle"
    for _ in range(2):
        assert rig.call("stop", "")["error_code"] == "CLOSE_FAILED"
    assert not rig.plugin._retiring and not rig.plugin._sessions
    assert rig.call("start", "auto")["error_code"] is None
    wait(lambda: len(rig.sdk.streams) == 3)
    assert rig.call("config", device_path=b.path)["state"] == "idle"
    assert rig.call("start")["device_path"] == b.path
    assert rig.call("start", "peer")["error_code"] == "CLOSE_FAILED"
    assert rig.sdk.opens == ["A-1", "B 2", "B 2"]


def test_failed_serial_skipped_while_encoder_drains_without_early_scan(rig, monkeypatch):
    from dobot.cra import camera_session
    entered, release = threading.Event(), threading.Event()
    encode = camera_session.encode_frame

    def delay(channel, frame):
        entered.set()
        release.wait(4)
        return encode(channel, frame)

    monkeypatch.setattr(camera_session, "encode_frame", delay)
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams
    worker = rig.plugin._sessions["A-1"].thread

    def failed_close():
        stream.closed += 1
        raise RuntimeError("close failed")

    stream.close = failed_close
    try:
        stream.send(rgb=RGB)
        assert entered.wait(1)
        stream.input.put(CameraError("DEVICE_OFFLINE", "unplug"))
        wait(lambda: rig.call()["error_code"] == "CLOSE_FAILED")
        scans = rig.sdk.scans
        rig.plugin._catalog._expires = 0
        assert rig.call()["available_devices"] == [rig.sdk.devices[1].describe()]
        assert rig.call("start", "auto")["serial_number"] == "B 2"
        wait(lambda: rig.sdk.opens == ["A-1", "B 2"])
        assert worker.is_alive() and rig.sdk.scans == scans
        rig.plugin._stop_s = .05
        assert rig.call("stop")["error_code"] == "STOP_TIMEOUT"
        assert rig.call("info", "")["state"] == rig.call()["state"] == "stopping"
    finally:
        release.set()
    worker.join(1)
    assert not worker.is_alive() and rig.call("info", "")["error_code"] == "CLOSE_FAILED"
    assert rig.call("stop")["error_code"] == "CLOSE_FAILED"
    assert not rig.pubs[0].data


def test_stop_and_close_errors_remain_visible_after_session_is_reaped(rig):
    rig.call("start")
    wait(lambda: len(rig.sdk.streams) == 1)
    stream, = rig.sdk.streams

    def failed_close():
        stream.closed += 1
        raise CameraError("STOP_FAILED", "STOP 0x11", close_error=CameraError("CLOSE_FAILED", "CLOSE 0x22"))

    stream.close = failed_close
    for reply in (rig.call("stop"), rig.call(), rig.call("stop", ""), rig.call("start")):
        assert reply["error_code"] == "STOP_FAILED"
        assert reply["error"].count("STOP 0x11") == reply["error"].count("CLOSE 0x22") == 1
    assert stream.closed == 1 and rig.sdk.opens == ["A-1"]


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
        assert rig.call("stop")["state"] == "stopping"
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
            info = camera_info.for_topic(status["camera_info"], f"/dobot_cra/ext_camera/{key}/{ch}")
            assert info is not None and (info.width, info.height) == ((4, 4) if ch == "rgb" else (640, 480))
            assert status["hardware_capture_timestamp_available"] is False
            assert status["stream_index"] == 0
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
    # Simulate an exclusive backend's missing entry without scanning during capture.
    rig.sdk.devices = []
    rig.plugin._catalog._devices = {}
    assert rig.call()["available_devices"] == []
    rig.call("config", "other", device_path="hikrobot://A-1", channel="depth")
    assert rig.call("start", "other")["state"] == "running"
    stream.send(depth=DEPTH)
    wait(lambda: rig.call(key="other")["fresh"])
    assert rig.sdk.opens == ["A-1"] and stream.closed == 0


def test_slow_binding_is_retryable_and_preserves_previous_config(rig, monkeypatch):
    catalog = rig.plugin._catalog
    catalog.wait(1)
    current, replacement = rig.sdk.devices[:2]
    rig.call("config", device_path=current.path)
    started, release = threading.Event(), threading.Event()
    waits = []

    def scan():
        started.set()
        release.wait(5)
        return rig.sdk.devices

    def observe_wait(timeout):
        waits.append(timeout)
        assert started.wait(1)

    rig.sdk.enumerate = scan
    original_wait = catalog.wait
    monkeypatch.setattr(catalog, "wait", observe_wait)
    catalog._expires = 0
    try:
        with pytest.raises(ValueError, match="请稍后重试"):
            rig.call("config", device_path=replacement.path)
        assert rig.call()["device_path"] == current.path
        assert waits == [1.5] and not rig.sdk.opens
    finally:
        release.set()
        original_wait(1)
    assert rig.call("config", device_path=replacement.path)["device_path"] == replacement.path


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

"""Contract tests for the Agent-facing U1 Pro cards without ROS installed."""

from __future__ import annotations

import sys
import io
import json
import os
import struct
import threading
import tempfile
import types
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from contextlib import redirect_stdout
from unittest import mock


def _install_stubs():
    common = types.ModuleType("rclpy")
    node = types.ModuleType("rclpy.node")
    node.Node = object
    context = types.ModuleType("rclpy.context")
    context.Context = type("Context", (), {})

    class Executor:
        def __init__(self, context=None):
            self.nodes = []

        def add_node(self, value):
            self.nodes.append(value)

        def remove_node(self, value):
            self.nodes.remove(value)

        def spin_once(self, timeout_sec=None):
            pass

        def shutdown(self):
            pass

    executors = types.ModuleType("rclpy.executors")
    executors.MultiThreadedExecutor = Executor
    common.init = lambda **kwargs: None
    common.ok = lambda **kwargs: False
    common.shutdown = lambda **kwargs: None
    common.executors = executors
    common.context = context
    qos = types.ModuleType("rclpy.qos")
    qos.QoSProfile = lambda **kwargs: kwargs
    qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2)
    common.node, common.qos = node, qos
    sys.modules.update({"rclpy": common, "rclpy.node": node, "rclpy.qos": qos,
                        "rclpy.context": context, "rclpy.executors": executors})

    std = types.ModuleType("std_msgs")
    std_msg = types.ModuleType("std_msgs.msg")
    std_msg.String = type("String", (), {})
    std_msg.Header = type("Header", (), {
        "__init__": lambda self: (
            setattr(self, "stamp", types.SimpleNamespace(sec=0, nanosec=0)),
            setattr(self, "frame_id", ""),
        )[-1]
    })
    std.msg = std_msg
    sys.modules.update({"std_msgs": std, "std_msgs.msg": std_msg})

    sensor = types.ModuleType("sensor_msgs")
    sensor_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msg.CompressedImage = type("CompressedImage", (), {
        "__init__": lambda self: setattr(self, "header", types.SimpleNamespace(
            stamp=types.SimpleNamespace(sec=0, nanosec=0), frame_id=""))})
    sensor.msg = sensor_msg
    sys.modules.update({"sensor_msgs": sensor, "sensor_msgs.msg": sensor_msg})

    shm = types.ModuleType("shm_msgs")
    shm_msg = types.ModuleType("shm_msgs.msg")
    shm_msg.Image6m = type("Image6m", (), {})
    shm.msg = shm_msg
    sys.modules.update({"shm_msgs": shm, "shm_msgs.msg": shm_msg})

    def message(name):
        return type(name, (), {"__init__": lambda self: None})

    audio = types.ModuleType("audio_msgs")
    audio_msg = types.ModuleType("audio_msgs.msg")
    for name in ("AudioChunk", "AudioInData", "AudioOutData", "AudioInfo", "DoaEvent"):
        setattr(audio_msg, name, message(name))
    audio_srv = types.ModuleType("audio_msgs.srv")
    for name in ("EnableAudioIn", "EnableAudioOut",
                 "AudioDeviceInfoList", "SetAudioDevice"):
        setattr(audio_srv, name, type(name, (), {"Request": message("Request")}))
    audio.msg, audio.srv = audio_msg, audio_srv
    sys.modules.update({"audio_msgs": audio, "audio_msgs.msg": audio_msg, "audio_msgs.srv": audio_srv})

    driver = types.ModuleType("driver_msgs")
    driver_srv = types.ModuleType("driver_msgs.srv")
    for name in ("GetManagerState", "SetManagerState"):
        setattr(driver_srv, name, type(name, (), {"Request": message("Request")}))
    driver.srv = driver_srv
    sys.modules.update({"driver_msgs": driver, "driver_msgs.srv": driver_srv})

    robo = types.ModuleType("robo_sdk")
    robo_srv = types.ModuleType("robo_sdk.srv")
    robo_srv.StringCall = type("StringCall", (), {"Request": type("Request", (), {"__init__": lambda self: setattr(self, "params", "")})})
    robo.srv = robo_srv
    sys.modules.update({"robo_sdk": robo, "robo_sdk.srv": robo_srv})
    action = types.ModuleType("uworld_action_msgs")
    action_srv = types.ModuleType("uworld_action_msgs.srv")
    action_srv.PlayMotion = type("PlayMotion", (), {
        "Request": type("Request", (), {
            "__init__": lambda self: (setattr(self, "motion_type", 0), setattr(self, "motion_name", ""))[-1]
        })
    })
    action.srv = action_srv
    sys.modules.update({"uworld_action_msgs": action, "uworld_action_msgs.srv": action_srv})
    std_srv = types.ModuleType("std_srvs.srv")
    std_srv.Trigger = type("Trigger", (), {"Request": message("Request")})
    sys.modules.update({"std_srvs.srv": std_srv})


_install_stubs()

from device import MIC_TOPIC, PLAYBACK_TOPIC, SPEAKER_TOPIC  # noqa: E402


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeAudioChunk:
    def __init__(self):
        self.header = types.SimpleNamespace(frame_id="input", stamp=types.SimpleNamespace(sec=12, nanosec=34))
        self.format = ""
        self.data = []


class FakeAudioOutData:
    def __init__(self):
        self.header = None
        self.uuid = ""
        self.data = types.SimpleNamespace(data=[])


class FakeAudioEnableClient:
    def __init__(self, code=0):
        self.code = code
        self.requests = []
        self.srv_name = "/sys/device/audio_out/enable"

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        self.requests.append(request)
        response = types.SimpleNamespace(code=self.code)
        return types.SimpleNamespace(done=lambda: True, result=lambda: response)



def _make_face_play(
    device_mod,
    audio,
    *,
    plugin_config=None,
    motion_catalog=None,
    catalog_available=False,
    **kwargs,
):
    expr = device_mod.ExpressionPlugin(audio, motion_catalog, catalog_available)
    head = device_mod.HeadPlugin(audio, motion_catalog, catalog_available)
    cfg = {"auto_enabled": True} if plugin_config is None else plugin_config
    return device_mod.FacePlayPlugin(audio, expr, head, cfg, **kwargs)


class FakeNodes:
    def __init__(self):
        self.namespace = "test"
        self.mic_topic = "/test/mic/audio"
        self.mic_enabled = []
        self.event_enabled = []
        self.interrupts = 0
        self.string_calls = []
        self.playback_listener = None
        self.mic_publisher = FakePublisher()

    def set_mic_enabled(self, enabled):
        self.mic_enabled.append(enabled)
        return {"code": 0}

    def wait_for_mic_frame(self, timeout):
        return True

    def set_event_enabled(self, name, enabled):
        self.event_enabled.append((name, enabled))

    def call(self, name, request):
        if name == "interrupt":
            self.interrupts += 1
            return {"error_code": 0}
        raise AssertionError(f"unexpected service: {name}")

    def string_call(self, name, params, *, timeout=None):
        self.string_calls.append((name, params))
        self.last_string_timeout = timeout
        if name in {"play_action", "play_text"}:
            return {"ok": True, "code": "OK", "data": {
                "accepted": True, "uuid": f"adapter-{len(self.string_calls)}"}}
        return {"ok": True, "code": "OK", "data": {}}

    def play_motion(self, motion_type, motion_name, legacy_action=None):
        del motion_type, motion_name
        self.string_calls.append(("play_action", {"action": legacy_action}))
        return {"ok": True, "code": "OK", "data": {}}

    def trigger_call(self, name, *, timeout=None):
        self.interrupts += name == "interrupt"
        self.last_trigger_timeout = timeout
        return {"success": True}

    def add_playback_listener(self, listener):
        self.playback_listener = listener

    def close_speaker_subscription(self):
        pass

    def speaker_is_active(self, now=None):
        import device

        return device.U1Nodes.speaker_is_active(self, now)


class U1CardContractTests(unittest.TestCase):
    def test_audio_device_domain_matches_vendor_adapter_runtime(self):
        import yaml

        config = yaml.safe_load(Path(__file__).with_name("config.yaml").read_text())
        self.assertEqual(config["ros"]["robot_domain_id"], 20)
        self.assertEqual(config["ros"]["audio_device_domain_id"], 2)

    def test_cyclonedds_config_overrides_inherited_uri(self):
        import common.vendor_runtime as runtime

        configured = "<CycloneDDS><Domain><Tracing><OutputFile>/dev/null</OutputFile></Tracing></Domain></CycloneDDS>"
        with mock.patch.dict(os.environ, {"CYCLONEDDS_URI": "<invalid/>"}, clear=True):
            runtime.configure_cyclonedds({"ros": {
                "robot_interface": "lo",
                "cyclonedds_uri": configured,
            }})
            self.assertEqual(os.environ["CYCLONEDDS_URI"], "<invalid/>")

    def test_cyclonedds_uses_generated_uri_when_config_uri_is_absent(self):
        import common.vendor_runtime as runtime

        with mock.patch.dict(os.environ, {}, clear=True):
            interface = runtime.configure_cyclonedds({"ros": {"robot_interface": "lo"}})
            self.assertEqual(interface, "lo")
            uri = os.environ["CYCLONEDDS_URI"]
            root = ET.fromstring(uri)
            general = root.find("./Domain/General")
            self.assertIsNotNone(general)
            self.assertIsNone(general.find("AllowMulticast"))
            self.assertEqual(general.find("./Interfaces/NetworkInterface").attrib["name"], "lo")
            self.assertIsNone(root.find("./Domain/Tracing/OutputFile"))

    def test_deployment_shares_vendor_runtime_ipc(self):
        service = Path(__file__).with_name("deploy") / "service.yml"
        text = service.read_text()
        self.assertIn("/tmp/robo/ipc:/tmp/robo/ipc", text)
        self.assertIn("/dev/shm:/dev/shm", text)

    def test_stream_topics_match_robot_contract(self):
        self.assertEqual(SPEAKER_TOPIC, "/sys/device/audio_out/raw")
        self.assertEqual(MIC_TOPIC, "/sys/device/audio_in/raw")
        self.assertEqual(PLAYBACK_TOPIC, "/robo/media/subscribe/playback_state")

    def test_audio_in_data_is_normalized_to_driver_pcm_contract(self):
        import device

        message = types.SimpleNamespace(sample_rate=8000, channels=2,
                                        sample_format="S16LE")
        payload = struct.pack("<hhhh", 1000, -1000, 2000, 0)
        normalized = device._normalize_pcm16k(message, payload)
        self.assertEqual(len(normalized), 8)
        self.assertEqual(struct.unpack("<4h", normalized), (0, 333, 666, 1000))

    def test_u1_cyclonedds_config_matches_official_sdk_runtime(self):
        config = Path(__file__).with_name("config.yaml").read_text(encoding="utf-8")
        self.assertIn("robot_domain_id: 20", config)
        self.assertIn('robot_interface: "lo"', config)
        self.assertIn("NetworkInterface name='lo'", config)
        self.assertIn("AllowMulticast>false", config)
        self.assertIn("MaxAutoParticipantIndex>200", config)

    def test_mic_uses_sdk_shared_memory_stream_and_closes_it(self):
        import device

        nodes = object.__new__(device.U1Nodes)
        nodes._audio_service_lock = threading.Lock()
        nodes.EnableAudioIn = types.SimpleNamespace(Request=type("Request", (), {}))
        nodes.call = mock.Mock(return_value=types.SimpleNamespace(code=0))
        nodes.trigger_call = mock.Mock(side_effect=[
            {"ok": True, "data": {"path": "/tmp/audio.stream", "frame_payload_size": 8, "max_frames": 2}},
            {"ok": True, "data": {"state": "OPEN"}},
            {"ok": True},
        ])
        nodes._audio_header = lambda: types.SimpleNamespace()
        nodes._mic_forwarding = False
        nodes._mic_frames = 0
        nodes._mic_frame_event = threading.Event()
        nodes._mic_reader = None
        nodes._mic_stream = {}
        nodes._mic_stream_open = False
        nodes._mic_source = None
        nodes._mic_source_lock = threading.Lock()
        nodes._mic_pending_topic = None
        nodes._mic_source_timer = None
        class Reader:
            def __init__(self, config, metadata, callback):
                self.config = config
            def start(self):
                pass
            def stop(self):
                pass
        with mock.patch.object(device, "VideoSharedMemoryReader", Reader):
            result = nodes.set_mic_enabled(True)
        self.assertTrue(nodes._mic_forwarding)
        self.assertIn("device raw-topic fallback", result["source"])
        nodes.set_mic_enabled(False)
        self.assertFalse(nodes._mic_forwarding)
        self.assertEqual([call.args[0] for call in nodes.trigger_call.call_args_list],
                         ["audio_open", "audio_state", "audio_close"])

    def test_mic_sdk_open_failure_does_not_enable_forwarding(self):
        import device

        nodes = object.__new__(device.U1Nodes)
        nodes._audio_service_lock = threading.Lock()
        nodes.EnableAudioIn = types.SimpleNamespace(Request=type("Request", (), {}))
        nodes.call = mock.Mock(return_value=types.SimpleNamespace(code=0))
        nodes.trigger_call = mock.Mock(side_effect=RuntimeError("device busy"))
        nodes._mic_forwarding = True
        nodes._mic_reader = None
        nodes._mic_stream = {}
        nodes._mic_stream_open = False
        with self.assertRaisesRegex(RuntimeError, "device busy"):
            nodes.set_mic_enabled(True)
        self.assertFalse(nodes._mic_forwarding)

    def test_mic_uses_device_topic_when_sdk_ring_is_empty(self):
        import device

        nodes = object.__new__(device.U1Nodes)
        nodes._audio_service_lock = threading.Lock()
        nodes.EnableAudioIn = types.SimpleNamespace(Request=type("Request", (), {}))
        nodes.call = mock.Mock(return_value=types.SimpleNamespace(code=0))
        nodes.trigger_call = mock.Mock(side_effect=[
            {"ok": True, "data": {"path": "/tmp/audio.stream", "frame_payload_size": 8, "max_frames": 2}},
            {"ok": True, "data": {"state": "OPEN"}},
            {"ok": True},
        ])
        nodes._mic_forwarding = False
        nodes._mic_reader = None
        nodes._mic_stream = {}
        nodes._mic_stream_open = False
        nodes._mic_frame_event = threading.Event()
        nodes._mic_frames = 0
        nodes._mic_source = None
        nodes._mic_source_lock = threading.Lock()
        nodes._mic_pending_topic = None
        nodes._mic_source_timer = None
        class SilentReader:
            def __init__(self, config, metadata, callback):
                self.config = config
                self.callback = callback

            def start(self, timeout=2.0):
                pass

            def stop(self):
                pass

        with mock.patch.object(device, "VideoSharedMemoryReader", SilentReader):
            result = nodes.set_mic_enabled(True)
        self.assertTrue(nodes._mic_stream_open)
        self.assertIsNotNone(nodes._mic_reader)
        self.assertIn("device raw-topic fallback", result["source"])
        publisher = FakePublisher()
        nodes._mic_publisher = publisher
        nodes.AudioChunk = FakeAudioChunk
        nodes._audio_header = lambda: types.SimpleNamespace(
            stamp=types.SimpleNamespace(sec=0, nanosec=0), frame_id="")
        nodes._mic_topic_callback(types.SimpleNamespace(
            data=[1, 2, 3, 4], sample_rate=16000, channels=1, sample_format="S16LE"))
        nodes._select_topic_mic_source()
        self.assertEqual(len(publisher.messages), 1)
        self.assertEqual(nodes._mic_source, "topic")
        nodes.set_mic_enabled(False)
        self.assertEqual([call.args[0] for call in nodes.trigger_call.call_args_list],
                         ["audio_open", "audio_state", "audio_close"])

    def test_sdk_ring_reader_ignores_uncommitted_slot_and_reads_latest_frame(self):
        import device
        import struct

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "video.stream"
            payload_size = 4
            max_frames = 2
            header = struct.pack("<8Q", 2, max_frames, payload_size, 0, 0, 0, 0, 0)
            committed = struct.pack("<4Q", 1, 1234, 4, 0) + b"LEFT"
            uncommitted = struct.pack("<4Q", 2, 5678, 4, 0) + b"RACE"
            path.write_bytes(header + committed + uncommitted)
            received = []
            ready = threading.Event()

            def on_frame(payload, metadata, timestamp):
                received.append((payload, metadata, timestamp))
                ready.set()

            reader = device.VideoSharedMemoryReader({
                "path": str(path), "frame_payload_size": payload_size, "max_frames": max_frames,
            }, lambda: {"width": 1}, on_frame)
            reader.start()
            self.assertTrue(ready.wait(1.0))
            reader.stop()
            self.assertEqual(received, [(b"LEFT", {"width": 1}, 1234)])

    def test_sdk_ring_reader_honors_aligned_slot_stride(self):
        import device

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "audio.stream"
            payload_size = 8
            max_frames = 2
            header = struct.pack("<8Q", 2, max_frames, payload_size, 0, 0, 0, 0, 0)
            first = (struct.pack("<4Q", 1, 1234, 4, 0) + b"PCM1"
                     + bytes(payload_size - 4) + bytes(64 - 32 - payload_size))
            second = (struct.pack("<4Q", 2, 5678, 4, 0) + b"RACE"
                      + bytes(payload_size - 4) + bytes(64 - 32 - payload_size))
            path.write_bytes(header + first + second)
            received = []
            ready = threading.Event()

            def on_frame(payload, metadata, timestamp):
                received.append((payload, metadata, timestamp))
                ready.set()

            reader = device.VideoSharedMemoryReader({
                "path": str(path), "frame_payload_size": payload_size, "max_frames": max_frames,
            }, lambda: {}, on_frame)
            reader.start()
            self.assertTrue(ready.wait(1.0))
            reader.stop()
            self.assertEqual(received, [(b"PCM1", {}, 1234)])

    def test_event_bridge_keeps_sdk_string_payloads(self):
        import device

        message = types.SimpleNamespace(data='{"code":"EVENT","data":{"azimuth":12.5}}')
        self.assertEqual(device._event_json(message), message.data)
        self.assertEqual(device._event_data(message.data), {"azimuth": 12.5})

    def test_fixed_byte_array_ros_string_decodes_encoding(self):
        import device

        raw = list(b"yuv422_yuy2\0") + [0] * (256 - len(b"yuv422_yuy2\0"))
        value = types.SimpleNamespace(data=types.SimpleNamespace(tolist=lambda: raw))
        self.assertEqual(device._message_text(value), "yuv422_yuy2")

    def test_fixed_byte_array_ros_string_honors_declared_size(self):
        import device

        value = types.SimpleNamespace(data=list(b"rgb8junk"), size=4)
        self.assertEqual(device._message_text(value), "rgb8")

    def test_audio_domain_executor_survives_callback_exception(self):
        import device

        nodes = object.__new__(device.U1Nodes)
        nodes._audio_context = object()
        nodes._audio_executor = mock.Mock()
        nodes._audio_executor.spin_once.side_effect = [RuntimeError("callback error"), None]
        nodes._rclpy = types.SimpleNamespace(ok=mock.Mock(side_effect=[True, True, False]))
        with mock.patch.object(device.time, "sleep"):
            nodes._spin_audio_device()
        self.assertEqual(nodes._audio_executor.spin_once.call_count, 2)

    def test_agent_facing_plugins_exist(self):
        import device

        self.assertTrue(hasattr(device, "MicPlugin"))
        self.assertTrue(hasattr(device, "SpeakerPlugin"))
        self.assertTrue(hasattr(device, "AudioPlugin"))
        self.assertNotIn("AuthPlugin", vars(device))

    def test_build_plugins_follow_plugin_contract(self):
        import device

        nodes = types.SimpleNamespace(
            namespace="test",
            mic_topic="/test/mic/audio",
            add_playback_listener=lambda listener: None,
            initialize_robot=mock.Mock(),
        )
        with mock.patch.object(device, "U1Nodes", return_value=nodes):
            plugins = device.build_plugins({}, "test", object())
        nodes.initialize_robot.assert_called_once_with()

        prefixes = [plugin.PREFIX for plugin in plugins]
        self.assertEqual(prefixes, [
            "lifecycle", "mic", "speaker", "tts", "expression", "face_play", "head",
            "system_controls", "camera_left", "camera_right",
        ])
        self.assertEqual(len(prefixes), len(set(prefixes)))
        for plugin in plugins:
            self.assertTrue(plugin.PREFIX)
            self.assertTrue(callable(plugin.start))
            self.assertTrue(callable(plugin.stop))
            self.assertTrue(callable(plugin.dispatch))
            result = plugin.dispatch("unknown", {})
            self.assertTrue(result is None or isinstance(result, dict))
            if hasattr(plugin, "get_tool"):
                self.assertEqual(plugin.get_tool()["name"], plugin.PREFIX)

    def test_nodes_are_registered_with_the_matching_domain_executors(self):
        import device

        class FakeExecutor:
            def __init__(self):
                self.nodes = []

            def add_node(self, node):
                self.nodes.append(node)

            def remove_node(self, node):
                self.nodes.remove(node)

        class FakeRos:
            ctx_robot = object()
            ctx_core = object()

            def __init__(self):
                self.executor_robot = FakeExecutor()
                self.executor_core = FakeExecutor()

        class FakeNode:
            def __init__(self, name, **kwargs):
                self.name = name
                self.clients = {}

            def create_publisher(self, *args, **kwargs):
                return types.SimpleNamespace(publish=lambda message: None)

            def create_subscription(self, *args, **kwargs):
                self.subscriptions = getattr(self, "subscriptions", [])
                self.subscriptions.append(args)
                return types.SimpleNamespace()

            def create_client(self, srv_type, name):
                client = types.SimpleNamespace(srv_name=name)
                self.clients[name] = client
                return client

            def destroy_node(self):
                pass

            def destroy_subscription(self, subscription):
                pass

        original_node = sys.modules["rclpy.node"].Node
        original_context = sys.modules["rclpy.context"].Context
        original_init = sys.modules["rclpy"].init
        original_ok = sys.modules["rclpy"].ok
        original_shutdown = sys.modules["rclpy"].shutdown
        sys.modules["rclpy.node"].Node = FakeNode
        class FakeContext:
            pass

        initialized_domains = []
        sys.modules["rclpy.context"].Context = FakeContext
        sys.modules["rclpy"].init = lambda context, domain_id: initialized_domains.append((context, domain_id))
        sys.modules["rclpy"].ok = lambda context: False
        sys.modules["rclpy"].shutdown = lambda context: None
        try:
            ros = FakeRos()
            nodes = device.U1Nodes({}, "test", ros)
            self.assertEqual(ros.executor_robot.nodes, [nodes.robot])
            self.assertEqual(ros.executor_core.nodes, [nodes.core])
            self.assertEqual(len(nodes.robot.subscriptions), 2)
            self.assertEqual(len(getattr(nodes.audio_device, "subscriptions", [])), 1)
            self.assertEqual(initialized_domains[0][1], 2)
            self.assertIn("/sys/device/audio_in/raw",
                          [sub[1] for sub in nodes.audio_device.subscriptions])
            self.assertEqual(nodes.robot.clients["/robo/audio/call/open_stream"].srv_name,
                             "/robo/audio/call/open_stream")
            self.assertEqual(nodes.robot.clients["/robo/video/call/stream_state"].srv_name,
                             "/robo/video/call/stream_state")
            self.assertEqual(nodes.robot.clients["/robo/audio/call/play_action"].srv_name,
                             "/robo/audio/call/play_action")
            self.assertEqual(nodes.robot.clients["/robo/auth/call/authorize"].srv_name, "/robo/auth/call/authorize")
            self.assertEqual(nodes.robot.clients["/robo/system/call/set_vision_enabled"].srv_name,
                             "/robo/system/call/set_vision_enabled")
            self.assertEqual(nodes.robot.clients["/robo/system/call/get_vision_enabled"].srv_name,
                             "/robo/system/call/get_vision_enabled")
            self.assertIn("/sys/device/audio_in/raw",
                          [sub[1] for sub in nodes.audio_device.subscriptions])
            nodes.close()
            self.assertEqual(ros.executor_robot.nodes, [])
            self.assertEqual(ros.executor_core.nodes, [])
        finally:
            sys.modules["rclpy.node"].Node = original_node
            sys.modules["rclpy.context"].Context = original_context
            sys.modules["rclpy"].init = original_init
            sys.modules["rclpy"].ok = original_ok
            sys.modules["rclpy"].shutdown = original_shutdown

    def test_disabled_event_callback_does_not_publish(self):
        import device

        publisher = FakePublisher()
        nodes = types.SimpleNamespace(String=lambda: types.SimpleNamespace(data=""), _event_forwarding={}, _event_publishers={"event": publisher})
        callback = device.U1Nodes._event_callback(nodes, "event")
        callback(types.SimpleNamespace(value=1))
        self.assertEqual(publisher.messages, [])
        nodes._event_forwarding["event"] = True
        callback(types.SimpleNamespace(value=1))
        self.assertEqual(len(publisher.messages), 1)

    def test_mic_stop_disables_audio_forwarding(self):
        import device

        nodes = FakeNodes()
        plugin = device.MicPlugin(nodes)
        plugin.start()
        plugin.stop()
        self.assertEqual(nodes.mic_enabled, [True, False])
        self.assertFalse(plugin.running)

    def test_mic_start_failure_returns_error_state(self):
        import device

        nodes = FakeNodes()
        nodes.set_mic_enabled = mock.Mock(side_effect=RuntimeError("service unavailable"))
        plugin = device.MicPlugin(nodes)
        result = plugin.dispatch("start", {})
        self.assertEqual(result["state"], "error")
        self.assertFalse(plugin.running)
        self.assertFalse(plugin._enable_requested)
        nodes.set_mic_enabled.assert_called_once_with(True)

    def test_mic_no_frame_timeout_disables_device(self):
        import device

        nodes = FakeNodes()
        nodes.wait_for_mic_frame = mock.Mock(return_value=False)
        plugin = device.MicPlugin(nodes)
        result = plugin.start()
        self.assertEqual(result["state"], "error")
        self.assertIn("no PCM frames received", result["message"])
        self.assertEqual(nodes.mic_enabled, [True, False])
        self.assertFalse(plugin._enable_requested)
        self.assertFalse(plugin.running)

    def test_mic_timeout_reports_disable_failure_and_keeps_cleanup_pending(self):
        import device

        nodes = FakeNodes()
        nodes.wait_for_mic_frame = mock.Mock(return_value=False)
        nodes.set_mic_enabled = mock.Mock(side_effect=[{"code": 0}, RuntimeError("disable service timeout")])
        plugin = device.MicPlugin(nodes)
        result = plugin.start()
        self.assertEqual(result["state"], "error")
        self.assertIn("disable failed: disable service timeout", result["message"])
        self.assertTrue(plugin._enable_requested)
        self.assertFalse(plugin.running)

    def test_unknown_actions_return_none(self):
        import device

        nodes = FakeNodes()
        self.assertIsNone(device.MicPlugin(nodes).dispatch("unknown", {}))
        self.assertIsNone(device.SpeakerPlugin(nodes).dispatch("unknown", {}))
        self.assertIsNone(device.AudioPlugin(nodes).dispatch("unknown", {}))
        self.assertEqual(device.SpeakerPlugin(nodes).dispatch("start", {})["state"], "waiting_for_input")

    def test_camera_contract_and_expression_contract(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        camera = device.EyeCameraPlugin(nodes, "left")
        camera_tool = camera.get_tool()
        self.assertEqual(camera_tool["name"], "camera_left")
        self.assertEqual(camera_tool["topic_out"], [{"topic": "/test/camera/left", "format": "image/jpeg"}])
        self.assertEqual(camera.source_topic, "/sensor/camera/left_eye/color/raw")
        expression = device.ExpressionPlugin(audio)
        expression_tool = expression.get_tool()
        self.assertEqual(expression_tool["name"], "expression")
        self.assertIn("play", expression_tool["inputSchema"]["properties"]["action"]["enum"])
        with self.assertRaises(ValueError):
            expression.dispatch("play", {"name": "not-an-expression"})

    def test_camera_converts_vendor_header_before_publishing(self):
        import device

        publisher = FakePublisher()
        class Header:
            def __init__(self):
                self.stamp = types.SimpleNamespace(sec=0, nanosec=0)
                self.frame_id = ""

        class CompressedImage:
            def __init__(self):
                self.header = Header()
                self.format = ""
                self.data = []

        nodes = types.SimpleNamespace(
            namespace="test",
            CompressedImage=CompressedImage,
            Image6m=types.SimpleNamespace,
            core=types.SimpleNamespace(create_publisher=lambda *args: publisher),
            robot=types.SimpleNamespace(create_subscription=lambda *args: None),
            _sensor_qos=None,
        )
        camera = device.EyeCameraPlugin(nodes, "left")
        camera._publisher = publisher
        frame = types.SimpleNamespace(
            width=1,
            height=1,
            step=3,
            encoding="rgb8",
            header=types.SimpleNamespace(
                stamp=types.SimpleNamespace(sec=7, nanosec=8),
                frame_id="left-camera",
            ),
            data=[255, 0, 0],
        )
        camera._on_frame(frame)
        self.assertEqual(len(publisher.messages), 1)
        header = publisher.messages[0].header
        self.assertEqual(header.stamp.sec, 7)
        self.assertEqual(header.stamp.nanosec, 8)
        self.assertEqual(header.frame_id, "left-camera")
        self.assertTrue(publisher.messages[0].data)
        self.assertEqual(camera._state()["metadata"]["width"], 1)

    def test_camera_bad_frame_does_not_report_running(self):
        import device

        publisher = FakePublisher()

        def subscribe(_msg_type, _topic, callback, _qos):
            bad_frame = types.SimpleNamespace(
                width=1, height=1, step=1, encoding="unsupported", data=[0],
                header=types.SimpleNamespace(
                    frame_id="left_eye", stamp=types.SimpleNamespace(sec=0, nanosec=0)))
            callback(bad_frame)
            return "camera-subscription"

        nodes = types.SimpleNamespace(
            namespace="test",
            CompressedImage=types.SimpleNamespace,
            core=types.SimpleNamespace(create_publisher=lambda *args: publisher),
            Image6m=object,
            audio_device=types.SimpleNamespace(
                create_subscription=mock.Mock(side_effect=subscribe),
                destroy_subscription=mock.Mock()),
            _sensor_qos=object(),
            open_video=mock.Mock(return_value={"stream": {
                "state": "OPEN", "path": "/tmp/u1-video", "frame_payload_size": 8,
                "max_frames": 2}}),
            close_video=mock.Mock(return_value={"state": "closed"}),
            video_metadata=mock.Mock(return_value={}),
        )
        camera = device.EyeCameraPlugin(nodes, "left")
        class IdleReader:
            def __init__(self, config, metadata_getter, callback):
                self._error = ""

            def start(self):
                pass

            def stop(self):
                pass

        with mock.patch.object(device, "VideoSharedMemoryReader", IdleReader), \
                mock.patch.object(device, "CAMERA_FRAME_TIMEOUT", 0.01):
            result = camera.start()
        self.assertEqual(result["state"], "error")
        self.assertIn("unsupported U1 Pro video encoding", result["message"])
        nodes.close_video.assert_called_once_with()
        self.assertFalse(camera.running)

    def test_right_camera_retries_device_subscription(self):
        import device

        publisher = FakePublisher()
        subscribe_count = 0

        def subscribe(_msg_type, _topic, callback, _qos):
            nonlocal subscribe_count
            subscribe_count += 1
            if subscribe_count == 2:
                callback(types.SimpleNamespace(
                    width=1, height=1, step=3, encoding="rgb8", data=[255, 0, 0],
                    header=types.SimpleNamespace(
                        frame_id="right_eye",
                        stamp=types.SimpleNamespace(sec=1, nanosec=2))))
            return f"camera-subscription-{subscribe_count}"

        nodes = types.SimpleNamespace(
            namespace="test",
            CompressedImage=sys.modules["sensor_msgs.msg"].CompressedImage,
            Image6m=object,
            core=types.SimpleNamespace(create_publisher=lambda *args: publisher),
            audio_device=types.SimpleNamespace(
                create_subscription=subscribe,
                destroy_subscription=mock.Mock()),
            _sensor_qos=object(),
            open_video=mock.Mock(return_value={"stream": {
                "state": "OPEN", "path": "/tmp/u1-video", "frame_payload_size": 8,
                "max_frames": 2}}),
            close_video=mock.Mock(return_value={"state": "closed"}),
            video_metadata=mock.Mock(return_value={}),
        )
        camera = device.EyeCameraPlugin(nodes, "right")

        class IdleReader:
            def __init__(self, config, metadata_getter, callback):
                self._error = ""

            def start(self, timeout=0.5):
                pass

            def stop(self):
                pass

        with mock.patch.object(device, "VideoSharedMemoryReader", IdleReader), \
                mock.patch.object(device, "CAMERA_FRAME_TIMEOUT", 0.01), \
                mock.patch.object(device, "CAMERA_RIGHT_RETRY_TIMEOUT", 0.01):
            result = camera.start()
        self.assertEqual(result["state"], "running")
        self.assertEqual(subscribe_count, 2)
        self.assertEqual(camera._frames, 1)

    def test_expression_and_head_use_declared_names_without_list_actions(self):
        import device

        expression = device.ExpressionPlugin(device.AudioPlugin(FakeNodes()))
        head = device.HeadPlugin(expression.audio)
        expression_schema = expression.get_tool()["inputSchema"]
        head_schema = head.get_tool()["inputSchema"]
        self.assertEqual(expression_schema["x-resource"], device.VENDOR_ACTION_RESOURCE)
        self.assertEqual(head_schema["x-resource"], device.VENDOR_ACTION_RESOURCE)
        self.assertNotIn("list_actions", expression_schema["properties"]["action"]["enum"])
        self.assertNotIn("list_actions", head_schema["properties"]["action"]["enum"])
        self.assertNotIn("look_down", expression_schema["properties"]["name"]["enum"])
        self.assertNotIn("look_up", expression_schema["properties"]["name"]["enum"])
        self.assertNotIn("nod", expression_schema["properties"]["name"]["enum"])
        self.assertEqual(head_schema["properties"]["name"]["enum"],
                         ["look_down", "look_up", "nod", "shake", "tilt"])
        self.assertIsNone(expression.dispatch("list_actions", {}))

    def test_vendor_string_call_failure_envelope_is_preserved(self):
        import device

        self.assertEqual(device._decode_vendor_result(types.SimpleNamespace(
            success=False, message='{"code":"FAILED"}')),
            {"code": "FAILED", "ok": False})

    def test_authorization_logs_do_not_include_vendor_response(self):
        import device

        nodes = types.SimpleNamespace(
            config={"auth": {key: "secret-value" for key in ("appid", "api_key", "api_secret", "device_id", "license")}},
            trigger_call=mock.Mock(return_value={"code": "UNAUTHORIZED", "data": {"authorized": False}}),
            string_call=mock.Mock(side_effect=[
                {"ok": True, "code": "OK", "data": {"authorized": True, "token": "do-not-log", "license": "private"}},
            ]),
            get_system_enabled=mock.Mock(return_value={"code": "OK", "data": {"enabled": False}}),
        )
        output = io.StringIO()
        with redirect_stdout(output):
            device.U1Nodes.initialize_robot(nodes)
        text = output.getvalue()
        self.assertNotIn("secret-value", text)
        self.assertNotIn("do-not-log", text)
        self.assertIn("authorization request completed", text)
        self.assertIn("autonomous behavior switches are disabled", text)

    def test_existing_vendor_authorization_skips_credential_submission(self):
        import device

        nodes = types.SimpleNamespace(
            config={},
            trigger_call=mock.Mock(return_value={"code": "OK", "data": {"authorized": True}}),
            call=mock.Mock(),
            string_call=mock.Mock(return_value={"ok": True, "code": "OK", "data": {"authorized": True}}),
            get_system_enabled=mock.Mock(return_value={"code": "OK", "data": {"enabled": False}}),
            set_system_enabled=mock.Mock(),
        )
        device.U1Nodes.initialize_robot(nodes)
        nodes.trigger_call.assert_called_once_with("auth_state")
        nodes.set_system_enabled.assert_not_called()
        self.assertEqual(nodes.get_system_enabled.call_count, 3)

    def test_unauthorized_vendor_state_performs_authorization(self):
        import device

        nodes = types.SimpleNamespace(
            config={"auth": {key: "present" for key in ("appid", "api_key", "api_secret", "device_id", "license")}},
            trigger_call=mock.Mock(return_value={"code": "UNAUTHORIZED", "data": {"authorized": False}}),
            string_call=mock.Mock(side_effect=[
                {"ok": True, "code": "OK", "data": {"authorized": True}},
            ]),
            call=mock.Mock(),
            get_system_enabled=mock.Mock(return_value={"code": "OK", "data": {"enabled": False}}),
            set_system_enabled=mock.Mock(),
        )
        device.U1Nodes.initialize_robot(nodes)
        self.assertEqual(nodes.string_call.call_args_list[0].args,
                         ("authorize", mock.ANY))
        nodes.set_system_enabled.assert_not_called()

    def test_authorization_loads_secret_file_and_license(self):
        import device

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "robo.license").write_text('{"license":"test"}', encoding="utf-8")
            (root / "robo_auth.json").write_text(json.dumps({
                "appid": "app",
                "api_key": "key",
                "api_secret": "secret",
                "device_id": "device",
                "license_file": "robo.license",
            }), encoding="utf-8")
            nodes = object.__new__(device.U1Nodes)
            nodes.config = {}
            nodes.string_call = mock.Mock(return_value={"ok": True, "code": "OK", "data": {"authorized": True}})
            nodes.set_system_enabled = mock.Mock(return_value={"enabled": False})
            with mock.patch.dict(os.environ, {"U1_PRO_AUTH_FILE": str(root / "robo_auth.json")}, clear=False):
                nodes.initialize_robot()
            payload = nodes.string_call.call_args_list[0].args[1]
            self.assertEqual(payload["appid"], "app")
            self.assertEqual(payload["license"], '{"license":"test"}')

    def test_authorization_fails_closed_for_missing_credentials(self):
        import device

        nodes = object.__new__(device.U1Nodes)
        nodes.config = {}
        nodes.string_call = mock.Mock()
        with mock.patch.dict(os.environ, {}, clear=True), self.assertRaisesRegex(RuntimeError, "missing fields"):
            nodes.initialize_robot()
        nodes.string_call.assert_not_called()

    def test_authorization_fails_closed_for_malformed_auth_file(self):
        import device

        with tempfile.TemporaryDirectory() as directory:
            auth_path = Path(directory) / "robo_auth.json"
            auth_path.write_text("not json", encoding="utf-8")
            nodes = object.__new__(device.U1Nodes)
            nodes.config = {}
            nodes.string_call = mock.Mock()
            with mock.patch.dict(os.environ, {"U1_PRO_AUTH_FILE": str(auth_path)}, clear=True):
                with self.assertRaisesRegex(RuntimeError, "missing fields"):
                    nodes.initialize_robot()
            nodes.string_call.assert_not_called()

    def test_authorization_fails_closed_for_rejected_vendor_response(self):
        import device

        nodes = types.SimpleNamespace(
            config={"auth": {key: "present" for key in ("appid", "api_key", "api_secret", "device_id", "license")}},
            string_call=mock.Mock(return_value={"ok": False, "code": "AUTHORIZE_FAILED", "data": {}}),
        )
        with self.assertRaisesRegex(RuntimeError, "authorization was rejected"):
            device.U1Nodes.initialize_robot(nodes)

    def test_authorization_failure_does_not_disable_wakeup_or_expose_plugins(self):
        import device

        def fail_authorization():
            raise RuntimeError("U1 Pro authorization was rejected")

        nodes = types.SimpleNamespace(
            config={"auth": {key: "present" for key in ("appid", "api_key", "api_secret", "device_id", "license")}},
            namespace="test",
            mic_topic="/test/mic/audio",
            add_playback_listener=lambda listener: None,
            close=mock.Mock(),
            string_call=mock.Mock(return_value={"ok": False, "code": "AUTHORIZE_FAILED", "data": {}}),
            trigger_call=mock.Mock(return_value={"code": "UNAUTHORIZED", "data": {"authorized": False}}),
            initialize_robot=fail_authorization,
        )
        ros = mock.Mock()
        with mock.patch.object(device, "U1Nodes", return_value=nodes):
            with self.assertRaisesRegex(RuntimeError, "authorization was rejected"):
                device.build_plugins({}, "test", ros)
        nodes.string_call.assert_not_called()
        nodes.close.assert_called_once_with()
        ros.shutdown.assert_called_once_with()

    def test_startup_fails_if_an_enabled_behavior_cannot_be_disabled(self):
        import device

        nodes = types.SimpleNamespace(
            config={},
            trigger_call=mock.Mock(return_value={"code": "OK", "data": {"authorized": True}}),
            get_system_enabled=mock.Mock(return_value={"code": "OK", "data": {"enabled": True}}),
            set_system_enabled=mock.Mock(side_effect=RuntimeError("vendor switch unavailable")),
        )
        with self.assertRaisesRegex(RuntimeError, "vendor switch unavailable"):
            device.U1Nodes.initialize_robot(nodes)
        nodes.set_system_enabled.assert_called_once_with("wakeup_enabled", False)

    def test_startup_accepts_rejected_redundant_disable_when_state_is_off(self):
        import device

        nodes = types.SimpleNamespace(
            config={},
            trigger_call=mock.Mock(return_value={"code": "OK", "data": {"authorized": True}}),
            get_system_enabled=mock.Mock(side_effect=[
                {"code": "OK", "data": {"enabled": False}},
                {"code": "OK", "data": {"enabled": False}},
                {"code": "OK", "data": {"enabled": True}},
                {"code": "OK", "data": {"enabled": False}},
            ]),
            set_system_enabled=mock.Mock(side_effect=RuntimeError("SET_VISION_ENABLED_FAILED")),
        )
        device.U1Nodes.initialize_robot(nodes)
        nodes.set_system_enabled.assert_called_once_with("vision_enabled", False)

    def test_acp_error_log_escapes_action_id(self):
        import device

        with mock.patch.object(device.urllib.request, "urlopen", side_effect=RuntimeError("transport details")):
            output = io.StringIO()
            with redirect_stdout(output):
                device._acp_notify("request\nforged", "error", {})
        self.assertIn(r"action_id=request\nforged", output.getvalue())
        self.assertNotIn("transport details", output.getvalue())

    def test_video_frame_conversion_strips_step_padding(self):
        import device

        metadata = {"width": 2, "height": 2, "step": 8, "encoding": "rgb8"}
        payload = bytes((255, 0, 0, 0, 255, 0, 99, 99,
                         0, 0, 255, 255, 255, 255, 88, 88))
        jpeg = device._jpeg_from_frame(payload, metadata)
        self.assertTrue(jpeg.startswith(b"\xff\xd8\xff"))

    def test_video_frame_conversion_supports_yuy2_encoding(self):
        import device

        metadata = {"width": 2, "height": 2, "step": 4, "encoding": "yuv422_yuy2"}
        payload = bytes((100, 128, 150, 128, 80, 128, 120, 128))
        jpeg = device._jpeg_from_frame(payload, metadata)
        self.assertTrue(jpeg.startswith(b"\xff\xd8\xff"))

    def test_mic_converts_sdk_shared_memory_payload_to_pcm_chunk(self):
        import device

        publisher = FakePublisher()
        nodes = types.SimpleNamespace(
            _mic_forwarding=True,
            _mic_frames=0,
            _mic_frame_event=threading.Event(),
            AudioChunk=FakeAudioChunk,
            _mic_publisher=publisher,
            _audio_header=lambda: types.SimpleNamespace(
                stamp=types.SimpleNamespace(sec=0, nanosec=0), frame_id=""),
        )
        device.U1Nodes._publish_mic_frame(nodes, b"\x01\x02\x03\x04", {}, 1_000_000_002)
        self.assertEqual(len(publisher.messages), 1)
        self.assertEqual(publisher.messages[0].format, "audio/pcm-16k")
        self.assertEqual(publisher.messages[0].data, [1, 2, 3, 4])
        self.assertEqual(publisher.messages[0].header.stamp.sec, 1)
        self.assertEqual(publisher.messages[0].header.stamp.nanosec, 2)

    def test_mic_sources_are_mutually_exclusive(self):
        import device

        publisher = FakePublisher()
        nodes = types.SimpleNamespace(
            _mic_forwarding=True,
            _mic_source="sdk",
            _mic_source_lock=threading.Lock(),
            _mic_frames=0,
            _mic_frame_event=threading.Event(),
            AudioChunk=FakeAudioChunk,
            _mic_publisher=publisher,
            _audio_header=lambda: types.SimpleNamespace(
                stamp=types.SimpleNamespace(sec=0, nanosec=0), frame_id=""),
        )
        message = types.SimpleNamespace(data=[1, 2, 3, 4], sample_rate=16000, channels=1, sample_format="S16LE")
        device.U1Nodes._mic_topic_callback(nodes, message)
        self.assertEqual(publisher.messages, [])
        device.U1Nodes._publish_mic_frame(nodes, b"\x01\x02", {}, 1)
        self.assertEqual(len(publisher.messages), 1)

    def test_mic_sdk_wins_when_topic_arrives_first(self):
        import device

        publisher = FakePublisher()
        nodes = types.SimpleNamespace(
            _mic_forwarding=True,
            _mic_source=None,
            _mic_source_lock=threading.Lock(),
            _mic_pending_topic=None,
            _mic_source_timer=None,
            _mic_frames=0,
            _mic_frame_event=threading.Event(),
            AudioChunk=FakeAudioChunk,
            _mic_publisher=publisher,
            _audio_header=lambda: types.SimpleNamespace(
                stamp=types.SimpleNamespace(sec=0, nanosec=0), frame_id=""),
        )
        message = types.SimpleNamespace(
            data=[1, 2, 3, 4], sample_rate=16000, channels=1, sample_format="S16LE",
            header=types.SimpleNamespace())

        device.U1Nodes._mic_topic_callback(nodes, message)
        self.assertEqual(nodes._mic_source, None)
        device.U1Nodes._publish_mic_frame(nodes, b"\x05\x06", {}, 1)

        self.assertEqual(nodes._mic_source, "sdk")
        self.assertEqual(len(publisher.messages), 1)
        self.assertEqual(publisher.messages[0].data, [5, 6])

    def test_expression_and_head_call_deployed_sdk_motion_service(self):
        import device

        nodes = FakeNodes()
        expression = device.ExpressionPlugin(device.AudioPlugin(nodes))
        result = expression.dispatch("play", {"name": "smile"})
        self.assertEqual(result["state"], "queued")
        self.assertEqual(expression.audio._active["vendor_uuid"], "adapter-1")
        expression.audio._on_playback_state({"uuid": "adapter-1", "phase": "result",
                                              "success": True, "state_name": "COMPLETED"})
        head = device.HeadPlugin(expression.audio)
        result = head.dispatch("play", {"name": "shake"})
        self.assertEqual(result["state"], "queued")
        self.assertEqual(expression.audio._active["vendor_uuid"], "adapter-2")
        self.assertEqual([name for name, _params in nodes.string_calls],
                         ["play_action", "play_action"])
        self.assertEqual([params["action"] for _name, params in nodes.string_calls], ["A007", "A011"])
        self.assertTrue(all(params["uuid"] for _name, params in nodes.string_calls))

    def test_video_stream_enables_distinct_eye_topics_and_closes(self):
        import device

        subscriptions = []
        def subscribe(_msg_type, topic, callback, _qos):
            subscriptions.append(topic)
            frame = types.SimpleNamespace(
                width=1, height=1, step=3, encoding="rgb8", data=[255, 0, 0],
                header=types.SimpleNamespace(
                    frame_id=topic.rsplit("/", 2)[-2],
                    stamp=types.SimpleNamespace(sec=1, nanosec=2)))
            callback(frame)
            return f"sub:{topic}"

        nodes = types.SimpleNamespace(
            namespace="test",
            core=types.SimpleNamespace(create_publisher=lambda *args: FakePublisher()),
            CompressedImage=sys.modules["sensor_msgs.msg"].CompressedImage,
            Image6m=object,
            audio_device=types.SimpleNamespace(
                create_subscription=subscribe,
                destroy_subscription=mock.Mock()),
            _sensor_qos=object(),
            open_video=mock.Mock(return_value={"stream": {
                "state": "OPEN", "path": "/tmp/u1-video", "frame_payload_size": 8,
                "max_frames": 2}}),
            video_metadata=mock.Mock(return_value={"frame_id": "u1-camera"}),
            close_video=mock.Mock(return_value={"state": "closed"}),
        )
        left = device.EyeCameraPlugin(nodes, "left")
        right = device.EyeCameraPlugin(nodes, "right")
        class Reader:
            def __init__(self, config, metadata_getter, callback):
                self.callback = callback

            def start(self):
                pass

            def stop(self):
                pass

        with mock.patch.object(device, "VideoSharedMemoryReader", Reader):
            self.assertEqual(left.start()["state"], "running")
            self.assertEqual(right.start()["state"], "running")
            self.assertEqual(left._frames, 1)
            self.assertEqual(right._frames, 1)
            self.assertEqual(subscriptions, [
                "/sensor/camera/left_eye/color/raw",
                "/sensor/camera/right_eye/color/raw",
            ])
            left._on_shared_frame(b"\xff\xd8\xffjpeg", {"frame_id": "left_eye"}, 7)
            right._on_shared_frame(b"\xff\xd8\xffjpeg", {"frame_id": "left_eye"}, 7)
            self.assertIsNotNone(left.wait_for_jpeg(after_sequence=1, timeout_s=1.0)[0])
            self.assertEqual(left._frames, 2)
            self.assertEqual(right._frames, 1)
            left.stop()
            right.stop()
        self.assertEqual(nodes.open_video.call_count, 2)
        self.assertEqual(nodes.close_video.call_count, 2)

    def test_video_sdk_stream_is_reference_counted(self):
        import device

        nodes = object.__new__(device.U1Nodes)
        nodes._video_users = 0
        nodes._video_stream = {}
        nodes._video_lock = threading.Lock()
        nodes.trigger_call = mock.Mock(side_effect=[
            {"ok": True, "data": {"path": "/tmp/robo/ipc/video.stream",
                                   "frame_payload_size": 8388608, "max_frames": 8}},
            {"ok": True, "data": {"state": "OPEN"}},
            {"ok": True},
        ])
        first = nodes.open_video()
        second = nodes.open_video()
        self.assertEqual(first["stream"]["path"], second["stream"]["path"])
        self.assertEqual(nodes._video_users, 2)
        self.assertEqual(nodes.trigger_call.call_args_list, [mock.call("video_open"),
                                                              mock.call("video_state")])
        self.assertEqual(nodes.close_video(), {"state": "open", "users": 1})
        self.assertEqual(nodes.trigger_call.call_count, 2)
        self.assertEqual(nodes.close_video(), {"state": "closed", "users": 0, "vendor": {"ok": True}})
        self.assertEqual(nodes.trigger_call.call_args_list[-1], mock.call("video_close"))

    def test_lifecycle_start_does_not_repeat_robot_initialization(self):
        import device

        nodes = mock.Mock()
        lifecycle = device._LifecyclePlugin(nodes)
        lifecycle.start()
        nodes.initialize_robot.assert_not_called()

    def test_tts_stop_interrupts_vendor_playback(self):
        import device

        nodes = FakeNodes()
        plugin = device.AudioPlugin(nodes)
        self.assertEqual(plugin.dispatch("start", {}), {"state": "ready"})
        plugin.dispatch("speak", {"text": "hello"})
        with mock.patch.object(device, "_acp_notify"):
            result = plugin.dispatch("stop", {})
        self.assertEqual(nodes.interrupts, 1)
        self.assertEqual(result["state"], "idle")
        self.assertFalse(plugin.running)

    def test_tts_rejected_request_clears_active_action_and_notifies_acp(self):
        import device

        nodes = FakeNodes()
        nodes.string_call = mock.Mock(return_value={
            "code": "OK", "data": {"accepted": False, "code": 17}, "message": "vendor busy"})
        plugin = device.AudioPlugin(nodes)
        with mock.patch.object(device, "_acp_notify") as notify:
            with self.assertRaisesRegex(RuntimeError, "vendor busy"):
                plugin.dispatch("speak", {"text": "hello", "action_id": "rejected-1"})
        self.assertIsNone(plugin._active)
        notify.assert_called_once_with(
            "rejected-1", "error",
            {"state": "error", "message": "vendor busy", "action_id": "rejected-1"},
            "tts",
        )

    def test_vendor_failure_envelopes_are_detected(self):
        import device

        self.assertTrue(device._vendor_request_failed({"code": "BUSY"}))
        self.assertTrue(device._vendor_request_failed({
            "code": "OK", "data": {"accepted": False, "code": 17}}))
        self.assertFalse(device._vendor_request_failed({
            "code": "OK", "data": {"accepted": True, "code": 0}}))

    def test_tts_idle_stop_is_stable(self):
        import device

        plugin = device.AudioPlugin(FakeNodes())
        self.assertEqual(plugin.dispatch("stop", {}), {"state": "idle"})

    def test_tts_interrupt_is_an_explicit_alias_for_stop(self):
        import device

        nodes = FakeNodes()
        plugin = device.AudioPlugin(nodes)
        plugin.dispatch("speak", {"text": "hello"})
        with mock.patch.object(device, "_acp_notify"):
            result = plugin.dispatch("interrupt", {})
        self.assertEqual(result["state"], "idle")
        self.assertEqual(nodes.interrupts, 1)

    def test_tts_schema_has_completion_contract(self):
        import device

        tool = device.AudioPlugin(FakeNodes()).get_tool()
        schema = tool["inputSchema"]
        self.assertEqual(tool["name"], "tts")
        self.assertEqual(schema["properties"]["action"]["enum"], ["start", "speak", "interrupt", "stop", "info"])
        self.assertEqual(schema["x-completion"]["actions"], ["speak"])
        self.assertEqual(schema["x-resource"], device.VENDOR_ACTION_RESOURCE)

    def test_head_card_uses_readable_preset_names(self):
        import device

        nodes = FakeNodes()
        head = device.HeadPlugin(device.AudioPlugin(nodes))
        head_schema = head.get_tool()["inputSchema"]
        self.assertEqual(head_schema["x-completion"]["actions"], ["play"])
        self.assertEqual(head_schema["properties"]["name"]["enum"],
                         ["look_down", "look_up", "nod", "shake", "tilt"])
        result = head.dispatch("play", {"name": "tilt"})
        self.assertEqual(result["state"], "queued")

    def test_system_switch_cards_use_documented_vendor_services(self):
        import device

        nodes = mock.Mock()
        nodes.string_call.return_value = {"ok": True}
        nodes.trigger_call.side_effect = [
            {"code": "OK", "data": {"enabled": False}},
            {"code": "OK", "data": {"enabled": False}},
        ]
        nodes.get_system_enabled.return_value = {"code": "OK", "data": {"enabled": False}}
        wakeup = device._SystemSwitchPlugin(nodes, "wakeup_control", "wakeup_enabled", "wakeup_enabled_state", "wakeup")
        vision = device._SystemSwitchPlugin(nodes, "visual_follow_control", "vision_enabled", "vision_enabled_state", "vision")
        self.assertEqual(device.U1Nodes.set_system_enabled(nodes, "wakeup_enabled", False), {
            "ok": True, "requested": False, "enabled": False,
            "state": {"code": "OK", "data": {"enabled": False}},
        })
        self.assertEqual(vision.dispatch("status", {}), {"code": "OK", "data": {"enabled": False}})
        self.assertEqual(wakeup.dispatch("start", {}), {"state": "ready"})
        self.assertEqual(wakeup.dispatch("stop", {}), {"state": "idle"})
        controls = device.SystemControlsPlugin(nodes)
        all_state = controls.dispatch("status", {"control": "all"})
        self.assertEqual(set(all_state), {"wakeup", "wakeup_followup", "visual_behavior"})
        nodes.string_call.assert_called_once_with("wakeup_enabled", {"enabled": False})
        nodes.get_system_enabled.assert_has_calls([
            mock.call("wakeup_enabled_state"), mock.call("vision_enabled_state"),
        ])

    def test_system_switch_accepts_successful_business_state_with_false_transport_flag(self):
        import device

        nodes = mock.Mock()
        nodes.string_call.return_value = {"ok": True}
        nodes.get_system_enabled.return_value = {
            "success": False, "code": "OK", "data": {"enabled": False},
        }
        self.assertEqual(device.U1Nodes.set_system_enabled(nodes, "vision_enabled", False)["enabled"], False)

    def test_speaker_enables_stereo_output_before_subscribing(self):
        import device

        nodes = object.__new__(device.U1Nodes)
        nodes._speaker_subscription = None
        nodes._speaker_uuid = ""
        nodes._speaker_frames = 0
        nodes._speaker_enabled = False
        nodes._audio_service_lock = threading.Lock()
        nodes._audio_qos = object()
        nodes._speaker_qos = object()
        nodes._speaker_forwarding = False
        nodes._speaker_enable_client = FakeAudioEnableClient()
        nodes._speaker_enable_request_type = type("Request", (), {})
        nodes.AudioInfo = type("AudioInfo", (), {})
        nodes.AudioChunk = object
        nodes.close_speaker_subscription = lambda: None
        nodes._start_pulse_output = lambda: False
        nodes.core = types.SimpleNamespace(create_subscription=mock.Mock(return_value="subscription"))
        nodes.AudioChunk = object
        result = nodes.connect_speaker("/tts/audio")
        self.assertEqual(len(nodes._speaker_enable_client.requests), 1)
        request = nodes._speaker_enable_client.requests[0]
        self.assertTrue(request.enable)
        self.assertEqual(request.info.channels, 2)
        self.assertEqual(request.info.sample_rate, 16000)
        self.assertEqual(request.info.sample_format, "S16LE")
        nodes.core.create_subscription.assert_called_once()
        self.assertEqual(nodes.core.create_subscription.call_args.args[1], "/tts/audio")
        self.assertEqual(result["input_topic"], "/tts/audio")
        self.assertTrue(nodes._speaker_forwarding)

    def test_speaker_rejects_start_when_no_output_path_is_available(self):
        import device

        nodes = object.__new__(device.U1Nodes)
        nodes._speaker_subscription = None
        nodes._speaker_uuid = ""
        nodes._speaker_frames = 0
        nodes._speaker_enabled = False
        nodes._speaker_enable_client = FakeAudioEnableClient(code=7)
        nodes._speaker_enable_request_type = type("Request", (), {})
        nodes.AudioInfo = type("AudioInfo", (), {})
        nodes.AudioChunk = object
        nodes._audio_qos = object()
        nodes._speaker_qos = object()
        nodes.close_speaker_subscription = lambda: None
        nodes._start_pulse_output = lambda: False
        nodes.core = types.SimpleNamespace(create_subscription=mock.Mock())
        with self.assertRaisesRegex(RuntimeError, "no verified output path"):
            nodes.connect_speaker("/tts/audio")
        nodes.core.create_subscription.assert_not_called()
        self.assertFalse(nodes._speaker_forwarding)

    def test_tts_uses_documented_play_text_payload(self):
        import device

        nodes = FakeNodes()
        plugin = device.AudioPlugin(nodes)
        plugin.start()
        action = plugin.dispatch("speak", {"text": "hello", "action_id": "request-1"})
        self.assertEqual(action["state"], "queued")
        self.assertEqual(nodes.string_calls[0][0], "play_text")
        self.assertEqual(nodes.string_calls[0][1]["text"], "hello")
        vendor_uuid = nodes.string_calls[0][1]["uuid"]
        self.assertTrue(vendor_uuid)
        self.assertNotEqual(vendor_uuid, "request-1")
        self.assertEqual(plugin._active["vendor_uuid"], "adapter-1")

    def test_playback_result_completes_only_matching_active_action(self):
        import device

        nodes = FakeNodes()
        plugin = device.AudioPlugin(nodes)
        plugin.start()
        plugin.dispatch("speak", {"text": "hello", "action_id": "request-2"})
        vendor_uuid = plugin._active["vendor_uuid"]
        with mock.patch.object(device, "_acp_notify") as notify:
            plugin._on_playback_state({"uuid": "old", "phase": "result", "success": True, "state_name": "COMPLETED"})
            notify.assert_not_called()
            plugin._on_playback_state({"uuid": vendor_uuid, "phase": "feedback", "success": True, "state_name": "COMPLETED"})
            notify.assert_not_called()
            plugin._on_playback_state({"code": "EVENT", "data": {"uuid": vendor_uuid, "phase": "result", "success": True, "state": "COMPLETED", "message": "x" * 1000, "unexpected": "drop"}})
            notify.assert_called_once()
            self.assertEqual(notify.call_args.args[1], "completed")
            self.assertEqual(notify.call_args.args[3], "tts")
            playback = notify.call_args.args[2]["playback"]
            self.assertEqual(playback["message"], "x" * 512)
            self.assertNotIn("unexpected", playback)

    def test_speaker_callback_drops_audio_after_stop(self):
        import device

        publisher = FakePublisher()
        nodes = types.SimpleNamespace(
            _speaker_forwarding=True,
            _speaker_frames=0,
            AudioOutData=FakeAudioOutData,
            _speaker_uuid="u1-test",
            _speaker_publisher=publisher,
        )
        message = types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="input", stamp=types.SimpleNamespace(sec=12, nanosec=34)),
            format=device.AUDIO_FORMAT,
            data=[1, 0, 2, 0],
        )
        device.U1Nodes._speaker_callback(nodes, message)
        nodes._speaker_forwarding = False
        device.U1Nodes._speaker_callback(nodes, message)
        self.assertEqual(len(publisher.messages), 1)
        self.assertIs(publisher.messages[0].header, message.header)
        self.assertEqual(publisher.messages[0].data.data, [1, 0, 1, 0, 2, 0, 2, 0])

    def test_speaker_pulse_queue_applies_backpressure_then_continues(self):
        import device

        nodes = types.SimpleNamespace(
            _speaker_forwarding=True,
            _speaker_frames=0,
            _speaker_audio_blocks_dropped=0,
            _speaker_use_pulse=True,
            _speaker_audio_queue=device.queue.Queue(maxsize=2),
            _speaker_process=types.SimpleNamespace(poll=lambda: None),
            _speaker_audio_thread=types.SimpleNamespace(is_alive=lambda: True),
            _speaker_writer_last_progress=device.time.monotonic(),
            _speaker_publisher=FakePublisher(),
        )
        for value in (1, 2):
            message = types.SimpleNamespace(
                format=device.AUDIO_FORMAT,
                data=[value, 0],
            )
            device.U1Nodes._speaker_callback(nodes, message)

        enqueue_done = threading.Event()

        def enqueue_last_block():
            message = types.SimpleNamespace(format=device.AUDIO_FORMAT, data=[3, 0])
            device.U1Nodes._speaker_callback(nodes, message)
            enqueue_done.set()

        producer = threading.Thread(target=enqueue_last_block)
        producer.start()
        self.assertFalse(enqueue_done.wait(timeout=0.05))
        self.assertEqual(nodes._speaker_audio_queue.get(timeout=0.1), bytes([1, 0]))
        self.assertTrue(enqueue_done.wait(timeout=0.5))
        producer.join(timeout=0.5)

        self.assertEqual(list(nodes._speaker_audio_queue.queue), [bytes([2, 0]), bytes([3, 0])])
        self.assertEqual(nodes._speaker_frames, 3)
        self.assertEqual(nodes._speaker_audio_blocks_dropped, 0)
        self.assertTrue(nodes._speaker_forwarding)

    def test_speaker_stops_forwarding_when_writer_stalls(self):
        import device

        nodes = types.SimpleNamespace(
            _speaker_forwarding=True,
            _speaker_audio_blocks_dropped=0,
            _speaker_audio_queue=device.queue.Queue(maxsize=1),
            _speaker_process=types.SimpleNamespace(poll=lambda: None),
            _speaker_audio_thread=types.SimpleNamespace(is_alive=lambda: True),
            _speaker_writer_last_progress=(
                device.time.monotonic() - device.SPEAKER_WRITER_STALL_TIMEOUT - 1),
        )
        nodes._speaker_audio_queue.put(b"queued")

        device.U1Nodes._enqueue_speaker_block(nodes, b"incoming")

        self.assertFalse(nodes._speaker_forwarding)
        self.assertEqual(nodes._speaker_audio_blocks_dropped, 1)
        self.assertIn("stopped making progress", nodes._speaker_playback_error)

    def test_speaker_accepts_audio_after_idle_writer_wait(self):
        import device

        nodes = types.SimpleNamespace(
            _speaker_forwarding=True,
            _speaker_audio_blocks_dropped=0,
            _speaker_audio_queue=device.queue.Queue(maxsize=1),
            _speaker_process=types.SimpleNamespace(poll=lambda: None),
            _speaker_audio_thread=types.SimpleNamespace(is_alive=lambda: True),
            _speaker_writer_last_progress=(
                device.time.monotonic() - device.SPEAKER_WRITER_STALL_TIMEOUT - 1),
        )

        device.U1Nodes._enqueue_speaker_block(nodes, b"first audio")

        self.assertTrue(nodes._speaker_forwarding)
        self.assertEqual(nodes._speaker_audio_queue.get_nowait(), b"first audio")
        self.assertEqual(nodes._speaker_audio_blocks_dropped, 0)

    def test_speaker_pulse_blocks_are_40ms_and_preserve_pcm_bytes(self):
        import device

        payload = bytes(index % 256 for index in range(device.SPEAKER_BLOCK_BYTES + 320))
        nodes = types.SimpleNamespace(
            _speaker_forwarding=True,
            _speaker_frames=0,
            _speaker_use_pulse=True,
            _speaker_audio_queue=device.queue.Queue(),
            _speaker_process=types.SimpleNamespace(poll=lambda: None),
            _speaker_audio_thread=types.SimpleNamespace(is_alive=lambda: True),
            _speaker_publisher=FakePublisher(),
        )
        message = types.SimpleNamespace(format=device.AUDIO_FORMAT, data=payload)

        device.U1Nodes._speaker_callback(nodes, message)

        blocks = list(nodes._speaker_audio_queue.queue)
        self.assertEqual([len(block) for block in blocks], [device.SPEAKER_BLOCK_BYTES, 320])
        self.assertEqual(b"".join(blocks), payload)
        self.assertEqual(device.SPEAKER_BLOCK_MS, 40)

    def test_speaker_pulse_writer_failure_stops_forwarding_without_blocking(self):
        import device

        class BrokenPipe:
            def write(self, payload):
                raise BrokenPipeError("sink disconnected")

            def flush(self):
                pass

        process = types.SimpleNamespace(stdin=BrokenPipe(), poll=lambda: None)
        nodes = types.SimpleNamespace(
            _speaker_process=process,
            _speaker_writer_stop=threading.Event(),
            _speaker_forwarding=True,
            _speaker_audio_queue=device.queue.Queue(),
            _speaker_audio_thread=None,
        )
        nodes._speaker_audio_queue.put(b"pcm")

        device.U1Nodes._pulse_writer(nodes)

        self.assertFalse(nodes._speaker_forwarding)
        self.assertIn("paplay write failed", nodes._speaker_playback_error)
        plugin = device.SpeakerPlugin(types.SimpleNamespace(
            _speaker_frames=1,
            _speaker_audio_queue=nodes._speaker_audio_queue,
            _speaker_audio_blocks_dropped=0,
            _speaker_use_pulse=True,
            _speaker_process=process,
            _speaker_playback_error=nodes._speaker_playback_error,
        ))
        plugin.running = True
        self.assertEqual(plugin.dispatch("info", {})["state"], "error")
        nodes._speaker_audio_queue = device.queue.Queue(maxsize=1)
        nodes._speaker_audio_queue.put(b"stale")
        device.U1Nodes._enqueue_speaker_block(nodes, b"next")
        self.assertEqual(nodes._speaker_audio_queue.get_nowait(), b"stale")

    def test_speaker_uses_pulse_server_environment_override(self):
        import device

        process = mock.Mock()
        process.poll.return_value = None
        nodes = object.__new__(device.U1Nodes)
        nodes.config = {"speaker_pulse_server": "tcp:configured:1111"}
        nodes._speaker_process = None
        with mock.patch.dict(device.os.environ, {"PULSE_SERVER": "tcp:environment:2222"}), \
                mock.patch.object(device.shutil, "which", return_value="/usr/bin/paplay"), \
                mock.patch.object(device.subprocess, "Popen", return_value=process) as popen:
            self.assertTrue(device.U1Nodes._start_pulse_output(nodes))
            args = popen.call_args.args[0]
            self.assertEqual(args[args.index("--server") + 1], "tcp:environment:2222")
            self.assertEqual(popen.call_args.kwargs["env"]["PULSE_SERVER"], "tcp:environment:2222")
            device.U1Nodes._stop_pulse_output(nodes)

    def test_speaker_callback_rejects_non_pcm_input(self):
        import device

        publisher = FakePublisher()
        nodes = types.SimpleNamespace(
            _speaker_forwarding=True,
            AudioOutData=FakeAudioOutData,
            _speaker_uuid="u1-test",
            _speaker_publisher=publisher,
        )
        message = types.SimpleNamespace(
            header=types.SimpleNamespace(),
            format="audio/opus",
            data=[1, 2, 3],
        )
        device.U1Nodes._speaker_callback(nodes, message)
        self.assertEqual(publisher.messages, [])

    def test_driver_yaml_cards_match_plugins_and_dockerfile_copies_face_play(self):
        import device
        import yaml

        driver_doc = yaml.safe_load(Path(__file__).with_name("driver.yaml").read_text(encoding="utf-8"))
        dockerfile = Path(__file__).with_name("Dockerfile").read_text(encoding="utf-8")
        self.assertIn("face_play.py", dockerfile)

        nodes = types.SimpleNamespace(
            namespace="test",
            mic_topic="/test/mic/audio",
            add_playback_listener=lambda listener: None,
            initialize_robot=mock.Mock(),
        )
        with mock.patch.object(device, "U1Nodes", return_value=nodes):
            plugins = device.build_plugins({}, "test", object())
        declared = [(item["name"], item["type"]) for item in driver_doc["cards"]]
        built = [
            (plugin.get_tool()["name"], plugin.get_tool()["type"])
            for plugin in plugins
            if hasattr(plugin, "get_tool")
        ]
        self.assertEqual(declared, built)
        self.assertIn(("face_play", "actuator"), declared)

    def test_face_play_tool_schema_and_hooks_contract(self):
        import device
        import face_play as u1_face_play

        audio = device.AudioPlugin(FakeNodes())
        plugin = _make_face_play(device, audio)
        definition = plugin.get_tool()
        schema = definition["inputSchema"]

        self.assertEqual(definition["name"], "face_play")
        self.assertEqual(definition["type"], "actuator")
        self.assertEqual(schema["x-resource"], device.VENDOR_ACTION_RESOURCE)
        self.assertEqual(schema["x-completion"], {"actions": ["play"], "timeout": 120})
        self.assertNotIn("effect", schema["properties"]["action"]["enum"])
        self.assertNotIn("effect", schema.get("x-action-params", {}))
        self.assertEqual(
            schema["x-hooks"],
            {hook: {"action": "effect", "params": {"hook_id": hook}} for hook in u1_face_play.HOOKS},
        )

        config_props = definition["configSchema"]["properties"]
        self.assertIn("auto_enabled", config_props)
        self.assertIn("cooldown_sec", config_props)
        self.assertIn("manual_hold_sec", config_props)
        for hook in u1_face_play.HOOKS:
            self.assertEqual(config_props[hook]["enum"][0], "off")
            self.assertIn("smile", config_props[hook]["enum"])

        # When the firmware motion catalog is empty, `name` omits empty `enum` arrays.
        empty_plugin = _make_face_play(device, audio, motion_catalog={}, catalog_available=True)
        empty_name_prop = empty_plugin.get_tool()["inputSchema"]["properties"]["name"]
        self.assertNotIn("enum", empty_name_prop)

    def test_face_play_auto_hooks_yield_to_manual_and_sibling_actions(self):
        import device

        clock = [100.0]
        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes, clock=lambda: clock[0])
        face_play = _make_face_play(device, audio, clock=lambda: clock[0], schedule=lambda d, cb: None)
        head = device.HeadPlugin(audio)
        tts = audio

        # Boot-time plugin.start() returns ready without activating Canvas x-hooks.
        self.assertEqual(face_play.start(), {"state": "ready"})
        skipped = face_play.dispatch("effect", {"hook_id": "on_thinking"})
        self.assertEqual(skipped, {"state": "skipped", "reason": "card_not_started"})
        self.assertEqual(nodes.string_calls, [])

        # Canvas start enables x-hooks; auto playback never emits bogus ACP completions.
        started = face_play.dispatch("start", {"instance_id": "canvas-1"})
        self.assertEqual(started["state"], "ready")
        self.assertTrue(started["canvas_active"])

        playing = face_play.dispatch("effect", {"hook_id": "on_thinking"})
        self.assertEqual(playing["state"], "playing")
        self.assertEqual(nodes.string_calls[-1][1]["action"], "A029")
        auto_uuid = audio._active["vendor_uuid"]
        with mock.patch.object(device, "_acp_notify") as notify:
            audio._on_playback_state({
                "uuid": auto_uuid,
                "phase": "result",
                "success": True,
                "state_name": "COMPLETED",
            })
            notify.assert_not_called()
        self.assertIsNone(face_play.arbiter.showing)

        # Start another auto face, then preempt it with a sibling manual card (`head.play`).
        clock[0] += 5.0
        self.assertEqual(face_play.dispatch("effect", {"hook_id": "on_thinking"})["state"], "playing")
        self.assertEqual(face_play.arbiter.showing, "on_thinking")
        queued_head = head.dispatch("play", {"name": "nod", "action_id": "head-1"})
        self.assertEqual(queued_head["state"], "queued")
        self.assertEqual(nodes.interrupts, 1)
        self.assertIsNone(face_play.arbiter.showing)

        # `face_play.cancel` / `stop` must NOT interrupt an active sibling `head` or `tts` action.
        cancelled = face_play.dispatch("cancel", {})
        self.assertFalse(cancelled["interrupted"])
        self.assertEqual(nodes.interrupts, 1)
        self.assertEqual(audio._active["tool_name"], "head")

        with mock.patch.object(device, "_acp_notify") as notify:
            audio._on_playback_state({
                "uuid": audio._active["vendor_uuid"],
                "phase": "result",
                "success": True,
                "state_name": "COMPLETED",
            })
            notify.assert_called_once()
            self.assertEqual(notify.call_args.args[:2], ("head-1", "completed"))

        # Manual hold after `head.play` suppresses automatic hooks for `manual_hold_sec` (10s).
        clock[0] += 2.0
        self.assertEqual(
            face_play.dispatch("effect", {"hook_id": "on_speaking"}),
            {"state": "skipped", "reason": "manual_hold"},
        )

        # Manual `face_play.play` always works, reports ACP completion/cancellation, and owns its stop.
        manual = face_play.dispatch("play", {"name": "smile", "action_id": "fp-manual-1"})
        self.assertEqual(manual["state"], "queued")
        self.assertEqual(face_play.arbiter.showing, "manual")
        with mock.patch.object(device, "_acp_notify") as notify:
            stopped = face_play.dispatch("cancel", {})
            self.assertTrue(stopped["interrupted"])
            notify.assert_called_once_with(
                "fp-manual-1",
                "cancelled",
                {"state": "cancelled", "action_id": "fp-manual-1"},
                "face_play",
            )
        self.assertEqual(nodes.interrupts, 2)

        # Check `list`, `config`, and `info` while active, and ensure `stop` does not kill `tts`.
        listing = face_play.dispatch("list", {})
        self.assertEqual(
            len(listing["expressions"]),
            len(device.ExpressionPlugin.EXPRESSIONS) + len(device.HeadPlugin.HEAD_ACTIONS),
        )
        self.assertGreaterEqual(len(listing["combos"]), 8)
        cfg_res = face_play.dispatch("config", {"on_hearing": "gaze", "cooldown_sec": 3.0})
        self.assertEqual(cfg_res["config"]["effects"]["on_hearing"], "gaze")
        self.assertEqual(cfg_res["config"]["cooldown_sec"], 3.0)

        tts.dispatch("speak", {"text": "你好", "action_id": "tts-1"})
        stopped_card = face_play.dispatch("stop", {"instance_id": "canvas-1"})
        self.assertEqual(stopped_card, {"state": "idle", "interrupted": False})
        self.assertEqual(audio._active["tool_name"], "tts")

    def test_stop_owned_serializes_global_interrupt_against_concurrent_head_play(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        head = device.HeadPlugin(audio)
        audio.play_auto("thinking", "A029", "on_thinking")

        firmware_order = []
        in_interrupt = threading.Event()
        allow_interrupt_finish = threading.Event()
        original_string_call = nodes.string_call

        def tracked_string_call(name, params):
            firmware_order.append((name, params.get("action")))
            return original_string_call(name, params)

        def blocking_interrupt(name):
            in_interrupt.set()
            self.assertTrue(allow_interrupt_finish.wait(timeout=2.0))
            firmware_order.append((name, None))
            return {"success": True}

        nodes.string_call = tracked_string_call
        nodes.trigger_call = blocking_interrupt

        stop_thread = threading.Thread(target=audio.stop_owned, args=("face_play",))
        head_results = []
        head_thread = threading.Thread(
            target=lambda: head_results.append(head.dispatch("play", {"name": "shake", "action_id": "h-race"}))
        )

        stop_thread.start()
        self.assertTrue(in_interrupt.wait(timeout=1.0))
        head_thread.start()
        # Give `head_thread` a moment to contend on `_rpc_lock`; it must NOT send `play_action` yet.
        device.time.sleep(0.03)
        self.assertEqual(firmware_order, [])
        allow_interrupt_finish.set()
        stop_thread.join(timeout=1.0)
        head_thread.join(timeout=1.0)

        self.assertEqual(head_results[0]["state"], "queued")
        self.assertEqual(firmware_order, [("interrupt", None), ("play_action", "A011")])
        self.assertEqual(audio._active["tool_name"], "head")

    def test_auto_preemption_does_not_deadlock_ros_mutually_exclusive_callback_group(self):
        import device

        clock = [100.0]
        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes, clock=lambda: clock[0])
        face_play = _make_face_play(device, audio, clock=lambda: clock[0], schedule=lambda d, cb: None)
        face_play.dispatch("start", {"instance_id": "canvas-1"})
        self.assertEqual(face_play.dispatch("effect", {"hook_id": "on_thinking"})["state"], "playing")
        old_uuid = audio._active["vendor_uuid"]

        # Simulate ROS 2 single `MutuallyExclusiveCallbackGroup`: the service client
        # response for `interrupt` cannot finish until `_on_playback_state` returns.
        def interrupt_waiting_on_ros_callback(_name, **_kwargs):
            cb_done = threading.Event()

            def ros_executor_delivery():
                audio._on_playback_state({
                    "uuid": old_uuid,
                    "phase": "result",
                    "success": True,
                    "state_name": "COMPLETED",
                })
                cb_done.set()

            ros_thread = threading.Thread(target=ros_executor_delivery)
            ros_thread.start()
            if not cb_done.wait(timeout=1.0):
                raise TimeoutError("ROS playback_state callback deadlocked waiting on arbiter lock")
            ros_thread.join(timeout=1.0)
            return {"success": True}

        nodes.trigger_call = interrupt_waiting_on_ros_callback
        clock[0] += 1.5
        preempted = face_play.dispatch("effect", {"hook_id": "on_speaking"})
        self.assertEqual(preempted["state"], "playing")
        self.assertEqual(preempted["expression"], "smile")
        self.assertEqual(face_play.arbiter.showing, "on_speaking")

    def test_face_play_holds_speaking_while_speaker_pcm_stream_is_active(self):
        import device

        clock = [100.0]
        timers = []
        nodes = FakeNodes()
        nodes._speaker_forwarding = True
        nodes._speaker_audio_queue = device.queue.Queue()
        nodes._speaker_last_frame_at = 100.0
        audio = device.AudioPlugin(nodes, clock=lambda: clock[0])
        face_play = _make_face_play(
            device,
            audio,
            clock=lambda: clock[0],
            schedule=lambda delay, cb: timers.append((clock[0] + delay, cb)),
        )
        face_play.dispatch("start", {"instance_id": "canvas-1"})
        self.assertEqual(face_play.dispatch("effect", {"hook_id": "on_speaking"})["state"], "playing")
        self.assertTrue(audio.is_speech_playing(clock[0]))

        # Unmarked `on_idle` arrives while speaker PCM frames keep arriving.
        self.assertEqual(face_play.dispatch("effect", {"hook_id": "on_idle"})["state"], "scheduled")
        clock[0] = 100.5
        nodes._speaker_last_frame_at = 100.45
        timers.sort(key=lambda item: item[0])
        due, cb = timers.pop(0)
        self.assertLessEqual(due, clock[0])
        cb()
        self.assertTrue(face_play.arbiter.speaking)

        # Speaker stream stops; next grace check clears `speaking`.
        clock[0] = 101.2
        timers.sort(key=lambda item: item[0])
        due, cb = timers.pop(0)
        self.assertLessEqual(due, clock[0])
        cb()
        self.assertFalse(face_play.arbiter.speaking)

    def test_fast_playback_result_before_rpc_return_defers_acp_until_response_sent(self):
        import device
        from common.vendor_runtime import DriverBundle, marked_strings

        class FastCompleteNodes(FakeNodes):
            def __init__(self, *, echo_request_uuid: bool = False):
                super().__init__()
                self.echo_request_uuid = echo_request_uuid

            def string_call(self, name, params):
                response = super().string_call(name, params)
                if name == "play_action":
                    event_uuid = params["uuid"] if self.echo_request_uuid else response["data"]["uuid"]
                    if self.echo_request_uuid:
                        response["data"]["uuid"] = event_uuid
                    # Simulate firmware emitting `phase="result"` before `string_call` returns.
                    self.playback_listener({
                        "data": {
                            "phase": "result",
                            "uuid": event_uuid,
                            "success": True,
                            "state_name": "COMPLETED",
                        }
                    })
                return response

        for echo_uuid in (False, True):
            with self.subTest(echo_request_uuid=echo_uuid):
                nodes = FastCompleteNodes(echo_request_uuid=echo_uuid)
                audio = device.AudioPlugin(nodes)
                face_play = _make_face_play(device, audio, schedule=lambda d, cb: None)
                bundle = DriverBundle([audio, face_play])

                with mock.patch.object(device, "_acp_notify") as notify:
                    queued = bundle.dispatch("face_play", {"action": "play", "name": "blink", "action_id": "fast-1"})
                    self.assertEqual(queued["state"], "queued")
                    self.assertFalse(audio.is_manual_busy())
                    self.assertIsNone(audio.active_snapshot())
                    self.assertIsNone(face_play.arbiter.showing)
                    # ACP completion MUST wait until the MCP reply carrying action_id is written.
                    notify.assert_not_called()
                    marked = marked_strings(queued)
                    self.assertEqual(marked, ["fast-1"])

                    for value in marked:
                        bundle.action_response_sent(value)
                    notify.assert_called_once()
                    self.assertEqual(notify.call_args.args[:2], ("fast-1", "completed"))

                    # Repeated response_sent calls must be idempotent.
                    for value in marked:
                        bundle.action_response_sent(value)
                    notify.assert_called_once()

                # Subsequent manual action succeeds immediately instead of reporting busy.
                with mock.patch.object(device, "_acp_notify") as notify:
                    second = bundle.dispatch("face_play", {"action": "play", "name": "smile", "action_id": "fast-2"})
                    self.assertEqual(second["state"], "queued")
                    self.assertFalse(audio.is_manual_busy())
                    notify.assert_not_called()
                    for value in marked_strings(second):
                        bundle.action_response_sent(value)
                    notify.assert_called_once()
                    self.assertEqual(notify.call_args.args[:2], ("fast-2", "completed"))

    def test_cancel_auto_with_mismatched_uuid_leaves_active_auto_untouched(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        first = audio.play_auto("thinking", "A029", "on_thinking")
        second = audio.play_auto("smile", "A007", "on_speaking", preempt=True)
        self.assertTrue(first["accepted"] and second["accepted"])
        interrupts_before = nodes.interrupts

        # Stale cleanup passing the old UUID must NOT cancel the newer `smile`.
        ignored = audio.cancel_auto(expected_vendor_uuid=first["vendor_uuid"])
        self.assertFalse(ignored["interrupted"])
        self.assertEqual(nodes.interrupts, interrupts_before)
        self.assertEqual(audio._active["vendor_uuid"], second["vendor_uuid"])

        # Matching UUID cancels cleanly.
        cancelled = audio.cancel_auto(expected_vendor_uuid=second["vendor_uuid"])
        self.assertTrue(cancelled["interrupted"])
        self.assertIsNone(audio._active)


    def test_face_play_rejected_cancel_keeps_action_active(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        face = _make_face_play(device, audio)
        face.dispatch("play", {"name": "thinking", "action_id": "cancel-retry"})
        with mock.patch.object(device, "_acp_notify") as notify:
            with mock.patch.object(nodes, "trigger_call", return_value={"success": False, "message": "busy"}):
                result = face.dispatch("cancel", {})
            self.assertEqual(result["state"], "error")
            self.assertFalse(result["interrupted"])
            self.assertEqual(result["interrupt_error"], "busy")
            self.assertTrue(audio.is_manual_busy())
            notify.assert_not_called()

            self.assertTrue(face.dispatch("cancel", {})["interrupted"])
            self.assertFalse(audio.is_manual_busy())
            notify.assert_called_once()
            self.assertEqual(notify.call_args.args[:2], ("cancel-retry", "cancelled"))

    def test_face_play_info_preserves_stale_action_for_explicit_cancel(self):
        import device

        now = [100.0]
        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes, clock=lambda: now[0])
        face = _make_face_play(device, audio, clock=lambda: now[0])
        self.assertTrue(audio.play_auto("thinking", "A029", "on_thinking")["accepted"])
        now[0] += 21.0
        face.dispatch("info", {})
        self.assertEqual(nodes.interrupts, 0)
        self.assertTrue(face.dispatch("cancel", {})["interrupted"])
        self.assertEqual(nodes.interrupts, 1)


    def test_failed_preemption_keeps_original_action_and_sends_no_replacement(self):
        import device

        for replacement in ("auto", "head"):
            for response in ({"success": False, "message": "busy"}, TimeoutError("interrupt timed out")):
                with self.subTest(replacement=replacement, response=response):
                    nodes = FakeNodes()
                    audio = device.AudioPlugin(nodes)
                    original = audio.play_auto("thinking", "A029", "on_thinking")
                    listener = mock.Mock()
                    audio.add_completion_listener(listener)
                    failure = (
                        {"side_effect": response}
                        if isinstance(response, Exception)
                        else {"return_value": response}
                    )
                    with mock.patch.object(nodes, "trigger_call", **failure):
                        if replacement == "auto":
                            result = audio.play_auto("smile", "A007", "on_speaking", preempt=True)
                            self.assertFalse(result["accepted"])
                        else:
                            result = device.HeadPlugin(audio).dispatch("play", {"name": "shake"})
                            self.assertEqual(result["state"], "error")
                    self.assertEqual(audio.active_auto()["vendor_uuid"], original["vendor_uuid"])
                    self.assertEqual(len(nodes.string_calls), 1)
                    listener.assert_not_called()
                    self.assertTrue(audio.cancel_auto()["interrupted"])

    def test_expression_and_head_stop_only_their_own_actions(self):
        import device

        for card_type, name in ((device.ExpressionPlugin, "smile"), (device.HeadPlugin, "shake")):
            with self.subTest(card_type=card_type):
                nodes = FakeNodes()
                audio = device.AudioPlugin(nodes)
                card = card_type(audio)
                face = _make_face_play(device, audio)
                face.dispatch("play", {"name": "thinking", "action_id": "face"})
                with mock.patch.object(device, "_acp_notify") as notify:
                    self.assertFalse(card.dispatch("stop", {})["interrupted"])
                    self.assertEqual(nodes.interrupts, 0)
                    notify.assert_not_called()
                    self.assertTrue(face.dispatch("cancel", {})["interrupted"])

                    self.assertEqual(card.dispatch("play", {"name": name})["state"], "queued")
                    self.assertTrue(card.dispatch("interrupt", {})["interrupted"])
                    self.assertEqual(nodes.interrupts, 2)

    def test_face_play_emotion_prompt_guide_and_semantic_play_aliases(self):
        import device

        clock = [100.0]
        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes, clock=lambda: clock[0])
        face_play = _make_face_play(device, audio, clock=lambda: clock[0], schedule=lambda d, cb: None)

        tool_def = face_play.get_tool()
        self.assertIn("tts.speak", tool_def["description"])
        play_desc = tool_def["inputSchema"]["x-action-params"]["play"]["description"]
        self.assertIn("happy", play_desc)
        self.assertIn("laugh", play_desc)
        self.assertIn("surprised", play_desc)

        listing = face_play.dispatch("list", {})
        self.assertIn("happy", listing["prompt_guide"])
        by_name = {item["name"]: item for item in listing["expressions"]}
        self.assertTrue(by_name["happy"]["recommended_for"])

        # Start card on Canvas and verify an LLM emotion call preempts `on_thinking`
        # and holds priority against concurrent `on_speaking` baseline micro-expressions.
        face_play.dispatch("start", {"instance_id": "canvas-1"})
        self.assertEqual(face_play.dispatch("effect", {"hook_id": "on_thinking"})["state"], "playing")

        queued = face_play.dispatch("play", {"emotion": "抱歉", "action_id": "emo-1"})
        self.assertEqual(queued["state"], "queued")
        self.assertEqual(queued["expression"], "apologize")
        self.assertEqual(queued["steps"], ["shake", "sad"])
        self.assertEqual(queued["motion_id"], "A011")
        self.assertEqual(nodes.string_calls[-1][1]["action"], "A011")
        self.assertEqual(
            face_play.dispatch("effect", {"hook_id": "on_speaking"}),
            {"state": "skipped", "reason": "vendor_action_busy"},
        )

        # Finish both steps of `apologize` (`shake` -> `sad`), then verify `welcome` combo and Chinese single label.
        audio._on_playback_state({
            "uuid": audio._active["vendor_uuid"],
            "phase": "result",
            "success": True,
            "state_name": "COMPLETED",
        })
        deadline = device.time.monotonic() + 2.0
        while (
            audio.active_snapshot() is None
            or audio.active_snapshot().get("vendor_uuid") is None
        ) and device.time.monotonic() < deadline:
            device.time.sleep(0.01)
        self.assertEqual(nodes.string_calls[-1][1]["action"], "A021")
        audio._on_playback_state({
            "uuid": audio.active_snapshot()["vendor_uuid"],
            "phase": "result",
            "success": True,
            "state_name": "COMPLETED",
        })
        self.assertIsNone(audio.active_snapshot())
        self.assertIsNone(face_play.arbiter.showing)

        queued_welcome = face_play.dispatch("play", {"name": "welcome", "action_id": "emo-2"})
        self.assertEqual(queued_welcome["expression"], "welcome")
        self.assertEqual(queued_welcome["steps"], ["happy", "nod"])
        self.assertEqual(queued_welcome["motion_id"], "A023")
        with mock.patch.object(device, "_acp_notify"):
            self.assertTrue(face_play.dispatch("cancel", {})["interrupted"])
        queued_zh = face_play.dispatch("play", {"name": "大笑", "action_id": "emo-3"})
        self.assertEqual(queued_zh["expression"], "laugh")
        self.assertEqual(queued_zh["motion_id"], "A033")

        with self.assertRaises(ValueError):
            face_play.dispatch("play", {"name": "nonexistent_emotion"})

    def test_native_tts_does_not_arm_manual_hold_against_subsequent_auto_hooks(self):
        import device

        clock = [100.0]
        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes, clock=lambda: clock[0])
        face_play = _make_face_play(device, audio, clock=lambda: clock[0], schedule=lambda d, cb: None)
        face_play.dispatch("start", {"instance_id": "canvas-1"})

        # Turn 1: thinking starts, then native `tts.speak` preempts it safely.
        self.assertEqual(face_play.dispatch("effect", {"hook_id": "on_thinking"})["state"], "playing")
        queued = audio.dispatch("speak", {"text": "你好", "action_id": "tts-native-1"})
        self.assertEqual(queued["state"], "queued")
        self.assertEqual(audio.active_snapshot()["tool_name"], "tts")

        # While native `tts.speak` is playing, auto hooks yield (`vendor_action_busy`).
        self.assertEqual(
            face_play.dispatch("effect", {"hook_id": "on_error"}),
            {"state": "skipped", "reason": "vendor_action_busy"},
        )

        # Once native `tts.speak` completes, `manual_hold` is NOT armed, so the next turn works immediately.
        with mock.patch.object(device, "_acp_notify"):
            audio._on_playback_state({
                "uuid": audio.active_snapshot()["vendor_uuid"],
                "phase": "result",
                "success": True,
                "state_name": "COMPLETED",
            })
        self.assertIsNone(audio.active_snapshot())
        self.assertFalse(face_play.arbiter.info()["manual_hold"])

        clock[0] += 3.0
        next_turn = face_play.dispatch("effect", {"hook_id": "on_thinking"})
        self.assertEqual(next_turn["state"], "playing")
        self.assertEqual(next_turn["expression"], "thinking")

    def test_audio_plugin_has_no_dead_queue_wrapper_and_tts_stop_is_sibling_safe(self):
        import device

        self.assertFalse(hasattr(device.AudioPlugin, "_queue"))

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        face_play = _make_face_play(device, audio, schedule=lambda d, cb: None)
        face_play.dispatch("start", {"instance_id": "canvas-1"})

        # Active auto face expression must not be interrupted by `tts.stop` / `tts.interrupt`.
        self.assertEqual(face_play.dispatch("effect", {"hook_id": "on_thinking"})["state"], "playing")
        with mock.patch.object(device, "_acp_notify") as notify:
            self.assertEqual(audio.dispatch("stop", {}), {"state": "idle"})
            self.assertEqual(audio.dispatch("interrupt", {}), {"state": "idle"})
            notify.assert_not_called()
        self.assertEqual(nodes.interrupts, 0)
        self.assertEqual(audio.active_auto()["expression"], "thinking")

        # Active manual face expression must also remain untouched by `tts.stop`.
        face_play.dispatch("play", {"name": "smile", "action_id": "fp-keep"})
        self.assertEqual(nodes.interrupts, 1)  # preempted auto thinking
        with mock.patch.object(device, "_acp_notify") as notify:
            self.assertEqual(audio.dispatch("stop", {}), {"state": "idle"})
            notify.assert_not_called()
        self.assertEqual(nodes.interrupts, 1)
        self.assertEqual(audio.active_snapshot()["tool_name"], "face_play")

        # Cancelling face_play and starting tts lets `tts.stop` interrupt its own action.
        with mock.patch.object(device, "_acp_notify"):
            self.assertTrue(face_play.dispatch("cancel", {})["interrupted"])
        audio.dispatch("speak", {"text": "hello", "action_id": "tts-own"})
        with mock.patch.object(device, "_acp_notify") as notify:
            stopped = audio.dispatch("stop", {})
            notify.assert_called_once()
            self.assertEqual(notify.call_args.args[:2], ("tts-own", "cancelled"))
        self.assertEqual(stopped["state"], "idle")
        self.assertIsNone(audio.active_snapshot())

    def test_face_play_get_tool_is_cached_and_side_effect_free(self):
        import device

        clock = [100.0]
        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes, clock=lambda: clock[0])
        face_play = _make_face_play(device, audio, clock=lambda: clock[0], schedule=lambda d, cb: None)
        face_play.dispatch("start", {"instance_id": "canvas-1"})
        self.assertEqual(face_play.dispatch("effect", {"hook_id": "on_thinking"})["state"], "playing")

        # Advance past auto stale timeout; calling `get_tool()` must NOT call
        # `arbiter.info()` or `audio.active_auto()` or mutate `showing`.
        clock[0] += 30.0
        with mock.patch.object(audio, "active_auto", wraps=audio.active_auto) as active_auto_spy, \
                mock.patch.object(face_play.arbiter, "info", wraps=face_play.arbiter.info) as info_spy:
            first = face_play.get_tool()
            second = face_play.get_tool()
        self.assertIs(first, second)
        active_auto_spy.assert_not_called()
        info_spy.assert_not_called()
        self.assertEqual(face_play.arbiter.showing, "on_thinking")

        # Updating config invalidates the cached tool schema immediately.
        face_play.dispatch("config", {"on_thinking": "happy"})
        updated = face_play.get_tool()
        self.assertIsNot(updated, first)
        self.assertEqual(updated["configSchema"]["properties"]["on_thinking"]["default"], "happy")

    def test_face_play_recovers_when_boot_motion_catalog_starts_empty(self):
        import device

        ready_catalog = {
            "A001": {"motion_id": "A001", "name": "眨眼"},
            "A007": {"motion_id": "A007", "name": "微笑"},
            "A022": {"motion_id": "A022", "name": "惊讶"},
            "A029": {"motion_id": "A029", "name": "思考"},
        }
        calls = [0]

        def flaky_loader():
            calls[0] += 1
            return {} if calls[0] == 1 else ready_catalog

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        face_play = _make_face_play(
            device,
            audio,
            motion_catalog={},
            catalog_available=True,
            catalog_loader=flaky_loader,
            schedule=lambda d, cb: None,
        )
        self.assertEqual(face_play.expressions, {})
        self.assertNotIn("enum", face_play.get_tool()["inputSchema"]["properties"]["name"])

        # Background refresh in `start()` populates catalog and restores default effects.
        with mock.patch.object(device, "CATALOG_RETRY_SEC", 0.05):
            face_play.start()
            deadline = device.time.monotonic() + 2.0
            while not face_play.expressions and device.time.monotonic() < deadline:
                device.time.sleep(0.02)
        try:
            self.assertEqual(set(face_play.expressions), {"blink", "smile", "surprised", "thinking"})
            schema = face_play.get_tool()
            self.assertEqual(
                schema["inputSchema"]["properties"]["name"]["enum"],
                ["blink", "smile", "surprised", "thinking"],
            )
            self.assertEqual(schema["configSchema"]["properties"]["on_thinking"]["default"], "thinking")
            cfg = face_play.dispatch("config", {"on_thinking": "smile"})
            self.assertEqual(cfg["config"]["effects"]["on_thinking"], "smile")
        finally:
            face_play.stop()

        # MCP dispatch paths must NOT synchronously invoke the potentially slow catalog_loader.
        sync_calls = [0]

        def slow_loader():
            sync_calls[0] += 1
            return ready_catalog

        nonblocking_plugin = _make_face_play(
            device,
            audio,
            motion_catalog={},
            catalog_available=True,
            catalog_loader=slow_loader,
            schedule=lambda d, cb: None,
        )
        self.assertEqual(nonblocking_plugin.dispatch("list", {})["expressions"], [])
        self.assertEqual(sync_calls[0], 0)

    def test_stop_owned_reports_not_interrupted_when_action_completes_during_interrupt(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        face = _make_face_play(device, audio, schedule=lambda d, cb: None)
        face.dispatch("play", {"name": "thinking", "action_id": "race-done"})
        vendor_uuid = audio.active_snapshot()["vendor_uuid"]

        def interrupt_after_natural_completion(_name):
            audio._on_playback_state({
                "uuid": vendor_uuid,
                "phase": "result",
                "success": True,
                "state_name": "COMPLETED",
            })
            return {"success": True}

        nodes.trigger_call = interrupt_after_natural_completion
        with mock.patch.object(device, "_acp_notify") as notify:
            result = face.dispatch("cancel", {})
        self.assertEqual(result["state"], "idle")
        self.assertFalse(result["interrupted"])
        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[:2], ("race-done", "completed"))

    def test_face_play_combo_completes_both_steps_under_single_acp_id(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        expr = device.ExpressionPlugin(audio)
        head = device.HeadPlugin(audio)
        face = device.FacePlayPlugin(
            audio,
            expr,
            head,
            schedule=lambda d, cb: None,
        )

        with mock.patch.object(device, "_acp_notify") as notify:
            queued = face.dispatch("play", {"name": "welcome", "action_id": "combo-1"})
            self.assertEqual(queued["state"], "queued")
            self.assertEqual(queued["steps"], ["happy", "nod"])
            self.assertEqual(nodes.string_calls[-1][1]["action"], "A023")

            # Step 1 finishes -> must NOT emit ACP completion yet; spawns step 2 (`nod` = A014).
            step1_uuid = audio.active_snapshot()["vendor_uuid"]
            audio._on_playback_state({
                "uuid": step1_uuid,
                "phase": "result",
                "success": True,
                "state_name": "COMPLETED",
            })
            notify.assert_not_called()

            deadline = device.time.monotonic() + 2.0
            while len(nodes.string_calls) < 2 and device.time.monotonic() < deadline:
                device.time.sleep(0.01)
            self.assertEqual(nodes.string_calls[-1][1]["action"], "A014")
            step2_uuid = audio.active_snapshot()["vendor_uuid"]
            self.assertNotEqual(step2_uuid, step1_uuid)

            # Step 2 finishes -> emits single ACP completed and clears arbiter state.
            audio._on_playback_state({
                "uuid": step2_uuid,
                "phase": "result",
                "success": True,
                "state_name": "COMPLETED",
            })
            notify.assert_called_once()
            self.assertEqual(notify.call_args.args[:2], ("combo-1", "completed"))
            self.assertIsNone(audio.active_snapshot())
            self.assertIsNone(face.arbiter.showing)

    def test_hook_play_auto_and_cancel_auto_fail_fast_when_rpc_lock_is_busy(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        with mock.patch.object(device, "HOOK_RPC_LOCK_TIMEOUT_S", 0.02),                 mock.patch.object(device, "STOP_RPC_LOCK_TIMEOUT_S", 0.02):
            audio._rpc_lock.acquire()
            try:
                t0 = device.time.monotonic()
                play_res = audio.play_auto("happy", "A023", "on_speaking")
                cancel_res = audio.cancel_auto()
                manual_stop_res = audio.stop_owned("face_play")
                elapsed = device.time.monotonic() - t0
            finally:
                audio._rpc_lock.release()
        self.assertEqual(play_res, {"accepted": False, "reason": "rpc_busy"})
        self.assertEqual(cancel_res, {"state": "busy", "interrupted": False, "reason": "rpc_busy"})
        self.assertEqual(manual_stop_res, {"state": "busy", "interrupted": False, "reason": "rpc_busy"})
        self.assertLess(elapsed, 0.5)

    def test_catalog_retry_sampling_suppresses_spam_and_validates_shared_plugin_args(self):
        import device

        # `U1Nodes.motion_catalog(quiet=True)` stays silent on exception instead of spamming logs.
        failing_nodes = object.__new__(device.U1Nodes)
        failing_nodes.string_call = mock.Mock(side_effect=RuntimeError("vendor offline"))
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(failing_nodes.motion_catalog(quiet=True), {})
        self.assertEqual(out.getvalue(), "")

        # `_ensure_catalog_loaded()` samples both empty-catalog and raised failures (1st + 12th).
        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        expr = device.ExpressionPlugin(audio, motion_catalog={}, catalog_available=True)
        head = device.HeadPlugin(audio, motion_catalog={}, catalog_available=True)
        face = device.FacePlayPlugin(
            audio,
            expr,
            head,
            catalog_loader=lambda: failing_nodes.motion_catalog(quiet=True),
            schedule=lambda d, cb: None,
        )
        out = io.StringIO()
        with redirect_stdout(out):
            for _ in range(13):
                self.assertFalse(face._ensure_catalog_loaded())
        lines = [line for line in out.getvalue().splitlines() if "motion catalog refresh" in line]
        self.assertEqual(len(lines), 2)
        self.assertIn("attempt 1 failed: empty catalog", lines[0])
        self.assertIn("attempt 12 failed: empty catalog", lines[1])

    def test_combo_cancel_during_pending_step_aborts_step2_and_notifies_cancelled(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        face = _make_face_play(device, audio, schedule=lambda d, cb: None)
        placeholder = {
            "action_id": "combo-gap-1",
            "vendor_uuid": None,
            "kind": "play_action",
            "tool_name": "face_play",
            "auto": False,
            "started_at": 100.0,
            "dispatching": False,
            "pending_step": True,
            "follow_up": [],
        }
        audio._active = placeholder
        face.arbiter.note_manual_play("welcome", None, action_id="combo-gap-1")

        with mock.patch.object(device, "_acp_notify") as notify:
            stopped = face.dispatch("cancel", {})
            # Follow-up worker acquiring `_rpc_lock` after cancel must see `_active`
            # was cleared and MUST NOT send step 2 to hardware.
            audio._run_follow_up_step(placeholder, "play_action", {"action": "A014"})
        self.assertTrue(stopped["interrupted"])
        self.assertEqual(nodes.interrupts, 0)
        self.assertEqual(nodes.string_calls, [])
        self.assertIsNone(audio.active_snapshot())
        self.assertIsNone(face.arbiter.showing)
        notify.assert_called_once_with(
            "combo-gap-1",
            "cancelled",
            {"state": "cancelled", "action_id": "combo-gap-1"},
            "face_play",
        )

    def test_combo_preempted_before_step2_reports_cancelled_and_auto_busy_reports_reason(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)
        face = _make_face_play(device, audio, schedule=lambda d, cb: None)

        # Manual action active: `cancel_auto` (`stop_owned(auto_only=True)`) reports `vendor_action_busy`.
        face.dispatch("play", {"name": "blink", "action_id": "manual-active"})
        busy = audio.cancel_auto()
        self.assertEqual(
            busy,
            {"state": "busy", "interrupted": False, "reason": "vendor_action_busy"},
        )

        # If another action already occupies `_active` when step 1 tries to advance a combo,
        # `_settle_or_advance_action` must report ACP `cancelled` rather than bogus `completed`/`error`.
        stale_combo = {
            "action_id": "combo-preempted",
            "vendor_uuid": "uuid-step1",
            "kind": "play_action",
            "tool_name": "face_play",
            "auto": False,
            "started_at": 100.0,
            "dispatching": False,
            "pending_step": False,
            "follow_up": [("play_action", {"action": "A014"})],
        }
        with mock.patch.object(device, "_acp_notify") as notify:
            audio._settle_or_advance_action(
                stale_combo,
                {"phase": "result", "uuid": "uuid-step1", "success": True, "state_name": "COMPLETED"},
            )
        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[:2], ("combo-preempted", "cancelled"))

    def test_hook_rpcs_use_bounded_timeout_and_queue_action_fails_fast_when_rpc_busy(self):
        import device

        nodes = FakeNodes()
        audio = device.AudioPlugin(nodes)

        # Automatic hook play + cancel pass HOOK_RPC_TIMEOUT_S to vendor RPCs.
        played = audio.play_auto("happy", "A014", "on_speaking")
        self.assertTrue(played["accepted"])
        self.assertEqual(nodes.last_string_timeout, device.HOOK_RPC_TIMEOUT_S)
        cancelled = audio.cancel_auto()
        self.assertTrue(cancelled["interrupted"])
        self.assertEqual(nodes.last_trigger_timeout, device.HOOK_RPC_TIMEOUT_S)

        # Manual queue_action fails fast with rpc_busy instead of blocking indefinitely
        # when _rpc_lock is held by a slow RPC.
        with mock.patch.object(device, "STOP_RPC_LOCK_TIMEOUT_S", 0.05):
            audio._rpc_lock.acquire()
            try:
                res = audio.queue_action("play_action", {"action": "A014"}, "busy-1", "face_play")
            finally:
                audio._rpc_lock.release()
        self.assertEqual(res["state"], "error")
        self.assertIn("rpc_busy", res["message"])
        self.assertEqual(res["action_id"], "busy-1")

        # face_play.cancel propagates `busy` and preserves arbiter state when _rpc_lock is held.
        face = _make_face_play(device, audio, schedule=lambda d, cb: None)
        face.dispatch("start", {"instance_id": "canvas-1"})
        face.dispatch("play", {"name": "blink", "action_id": "busy-cancel-1"})
        with mock.patch.object(device, "STOP_RPC_LOCK_TIMEOUT_S", 0.05):
            audio._rpc_lock.acquire()
            try:
                busy_cancel = face.dispatch("cancel", {})
            finally:
                audio._rpc_lock.release()
        self.assertEqual(busy_cancel["state"], "busy")
        self.assertEqual(busy_cancel["reason"], "rpc_busy")
        self.assertFalse(busy_cancel["interrupted"])
        self.assertEqual(face.arbiter.showing, "manual")

        # Sibling cards (tts, expression, head) also propagate `busy` instead of masking as `idle`.
        expr = device.ExpressionPlugin(audio)
        head = device.HeadPlugin(audio)
        with mock.patch.object(device, "STOP_RPC_LOCK_TIMEOUT_S", 0.05):
            audio._rpc_lock.acquire()
            try:
                self.assertEqual(audio.stop()["state"], "busy")
                self.assertEqual(expr.stop()["state"], "busy")
                self.assertEqual(head.stop()["state"], "busy")
            finally:
                audio._rpc_lock.release()

        # Disabling auto_enabled when cancel_auto returns rpc_busy preserves arbiter.showing.
        face.dispatch("cancel", {})
        face.dispatch("config", {"manual_hold_sec": 0.0})
        face.dispatch("effect", {"hook_id": "on_thinking"})
        self.assertEqual(face.arbiter.showing, "on_thinking")
        with mock.patch.object(device, "HOOK_RPC_LOCK_TIMEOUT_S", 0.05):
            audio._rpc_lock.acquire()
            try:
                busy_cfg = face.dispatch("config", {"auto_enabled": False})
            finally:
                audio._rpc_lock.release()
        self.assertEqual(busy_cfg["state"], "ready")
        self.assertEqual(busy_cfg["cancel_deferred"], "rpc_busy")
        self.assertEqual(face.arbiter.showing, "on_thinking")

        # Combo follow-up step bounds _rpc_lock wait, drops placeholder, and notifies ACP error on timeout.
        placeholder = {
            "action_id": "combo-busy-1",
            "vendor_uuid": None,
            "kind": "play_action",
            "tool_name": "face_play",
            "auto": False,
            "started_at": 100.0,
            "dispatching": False,
            "pending_step": True,
            "follow_up": [],
        }
        audio._active = placeholder
        with mock.patch.object(device, "STOP_RPC_LOCK_TIMEOUT_S", 0.05), mock.patch.object(device, "_acp_notify") as notify:
            audio._rpc_lock.acquire()
            try:
                audio._run_follow_up_step(placeholder, "play_action", {"action": "A014"})
            finally:
                audio._rpc_lock.release()
        self.assertIsNone(audio.active_snapshot())
        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[:2], ("combo-busy-1", "error"))


if __name__ == "__main__":
    unittest.main()

from __future__ import annotations

import importlib.util
import json
import math
import os
import struct
import sys
import threading
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader
    spec.loader.exec_module(module)
    return module


protocol = load("lynx_m20_basic_server", DRIVER / "basic_server.py")
m20 = load("lynx_m20_contract", DRIVER / "device.py")


def load_entry():
    return load("m20_entry", DRIVER / "main.py")


class FakeNative:
    def __init__(self): self.velocity_calls = []
    def request(self, message_type, command, items=None):
        return {"type": message_type, "command": command, "items": items or {}}
    def send_velocity(self, command, items):
        self.velocity_calls.append((command, dict(items)))
        return {"command": command, "items": items}


class FakeNodes:
    run_motion = m20.M20Nodes.run_motion

    def __init__(self):
        self.native = FakeNative()
        self.chassis_command_lock = threading.Lock()
        self.sleep_interlock = False
        self.sleep_state_known = True
        self.last_velocity = None
        self.motion_event_topic = "/host/lynx_m20/motion_events"
        self.events = []
    def publish_motion_event(self, event, **data):
        payload = {"event": event, **data}
        self.events.append(payload)
        return payload
    def publish_motion_state(self, state): return {"motion_state": state}
    def publish_gait(self, gait): return {"gait": gait}
    def set_ros_velocity(self, x, y, yaw, duration=0):
        self.last_velocity = ("ros2", x, y, yaw, duration)
        return {"velocity": [x, y, yaw], "duration": duration, "auto_stop": duration > 0}
    def set_native_velocity(self, command, values, duration=0):
        self.last_velocity = ("native", command, values, duration)
        return {**self.native.send_velocity(command, values), "duration": duration, "auto_stop": duration > 0}
    def stop_velocity(self, reason="command"):
        self.last_velocity = ("stopped", reason)
        self.publish_motion_event("motion_stopped", reason=reason)
    def motion_summary(self): return {"state": 17}


class LynxM20ContractTests(unittest.TestCase):
    def make_stream_nodes(self):
        nodes = object.__new__(m20.M20Nodes)
        nodes.config = {"velocity_command_timeout": 0.5, "topics": {"nav_cmd": "/NAV_CMD"}}
        nodes.native = FakeNative()
        nodes.native_velocity_command = 25
        nodes._motion_condition = threading.Condition(threading.Lock())
        nodes._motion_command = None
        nodes._motion_shutdown = False
        nodes.chassis_command_lock = threading.Lock()
        nodes.sleep_interlock = False
        nodes.sleep_state_known = True
        nodes._active_motion = None
        nodes.events = []
        nodes.nav_frames = []
        nodes.publish_motion_event = lambda event, **data: nodes.events.append({"event": event, **data})
        nodes._publish_nav_cmd = lambda velocity: nodes.nav_frames.append(tuple(velocity))
        nodes._motion_thread = threading.Thread(target=nodes._motion_stream_loop, daemon=True)
        nodes._motion_thread.start()
        return nodes

    def stop_stream_nodes(self, nodes):
        with nodes._motion_condition:
            nodes._motion_shutdown = True
            nodes._motion_condition.notify_all()
        nodes._motion_thread.join(1)

    def test_basic_server_json_frame_round_trip(self):
        frame = protocol.encode_frame(7, 2, 23, {"GaitParam": 0x3002})
        message_id, payload = protocol.decode_frame(frame)
        self.assertEqual(7, message_id)
        body = payload["PatrolDevice"]
        self.assertEqual((2, 23), (body["Type"], body["Command"]))
        self.assertEqual(0x3002, body["Items"]["GaitParam"])
        self.assertEqual(protocol.SYNC, frame[:4])

    def test_tcp_stream_decoder_handles_fragmented_and_concatenated_frames(self):
        first = protocol.encode_frame(1, 100, 100)
        second = protocol.encode_frame(2, 1002, 6)
        decoder = protocol.StreamDecoder()
        self.assertEqual([], decoder.feed(first[:9]))
        decoded = decoder.feed(first[9:] + second)
        self.assertEqual([1, 2], [item[0] for item in decoded])

    def test_official_motion_commands_use_documented_values(self):
        plugin = m20.M20MotionPlugin(FakeNodes())
        self.assertEqual(1, plugin.dispatch("stand", {"transport": "native"})["items"]["MotionParam"])
        self.assertEqual(4, plugin.dispatch("lie", {"transport": "native"})["items"]["MotionParam"])
        gait = plugin.dispatch("gait", {"transport": "native", "gait": "agile_flat"})
        self.assertEqual((2, 23, 0x3002), (gait["type"], gait["command"], gait["items"]["GaitParam"]))
        axis = plugin.dispatch("axis", {"x": 0.5, "y": 0, "yaw": -0.2})
        self.assertEqual(21, axis["command"])
        timed = plugin.dispatch("axis", {"x": 0.1, "y": 0, "yaw": 0, "duration": 2})
        self.assertEqual((2, True), (timed["duration"], timed["auto_stop"]))
        safe_default = plugin.dispatch("axis", {"x": 0.1, "y": 0, "yaw": 0})
        self.assertEqual((1.0, True), (safe_default["duration"], safe_default["auto_stop"]))
        continuous = plugin.dispatch("velocity", {"x": 0.1, "duration": 0})
        self.assertEqual((0, False), (continuous["duration"], continuous["auto_stop"]))
        stopped = plugin.dispatch("stopmotion", {"transport": "native"})
        self.assertEqual(("stopped", {"state": "stopped"}), (plugin.nodes.last_velocity[0], stopped))
        with self.assertRaises(ValueError): plugin.dispatch("axis", {"x": 1.1, "y": 0, "yaw": 0})
        with self.assertRaises(ValueError): plugin.dispatch("velocity", {"duration": 61})

    def test_g1_style_motion_card_exposes_contextual_parameters(self):
        motion = m20.M20MotionPlugin(FakeNodes()).get_tool()
        self.assertEqual("actuator", motion["type"])
        self.assertEqual(["transport"], motion["inputSchema"]["x-action-params"]["stand"]["params"])
        self.assertEqual(["transport", "x", "y", "yaw", "duration"], motion["inputSchema"]["x-action-params"]["velocity"]["params"])
        self.assertEqual(["transport"], motion["inputSchema"]["x-action-params"]["stopmotion"]["params"])
        self.assertNotIn("stop", motion["inputSchema"]["x-action-params"])
        self.assertEqual((1, 60), (motion["inputSchema"]["properties"]["duration"]["default"], motion["inputSchema"]["properties"]["duration"]["maximum"]))

    def test_axis_schema_exposes_safe_hardware_guidance_without_motion_defaults(self):
        properties = m20.M20MotionPlugin(FakeNodes()).get_tool()["inputSchema"]["properties"]
        self.assertEqual([1, -1], properties["x"]["examples"])
        self.assertEqual([0.5, -0.5], properties["y"]["examples"])
        self.assertEqual([0.4, -0.4], properties["yaw"]["examples"])
        for axis in ("x", "y", "yaw"):
            self.assertEqual((-1, 1), (properties[axis]["minimum"], properties[axis]["maximum"]))
            self.assertNotIn("default", properties[axis])
            self.assertIn("blank=0", properties[axis]["description"][:40])
        self.assertEqual("Use +/-1; blank=0.", properties["x"]["description"].split(" Forward")[0])
        self.assertEqual("Use |y| >= 0.5; blank=0.", properties["y"]["description"].split(" Left")[0])
        self.assertEqual("Use +/-0.4; +/-1 ~= 45deg; blank=0.", properties["yaw"]["description"].split(" Normalized")[0])

    def test_motion_events_is_a_distinct_read_only_sensor(self):
        tool_def = m20.M20MotionEventsPlugin(FakeNodes()).get_tool()
        self.assertEqual(("motion_events", "sensor", False), (tool_def["name"], tool_def["type"], tool_def["multiInstance"]))
        self.assertEqual(
            [{"topic": "/host/lynx_m20/motion_events", "format": "data/json"}],
            tool_def["topic_out"],
        )

    def test_continuous_state_stream_info_returns_authoritative_topic_out(self):
        class FakeStateNodes:
            status_topics = {key: f"/host/lynx_m20/{key}" for key in ("state", *m20.NATIVE_REPORTS)}
            streams = {
                "joints": {"robot_topic": "/JOINTS_DATA", "topic": "/host/lynx_m20/state/joints", "format": "sensor/skeleton"},
                "imu": {"robot_topic": "/IMU", "topic": "/host/lynx_m20/imu", "format": "data/json"},
                "lidar": {"robot_topic": "/LIDAR/POINTS", "topic": "/host/lynx_m20/lidar", "format": "sensor/pointcloud"},
            }

        plugin = m20.M20StatePlugin(FakeStateNodes())
        static_topics = {
            definition["name"]: definition["topic_out"]
            for definition in plugin.get_tools()
            if "topic_out" in definition
        }
        canvas_formats = {"data/json", "data/odometry", "sensor/pointcloud", "sensor/skeleton"}

        for topic_out in static_topics.values():
            for output in topic_out:
                self.assertIn(output["format"], canvas_formats)

        for name in (*FakeStateNodes.streams, *FakeStateNodes.status_topics):
            info = plugin.dispatch("info", {"_tool_name": name})
            self.assertEqual("ready", info["state"])
            self.assertEqual(static_topics[name], info["topic_out"])

    def test_json_state_stream_publishes_string_payload_and_keeps_snapshot_value(self):
        class FakeImu:
            def __init__(self):
                self.orientation = {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}

        nodes = object.__new__(m20.M20Nodes)
        nodes.lock = threading.Lock()
        nodes.values, nodes._received_at, nodes._publish_errors = {}, {}, {}
        publisher = Mock()
        callback = nodes._callback("imu", publisher, as_json=True, string_type=SimpleNamespace)
        callback(FakeImu())

        payload = json.loads(publisher.publish.call_args.args[0].data)
        self.assertEqual({"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}, payload["orientation"])
        self.assertEqual(payload, nodes.values["imu"])

    def test_json_state_streams_use_agent_core_compatible_format(self):
        source = (DRIVER / "device.py").read_text()
        self.assertNotIn('("imu", Imu, "/IMU", "data/imu"', source)
        self.assertIn('("imu", Imu, "/IMU", "data/json"', source)
        self.assertIn("core_msg_type = String if as_json else msg_type", source)

    def test_joint_mapping_matches_urdf_and_sdk_angles(self):
        import xml.etree.ElementTree as ET

        urdf = m20.M20StatePlugin(SimpleNamespace(streams={})).dispatch("model", {"_tool_name": "model"})["urdf"]
        names = [joint.get("name") for joint in ET.fromstring(urdf).findall("joint")]
        encoded = (20, -290, 48, 370, -19, -69, 313, 380, -18, 292, -46, 390, 17, 67, -315, 400)
        angles = (-5, -61, 112, 370, 6, -62, 113, -380, -7, 63, -114, 390, 8, 64, -115, -400)
        raw = [{"name": list(str(i).encode().ljust(4, b"\0")), "data_id": 15 - i, "position": math.radians(q)}
               for i, q in enumerate(encoded)]
        blank = [dict(row, name=[32] * 4, data_id=0) for row in raw]
        zero_based = [dict(row, data_id=i) for i, row in enumerate(blank)]
        one_based = [dict(row, data_id=i) for i, row in enumerate(blank, 1)]
        for rows in (raw[::-1], blank, zero_based[::-1], one_based[::-1]):
            frame = m20._joint_frame({"data": {"joints_data": rows}})
            self.assertEqual(16, frame["joint_count"])
            self.assertEqual(names, [joint["name"] for joint in frame["joints"]])
            for joint, angle in zip(frame["joints"], angles):
                self.assertAlmostEqual(angle, math.degrees(joint["q"]))
        for rows in (blank[:-1], one_based[:-1] + [one_based[-2]], [raw[0], *blank[1:]]):
            joints = m20._joint_frame({"data": {"joints_data": rows}})["joints"]
            self.assertTrue(all(j["q"] is None for j in joints[1:]))

    def test_joint_names_take_priority_over_motor_ids(self):
        rows = [{"name": list(b"FLWH"), "position": 4}, {"name": "fr_wh_joint", "position": 2},
                {"name": [256], "data_id": 11, "position": 6}, {"name": "HR_WHEEL_JOINT", "position": 8},
                {"data_id": 3, "position": 42}]
        joints = m20._joint_frame({"data": {"joints_data": rows}})["joints"]
        self.assertEqual([4, -2, None, -8], [joint["q"] for joint in joints[3::4]])

    def test_motion_events_separate_request_acceptance_from_feedback(self):
        nodes = FakeNodes()
        plugin = m20.M20MotionPlugin(nodes)
        plugin.dispatch("gait", {"transport": "native", "gait": "basic"})
        self.assertEqual(["motion_requested", "gait_requested"], [event["event"] for event in nodes.events])
        self.assertNotIn("gait_changed", [event["event"] for event in nodes.events])

    def test_motion_failure_is_published_and_reraised(self):
        nodes = FakeNodes()
        plugin = m20.M20MotionPlugin(nodes)
        with self.assertRaises(ValueError):
            plugin.dispatch("axis", {"x": 2, "y": 0, "yaw": 0})
        self.assertEqual("motion_command_failed", nodes.events[-1]["event"])

    def test_native_stream_uses_independent_thread_and_repeated_zero_stop(self):
        nodes = self.make_stream_nodes()
        try:
            result = nodes.set_native_velocity(21, {"X": 0.1, "Y": 0.0, "Yaw": 0.0}, duration=0.12)
            self.assertEqual((0.12, True), (result["duration"], result["auto_stop"]))
            deadline = time.monotonic() + 1
            while not any(event.get("reason") == "duration_expired" for event in nodes.events) and time.monotonic() < deadline:
                time.sleep(0.01)
            stopped = next(event for event in nodes.events if event.get("reason") == "duration_expired")
            self.assertLess(stopped["stop_delay"], 0.08)
            zero_calls = [items for _, items in nodes.native.velocity_calls if items and all(value == 0 for value in items.values())]
            self.assertEqual(3, len(zero_calls))
        finally:
            self.stop_stream_nodes(nodes)

    def test_signal_stops_velocity_before_http_poll_returns(self):
        from common import vendor_runtime as runtime

        nodes = self.make_stream_nodes()
        self.addCleanup(self.stop_stream_nodes, nodes)
        handlers, server = {}, Mock()

        def serve():
            nodes.set_native_velocity(21, {"X": 0.2}, duration=0)
            handlers[runtime.signal.SIGTERM](runtime.signal.SIGTERM, None)
            handlers[runtime.signal.SIGINT](runtime.signal.SIGINT, None)
            self.assertIsNone(nodes._motion_command)
            time.sleep(0.12)  # Hold the HTTP loop open for two refresh intervals.
            self.assertEqual([0.2, 0, 0, 0], [v["X"] for _, v in nodes.native.velocity_calls])

        server.serve_forever.side_effect = serve
        with (patch.multiple(runtime, configure_cyclonedds=Mock(), DualDomainROS2=Mock(),
                             ThreadingHTTPServer=Mock(return_value=server), start_registration=Mock()),
              patch.object(runtime.signal, "signal", handlers.__setitem__), patch("common.logsafe.install")):
            runtime.run_driver(__file__, "test", "test", lambda *_: [m20.M20MotionPlugin(nodes)],
                               config={"mcp_port": 9000})

    def test_switching_transport_stops_old_stream_before_new_command(self):
        nodes = self.make_stream_nodes()
        try:
            nodes.set_native_velocity(21, {"X": 0.2, "Y": 0.0, "Yaw": 0.0}, duration=0)
            nodes.set_ros_velocity(0.1, 0.0, 0.0, duration=0)
            native_zeros = [items for _, items in nodes.native.velocity_calls if items and all(value == 0 for value in items.values())]
            self.assertEqual(3, len(native_zeros))
            self.assertEqual((0.1, 0.0, 0.0), nodes.nav_frames[-1])
        finally:
            self.stop_stream_nodes(nodes)

    def test_missed_watchdog_stops_and_never_replays_stale_motion(self):
        nodes = self.make_stream_nodes()
        try:
            nodes.set_native_velocity(21, {"X": 0.2, "Y": 0.0, "Yaw": 0.0}, duration=0)
            with nodes._motion_condition:
                nodes._motion_command["last_send"] = time.monotonic() - 0.6
                nodes._motion_command["next_send"] = time.monotonic() - 0.5
                nodes._motion_condition.notify_all()
            deadline = time.monotonic() + 1
            while not any(event.get("reason") == "stream_watchdog_expired" for event in nodes.events) and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertTrue(any(event.get("reason") == "stream_watchdog_expired" for event in nodes.events))
            count_after_stop = len(nodes.native.velocity_calls)
            time.sleep(0.12)
            self.assertEqual(count_after_stop, len(nodes.native.velocity_calls))
            self.assertIsNone(nodes._motion_command)
        finally:
            self.stop_stream_nodes(nodes)

    def test_motion_stream_is_not_a_ros_timer(self):
        source = (DRIVER / "device.py").read_text()
        self.assertIn('name="m20-motion-stream"', source)
        self.assertNotIn("create_timer(0.05, self._send_active_native_velocity)", source)
        self.assertNotIn("create_timer(0.1, self._publish_active_velocity)", source)

    def test_camera_identity_enable_gate_and_native_power(self):
        for name, disabled, side in (("camera_front", "camera_rear", "Front"),
                                     ("camera_rear", "camera_front", "Back")):
            nodes = Mock(is_pro=False, native=protocol.BasicServerClient({}), streams={},
                         internal_streams={"motion_info": {"robot_topic": "/MOTION_INFO"}})
            with (self.subTest(camera=name), patch.object(m20, "M20Nodes", return_value=nodes),
                  patch.dict(sys.modules, {"sensor_msgs.msg": Mock(), "std_msgs.msg": Mock()})):
                config = {disabled: {"enabled": False}, "battery": {"enabled": False}}
                plugins = m20.build_plugins(config, "host", Mock())
                card, = (p for p in plugins if isinstance(p, m20.M20CameraPlugin))
                self.assertEqual(name, card.PREFIX)
                self.assertEqual(name, card.get_tool()["name"])
                topics = [c.args[1] for c in nodes.core.create_publisher.call_args_list]
                self.assertNotIn(f"/host/lynx_m20/{disabled}", topics)
                self.assertIsNone(card.dispatch("info", {})["power_on"])
                for value, expected in ((1, True), (0, False), (2, None), ("1", None), (True, None)):
                    items = {"DevEnable": {"Video": {side: value}}}
                    nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 5, "Items": items}})
                    self.assertIs(card.dispatch("info", {})["power_on"], expected)

    def test_camera_reconnects_after_worker_failure_and_missing_reference(self):
        from deep_robotics.lynx_m20 import camera

        nodes = Mock()
        nodes.core.errors.return_value = {}
        messages = SimpleNamespace(CompressedImage=lambda **args: SimpleNamespace(header=SimpleNamespace(), **args))
        with patch.dict(sys.modules, {"sensor_msgs.msg": messages}):
            card = camera.M20CameraPlugin(nodes, "host", "camera_front", "rtsp://camera")
        old, latest = b"\xff\xd8old\xff\xd9", b"\xff\xd8new\xff\xd9"
        with (patch("deep_robotics.lynx_m20.rtsp_jpeg.ffmpeg_executable", return_value="/media/ffmpeg"),
              patch.object(camera, "Popen") as spawn, patch.object(camera.select, "select") as ready,
              patch.object(card._stop, "wait", side_effect=[False] * 5 + [True]), patch("builtins.print") as log):
            process = spawn.return_value
            spawn.side_effect = [process] + [RuntimeError("worker failed")] * 2 + [process] * 3
            proc = process.__enter__.return_value
            proc.poll.return_value = None
            proc.returncode = 1
            proc.stdout.read.side_effect = [old + latest + old[:1], old[1:]] + [latest, b""] * 3
            proc.stderr.read.return_value = b"Could not find ref with POC"
            out = ([proc.stdout], [], [])
            ready.side_effect = [out, out, ([proc.stderr, proc.stdout], [], [])] + [out] * 6
            card.dispatch("start", {})
            card._thread.join(2)
            self.assertFalse(card._thread.is_alive())
            self.assertEqual("unavailable", card.dispatch("info", {})["stream_state"])
            self.assertEqual("idle", card.dispatch("stop", {})["stream_state"])
        for event in ("streaming", "ffmpeg exited", "worker failed", "H.265"):
            self.assertEqual(1, str(log.call_args_list).count(event), event)
        frames = [call.args[0].data.tobytes() for call in card.publisher.publish.call_args_list]
        self.assertEqual([latest, old] + [latest] * 3, frames)

    def test_heartbeat_discards_invalid_reports_and_resets_after_two_timeouts(self):
        client = protocol.BasicServerClient({})
        tcp = client._tcp = Mock()
        frame = protocol.encode_frame
        stream = (frame(0, 1002, 4, {"MotionStatus": {"Roll": 0}}) + frame(1, 100, 100)
                  + frame(0, 1002, 5, {"DevEnable": {"Video": {"Front": 1}}})
                  + frame(0, 1002, 6, {"BasicStatus": {"Gait": 0}})
                  + frame(0, 1002, 7, {"LocationStatus": {"Location": 1}}))
        location = frame(0, 1007, 3, {"LocationStatus": {"Location": 0}})
        tcp.recv.side_effect = [stream[:12], stream[12:], frame(2, 100, 100) + location,
                                frame(0, 1002, 6, {"ErrorCode": 9}), TimeoutError(), TimeoutError()]
        self.assertEqual("waiting", client.report(6)["state"])
        with patch.object(time, "monotonic", return_value=100) as clock:
            client.request(100, 100)
            for command in (4, 5, 6):
                self.assertIn("PatrolDevice", client.report(command))
            self.assertEqual(1, client.localization()["code"])
            clock.return_value += protocol.REPORT_STALE_AFTER_S
            self.assertEqual("stale", client.report(6)["state"])
            client.request(100, 100)
            self.assertEqual(0, client.localization()["code"])
        self.assertRaises(TimeoutError, client.request, 100, 100)
        self.assertEqual("error", client.report(6)["state"])
        self.assertRaises(TimeoutError, client.request, 100, 100)
        tcp.close.assert_called_once()

    def test_tcp_wait_cannot_block_udp_velocity(self):
        class FakeUdp:
            def __init__(self): self.sent = []
            def sendto(self, payload, address): self.sent.append((payload, address))

        client = protocol.BasicServerClient({"basic_server": {"enabled": True}})
        client._udp = FakeUdp()
        completed = threading.Event()
        with client._tcp_lock:
            worker = threading.Thread(
                target=lambda: (client.send_velocity(21, {"X": 0.1}), completed.set()),
                daemon=True,
            )
            worker.start()
            self.assertTrue(completed.wait(0.2), "UDP velocity was blocked by the TCP request lock")
        worker.join(1)
        self.assertEqual(1, len(client._udp.sent))

    def test_tcp_keeps_mode_reports_after_the_reply_in_the_same_read(self):
        client = protocol.BasicServerClient({})
        client._tcp = Mock()
        reply = protocol.encode_frame(1, 100, 100)
        report = protocol.encode_frame(42, 1002, 6, {"ControlUsageMode": 1})
        client._tcp.recv.return_value = reply + report
        with patch.object(protocol.time, "monotonic", return_value=10):
            self.assertEqual(100, client.request(100, 100)["PatrolDevice"]["Type"])
            self.assertEqual(protocol.decode_frame(report)[1], client.read_report("1002:6", since=0, max_age=3))
            self.assertIsNone(client.read_report("1002:6", since=10, max_age=3))
        with patch.object(protocol.time, "monotonic", return_value=14):
            self.assertIsNone(client.read_report("1002:6", since=0, max_age=3))
        client.close()
        with patch.object(protocol.time, "monotonic", return_value=11):
            self.assertIsNone(client.read_report("1002:6", since=0, max_age=3))

    def test_tcp_closed_connection_fails_immediately(self):
        client = protocol.BasicServerClient({})
        client._tcp = Mock()
        client._tcp.recv.return_value = b""
        with self.assertRaises(ConnectionError):
            client.request(100, 100)

    def test_light_commands_use_documented_native_protocol(self):
        nodes = FakeNodes()
        lights = m20.M20LightsPlugin(nodes).dispatch("lights", {"front": "on", "rear": "off"})
        self.assertEqual((1101, 2, {"Front": 1, "Back": 0}), (lights["type"], lights["command"], lights["items"]))

    def test_all_card_lifecycle_dispatch_is_separate_from_business_commands(self):
        from unittest.mock import Mock
        from common.vendor_runtime import DriverBundle
        nodes = Mock()
        nodes.status_topics = {key: f"/host/lynx_m20/{key}" for key in ("state", *m20.NATIVE_REPORTS)}
        nodes.streams = {"imu": {"topic": "/host/lynx_m20/imu", "format": "data/json"},
                         "odometry": {"topic": "/host/lynx_m20/odometry", "format": "data/odometry"}}
        nodes.motion_event_topic = "/host/lynx_m20/motion_events"
        plugins = [m20.M20StatePlugin(nodes), m20.M20MotionPlugin(nodes),
                   m20.M20MotionEventsPlugin(nodes), m20.M20ChargePlugin(nodes),
                   m20.M20HibernatePlugin(nodes), m20.M20LightsPlugin(nodes),
                   m20.M20ProNavigationPlugin(nodes)]
        bundle = DriverBundle(plugins)
        for definition in bundle.get_all_tools():
            if definition["type"] == "resource":
                continue
            name = definition["name"]
            with self.subTest(card=name):
                nodes.reset_mock()
                self.assertEqual("ready", bundle.dispatch(name, {"action": "info"})["state"])
                expected = "running" if definition.get("topic_out") else "ready"
                self.assertEqual(expected, bundle.dispatch(name, {"action": "start"})["state"])
                self.assertEqual("idle", bundle.dispatch(name, {"action": "stop"})["state"])
                nodes.native.request.assert_not_called()
                nodes.charge_pub.publish.assert_not_called()
                nodes.publish_motion_state.assert_not_called()
                nodes.publish_motion_event.assert_not_called()
                if name == "motion":
                    nodes.stop_velocity.assert_called_once()
                else:
                    nodes.stop_velocity.assert_not_called()
                nodes.close.assert_not_called()

    def test_charging_actions_have_distinct_names_and_keep_protocol(self):
        from unittest.mock import Mock
        nodes = Mock()
        nodes.run_motion.side_effect = lambda command, *args, **kwargs: command(*args)
        plugin = m20.M20ChargePlugin(nodes)
        actions = plugin.get_tool()["inputSchema"]["properties"]["action"]["enum"]
        self.assertEqual({"start_charging", "stop_charging", "reset"}, set(actions))
        for action, value in (("start_charging", 1), ("stop_charging", 0), ("reset", 2)):
            plugin.dispatch(action, {"transport": "native"})
            nodes.native.request.assert_called_with(2, 24, {"Charge": value})
        nodes.reset_mock()
        with self.assertRaises(ValueError):
            plugin.dispatch("unknown", {})
        nodes.native.request.assert_not_called()

    def test_base_driving_cards_declare_shared_resources(self):
        nodes = Mock()
        motion = m20.M20MotionPlugin(nodes).get_tool()
        navigation = m20.M20ProNavigationPlugin(nodes).get_tool()
        charging = m20.M20ChargePlugin(nodes).get_tool()
        hibernation = m20.M20HibernatePlugin(nodes).get_tool()
        self.assertEqual("base", motion["inputSchema"]["x-resource"])
        self.assertEqual(["base", "map"], navigation["inputSchema"]["x-resource"])
        self.assertEqual("base", charging["inputSchema"]["x-resource"])
        self.assertEqual("base", hibernation["inputSchema"]["x-resource"])

    def test_motion_summary_reports_feedback_age(self):
        nodes = object.__new__(m20.M20Nodes)
        nodes.lock = threading.Lock()
        nodes.values = {"motion_info": {"data": {"motion_state": {"state": 4}}}}
        nodes._received_at = {"motion_info": time.monotonic()}
        fresh = nodes.motion_summary()
        self.assertEqual(4, fresh["state"])
        self.assertLess(fresh["age_s"], 1)

    def test_hibernation_uses_basic_status_fallback_when_push_is_missing(self):
        nodes = Mock(native=Mock(enabled=True), is_pro=False, sleep_interlock=False)
        nodes.native.read_report.return_value = None
        nodes.native.request.return_value = {
            "PatrolDevice": {"Type": 1002, "Command": 6,
                              "Items": {"ControlUsageMode": 0}}
        }
        nodes.motion_active.return_value = False
        nodes.motion_summary.return_value = {
            "state": 4, "age_s": 0.1, "vel_x": 0, "vel_y": 0, "vel_yaw": 0,
        }
        result = m20.M20HibernatePlugin(nodes)._check()
        self.assertTrue(result["sleep_ready"])
        nodes.native.request.assert_called_once_with(1002, 6, None)

    def test_unknown_hibernation_and_navigation_actions_fail_without_commands(self):
        from unittest.mock import Mock
        for cls in (m20.M20HibernatePlugin, m20.M20LightsPlugin, m20.M20ProNavigationPlugin):
            nodes = Mock()
            plugin = cls(nodes)
            with self.assertRaises(ValueError):
                plugin.dispatch("unknown", {"enabled": True, "x": 1, "y": 2, "yaw": 0})
            nodes.native.request.assert_not_called()

    def test_standard_and_pro_boundaries_are_explicit(self):
        config = (DRIVER / "config.yaml").read_text()
        source = (DRIVER / "device.py").read_text()
        readme = (DRIVER / "README.md").read_text()
        self.assertIn('model_variant: "standard"', config)
        self.assertIn("if nodes.is_pro", source)
        self.assertIn("仅 M20 Pro", readme)
        self.assertIn("未提供舞蹈", readme)

    def test_ros2_uses_official_fastdds_topics_and_pinned_drdds(self):
        config = (DRIVER / "config.yaml").read_text()
        dockerfile = (DRIVER / "Dockerfile").read_text()
        for topic in ("/MOTION_STATE", "/GAIT", "/NAV_CMD", "/MOTION_INFO", "/IMU", "/LIDAR/POINTS", "/HES_STATUS", "/CHARGE", "/JOINTS_DATA"):
            self.assertIn(topic, config)
        self.assertIn("rmw_fastrtps_cpp", dockerfile)
        self.assertIn("a0d1a29eec5c4db5a9107595bb51e3be8122b86c", dockerfile)
        self.assertIn("deep-robotics-msg-${DEEP_ROBOTICS_MSG_REV}.zip", dockerfile)
        self.assertIn("1d268a76e80af8ea5aa3dc28de0c236de87bce55a5d397fdad1e23515f02a537", dockerfile)
        self.assertIn("sha256sum -c -", dockerfile)
        self.assertIn("python3 -m zipfile -e", dockerfile)
        self.assertNotIn("apt-get install -y --no-install-recommends unzip", dockerfile)
        self.assertNotIn("git clone", dockerfile)

        archive = DRIVER / "deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip"
        self.assertTrue(archive.is_file())
        import hashlib
        self.assertEqual(
            "1d268a76e80af8ea5aa3dc28de0c236de87bce55a5d397fdad1e23515f02a537",
            hashlib.sha256(archive.read_bytes()).hexdigest(),
        )

    def test_container_preserves_repository_depth_for_entrypoint(self):
        dockerfile = (DRIVER / "Dockerfile").read_text()
        self.assertIn("/work/deep_robotics/lynx_m20/", dockerfile)
        self.assertIn("python3 /work/deep_robotics/lynx_m20/main.py", dockerfile)
        self.assertNotIn("python3 /work/main.py", dockerfile)

    def test_no_stale_s10_identity_remains(self):
        old_model = "s" + "10"
        text_suffixes = {".md", ".py", ".yaml", ".yml", ".txt", ""}
        files = [path for path in DRIVER.glob("*") if path.suffix in text_suffixes]
        stale = [str(path) for path in files if path.is_file() and old_model in path.read_text().lower()]
        # The repository also supports the other robot; only inspect the M20 rows.
        for path in (ROOT / "README.md", ROOT / "README_zh.md"):
            rows = [line for line in path.read_text(encoding="utf-8").splitlines() if "deep_robotics/lynx_m20" in line]
            if any(old_model in row.lower() for row in rows):
                stale.append(str(path))
        self.assertEqual([], stale)

    def test_build_selector_metadata_is_english(self):
        metadata = (DRIVER / "driver.yaml").read_text()
        self.assertIn("name: DEEP Robotics Lynx M20 Driver", metadata)
        self.assertNotRegex(metadata, r"[\u4e00-\u9fff]")


class LynxM20LidarDeploymentTests(unittest.TestCase):
    def setUp(self):
        self.nodes = object.__new__(m20.M20Nodes)
        self.nodes.lock = threading.Lock()
        self.nodes.values, self.nodes._received_at = {}, {}
        self.nodes._publish_errors = {}
        self.nodes.robot = Mock()
        self.nodes.core = SimpleNamespace(errors=dict)
        self.nodes.native = protocol.BasicServerClient({})
        self.nodes.internal_streams = {"motion_info": {"robot_topic": "/MOTION_INFO"}}
        self.nodes.streams = {"lidar": {"topic": "/core/lidar", "robot_topic": "/LIDAR/POINTS"}}

    def test_native_monitors_publish_new_reports_once_and_keep_raw_queries(self):
        outputs = {}
        self.nodes.core.create_publisher = lambda cls, topic, depth: outputs.setdefault(topic, Mock())
        self.nodes._start_state_stream(SimpleNamespace, "/host/lynx_m20")
        plugin = m20.M20StatePlugin(self.nodes)
        publish = self.nodes.robot.create_timer.call_args.args[1]
        reports = {"native_motion_status": (4, {"MotionStatus": {"Roll": 0}}),
                   "native_device_status": (5, {"BatteryStatus": {"Voltage": 72}}),
                   "native_basic_status": (6, {"BasicStatus": {"Gait": 0}})}
        for cmd, items in reports.values():
            self.nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": cmd, "Items": items}})
        publish()
        publish()
        for name, (_, items) in reports.items():
            args = {"_tool_name": name}
            topic = plugin.dispatch("info", args)["topic_out"][0]["topic"]
            outputs[topic].publish.assert_called_once()
            self.assertEqual(items, plugin.dispatch("read", args)["PatrolDevice"]["Items"])
            self.assertEqual(items, json.loads(outputs[topic].publish.call_args.args[0].data))

    def test_replayed_cloud_goes_stale_and_reset_needs_progress(self):
        publisher = Mock()
        receive = self.nodes._lidar_callback("lidar", publisher, SimpleNamespace)
        cloud = self.cloud([(1, 2, 3, 0)])
        with patch.object(time, "monotonic") as now:
            for at, sec in ((0, 100), (1, 100), (3, 100), (6, 100), (7, 0), (9, 90)):
                now.return_value, cloud.header.stamp.sec = at, sec
                receive(cloud)
            publisher.publish.assert_called_once()
            self.assertEqual("stale", self.nodes.lidar_status("lidar")["state"])
            cloud.header.stamp.nanosec = 100_000_000
            receive(cloud)
            self.assertEqual(2, publisher.publish.call_count)
            self.assertEqual("fresh", self.nodes.lidar_status("lidar")["state"])
            now.return_value = 10
            cloud.header.stamp.sec += 1
            cloud.data = b""
            receive(cloud)
            status = self.nodes.lidar_status("lidar")
            self.assertEqual(("invalid", 1.0), (status["state"], status["age_s"]))

    def test_joint_stream_recovers_from_invalid_frames(self):
        nodes = self.nodes
        nodes._joint_drops = 0
        nodes._joint_invalid = False
        nodes.streams["joints"] = dict(topic="/skeleton", robot_topic="/JOINTS_DATA")
        skeleton = Mock()
        receive = nodes._callback("joints", skeleton, string_type=SimpleNamespace)
        with patch("builtins.print") as log:
            receive({})
            receive({"data": {"joints_data": [{"data_id": 3, "position": 1}]}})
            log.assert_called_once()
        skeleton.publish.assert_not_called()
        self.assertEqual("invalid", nodes.snapshot()["stream_status"]["joints"]["state"])
        for position in (0.3, 0.4):
            knee = {"name": "2", "position": position, "velocity": 0.5, "torque": -0.25, "motion_temp": 34}
            msg = {"data": {"joints_data": [knee, {"name": "1", "position": "bad"}]}}
            receive(msg)
            self.assertEqual(msg, nodes.values["joints"])
            joints = json.loads(skeleton.publish.call_args.args[0].data)["joints"]
            self.assertIsNone(joints[1]["q"])
            self.assertAlmostEqual(math.radians(160) - position, joints[2]["q"])
            self.assertEqual((-0.5, 0.25, 34), (joints[2]["dq"], joints[2]["tau"], joints[2]["temperature"]))
        skeleton.publish.side_effect = RuntimeError()
        receive(msg)
        skeleton.publish.side_effect = None
        self.assertEqual("publish_error", nodes.snapshot()["stream_status"]["joints"]["state"])
        receive(msg)
        self.assertEqual("fresh", nodes.snapshot()["stream_status"]["joints"]["state"])
        status = nodes._stream_status("joints", time.monotonic(), {"/skeleton": "failed"})
        self.assertEqual("publish_error", status["state"])

    def test_motion_updates_state_and_averages_available_odom_axes(self):
        self.nodes.is_pro = False
        self.nodes.core.create_publisher = Mock()
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}):
            self.nodes.odom = m20.M20OdomPlugin(self.nodes, "host")
        self.nodes._last_motion_state = self.nodes._last_gait = None
        receive = self.nodes._callback("motion_info", None)
        received_ms = 1_700_000_000_100
        for load in (0.0, 6.25):
            with patch.object(time, "time_ns", return_value=received_ms * 1_000_000):
                receive({"header": {"stamp": {"sec": 1_700_000_000}},
                         "data": {"payload": load, "vel_x": float("nan"), "vel_y": load, "vel_yaw": 0}})
            cached = self.nodes.snapshot()["motion_info"]["data"]
            self.assertIsNone(cached["vel_x"])
            self.assertEqual(load or None, cached.get("payload"))
        period, flush = self.nodes.robot.create_timer.call_args.args
        self.assertEqual(0.1, period)
        flush()
        flush()
        self.nodes.odom.publisher.publish.assert_called_once()
        self.assertEqual("fresh", self.nodes.snapshot()["stream_status"]["odom"]["state"])
        sample = self.nodes.values["odom"]
        self.assertEqual([None, 3.125, None, None, None, 0], sample["twist"])
        self.assertEqual(received_ms, sample["stamp_ms"])
        self.assertEqual(self.nodes.odom.interface["timing"]["stamp_source"], sample["vendor"]["stamp_source"])

        # Bypass the state cache so the odom plugin must sanitize each axis itself.
        self.nodes.odom.observe({"vel_x": math.nan, "vel_y": 1, "vel_yaw": math.inf}, time.monotonic(), received_ms)
        self.nodes.odom.observe({"vel_x": -math.inf}, time.monotonic(), received_ms + 1)
        flush()
        sample = json.loads(self.nodes.odom.publisher.publish.call_args.args[0].data)
        self.assertEqual([None, 1, None, None, None, None], sample["twist"])
        self.assertEqual(1, sample["vendor"]["samples"])

    def test_compose_model_selection(self):
        import yaml
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        self.assertIn("M20_MODEL_VARIANT", service["environment"])
        self.assertEqual(["/opt/phanthy-motus/.env"], service["env_file"])
        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual("standard", m20.resolve_model_variant(config))
            os.environ["M20_MODEL_VARIANT_DEFAULT"] = "pro"
            self.assertEqual("pro", m20.resolve_model_variant(config))
            os.environ["M20_MODEL_VARIANT"] = "standard"
            self.assertEqual("standard", m20.resolve_model_variant(config))

    @staticmethod
    def cloud(points):
        fields = [SimpleNamespace(name=name, count=1, offset=4 * i, datatype=7 if i < 3 else 8)
                  for i, name in enumerate(("x", "y", "z", "timestamp"))]
        return SimpleNamespace(fields=fields, width=1, height=len(points), point_step=20, row_step=24,
                               header=SimpleNamespace(frame_id="laser", stamp=SimpleNamespace(sec=1, nanosec=0)),
                               is_bigendian=True, data=b"".join(struct.pack(">fffd4x", *p) for p in points))

    def test_padded_big_endian_xyz_filter_and_sample(self):
        cloud = self.cloud([(0, 0, 0, 0), (1, 2, 3, 0), (float("nan"), 0, 0, 0),
                            (2, 0, 0, 0), (-4, 5, -6, 0), (4, 0, 0, 0)])
        with patch.object(m20, "MAX_LIDAR_POINTS", 2):
            packet, count = m20.pack_lidar_cloud(cloud)
        self.assertEqual(2, count)
        self.assertEqual((12, 2, 1, 2, 3, -4, 5, -6), struct.unpack("<II6f", packet))

    def test_invalid_cloud_layout_fields_and_combined_pro_sweeps(self):
        for change in (dict(name="bad"), dict(count=2), dict(datatype=4), dict(offset=19)):
            cloud = self.cloud([(1, 2, 3, 0)])
            vars(cloud.fields[0]).update(change)
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "field"):
                m20.pack_lidar_cloud(cloud)
        cloud = self.cloud([(1, 2, 3, 0)])
        cloud.data = cloud.data[:-1]
        with self.assertRaisesRegex(ValueError, "layout"):
            m20.pack_lidar_cloud(cloud)
        for stamps in ((0, .09, .02), (0, .1, .2)):
            with self.assertRaisesRegex(ValueError, "send_separately"):
                m20.pack_lidar_cloud(self.cloud([(1, 2, 3, t) for t in stamps]))

    def test_standard_publishes_both_clouds_and_only_caches_metadata(self):
        robot, core, outputs = Mock(), Mock(), {}
        core.create_publisher.side_effect = lambda cls, topic, depth: outputs.setdefault(topic, Mock())
        modules = {name: Mock() for name in ("drdds.msg", "nav_msgs.msg", "sensor_msgs.msg", "rclpy.qos")}
        modules["rclpy.node"] = Mock(Node=Mock(return_value=robot))
        modules["deep_robotics.lynx_m20.domain_bridge"] = Mock(CoreBridge=Mock(return_value=core))
        core.errors.return_value = {}
        array_type = Mock(side_effect=SimpleNamespace)
        modules["std_msgs.msg"] = SimpleNamespace(String=SimpleNamespace, UInt8MultiArray=array_type)
        with (patch.dict(sys.modules, modules), patch.dict(os.environ, {}, clear=True), patch("threading.Thread")):
            state = m20.build_plugins({"basic_server": {"enabled": False}}, "host", Mock())[0]
        receive = {topic: callback for (cls, topic, callback, qos), _ in robot.create_subscription.call_args_list
                   if cls is modules["sensor_msgs.msg"].PointCloud2}
        scan = self.cloud([(1, 2, 3, 0)] * m20.MAX_LIDAR_POINTS + [(1, 2, 3, .2)])
        for key, source in (("lidar", "/LIDAR/POINTS"), ("lidar_rear", "/LIDAR/POINTS2")):
            topic = f"/host/lynx_m20/{key}"
            receive[source](scan)
            output = [dict(topic=topic, format="sensor/pointcloud")]
            self.assertEqual(output, state.dispatch("info", {"_tool_name": key})["topic_out"])
            self.assertEqual(output, next(t["topic_out"] for t in state.get_tools() if t["name"] == key))
            core.create_publisher.assert_any_call(array_type, topic, 1)
            packet = outputs[topic].publish.call_args.args[0].data
            self.assertEqual((12, m20.MAX_LIDAR_POINTS), struct.unpack_from("<II", packet))
            self.assertEqual(8 + 12 * m20.MAX_LIDAR_POINTS, len(packet))
        with patch.object(time, "monotonic", return_value=time.monotonic()):
            next(call.args[1] for call in robot.create_timer.call_args_list if call.args[0] == 1.0)()
            snapshot = state.dispatch("read", {"_tool_name": "state"})
        self.assertEqual(snapshot, json.loads(outputs["/host/lynx_m20/state"].publish.call_args.args[0].data))
        self.assertLess(len(json.dumps(snapshot)), 2000)
        for key in ("lidar", "lidar_rear"):
            self.assertNotIn("data", snapshot[key])
            self.assertEqual(scan.height, snapshot[key]["point_count"])
            self.assertEqual(m20.MAX_LIDAR_POINTS, snapshot[key]["output_points"])
            self.assertEqual("fresh", snapshot["stream_status"][key]["state"])

    def test_robot_and_core_use_separate_profiles(self):
        from xml.etree import ElementTree as ET
        entry = load_entry()
        bridge = load("m20_bridge", DRIVER / "domain_bridge.py")
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        core = str(Path(temp.name) / "core.xml")
        Path(core).write_text("<dds/>")
        config = {"name": "Renamed M20", "basic_server": {"host": "10.21.33.103"}, "ros": {"core_domain_id": None}}

        def check_profiles(*_, config):
            self.assertIsNone(config["ros"]["core_domain_id"])
            robot = os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"]
            xml = ET.parse(robot)
            for tag in ("interfaceWhiteList", "defaultUnicastLocatorList", "metatrafficUnicastLocatorList"):
                addresses = xml.findall(f".//{{*}}{tag}//{{*}}address")
                self.assertEqual(["127.0.0.1", "10.21.33.212"], [a.text for a in addresses])
            with patch.object(bridge.multiprocessing, "get_context") as context, patch("threading.Thread"):
                publisher = bridge.CoreBridge(os.environ["M20_CORE_FASTDDS_PROFILE"])
                publisher._stop.is_set.return_value = False
                publisher.start()
                publisher._stop.is_set.return_value = True
            context.assert_called_once_with("spawn")
            context.return_value.Process.return_value.start.assert_called_once()
            worker = context.return_value.Process.call_args.kwargs
            ros = Mock()
            ros.init.side_effect = lambda **_: self.assertEqual(core, os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
            modules = {"rclpy": ros, "rclpy.node": Mock(), "rclpy.serialization": Mock(),
                       "rosidl_runtime_py.utilities": Mock()}
            with (patch.dict(sys.modules, modules), patch("common.logsafe.install"),
                  patch.dict(os.environ, {"FASTDDS_DEFAULT_PROFILES_FILE": robot})):
                worker["target"](*worker["args"])
                self.assertNotIn("FASTDDS_DEFAULT_PROFILES_FILE", os.environ)
            ros.init.assert_called_once_with(domain_id=42)
            self.assertEqual(robot, os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])

        for setting in ({}, {"M20_MODEL_VARIANT": "pro"}, {"M20_MODEL_VARIANT_DEFAULT": "pro"}):
            env = {"M20_CORE_FASTDDS_PROFILE": core, "FASTRTPS_DEFAULT_PROFILES_FILE": core, **setting}
            with (patch.dict(os.environ, env, clear=True), patch.object(entry.socket, "socket") as factory,
                  patch.object(entry, "load_config", return_value=config.copy()),
                  patch.object(entry, "run_driver", side_effect=check_profiles) as run):
                sock = factory.return_value.__enter__.return_value
                sock.getsockname.return_value = ("10.21.33.212", 0)
                entry.main()
                run.assert_called_once()
                # The Pro suffix follows the variant, not one exact configured name.
                self.assertEqual("Renamed M20 Pro" if setting else "Renamed M20",
                                 run.call_args.kwargs["config"]["name"])
                sock.connect.assert_called_once_with(("10.21.33.103", 30001))

    def test_dds_failure_is_local_and_clears_after_success(self):
        bridge = load("m20_bridge", DRIVER / "domain_bridge.py")
        front, rear, stop, node = Mock(), Mock(), Mock(), Mock()
        front.publish.side_effect = [RuntimeError(), None]
        node.create_publisher.side_effect = [front, rear]
        lanes = [(Mock(), name, "std_msgs/msg/UInt8MultiArray", 1, SimpleNamespace(value=False))
                 for name in ("front", "rear")]
        stop.is_set.side_effect = [False, False, True]
        errors = []
        rear.publish.side_effect = lambda _: errors.append(bool(lanes[0][-1].value))
        modules = {"rclpy": Mock(), "rclpy.node": Mock(Node=Mock(return_value=node)),
                   "rclpy.serialization": Mock(), "rosidl_runtime_py.utilities": Mock()}
        with patch.dict(sys.modules, modules), patch("common.logsafe.install"), patch.dict(os.environ):
            bridge._publish_core("core.xml", 42, lanes, stop, Mock())
        front.publish.assert_called_with(modules["rclpy.serialization"].deserialize_message.return_value)
        self.assertEqual([True, False], errors)

    def test_dead_dds_worker_marks_stream_and_requests_restart_once(self):
        bridge = load("m20_bridge", DRIVER / "domain_bridge.py")
        with patch.object(bridge.multiprocessing, "get_context") as context, patch.dict(sys.modules, {"rclpy.serialization": Mock()}):
            core = self.nodes.core = bridge.CoreBridge(__file__)
            core._stop.is_set.return_value = False
            publisher = core.create_publisher(str, "/core/lidar", 1)
        core._worker = Mock(exitcode=1)
        core._worker.is_alive.return_value = False
        publisher.publish("lost")
        context.return_value.Queue.return_value.put_nowait.assert_not_called()
        self.assertEqual("publish_error", self.nodes.lidar_status("lidar")["state"])
        self.assertEqual({"/core/lidar": "worker_exited"}, self.nodes.snapshot()["publish_errors"])
        core._stop.wait.return_value = False
        with patch.object(bridge.os, "kill") as kill:
            core._monitor_worker()
            kill.assert_called_once_with(os.getpid(), bridge.signal.SIGTERM)

    def test_robot_dds_rejects_unassigned_address(self):
        entry = load_entry()
        with (TemporaryDirectory() as tmp, patch.dict(os.environ, {}, clear=True),
              patch.object(entry.socket, "socket") as factory):
            factory.return_value.__enter__.return_value.bind.side_effect = OSError("not assigned")
            with self.assertRaisesRegex(ValueError, "Cannot select"):
                entry.configure_body_dds(Path(tmp) / "body.xml", {"ros": {"robot_dds_address": "10.21.33.99"}})


if __name__ == "__main__":
    unittest.main()

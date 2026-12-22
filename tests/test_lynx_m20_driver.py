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
    # main.py does `from device import ...`; other drivers' tests leave their own
    # top-level `device` in sys.modules, so pin it to M20's for the import.
    with patch.dict(sys.modules, {"device": m20}):
        return load("m20_entry", DRIVER / "main.py")


class FakeNative:
    def __init__(self): self.velocity_calls = []
    def request(self, message_type, command, items=None):
        return {"type": message_type, "command": command, "items": items or {}}
    def send_velocity(self, command, items):
        self.velocity_calls.append((command, dict(items)))
        return {"command": command, "items": items}


class FakeNodes:
    def __init__(self):
        self.native = FakeNative()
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
            state_output = [{"topic": "/host/lynx_m20/state", "format": "data/json"}]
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

        for name in FakeStateNodes.streams:
            info = plugin.dispatch("info", {"_tool_name": name})
            self.assertEqual("ready", info["state"])
            self.assertEqual(static_topics[name], info["topic_out"])

    def test_front_and_rear_camera_lifecycle_and_jpeg_output(self):
        from common.camera_info import parse

        frame = b"\xff\xd8jpeg\xff\xd9"
        messages = SimpleNamespace(CompressedImage=lambda: SimpleNamespace(header=SimpleNamespace()))
        for name, path in (("camera_front", "video1"), ("camera_rear", "video2")):
            with (self.subTest(camera=name), patch.dict(sys.modules, {"sensor_msgs.msg": messages}),
                  patch.object(threading, "Thread") as worker, patch.object(time, "monotonic", return_value=1) as clock):
                nodes = Mock(native=protocol.BasicServerClient({}))
                nodes.core.errors.return_value = {}
                url = f"rtsp://10.21.31.103:8554/{path}"
                camera = m20.M20CameraPlugin(nodes, "host", name, url)
                port = {"topic": f"/host/lynx_m20/{name}", "format": "image/jpeg"}
                expected = dict(port, schema="motus.camera/1", id=f"deep_robotics/lynx_m20/{name}",
                                width=480, height=360, half_fov_rad=None, source="unknown")
                self.assertEqual([port], camera.get_tool()["topic_out"])

                def dispatch(action, power=None):
                    reply = camera.dispatch(action, {})
                    self.assertEqual([port], reply.pop("topic_out"))
                    if action == "info":
                        self.assertIs(power, reply.pop("power_on"))
                        spec, = reply.pop("camera_info")
                        self.assertEqual(expected, {k: spec[k] for k in expected})
                        self.assertFalse(parse(spec).known)
                    return reply

                self.assertEqual({"state": "ready", "stream_state": "idle"}, dispatch("info"))
                nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 5, "Items": {
                    "DevEnable": {"Video": {"Front": 1, "Back": 0}},
                }}})
                loading = {"state": "loading", "stream_state": "waiting", "message": "等待相机首帧"}
                worker.return_value.is_alive.return_value = True
                self.assertEqual(loading, dispatch("start"))
                clock.return_value = 2
                self.assertEqual(loading, dispatch("info", power=name == "camera_front"))
                self.assertEqual(loading, dispatch("start"))
                clock.return_value = 1 + camera.STARTUP_SECONDS
                timeout = dispatch("info")
                self.assertEqual("error", timeout["state"])
                self.assertEqual(timeout, dispatch("start"))
                worker.assert_called_once()

                camera._process = Mock(**{"poll.return_value": None})
                self.assertEqual({"state": "waiting", "source_url": url, "source_format": "video/h265"}, dispatch(name))
                camera._read_frames([b"\xff\xd8partial", frame[:1], frame[1:-1], frame[-1:]])
                publish = nodes.core.create_publisher.return_value.publish
                publish.assert_called_once()
                image = publish.call_args.args[0]
                self.assertIs(nodes.robot.get_clock().now().to_msg(), image.header.stamp)
                self.assertEqual(("jpeg", "B", frame), (image.format, image.data.typecode, image.data.tobytes()))
                for action in (name, "info"):
                    self.assertEqual("running", dispatch(action)["state"])
                nodes.core.errors.return_value = {port["topic"]: "publish_failed"}
                self.assertEqual({"state": "error", "stream_state": "publish_error", "error": "publish_failed"},
                                 dispatch("info"))
                nodes.core.errors.return_value = {}
                self.assertEqual("running", dispatch("info")["state"])
                self.assertEqual({"state": "stopping", "stream_state": "stopping"}, dispatch("stop"))
                self.assertEqual({"state": "stopping", "stream_state": "stopping"}, dispatch("info"))
                self.assertEqual("error", dispatch("start")["state"])
                worker.assert_called_once()
                worker.return_value.is_alive.return_value = False
                self.assertEqual({"state": "idle"}, dispatch("stop"))
                self.assertEqual(loading, dispatch("start"))
                self.assertEqual(2, worker.call_count)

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

    def test_device_commands_use_documented_native_protocol(self):
        nodes = FakeNodes()
        lights = m20.M20LightsPlugin(nodes).dispatch("lights", {"front": "on", "rear": "off"})
        self.assertEqual((1101, 2, {"Front": 1, "Back": 0}), (lights["type"], lights["command"], lights["items"]))
        plugin = m20.M20DevicePlugin(nodes)
        mode = plugin.dispatch("mode", {"mode": "assist"})
        self.assertEqual({"Mode": 2}, mode["items"])
        sleep = plugin.dispatch("auto_sleep", {"enabled": True, "minutes": 10})
        self.assertEqual({"Auto": True, "Sleep": False, "Time": 10}, sleep["items"])

    def test_all_card_lifecycle_dispatch_is_separate_from_business_commands(self):
        from unittest.mock import Mock
        from common.vendor_runtime import DriverBundle

        nodes = Mock()
        nodes.state_output = [{"topic": "/host/lynx_m20/state", "format": "data/json"}]
        nodes.streams = {"imu": {"topic": "/host/lynx_m20/imu", "format": "data/json"},
                         "odometry": {"topic": "/host/lynx_m20/odometry", "format": "data/odometry"}}
        nodes.motion_event_topic = "/host/lynx_m20/motion_events"
        plugins = [m20.M20StatePlugin(nodes), m20.M20MotionPlugin(nodes),
                   m20.M20MotionEventsPlugin(nodes), m20.M20ChargePlugin(nodes),
                   m20.M20DevicePlugin(nodes), m20.M20LightsPlugin(nodes),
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

    def test_unknown_device_and_navigation_actions_fail_without_commands(self):
        from unittest.mock import Mock
        for cls in (m20.M20DevicePlugin, m20.M20LightsPlugin, m20.M20ProNavigationPlugin):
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
        self.nodes.streams = {"lidar": {"topic": "/core/lidar", "robot_topic": "/LIDAR/POINTS"}}
        self.nodes.derived_streams = {}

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

    def test_state_omits_zero_payload_and_normalizes_nonfinite_values(self):
        self.nodes.odom = None
        self.nodes._last_motion_state = self.nodes._last_gait = None
        receive = self.nodes._callback("motion_info", None)
        for load in (0.0, 6.25):
            receive({"data": {"payload": load, "vel_x": float("nan")}})
            cached = self.nodes.snapshot()["motion_info"]["data"]
            self.assertIsNone(cached["vel_x"])
            self.assertEqual(load or None, cached.get("payload"))
            self.assertEqual(load, self.nodes.values["motion_info"]["data"]["payload"])

    def _attach_odom(self, *, is_pro=False):
        nodes = self.nodes
        nodes.is_pro = is_pro
        nodes.streams["motion_info"] = {"topic": None, "robot_topic": "/MOTION_INFO"}
        nodes.core.create_publisher = Mock()
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}):
            nodes.odom = m20.M20OdomPlugin(nodes, "core")
        period, flush = nodes.robot.create_timer.call_args.args
        self.assertEqual(0.1, period)
        return nodes._callback("motion_info", None), flush

    def test_standard_odom_averages_valid_axes_without_localization(self):
        nodes = self.nodes
        nodes.native.localization = Mock()
        receive, flush = self._attach_odom()
        receive({"data": {"vel_x": True, "vel_y": float("nan")}})
        flush()
        nodes.odom.publisher.publish.assert_not_called()
        receive({"data": {"vel_x": 1, "vel_y": -2, "vel_yaw": False}})
        receive({"data": {"vel_x": 3, "vel_y": float("inf"), "vel_yaw": 0}})
        nodes.odom.publisher.publish.assert_not_called()
        flush()
        flush()
        nodes.odom.publisher.publish.assert_called_once()
        self.assertEqual([2.0, -2.0, None, None, None, 0.0], nodes.values["odom"]["twist"])
        self.assertEqual(2, nodes.values["odom"]["vendor"]["samples"])
        self.assertNotIn("localization", nodes.values["odom"]["vendor"])
        nodes.native.localization.assert_not_called()
        receive({"data": {"vel_x": 0}})
        flush()
        self.assertEqual([0.0, None, None, None, None, None], nodes.values["odom"]["twist"])

    def test_odometry_uses_measurement_or_arrival_time_before_publish_delay(self):
        from common.odom import is_fresh

        nodes = self.nodes
        receive, flush = self._attach_odom()
        now = 1_800_000_000_000
        for sec, offset, origin in ((0, 0, "received"), (5, 0, "received"),
                                    (1_799_999_999, -1000, "robot"), (1_800_000_001, 0, "received")):
            with patch.object(time, "time_ns", return_value=now * 1_000_000) as clock:
                receive({"header": {"stamp": {"sec": sec}}, "data": {"vel_x": 0}})
                clock.return_value = (now + 4500) * 1_000_000
                flush()
            sample = nodes.values["odom"]
            self.assertEqual((now + offset, origin), (sample["stamp_ms"], sample["vendor"]["stamp_source"]))
            self.assertEqual({}, nodes.odom.dispatch("info", {})["odom_interface"].get("timing", {}))
            self.assertTrue(is_fresh(sample, now, 3000))
            self.assertFalse(is_fresh(sample, now + 4500, 3000))
            if sec * 1000 > now:
                self.assertEqual(-1000, sample["vendor"]["stamp_skew_ms"])
                self.assertTrue(sample["vendor"]["stamp_reason"])

    def test_odom_publish_failure_preserves_motion_feedback_and_recovers(self):
        nodes = self.nodes
        receive, flush = self._attach_odom()
        nodes.publish_motion_event = Mock()
        nodes._last_motion_state = None
        nodes.odom.publisher.publish.side_effect = [None, RuntimeError("queue failed"), None]
        receive({"data": {"vel_x": 0.25, "motion_state": {"state": 4}}})
        flush()
        receive({"data": {"vel_x": 0, "motion_state": {"state": 0}}})
        flush()
        status = nodes.snapshot()["stream_status"]
        self.assertEqual("fresh", status["motion_info"]["state"])
        self.assertEqual("publish_error", status["odom"]["state"])
        self.assertEqual("queue failed", status["odom"]["error"])
        self.assertEqual(0, nodes.values["motion_info"]["data"]["vel_x"])
        self.assertEqual(0.25, nodes.values["odom"]["twist"][0])
        self.assertEqual(2, nodes.publish_motion_event.call_count)
        receive({"data": {"vel_x": 0}})
        flush()
        self.assertEqual("fresh", nodes.snapshot()["stream_status"]["odom"]["state"])
        self.assertEqual(0, nodes.values["odom"]["twist"][0])

    def test_bad_localization_never_interrupts_motion_odometry(self):
        nodes = self.nodes
        receive, flush = self._attach_odom(is_pro=True)
        nodes.streams["odometry"] = {"robot_topic": "/ODOM", "topic": "/core/odometry", "format": "data/odometry"}
        valid = {"LocationStatus": {"Location": 1, "Confidence": 0.0}}
        nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 7, "Items": valid}})
        receive({"data": {"vel_x": 0}})
        flush()
        self.assertEqual(0.0, nodes.values["odom"]["vendor"]["localization"]["confidence"])
        for items in (None, [], {}, {"LocationStatus": None}, {"LocationStatus": {"Location": float("nan")}},
                      {"ErrorCode": 57347}, {"ErrorCode": "9", "LocationStatus": {"Location": 1}}):
            with self.subTest(items=items):
                nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 7, "Items": items}})
                nodes.odom.publisher.reset_mock()
                receive({"data": {"vel_x": 0.25}})
                flush()
                nodes.odom.publisher.publish.assert_called_once()
                sample = json.loads(nodes.odom.publisher.publish.call_args.args[0].data)
                self.assertEqual([0.25, None, None, None, None, None], sample["twist"])
                location = sample["vendor"]["localization"]
                self.assertIn(location["report_state"], ("invalid", "error"))
                self.assertIsNone(location["code"])
        status = nodes.snapshot()["stream_status"]
        self.assertEqual(("fresh", "waiting"), (status["odom"]["state"], status["odometry"]["state"]))
        nodes.core.errors = Mock(return_value={"/core/odometry": "publish_failed"})
        self.assertEqual("publish_error", nodes.snapshot()["stream_status"]["odometry"]["state"])
        self.assertEqual("running", nodes.odom.dispatch("odom", {})["state"])
        nodes.core.errors = Mock(return_value={"/core/lynx_m20/state/odom": "worker_exited"})
        for action in ("info", "start", "odom"):
            result = nodes.odom.dispatch(action, {})
            self.assertEqual(("publish_error", "worker_exited"), (result["stream_state"], result["error"]))
            self.assertEqual("publish_error", result["stream_status"]["odom"]["state"])
        nodes.core.errors = dict
        self.assertEqual("running", nodes.odom.dispatch("odom", {})["state"])

    def test_native_queries_preserve_vendor_fields_in_state(self):
        plugin = m20.M20StatePlugin(self.nodes)
        reports = (
            ("native_motion_status", 4, {"MotorStatus": {"Joint": [0.1, 0.2, 0.3, 4.0] * 4}}),
            ("native_device_status", 5, {"CPU": {"AOS": {"Temperature": 62.5}},
                                         "DevEnable": {"Video": {"Front": 1, "Back": 0}}}),
            ("native_basic_status", 6, {"BasicStatus": {"ControlUsageMode": 1, "Direction": 0, "Sleep": 0}}),
        )
        for name, command, items in reports:
            payload = {"PatrolDevice": {"Type": 1002, "Command": command, "Items": items}}
            self.nodes.native._remember(payload)
            self.assertEqual(payload, plugin.dispatch(name, {"_tool_name": name}))
        state = plugin.dispatch("state", {"_tool_name": "state"})
        for name, command, items in reports:
            self.assertEqual(items, state["basic_server"]["reports"][f"1002:{command}"]["PatrolDevice"]["Items"])
            self.assertNotIn(name, state["stream_status"])

    def test_native_errors_invalidate_cached_reports_until_recovery(self):
        nodes, name = self.nodes, "native_motion_status"
        plugin = m20.M20StatePlugin(nodes)

        def query():
            return plugin.dispatch(name, {"_tool_name": name})

        def receive(items):
            nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 4, "Items": items}})

        with patch.object(time, "monotonic", return_value=100) as clock:
            self.assertEqual("waiting", query()["state"])
            for invalid in ({"ErrorCode": 57347}, {"BasicStatus": {"Gait": 0}}, {"MotionStatus": {}},
                            {"MotorStatus": {"Joint": [None, {}, []]}}, []):
                receive(invalid)
                self.assertIn(query()["state"], ("error", "invalid"))
            good = {"ErrorCode": "0", "MotionStatus": {"Roll": 0}}
            receive(good)
            clock.return_value += 0.2
            receive({"ErrorCode": 57347, "MotionStatus": {"Roll": 9}})
            self.assertEqual("error", query()["state"])
            self.assertNotIn("1002:4", nodes.native.snapshot()["reports"])
            receive(good)
            self.assertEqual(good, query()["PatrolDevice"]["Items"])
            self.assertEqual({}, nodes.native.snapshot()["report_errors"])
            clock.return_value += protocol.REPORT_STALE_AFTER_S
            self.assertEqual("stale", query()["state"])
            snapshot = nodes.snapshot()["basic_server"]
            self.assertEqual(["1002:4"], snapshot["stale_reports"])
            self.assertEqual(good, snapshot["reports"]["1002:4"]["PatrolDevice"]["Items"])

    def test_tcp_timeout_preserves_reports_until_expiry(self):
        client = self.nodes.native
        client._tcp = Mock()
        client._tcp.recv.side_effect = TimeoutError()
        with patch.object(time, "monotonic", return_value=1) as clock:
            for command, items in ((6, {"BasicStatus": {"Gait": 0}}), (7, {"LocationStatus": {"Location": 1}})):
                client._remember({"PatrolDevice": {"Type": 1002, "Command": command, "Items": items}})
            with self.assertRaises(TimeoutError):
                client.request(1101, 2)
            self.assertIn("PatrolDevice", client.report(6))
            self.assertEqual(1, client.localization()["code"])
            clock.return_value += protocol.REPORT_STALE_AFTER_S
            self.assertEqual("stale", client.report(6)["state"])
            self.assertEqual("stale", client.localization()["report_state"])

    def test_consecutive_heartbeat_timeouts_reconnect(self):
        client, first, second = self.nodes.native, Mock(), Mock()
        frame = protocol.encode_frame
        first.recv.side_effect = [TimeoutError(), frame(2, 100, 100), TimeoutError(), TimeoutError()]
        second.recv.return_value = frame(5, 100, 100) + frame(0, 1002, 6, {"BasicStatus": {"Gait": 0}})

        def timeout():
            with self.assertRaises(TimeoutError):
                client.request(100, 100)

        with patch.object(protocol.socket, "create_connection", side_effect=[first, second]):
            timeout()
            client.request(100, 100)  # Success resets the timeout count.
            timeout()
            first.close.assert_not_called()
            timeout()
            self.assertFalse(client.snapshot()["connected"])
            client.request(100, 100)
        first.close.assert_called_once()
        self.assertIn("PatrolDevice", client.report(6))

    def test_tcp_disconnect_invalidates_pending_reports_until_reconnected(self):
        client, first, second = self.nodes.native, Mock(), Mock()
        frame = protocol.encode_frame
        first.recv.side_effect = [frame(0, 1002, 6, {"BasicStatus": {"Gait": 1}}) +
                                  frame(0, 1002, 5, {"ErrorCode": 9}), b""]
        second.recv.side_effect = [frame(2, 100, 100),
                                   frame(3, 100, 100) + frame(0, 1002, 6, {"BasicStatus": {"Gait": 0}})]
        with patch.object(protocol.socket, "create_connection", side_effect=[first, second]):
            with self.assertRaises(ConnectionError):
                client.request(100, 100)
            self.assertEqual("waiting", client.report(6)["state"])
            self.assertEqual({}, client.snapshot()["report_errors"])
            client.request(100, 100)
            self.assertEqual("waiting", client.report(6)["state"])
            client.request(100, 100)
            self.assertEqual({"BasicStatus": {"Gait": 0}}, client.report(6)["PatrolDevice"]["Items"])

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
        modules["domain_bridge"] = Mock(CoreBridge=Mock(return_value=core))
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
        publish_state, = (call.args[1] for call in robot.create_timer.call_args_list if call.args[0] == 1.0)
        with patch.object(time, "monotonic", return_value=time.monotonic()):
            publish_state()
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
        image, state = "sensor_msgs/msg/CompressedImage", "std_msgs/msg/String"
        types = {image: object(), state: object()}
        lanes = [(Mock(), "camera_front", image, 2, SimpleNamespace(value=False)),
                 (Mock(), "state/odom", state, 10, SimpleNamespace(value=False))]
        for queue, topic, *_ in lanes:
            queue.get_nowait.return_value = topic.encode()
        first, second, stop, node = (Mock() for _ in range(4))
        first.publish.side_effect = [RuntimeError(), None]
        errors = []
        second.publish.side_effect = lambda _: errors.append(lanes[0][-1].value)
        node.create_publisher.side_effect = [first, second]
        stop.is_set.side_effect = [False, False, True]
        modules = {"rclpy": Mock(), "rclpy.node": Mock(Node=Mock(return_value=node)),
                   "rclpy.serialization": SimpleNamespace(deserialize_message=lambda data, cls: (data, cls)),
                   "rosidl_runtime_py.utilities": Mock(get_message=types.__getitem__)}
        with patch.dict(sys.modules, modules), patch("common.logsafe.install"), patch.dict(os.environ):
            bridge._publish_core("core.xml", 42, lanes, stop, Mock())
        first.publish.assert_called_with((b"camera_front", types[image]))
        second.publish.assert_called_with((b"state/odom", types[state]))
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

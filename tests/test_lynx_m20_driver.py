from __future__ import annotations

import importlib.util
import json
import sys
import threading
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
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
            streams = {
                "motion_info": {"robot_topic": "/MOTION_INFO", "topic": "/host/lynx_m20/motion_info", "format": "data/json"},
                "imu": {"robot_topic": "/IMU", "topic": "/host/lynx_m20/imu", "format": "data/json"},
                "lidar": {"robot_topic": "/LIDAR/POINTS", "topic": "/host/lynx_m20/lidar", "format": "sensor/pointcloud"},
            }
            rtsp_streams = {
                "camera_front": {"url": "rtsp://10.21.31.103:8554/video1", "format": "video/h265"},
            }
            diagnostic_topics = {
                name: [{"topic": f"/host/lynx_m20/{name}", "format": "data/json"}]
                for name in m20.DIAGNOSTIC_CARDS
            }

            def telemetry_status(self, name, *, include_sample=False):
                return {"data_status": "waiting"}

        plugin = m20.M20StatePlugin(FakeStateNodes())
        static_topics = {
            definition["name"]: definition["topic_out"]
            for definition in plugin.get_tools()
            if "topic_out" in definition
        }
        canvas_formats = {"data/json", "data/odometry", "sensor/pointcloud", "sensor/skeleton", "video/h265"}

        for topic_out in static_topics.values():
            for output in topic_out:
                self.assertIn(output["format"], canvas_formats)

        for name in (*FakeStateNodes.streams, *FakeStateNodes.rtsp_streams):
            info = plugin.dispatch("info", {"_tool_name": name})
            self.assertEqual("ready", info["state"])
            self.assertEqual(static_topics[name], info["topic_out"])

    def test_json_state_stream_publishes_string_payload_and_keeps_snapshot_value(self):
        class FakePublisher:
            def __init__(self): self.messages = []
            def publish(self, message): self.messages.append(message)

        class FakeString:
            def __init__(self): self.data = ""

        class FakeImu:
            def __init__(self):
                self.orientation = {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}

        nodes = object.__new__(m20.M20Nodes)
        nodes.lock = threading.Lock()
        nodes.values = {}
        nodes._telemetry_received_at = {}
        publisher = FakePublisher()
        callback = nodes._callback("imu", publisher, as_json=True, string_type=FakeString)
        callback(FakeImu())

        payload = json.loads(publisher.messages[0].data)
        self.assertEqual({"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}, payload["orientation"])
        self.assertEqual({"orientation": payload["orientation"]}, nodes.values["imu"])
        self.assertEqual((0.0, 1.0), (payload["orientation_x"], payload["orientation_w"]))

    def test_telemetry_cards_preserve_wire_samples_and_report_source_freshness(self):
        nodes = object.__new__(m20.M20Nodes)
        nodes.lock = threading.Lock()
        nodes.values = {}
        nodes._telemetry_received_at = {}
        nodes.robot = Mock()
        nodes.robot.get_topic_names_and_types.return_value = [("/robot/imu", ["sensor_msgs/msg/Imu"])]
        nodes.robot.get_node_names_and_namespaces.return_value = [("imu_publisher", "/robot")]
        nodes.is_pro = True
        nodes.rtsp_streams = {}
        nodes._last_motion_state = None
        nodes.publish_motion_event = Mock()
        sources = {"motion_info": "/MOTION_INFO", "imu": "/robot/imu", "joints": "/JOINTS_DATA"}
        nodes.streams = {
            name: {"robot_topic": topic, "topic": f"/host/lynx_m20/{name}", "format": "data/json"}
            for name, topic in sources.items()
        }
        samples = {
            "motion_info": {"header": {"stamp": {"sec": 0, "nanosec": 0}},
                            "data": {"vel_x": 0.0, "height": 0.0812, "motion_state": {"state": 0}}},
            "imu": {"header": {"stamp": {"sec": 12, "nanosec": 5}}, "linear_acceleration": {"z": 9.8}},
            "joints": {"data": {"joints_data": [
                {"name": m20.JOINT_NAMES[i], "position": i / 10} for i in range(16)
            ]}},
        }
        plugin = m20.M20StatePlugin(nodes)
        for name, sample in samples.items():
            with self.subTest(card=name), patch.object(m20.time, "monotonic", return_value=10) as clock:
                args = {"_tool_name": name}
                nodes.robot.count_publishers.return_value = 0
                absent = plugin.dispatch(name, args)
                self.assertEqual("no_publisher", absent["state"])
                self.assertIsNone(absent["sample"])
                nodes.robot.count_publishers.return_value = 1
                self.assertEqual("waiting", plugin.dispatch("info", args)["data_status"])
                publisher = Mock()
                nodes._callback(name, publisher, as_json=True, string_type=SimpleNamespace)(sample)
                wire = json.loads(publisher.publish.call_args.args[0].data)
                self.assertEqual(sample, {key: wire[key] for key in sample})
                live = plugin.dispatch(name, args)
                self.assertEqual(("running", "received", 0.0), (live["state"], live["data_status"], live["sample_age_sec"]))
                self.assertEqual(sample, live["sample"])
                nodes.robot.count_publishers.assert_called_with(sources[name])
                if name == "motion_info":
                    self.assertIsNone(live["source_stamp"])
                    self.assertEqual((0, 0.0, 0.0812), (wire["motion_state"], wire["vel_x"], wire["height"]))
                elif name == "imu":
                    self.assertEqual({"sec": 12, "nanosec": 5}, live["source_stamp"])
                    self.assertEqual(9.8, wire["linear_acceleration_z"])
                else:
                    self.assertEqual(16, live["joint_count"])
                    self.assertEqual(16, live["rendered_joint_count"])
                clock.return_value = 14
                stale = plugin.dispatch(name, args)
                self.assertEqual(("stale", 4.0, sample), (stale["state"], stale["sample_age_sec"], stale["sample"]))
        graph = plugin.dispatch("ros_graph", {"_tool_name": "ros_graph"})
        capabilities = plugin.dispatch("capabilities", {"_tool_name": "capabilities"})
        self.assertEqual(nodes.robot.get_node_names_and_namespaces.return_value, graph["nodes"])
        self.assertEqual(sources, {name: value["robot_topic"] for name, value in graph["telemetry_sources"].items()})
        self.assertEqual(graph["telemetry_sources"].keys(), capabilities["telemetry_sources"].keys())
        self.assertEqual("configuration", capabilities["model_source"])
        self.assertEqual(["odometry", "localization", "navigation"], capabilities["pro_only_enabled"])
        self.assertFalse(capabilities["hardware_validated"])

    def _mock_ros_nodes(self):
        robot, core = Mock(), Mock()
        robot.count_publishers.return_value = 1
        publishers = {}
        def create_publisher(msg_type, topic, depth):
            publishers[topic] = Mock()
            return publishers[topic]
        core.create_publisher.side_effect = create_publisher
        sensor_qos = object()
        modules = {
            "drdds.msg": SimpleNamespace(**dict.fromkeys(
                ("Gait", "JointsData", "MotionInfo", "MotionState", "NavCmd", "NavSat", "StdMsgInt32", "StdStatus"),
                SimpleNamespace,
            )),
            "nav_msgs.msg": SimpleNamespace(Odometry=SimpleNamespace),
            "sensor_msgs.msg": SimpleNamespace(Imu=SimpleNamespace, PointCloud2=SimpleNamespace),
            "std_msgs.msg": SimpleNamespace(String=SimpleNamespace),
            "rclpy.node": SimpleNamespace(Node=Mock(side_effect=[robot, core])),
            "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=sensor_qos),
        }
        with patch.dict(sys.modules, modules), patch.object(m20.threading, "Thread"):
            nodes = m20.M20Nodes({}, "host", Mock())
        self.assertEqual(
            {"/IMU", "/JOINTS_DATA", "/MOTION_INFO"},
            {call.args[1] for call in robot.create_subscription.call_args_list if call.args[3] is sensor_qos},
        )
        return nodes, publishers

    def test_joints_card_keeps_raw_topic_and_publishes_named_skeleton(self):
        from common.vendor_runtime import DriverBundle

        nodes, publishers = self._mock_ros_nodes()
        core_topic = "/host/lynx_m20/state/joints"
        callback = next(call.args[2] for call in nodes.robot.create_subscription.call_args_list
                        if call.args[1] == "/JOINTS_DATA")
        raw_publisher = publishers["/host/lynx_m20/joints"]
        skeleton_publisher = publishers[core_topic]
        frame = {"data": {"joints_data": [
            {"name": [49, 53, 0, 0], "position": -0.1, "velocity": 0.0, "torque": 0.0, "motion_temp": 33.0},
            {"name": [48, 0, 0, 0], "position": 0.0},
            {"name": [49, 0, 0, 0], "position": None},
            {"name": [57, 57, 0, 0], "position": 1.0},
        ]}}
        callback(frame)
        self.assertEqual(frame, json.loads(raw_publisher.publish.call_args.args[0].data))
        payload = json.loads(skeleton_publisher.publish.call_args.args[0].data)
        self.assertEqual("sensor/skeleton", payload["format"])
        self.assertEqual(2, payload["joint_count"])
        self.assertEqual([
            {"idx": 0, "name": "fl_hipx_joint", "q": 0.0},
            {"idx": 15, "name": "hr_wheel_joint", "q": -0.1, "dq": 0.0, "tau": 0.0, "temperature": 33.0},
        ], payload["joints"])
        plugin = m20.M20StatePlugin(nodes)
        bundle = DriverBundle([plugin])
        tools = {card["name"]: card for card in bundle.get_all_tools()}
        topic_out = [{"topic": core_topic, "format": "sensor/skeleton"}]
        self.assertEqual(topic_out, tools["joints"]["topic_out"])
        self.assertEqual("resource", tools["model"]["type"])
        for action, state in (("info", "running"), ("start", "running"), ("stop", "idle")):
            result = bundle.dispatch("joints", {"action": action})
            self.assertEqual((state, topic_out), (result["state"], result["topic_out"]))
        self.assertEqual(2, bundle.dispatch("joints", {})["rendered_joint_count"])
        model = ET.fromstring(bundle.dispatch("model", {})["urdf"])
        self.assertEqual(set(m20.JOINT_NAMES), {joint.get("name") for joint in model.findall("joint")
                                               if joint.get("type") != "fixed"})
        self.assertIn("resource/M20_kinematic.urdf", (DRIVER / "Dockerfile").read_text(encoding="utf-8"))
        self.assertRegex((DRIVER / "driver.yaml").read_text(encoding="utf-8"), r"name: model,\s+type: resource")
        callback({"data": {"joints_data": []}})
        self.assertEqual(1, skeleton_publisher.publish.call_count)
        self.assertEqual("invalid", bundle.dispatch("joints", {})["data_status"])

    def test_diagnostic_cards_have_distinct_canvas_streams_and_publish_their_own_data(self):
        from common.vendor_runtime import DriverBundle

        nodes, publishers = self._mock_ros_nodes()
        nodes.robot.get_topic_names_and_types.return_value = [("/IMU", ["sensor_msgs/msg/Imu"])]
        nodes.robot.get_node_names_and_namespaces.return_value = [("imu_publisher", "/")]
        plugin = m20.M20StatePlugin(nodes)
        bundle = DriverBundle([plugin])
        definitions = {tool["name"]: tool for tool in bundle.get_all_tools()}
        expected_topics = {
            "errors": "/host/lynx_m20/errors",
            "capabilities": "/host/lynx_m20/capabilities",
            "ros_graph": "/host/lynx_m20/ros_graph",
        }
        for name, topic in expected_topics.items():
            with self.subTest(card=name):
                outputs = [{"topic": topic, "format": "data/json"}]
                self.assertEqual(outputs, definitions[name]["topic_out"])
                for action in ("info", "start", "stop"):
                    self.assertEqual(outputs, bundle.dispatch(name, {"action": action})["topic_out"])
        self.assertEqual("/host/lynx_m20/motion_info", definitions["motion_info"]["topic_out"][0]["topic"])

        with patch.object(nodes.native, "start"), patch.object(nodes.native, "request") as request, \
             patch.object(nodes, "close") as close, \
             patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}):
            plugin.start()
            period, tick = nodes.robot.create_timer.call_args.args
            self.assertEqual(1.0, period)

            def frame(name):
                return json.loads(publishers[expected_topics[name]].publish.call_args.args[0].data)

            with patch.object(m20.time, "monotonic", return_value=10) as clock:
                tick()
                self.assertEqual({"state": "waiting"}, frame("errors"))
                self.assertEqual("configuration", frame("capabilities")["model_source"])
                self.assertEqual([["/IMU", ["sensor_msgs/msg/Imu"]]], frame("ros_graph")["topics"])

                fault = {"Type": 1002, "Command": 3, "Items": {"ErrorList": []}}
                nodes.native._remember({"PatrolDevice": fault})
                tick()
                self.assertEqual({"state": "received", "sample_age_sec": 0, "PatrolDevice": fault}, frame("errors"))

                clock.return_value = 14
                tick()
                self.assertEqual({"state": "stale", "sample_age_sec": 4}, frame("errors"))

            plugin.stop()
            request.assert_not_called()
            nodes.robot.destroy_timer.assert_called_once_with(nodes.robot.create_timer.return_value)
            close.assert_called_once_with()

    def test_errors_card_distinguishes_empty_fault_list_from_missing_or_failed_reply(self):
        request = Mock()
        nodes = SimpleNamespace(native=SimpleNamespace(request=request), streams={}, rtsp_streams={})
        plugin = m20.M20StatePlugin(nodes)
        args = {"_tool_name": "errors"}
        for items, state in (
            ({"ErrorList": []}, "received"),
            ({"ErrorList": [{"errorCode": 1}]}, "received"),
            ({"ErrorCode": 57347}, "error"),
            ({}, "invalid"),
        ):
            with self.subTest(items=items):
                envelope = {"PatrolDevice": {"Type": 1002, "Command": 3, "Items": items}}
                request.return_value = envelope
                self.assertEqual({**envelope, "state": state}, plugin.dispatch("errors", args))
                request.assert_called_with(1002, 3)
        request.return_value = {"state": "disabled"}
        self.assertEqual({"state": "disabled"}, plugin.dispatch("errors", args))
        request.side_effect = TimeoutError("no reply")
        self.assertEqual({"state": "unavailable", "error": "no reply"}, plugin.dispatch("errors", args))

    def test_json_state_streams_use_agent_core_compatible_format(self):
        source = (DRIVER / "device.py").read_text()
        self.assertNotIn('("imu", Imu, "/IMU", "data/imu"', source)
        self.assertIn('("imu", Imu, "/IMU", "data/json"', source)
        self.assertIn("core_msg_type = String if as_json else msg_type", source)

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
        plugin = m20.M20DevicePlugin(FakeNodes())
        lights = plugin.dispatch("lights", {"front": True, "rear": False})
        self.assertEqual((1101, 2, {"Front": 1, "Back": 0}), (lights["type"], lights["command"], lights["items"]))
        mode = plugin.dispatch("mode", {"mode": "assist"})
        self.assertEqual({"Mode": 2}, mode["items"])
        sleep = plugin.dispatch("auto_sleep", {"enabled": True, "minutes": 10})
        self.assertEqual({"Auto": True, "Sleep": False, "Time": 10}, sleep["items"])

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
        stale = [str(path) for path in files if path.is_file() and old_model in path.read_text(encoding="utf-8").lower()]
        for path in (ROOT / "README.md", ROOT / "README_zh.md"):
            m20_rows = (line.lower() for line in path.read_text(encoding="utf-8").splitlines() if "deep_robotics/lynx_m20" in line)
            if any(old_model in row for row in m20_rows):
                stale.append(str(path))
        self.assertEqual([], stale)

    def test_build_selector_metadata_is_english(self):
        metadata = (DRIVER / "driver.yaml").read_text()
        self.assertIn("name: DEEP Robotics Lynx M20 Driver", metadata)
        self.assertNotRegex(metadata, r"[\u4e00-\u9fff]")


if __name__ == "__main__":
    unittest.main()

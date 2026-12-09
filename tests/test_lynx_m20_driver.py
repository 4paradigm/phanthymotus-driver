from __future__ import annotations

import importlib.util
import json
import struct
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
    def make_sensor_nodes(self):
        nodes = object.__new__(m20.M20Nodes)
        nodes.lock = threading.Lock()
        nodes.values = {}
        nodes._received_at = {}
        nodes.native = protocol.BasicServerClient({})
        nodes.robot = SimpleNamespace(count_publishers=Mock(return_value=0))
        nodes.streams = {
            "lidar": {"robot_topic": "/LIDAR/POINTS", "topic": "/host/lynx_m20/lidar", "format": "sensor/pointcloud"},
            "lidar_rear": {"robot_topic": "/LIDAR/POINTS2", "topic": "/host/lynx_m20/lidar_rear", "format": "sensor/pointcloud"},
            "imu": {"robot_topic": "/IMU", "topic": "/host/lynx_m20/imu", "format": "data/json"},
            "odometry": {"robot_topic": "/ODOM", "topic": "/host/lynx_m20/odometry", "format": "data/odometry"},
            "hard_estop": {"robot_topic": "/HES_STATUS", "topic": "/host/lynx_m20/hard_estop", "format": "data/json"},
        }
        nodes.rtsp_streams = {"camera_front": {"url": "rtsp://10.21.31.103:8554/video1", "format": "video/h265"}}
        return nodes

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
        nodes = self.make_sensor_nodes()
        plugin = m20.M20StatePlugin(nodes)
        static_topics = {
            definition["name"]: definition["topic_out"]
            for definition in plugin.get_tools()
            if "topic_out" in definition
        }
        canvas_formats = {"data/json", "data/odometry", "sensor/pointcloud", "video/h265"}

        for topic_out in static_topics.values():
            for output in topic_out:
                self.assertIn(output["format"], canvas_formats)

        for name in (*nodes.streams, *nodes.rtsp_streams):
            info = plugin.dispatch("info", {"_tool_name": name})
            self.assertEqual("ready", info["state"])
            self.assertEqual(static_topics[name], info["topic_out"])

        from common.vendor_runtime import DriverBundle

        bundle = DriverBundle([plugin])
        for name in ("lidar", "lidar_rear"):
            self.assertEqual(
                {"state": "running", "topic_out": static_topics[name]},
                bundle.dispatch(name, {"action": "start"}),
            )
        self.assertEqual({"state": "running"}, bundle.dispatch("state", {"action": "start"}))
        for name in ("lidar", "lidar_rear", "state"):
            self.assertEqual({"state": "idle"}, bundle.dispatch(name, {"action": "stop"}))

    def test_json_state_stream_publishes_string_payload_and_keeps_snapshot_value(self):
        class FakePublisher:
            def __init__(self): self.messages = []
            def publish(self, message): self.messages.append(message)

        class FakeString:
            def __init__(self): self.data = ""

        class FakeImu:
            def __init__(self):
                self.orientation = {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}

        nodes = self.make_sensor_nodes()
        publisher = FakePublisher()
        callback = nodes._callback("imu", publisher, as_json=True, string_type=FakeString)
        callback(FakeImu())

        payload = json.loads(publisher.messages[0].data)
        self.assertEqual({"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}, payload["orientation"])
        self.assertEqual(payload, nodes.values["imu"])

    def test_lidar_packs_padded_pointcloud_and_reports_empty_frames(self):
        nodes = self.make_sensor_nodes()
        publisher = Mock()
        callback = nodes._lidar_callback("lidar", publisher, SimpleNamespace)
        plugin = m20.M20StatePlugin(nodes)
        args = {"_tool_name": "lidar"}
        self.assertEqual("waiting", plugin.dispatch("lidar", args)["state"])
        fields = [SimpleNamespace(name=axis, offset=offset, datatype=7, count=1)
                  for axis, offset in zip("xyz", (0, 4, 8))]
        msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="lidar"), width=1, height=2,
            point_step=12, row_step=16, is_bigendian=True, fields=fields,
            data=struct.pack(">fff4xfff4x", 1, 2, 3, -4, 5, -6),
        )
        with patch.object(m20.time, "monotonic", return_value=10):
            callback(msg)
            result = plugin.dispatch("lidar", args)
            self.assertEqual("fresh", result["state"])
            self.assertEqual((2, 2, "lidar"), (result["point_count"], result["output_points"], result["frame_id"]))
            packet = publisher.publish.call_args.args[0].data
            self.assertEqual((12, 2, 1, 2, 3, -4, 5, -6), struct.unpack("<II6f", packet))

        with patch.object(m20.time, "monotonic", return_value=10.01):
            callback(msg)

        with patch.object(m20.time, "monotonic", return_value=14):
            self.assertEqual("stale", plugin.dispatch("lidar", args)["state"])
        bad_frames = (
            (b"", "invalid PointCloud2 row layout"),
            (None, "invalid PointCloud2 byte buffer"),
            (struct.pack(">fff4xfff4x", float("nan"), 2, 3, 4, float("inf"), 6), "no valid XYZ"),
            (bytes(32), "no valid XYZ"),
        )
        for timestamp, (data, error) in enumerate(bad_frames, start=14):
            with patch.object(m20.time, "monotonic", return_value=timestamp):
                msg.data = data
                callback(msg)
                result = plugin.dispatch("lidar", args)
                self.assertEqual("invalid", result["state"])
                self.assertIn(error, result["error"])
        self.assertEqual(1, publisher.publish.call_count)

    def test_lidar_keeps_sparse_valid_points_when_downsampling(self):
        width = 20000
        raw = bytearray(width * 12)
        struct.pack_into("<fff", raw, 12, 0, -2.5, 3.5)
        struct.pack_into("<fff", raw, (width - 1) * 12, 5, 0, -1)
        msg = SimpleNamespace(
            width=width, height=1, point_step=12, row_step=len(raw), is_bigendian=False, data=raw,
            fields=[SimpleNamespace(name=axis, offset=offset, datatype=7, count=1)
                    for axis, offset in zip("xyz", (0, 4, 8))],
        )
        packet, count = m20.pack_lidar_cloud(msg)
        self.assertEqual(2, count)
        self.assertEqual((12, 2, 0, -2.5, 3.5, 5, 0, -1), struct.unpack("<II6f", packet))

    def test_lidar_reports_both_sources_independently(self):
        nodes = self.make_sensor_nodes()
        nodes.robot.count_publishers.side_effect = {"/LIDAR/POINTS": 0, "/LIDAR/POINTS2": 1}.__getitem__
        plugin = m20.M20StatePlugin(nodes)
        rear_pub = Mock()
        rear_frame = SimpleNamespace(
            header=SimpleNamespace(frame_id="rear_lidar"), width=1, height=1,
            point_step=12, row_step=12, is_bigendian=False,
            fields=[SimpleNamespace(name=axis, offset=offset, datatype=7, count=1)
                    for axis, offset in zip("xyz", (0, 4, 8))],
            data=struct.pack("<fff", -1, 2, 3),
        )
        front_info = plugin.dispatch("info", {"_tool_name": "lidar"})
        self.assertEqual("waiting", front_info["source_status"]["state"])
        self.assertEqual(0, front_info["source_status"]["source_publishers"])
        rear_info = plugin.dispatch("info", {"_tool_name": "lidar_rear"})
        self.assertEqual("waiting", rear_info["source_status"]["state"])
        self.assertEqual(1, rear_info["source_status"]["source_publishers"])

        nodes._lidar_callback("lidar_rear", rear_pub, SimpleNamespace)(rear_frame)
        self.assertEqual((12, 1, -1, 2, 3), struct.unpack("<II3f", rear_pub.publish.call_args.args[0].data))
        reading = plugin.dispatch("lidar_rear", {"_tool_name": "lidar_rear"})
        self.assertEqual(("fresh", 1, "rear_lidar"), (reading["state"], reading["source_publishers"], reading["frame_id"]))
        self.assertEqual("waiting", plugin.dispatch("lidar", {"_tool_name": "lidar"})["state"])
        self.assertNotIn("lidar", nodes.values)

    def test_m20_pro_defaults_to_merged_cloud_and_buffered_dds(self):
        import yaml

        from common.vendor_runtime import DriverBundle

        module_names = {
            "drdds.msg": "Gait JointsData MotionInfo MotionState NavCmd NavSat StdMsgInt32 StdStatus",
            "nav_msgs.msg": "Odometry",
            "sensor_msgs.msg": "Imu PointCloud2",
            "std_msgs.msg": "String UInt8MultiArray",
        }
        ros2_modules = {
            module: SimpleNamespace(**{name: type(name, (), {}) for name in names.split()})
            for module, names in module_names.items()
        }
        node = Mock()
        core_bridge = Mock()
        ros2_modules.update({
            "domain_bridge": SimpleNamespace(CoreBridge=core_bridge),
            "rclpy.node": SimpleNamespace(Node=Mock(return_value=node)),
            "rclpy.qos": SimpleNamespace(
                QoSProfile=SimpleNamespace,
                ReliabilityPolicy=SimpleNamespace(BEST_EFFORT="best_effort"),
            ),
        })
        profile = DRIVER / "fastdds-pro.xml"
        with patch.dict(sys.modules, ros2_modules), patch.object(m20.threading, "Thread"):
            with patch.dict(m20.os.environ, {}, clear=True):
                plugins = m20.build_plugins({"model_variant": "pro"}, "host", Mock())
                self.assertEqual(str(profile), m20.os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
                self.assertIn("lidar", plugins[0].nodes.streams)
                self.assertNotIn("lidar_rear", plugins[0].nodes.streams)

            with patch.dict(m20.os.environ, {"FASTDDS_DEFAULT_PROFILES_FILE": "/site.xml"}, clear=True):
                plugins = m20.build_plugins({"model_variant": "pro", "lidar_rear_enabled": True}, "host", Mock())
                self.assertNotIn("FASTRTPS_DEFAULT_PROFILES_FILE", m20.os.environ)
                self.assertIn("lidar_rear", plugins[0].nodes.streams)

            service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))
            env = dict(item.split("=", 1) for item in service["deep-robotics-lynx-m20"]["environment"])
            self.assertEqual("${M20_MODEL_VARIANT:-pro}", env["M20_MODEL_VARIANT"])
            env["M20_MODEL_VARIANT"] = "pro"
            node.create_publisher.reset_mock()
            with patch.dict(m20.os.environ, env, clear=True):
                config = {"model_variant": "standard", "name": "云深处山猫 M20"}
                plugins = m20.build_plugins(config, "lynx_m20", Mock())
                self.assertEqual(str(profile), m20.os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
                self.assertEqual("云深处山猫 M20 Pro", config["name"])
                tools = DriverBundle(plugins).get_all_tools()
                manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
                self.assertEqual({(t["name"], t["type"]) for t in tools},
                                 {(t["name"], t["type"]) for t in manifest["cards"]})
                self.assertEqual({"sensor"}, {t["type"] for t in tools})
                node.create_publisher.assert_not_called()
                core_bridge.assert_called_once_with(env["M20_CORE_FASTDDS_PROFILE"], 42, node.get_clock.return_value)
                core_bridge.return_value.start.assert_called_once()
                with patch.object(plugins[0].nodes, "stop_velocity") as stop_velocity:
                    plugins[0].stop()
                    plugins[0].stop()
                    stop_velocity.assert_not_called()
                core_bridge.return_value.destroy_node.assert_called_once()

            with patch.dict(m20.os.environ, {}, clear=True):
                plugins = m20.build_plugins({"model_variant": "standard"}, "host", Mock())
                self.assertNotIn("FASTRTPS_DEFAULT_PROFILES_FILE", m20.os.environ)
                self.assertIn("lidar_rear", plugins[0].nodes.streams)

        xml = ET.parse(profile)
        for key in ("sendBufferSize", "receiveBufferSize"):
            self.assertEqual("8388608", xml.findtext(f".//{{*}}{key}"))
        addresses = {"127.0.0.1", "10.21.31.104"}
        for key in ("interfaceWhiteList", "defaultUnicastLocatorList", "metatrafficUnicastLocatorList"):
            self.assertEqual(addresses, {ip.text for ip in xml.findall(f".//{{*}}{key}//{{*}}address")})
        self.assertIn(profile.name, (DRIVER / "Dockerfile").read_text(encoding="utf-8"))

    def test_state_reports_source_age_without_overwriting_raw_values(self):
        nodes = self.make_sensor_nodes()
        plugin = m20.M20StatePlugin(nodes)
        report = {"PatrolDevice": {"Type": 1002, "Command": 4, "Items": {"ErrorCode": 57347}}}
        imu = {"angular_velocity": {"x": 0.0}}
        odometry = {"pose": {"pose": {"position": {"z": -100000}}}}
        with patch.object(m20.time, "monotonic", return_value=10):
            waiting = plugin.dispatch("state", {"_tool_name": "state"})
            self.assertNotIn("imu", waiting)
            self.assertEqual("waiting", waiting["stream_status"]["imu"]["state"])
            self.assertEqual("waiting", waiting["basic_server"]["report_status"]["1002:4"]["state"])
            nodes._callback("imu", Mock(), as_json=True, string_type=SimpleNamespace)(imu)
            nodes._callback("odometry", Mock())(odometry)
            nodes._callback("hard_estop", Mock(), as_json=True, string_type=SimpleNamespace)({"value": 0})
            nodes.native._remember(report)
            fresh = nodes.snapshot()
            self.assertEqual({"robot_topic": "/IMU", "state": "fresh", "age_s": 0.0}, fresh["stream_status"]["imu"])
            self.assertEqual("unverified", fresh["stream_status"]["odometry"]["pose_validity"])
            self.assertEqual("error", fresh["basic_server"]["report_status"]["1002:4"]["state"])
            nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 7, "Items": {
                "LocationStatus": {"Confidence": 0},
            }}})
            self.assertEqual("invalid", nodes.snapshot()["stream_status"]["odometry"]["pose_validity"])

        with patch.object(m20.time, "monotonic", return_value=14):
            stale = nodes.snapshot()
            self.assertEqual("stale", stale["stream_status"]["imu"]["state"])
            self.assertEqual(4.0, stale["stream_status"]["imu"]["age_s"])
            self.assertEqual("last_known", stale["stream_status"]["hard_estop"]["state"])
            self.assertEqual({"value": 0}, stale["hard_estop"])
            self.assertEqual("stale", stale["basic_server"]["report_status"]["1002:4"]["state"])
            self.assertEqual("unverified", stale["stream_status"]["odometry"]["pose_validity"])
            self.assertEqual(report, stale["basic_server"]["reports"]["1002:4"])
            self.assertEqual(imu, stale["imu"])
            self.assertEqual(odometry, stale["odometry"])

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
        self.assertIn("COPY deploy/service.yml /deploy/service.yml", dockerfile)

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

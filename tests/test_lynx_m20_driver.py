from __future__ import annotations

import importlib.util
import json
import struct
import sys
import threading
import time
import unittest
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
            state_output = [{"topic": "/host/lynx_m20/state", "format": "data/json"}]
            streams = {
                "motion_info": {"robot_topic": "/MOTION_INFO", "topic": "/host/lynx_m20/motion_info", "format": "data/json"},
                "imu": {"robot_topic": "/IMU", "topic": "/host/lynx_m20/imu", "format": "data/json"},
                "lidar": {"robot_topic": "/LIDAR/POINTS", "topic": "/host/lynx_m20/lidar", "format": "sensor/pointcloud"},
            }
            rtsp_streams = {
                "camera_front": {"url": "rtsp://10.21.31.103:8554/video1", "format": "video/h265"},
            }

        plugin = m20.M20StatePlugin(FakeStateNodes())
        static_topics = {
            definition["name"]: definition["topic_out"]
            for definition in plugin.get_tools()
            if "topic_out" in definition
        }
        canvas_formats = {"data/json", "data/odometry", "sensor/pointcloud", "video/h265"}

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
        nodes._received_at = {}
        publisher = FakePublisher()
        callback = nodes._callback("imu", publisher, as_json=True, string_type=FakeString)
        callback(FakeImu())

        payload = json.loads(publisher.messages[0].data)
        self.assertEqual({"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}, payload["orientation"])
        self.assertEqual(payload, nodes.values["imu"])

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
        stale = [str(path) for path in files if path.is_file() and old_model in path.read_text().lower()]
        self.assertEqual([], stale)

    def test_build_selector_metadata_is_english(self):
        metadata = (DRIVER / "driver.yaml").read_text()
        self.assertIn("name: DEEP Robotics Lynx M20 Driver", metadata)
        self.assertNotRegex(metadata, r"[\u4e00-\u9fff]")


class LynxM20LidarDeploymentTests(unittest.TestCase):
    def test_compose_model_variant_resolves_host_default_and_explicit_override(self):
        import os
        import yaml

        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        deploy = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))
        service = deploy["deep-robotics-lynx-m20"]
        self.assertIn("M20_MODEL_VARIANT", service["environment"])
        self.assertEqual([{"path": "/opt/phanthy-motus/lynx-m20.env", "required": False}], service["env_file"])
        for env, variant in (
            ({}, "standard"),
            ({"M20_MODEL_VARIANT_DEFAULT": "pro"}, "pro"),
            ({"M20_MODEL_VARIANT_DEFAULT": "pro", "M20_MODEL_VARIANT": "standard"}, "standard"),
        ):
            with self.subTest(env=env), patch.dict(os.environ, env, clear=True):
                self.assertEqual(variant, m20.resolve_model_variant(config))

    @staticmethod
    def cloud(points, endian="<", padding=0):
        fields = [SimpleNamespace(name=name, offset=offset, count=1, datatype=datatype)
                  for name, offset, datatype in (("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("timestamp", 12, 8))]
        return SimpleNamespace(
            width=1, height=len(points), row_step=20 + padding, point_step=20,
            is_bigendian=endian == ">", fields=fields,
            data=b"".join(struct.pack(endian + "fffd", *point) + bytes(padding) for point in points),
        )

    def test_standard_lidar_streams_bounded_xyz_and_only_keeps_metadata_in_state(self):
        import os

        class PointCloud2(SimpleNamespace):
            pass

        class UInt8MultiArray(SimpleNamespace):
            pass

        robot, core = Mock(), Mock()
        publishers = {}
        core.create_publisher.side_effect = lambda _cls, topic, _depth: publishers.setdefault(topic, Mock())
        drdds_types = "Gait JointsData MotionInfo MotionState NavCmd NavSat StdMsgInt32 StdStatus".split()
        modules = {
            "drdds.msg": SimpleNamespace(**dict.fromkeys(drdds_types, object)),
            "nav_msgs.msg": SimpleNamespace(Odometry=object),
            "sensor_msgs.msg": SimpleNamespace(Imu=object, PointCloud2=PointCloud2),
            "std_msgs.msg": SimpleNamespace(String=SimpleNamespace, UInt8MultiArray=UInt8MultiArray),
            "rclpy.node": SimpleNamespace(Node=Mock(side_effect=[robot, core])),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1)),
        }
        with (patch.dict(sys.modules, modules), patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": ""}),
              patch.object(m20.threading, "Thread")):
            os.environ.pop("M20_MODEL_VARIANT", None)
            os.environ.pop("M20_MODEL_VARIANT_DEFAULT", None)
            state = m20.build_plugins({"basic_server": {"enabled": False}}, "host", Mock())[0]

        definitions = {tool["name"]: tool for tool in state.get_tools()}
        inputs = {
            args[1]: args[2] for args, _ in robot.create_subscription.call_args_list
            if args[0] is PointCloud2
        }
        source_count = m20.MAX_LIDAR_POINTS + 1
        # Standard can use slower scans than the Pro-specific combined-frame check allows.
        points = [(i, 2, 3, 100 + 0.2 * i / source_count) for i in range(1, source_count + 1)]
        scan = PointCloud2(**vars(self.cloud(points)))
        scan.header = SimpleNamespace(frame_id="lidar_link", stamp=SimpleNamespace(sec=100, nanosec=0))
        for key, robot_topic in (("lidar", "/LIDAR/POINTS"), ("lidar_rear", "/LIDAR/POINTS2")):
            topic = f"/host/lynx_m20/{key}"
            output = [{"topic": topic, "format": "sensor/pointcloud"}]
            self.assertEqual(output, definitions[key]["topic_out"])
            self.assertEqual(output, state.dispatch("info", {"_tool_name": key})["topic_out"])
            core.create_publisher.assert_any_call(UInt8MultiArray, topic, 1)
            inputs[robot_topic](scan)
            message = publishers[topic].publish.call_args.args[0]
            self.assertEqual((12, m20.MAX_LIDAR_POINTS), struct.unpack_from("<II", message.data))
            self.assertEqual(8 + 12 * m20.MAX_LIDAR_POINTS, len(message.data))

        with patch.object(m20.time, "monotonic", return_value=time.monotonic()):
            snapshot = state.dispatch("read", {"_tool_name": "state"})
            robot.create_timer.call_args.args[1]()
        payload = publishers["/host/lynx_m20/state"].publish.call_args.args[0].data
        self.assertEqual(snapshot, json.loads(payload))
        self.assertLess(len(payload), 2000)
        for key in ("lidar", "lidar_rear"):
            self.assertNotIn("data", snapshot[key])
            self.assertEqual(source_count, snapshot[key]["point_count"])
            self.assertEqual(m20.MAX_LIDAR_POINTS, snapshot[key]["output_points"])
            self.assertEqual("fresh", snapshot["stream_status"][key]["state"])

    def test_pack_lidar_reads_padded_big_endian_rows_and_rejects_invalid_fields(self):
        points = [(1, 2, 3, 100.01), (-4, 5, -6, 100.09)]
        cloud = self.cloud(points, endian=">", padding=4)
        packet, count = m20.pack_lidar_cloud(cloud)
        self.assertEqual(2, count)
        self.assertEqual((12, 2, 1, 2, 3, -4, 5, -6), struct.unpack("<II6f", packet))
        cloud.data = cloud.data[:-1]
        with self.assertRaisesRegex(ValueError, "PointCloud2 layout"):
            m20.pack_lidar_cloud(cloud)
        for changes, error in (({"name": "bad"}, "field$"), ({"count": 2}, "field$"),
                               ({"datatype": 4}, "field$"), ({"offset": 19}, "field offset")):
            with self.subTest(changes=changes):
                cloud = self.cloud(points)
                vars(cloud.fields[0]).update(changes)
                with self.assertRaisesRegex(ValueError, error):
                    m20.pack_lidar_cloud(cloud)

    def test_pack_lidar_bounds_valid_points_and_rejects_two_sweeps(self):
        points = [(0, 0, 0, 0), (1, 0, 0, 100.01), (float("nan"), 0, 0, 0),
                  (2, 0, 0, 100.02), (3, 0, 0, 100.03), (4, 0, 0, 100.04)]
        with patch.object(m20, "MAX_LIDAR_POINTS", 2):
            packet, count = m20.pack_lidar_cloud(self.cloud(points))
        self.assertEqual(2, count)
        self.assertEqual((12, 2, 1, 0, 0, 3, 0, 0), struct.unpack("<II6f", packet))
        for timestamps in ((100.01, 100.09, 100.02), (100.01, 100.10, 100.20)):
            with self.subTest(timestamps=timestamps), self.assertRaisesRegex(ValueError, "combined LiDAR cloud"):
                m20.pack_lidar_cloud(self.cloud([(i, 0, 0, stamp) for i, stamp in enumerate(timestamps, 1)]))

    def test_deployed_variants_keep_robot_and_mounted_core_profiles_separate(self):
        import os
        from tempfile import TemporaryDirectory
        from xml.etree import ElementTree as ET

        entrypoint = load("lynx_m20_entrypoint", DRIVER / "main.py")
        bridge = load("lynx_m20_core_bridge", DRIVER / "domain_bridge.py")
        for variant, subnet in ((None, "10.21.31"), ("M20_MODEL_VARIANT_DEFAULT", "10.21.31"),
                                ("M20_MODEL_VARIANT", "10.21.33")):
            with self.subTest(variant_setting=variant, subnet=subnet), TemporaryDirectory() as scratch:
                core = Path(scratch) / "core.xml"
                core.write_text("<dds/>", encoding="utf-8")
                env = {"M20_CORE_FASTDDS_PROFILE": str(core)}
                if variant:
                    env[variant] = "pro"
                config = {"basic_server": {"host": f"{subnet}.103"}}
                with (patch.dict(os.environ, env, clear=True),
                      patch.object(entrypoint, "load_config", return_value=config),
                      patch.object(entrypoint.socket, "socket") as socket_factory):
                    sock = socket_factory.return_value.__enter__.return_value
                    sock.getsockname.return_value = (f"{subnet}.212", 42708)

                    def run_driver(*_):
                        robot_profile = os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"]
                        self.assertNotEqual(Path(robot_profile), core)
                        ns = {"dds": "http://www.eprosima.com"}
                        root = ET.parse(robot_profile)
                        for tag in ("interfaceWhiteList", "defaultUnicastLocatorList", "metatrafficUnicastLocatorList"):
                            addresses = root.findall(f".//dds:{tag}//dds:address", ns)
                            self.assertEqual(["127.0.0.1", f"{subnet}.212"], [a.text for a in addresses])
                        self.assertEqual(str(core), os.environ["M20_CORE_FASTDDS_PROFILE"])

                        def init(**kwargs):
                            self.assertEqual({"domain_id": 42}, kwargs)
                            self.assertEqual(str(core), os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
                            self.assertNotIn("FASTDDS_DEFAULT_PROFILES_FILE", os.environ)

                        core_ros = SimpleNamespace(init=init, try_shutdown=Mock())
                        modules = {"rclpy": core_ros, "rclpy.node": SimpleNamespace(Node=Mock())}
                        context = Mock()
                        with patch.object(bridge.multiprocessing, "get_context", return_value=context) as get_context:
                            bridge.CoreBridge(os.environ["M20_CORE_FASTDDS_PROFILE"], 42).start()
                        get_context.assert_called_once_with("spawn")
                        context.Process.return_value.start.assert_called_once()
                        worker = context.Process.call_args.kwargs
                        self.assertIs(bridge._publish_core, worker["target"])
                        self.assertEqual((str(core), 42), worker["args"][:2])
                        with (patch.dict(sys.modules, modules),
                              patch.dict(os.environ, {"FASTDDS_DEFAULT_PROFILES_FILE": robot_profile}),
                              patch("common.logsafe.install")):
                            worker["args"][3].wait.return_value = True
                            worker["target"](*worker["args"])
                        self.assertEqual(robot_profile, os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])

                    with patch.object(entrypoint, "run_driver", side_effect=run_driver) as startup:
                        entrypoint.main()
                    startup.assert_called_once()
                    sock.connect.assert_called_once_with((f"{subnet}.103", 30001))

    def test_robot_dds_rejects_unassigned_explicit_address(self):
        import os

        entrypoint = load("lynx_m20_entrypoint", DRIVER / "main.py")
        config = {"ros": {"robot_dds_address": "10.21.33.212"}}
        with (patch.dict(os.environ, {}, clear=True), patch.object(entrypoint.socket, "socket") as socket_factory):
            sock = socket_factory.return_value.__enter__.return_value
            sock.bind.side_effect = OSError("address not available")
            with self.assertRaisesRegex(ValueError, "Cannot select the robot DDS address"):
                entrypoint.configure_robot_dds(config, DRIVER)
            sock.bind.assert_called_once_with(("10.21.33.212", 0))
            sock.connect.assert_not_called()


if __name__ == "__main__":
    unittest.main()

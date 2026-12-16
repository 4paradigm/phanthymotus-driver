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
from xml.etree.ElementTree import fromstring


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

    def test_continuous_state_stream_lifecycle(self):
        class FakeStateNodes:
            state_output = [{"topic": "/host/lynx_m20/state", "format": "data/json"}]
            diagnostic_topics = {
                name: [{"topic": f"/host/lynx_m20/{name}", "format": "data/json"}]
                for name in ("errors", "capabilities", "ros_graph")
            }
            streams = {
                "motion_info": {"robot_topic": "/MOTION_INFO", "topic": "/host/lynx_m20/motion_info", "format": "data/json"},
                "imu": {"robot_topic": "/IMU", "topic": "/host/lynx_m20/imu", "format": "data/json"},
                "joints": {"robot_topic": "/JOINTS_DATA", "topic": "/host/lynx_m20/joints",
                           "format": "data/json", "skeleton_topic": "/host/lynx_m20/state/joints"},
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
        canvas_formats = {"data/json", "data/odometry", "sensor/pointcloud", "sensor/skeleton", "video/h265"}

        for topic_out in static_topics.values():
            for output in topic_out:
                self.assertIn(output["format"], canvas_formats)

        for name in static_topics:
            with self.subTest(tool=name):
                args = {"_tool_name": name}
                self.assertEqual({"state": "ready", "topic_out": static_topics[name]}, plugin.dispatch("info", args))
                self.assertEqual("running", plugin.dispatch("start", args)["state"])
                self.assertEqual("idle", plugin.dispatch("stop", args)["state"])
        self.assertEqual(len(static_topics), len({outputs[0]["topic"] for outputs in static_topics.values()}))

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

    def test_joints_skeleton_matches_vendor_model(self):
        raw = {"data": {"joints_data": [{"name": [49, 53, 0, 0], "position": 7.0, "torque": 0.0}]}}
        frame = m20._joint_frame(raw)
        self.assertEqual({"idx": 15, "name": "hr_wheel_joint", "q": -7.0, "tau": 0.0}, frame["joints"][15])
        urdf = fromstring(m20.M20StatePlugin(None).dispatch("model", {"_tool_name": "model"})["urdf"])
        self.assertEqual(set(m20.JOINT_NAMES), {joint.get("name") for joint in urdf.findall("joint")})

    def test_joints_decode_vendor_encoder_order_and_directions(self):
        # Independent SDK encoder fixture in degrees, including continuous wheel turns.
        encoded = (20, -290, 48, 370, -19, -69, 313, 380, -18, 292, -46, 390, 17, 67, -315, 400)
        angles = (-5, -61, 112, 370, 6, -62, 113, -380, -7, 63, -114, 390, 8, 64, -115, -400)
        raw = [{"name": list(str(i).encode().ljust(4, b"\0")), "position": math.radians(q)}
               for i, q in enumerate(encoded)]
        frame = m20._joint_frame({"data": {"joints_data": raw[::-1]}})
        self.assertEqual(16, frame["joint_count"])
        for i, joint in enumerate(frame["joints"]):
            name = f"{('fl', 'fr', 'hl', 'hr')[i // 4]}_{('hipx', 'hipy', 'knee', 'wheel')[i % 4]}_joint"
            self.assertEqual((i, name), (joint["idx"], joint["name"]))
            self.assertAlmostEqual(angles[i], math.degrees(joint["q"]))

    def test_joints_decode_official_sdk_placeholder_names_by_position(self):
        raw = [{"name": [32, 32, 32, 32], "position": float(index)} for index in range(16)]
        frame = m20._joint_frame({"data": {"joints_data": raw}})
        self.assertEqual(list(range(16)), [joint["idx"] for joint in frame["joints"]])
        self.assertEqual(-15.0, frame["joints"][-1]["q"])
        incomplete = m20._joint_frame({"data": {"joints_data": raw[:-1]}})
        self.assertTrue(all(j["q"] is None for j in incomplete["joints"]))
        raw[0] = {"name": [48, 0, 0, 0], "position": 0.0}
        mixed = m20._joint_frame({"data": {"joints_data": raw}})["joints"]
        self.assertIsNotNone(mixed[0]["q"])
        self.assertTrue(all(j["q"] is None for j in mixed[1:]))

    def test_joints_prefer_names_and_fall_back_to_valid_motor_ids(self):
        entries = [{"name": list(b"FLWH"), "position": 4, "data_id": 14003},
                   {"name": "fr_wh_joint", "position": 2},
                   {"name": [256], "data_id": 11, "position": 6},
                   {"name": "HR_WHEEL_JOINT", "position": 8, "data_id": 3},
                   {"data_id": 3, "position": 42}]
        joints = m20._joint_frame({"data": {"joints_data": entries}})["joints"]
        self.assertEqual([4, -2, 6, -8], [j["q"] for j in joints[3::4]])
        entries = [{"data_id": i, "position": i} for i in range(16, 0, -1)]
        joints = m20._joint_frame({"data": {"joints_data": entries}})["joints"]
        self.assertEqual(-16, joints[-1]["q"])

    def make_diagnostic_plugin(self):
        pubs = {name: Mock() for name in ("ros_graph", "errors", "capabilities")}
        robot = Mock()
        robot.get_topic_names_and_types.return_value = [("/IMU", ["sensor_msgs/msg/Imu"])]
        robot.get_node_names_and_namespaces.return_value = [("imu_node", "/")]
        robot.count_publishers.return_value = 1
        streams = {name: {"robot_topic": f"/{name.upper()}"} for name in ("motion_info", "imu", "joints")}
        nodes = SimpleNamespace(native=protocol.BasicServerClient({}), robot=robot, diagnostic_pubs=pubs, string_type=SimpleNamespace,
                                streams=streams, rtsp_streams={}, is_pro=True)
        return m20.M20StatePlugin(nodes)

    def test_diagnostic_streams_publish_own_snapshots_without_polling_tcp(self):
        plugin = self.make_diagnostic_plugin()
        native = plugin.nodes.native
        native._tcp = Mock(recv=Mock(return_value=protocol.encode_frame(1, 1002, 3, {"ErrorList": []})))
        native.request(1002, 3)
        with patch.dict(sys.modules, {"std_msgs.msg": None}), \
             patch.object(plugin, "dispatch", side_effect=AssertionError("timer must not dispatch")), \
             patch.object(plugin, "_capabilities", wraps=plugin._capabilities) as capabilities, \
             patch.object(native, "request") as request:
            plugin._publish_diagnostics()
            plugin._publish_diagnostics()
            capabilities.assert_called_once()
            request.assert_not_called()
        frames = {name: json.loads(pub.publish.call_args.args[0].data) for name, pub in plugin.nodes.diagnostic_pubs.items()}
        self.assertEqual("received", frames["errors"]["state"])
        self.assertEqual([], frames["errors"]["PatrolDevice"]["Items"]["ErrorList"])
        self.assertEqual("configuration", frames["capabilities"]["model_source"])
        self.assertEqual("/IMU", frames["ros_graph"]["topics"][0][0])
        self.assertEqual(1, frames["ros_graph"]["publishers"]["/IMU"])

    def test_diagnostic_failures_are_isolated_and_retry_next_tick(self):
        plugin = self.make_diagnostic_plugin()
        pubs = plugin.nodes.diagnostic_pubs
        plugin.nodes.robot.count_publishers.side_effect = [RuntimeError("graph unavailable"), 1, 1, 1]
        with patch.object(plugin, "_fault_status", side_effect=[{"bad": object()}, {"state": "received"}]), \
             patch("builtins.print") as log:
            plugin._publish_diagnostics()
            self.assertEqual(2, log.call_count)
            self.assertIn("RuntimeError", log.call_args_list[0].args[0])
            self.assertIn("TypeError", log.call_args_list[1].args[0])
            self.assertEqual([0, 0, 1], [pub.publish.call_count for pub in pubs.values()])
            plugin._publish_diagnostics()
            self.assertEqual([1, 1, 2], [pub.publish.call_count for pub in pubs.values()])

    def test_protocol_strings_match_requests_and_update_fault_cache(self):
        native = protocol.BasicServerClient({})
        tcp = native._tcp = Mock()
        for mid, (kind, command) in enumerate((("1002", "3"), ("0X0000 03EA", "0x0000 0003")), 1):
            body = {"Type": kind, "Command": command, "Items": {"ErrorList": []}}
            payload = json.dumps({"PatrolDevice": body}).encode()
            tcp.recv.return_value = protocol.HEADER.pack(protocol.SYNC, len(payload), mid, 1) + payload
            result = native.request(1002, 3)
            report, stamp, error = native.latest_fault_report()
            self.assertIs(result, report)
            self.assertIsNotNone(stamp)
            self.assertIsNone(error)
        self.assertEqual({"1002:3"}, set(native.latest))
        tcp.close.assert_not_called()

    def test_delayed_fault_reply_cannot_replace_the_matching_response(self):
        native = protocol.BasicServerClient({})
        old = protocol.encode_frame(1, 1002, 3, {"ErrorList": []})
        current = protocol.encode_frame(2, 1002, 3, {"ErrorList": [7]})
        heartbeat = protocol.encode_frame(3, 100, 100)
        native._tcp = Mock(recv=Mock(side_effect=[TimeoutError(), current + old, old + heartbeat]))
        with self.assertRaises(TimeoutError):
            native.request(1002, 3)
        reply = native.request(1002, 3)
        self.assertEqual([7], reply["PatrolDevice"]["Items"]["ErrorList"])
        self.assertIs(reply, native.latest_fault_report()[0])
        native.request(100, 100)
        self.assertIs(reply, native.snapshot()["reports"]["1002:3"])

    def test_heartbeat_error_does_not_mask_successful_fault_read(self):
        plugin = self.make_diagnostic_plugin()
        native = plugin.nodes.native
        native.last_error = "earlier heartbeat failed"
        plugin._publish_diagnostics()
        stream = plugin.nodes.diagnostic_pubs["errors"].publish
        self.assertEqual("unavailable", json.loads(stream.call_args.args[0].data)["state"])
        frame = protocol.encode_frame(1, 1002, 3, {"ErrorList": [7]})
        native._tcp = Mock(recv=Mock(side_effect=[frame, TimeoutError("timeout")]))
        reply = plugin.dispatch("read", {"_tool_name": "errors"})
        plugin._publish_diagnostics()
        self.assertEqual("received", reply["state"])
        self.assertEqual(reply, json.loads(stream.call_args.args[0].data))
        self.assertEqual("earlier heartbeat failed", native.snapshot()["last_error"])
        failed = plugin.dispatch("read", {"_tool_name": "errors"})
        self.assertEqual(("unavailable", "timeout"), (failed["state"], failed["error"]))

    def test_fault_status_unavailable_invalid_error_and_disabled(self):
        native = protocol.BasicServerClient({})
        status = m20.M20StatePlugin(SimpleNamespace(native=native))._fault_status
        self.assertEqual({"state": "waiting"}, status(None))
        self.assertEqual({"state": "unavailable", "age_s": None, "error": "timeout"},
                         status(None, error="timeout"))
        for items, state in (({}, "invalid"), ({"ErrorList": 0}, "invalid"),
                             ({"ErrorCode": 9, "ErrorList": []}, "error"), ({"ErrorList": []}, "received")):
            self.assertEqual(state, status({"PatrolDevice": {"Items": items}})["state"])
        native.enabled = False
        self.assertEqual({"state": "disabled"}, status(None, error="timeout"))

    def test_heartbeat_and_fault_poll_share_one_socket_and_keep_deadlines(self):
        native = protocol.BasicServerClient({})
        plugin = m20.M20StatePlugin(SimpleNamespace(native=native))
        tcp = Mock()
        states, beats, polls = [], [], []
        now = 0.0

        def wait(delay):
            nonlocal now
            states.append(plugin._fault_status(*native.latest_fault_report()))
            now += delay
            return now > 8

        def respond(size):
            nonlocal now
            mid, payload = protocol.decode_frame(tcp.sendall.call_args.args[0])
            kind = payload["PatrolDevice"]["Type"]
            timeout = tcp.settimeout.call_args.args[0]
            if kind == 100:
                beats.append(now)
                self.assertEqual(native.timeout, timeout)
                # At t=7 a slow heartbeat leaves too little time for the fault poll.
                now += {1: 0.07, 7: 0.9}.get(len(beats), 0.01)
                return protocol.encode_frame(mid, 100, 100)
            polls.append(now)
            self.assertLessEqual(timeout, native.FAULT_TIMEOUT_SEC)
            if len(polls) == 2:
                now += timeout
                raise TimeoutError("timeout")
            return protocol.encode_frame(mid, 1002, 3, {"ErrorList": [] if len(polls) == 1 else [7]})

        tcp.recv.side_effect = respond
        with patch.object(native._stop, "wait", side_effect=wait), \
             patch.object(protocol.socket, "create_connection", return_value=tcp) as connect, \
             patch.object(protocol.time, "monotonic", side_effect=lambda: now):
            native._heartbeat()
            now = 11.1
            stale = plugin._fault_status(*native.latest_fault_report())
        connect.assert_called_once()
        tcp.close.assert_not_called()
        self.assertEqual(list(range(1, 9)), beats)
        self.assertEqual([1.07, 3.01, 5.01, 8.01], polls)
        self.assertEqual({"state": "unavailable", "age_s": 2.19, "error": "timeout"}, states[3])
        self.assertEqual([7], states[5]["PatrolDevice"]["Items"]["ErrorList"])
        self.assertEqual({"state": "stale", "age_s": 3.09}, stale)

    def test_failed_tcp_discards_partial_frames_and_reconnects(self):
        for failure in (ConnectionResetError("reset"), b"", TimeoutError()):
            native = protocol.BasicServerClient({})
            broken = native._tcp = Mock()
            broken.recv.side_effect = [protocol.encode_frame(1, 1002, 3)[:9], failure]
            with self.assertRaises(OSError):
                native.request(1002, 3)
            broken.close.assert_called_once()
            self.assertFalse(native.snapshot()["connected"])
            self.assertFalse(native._decoder.buffer)
            self.assertTrue(native.latest_fault_report()[2])
            with patch.object(protocol.socket, "create_connection") as connect:
                connect.return_value.recv.return_value = protocol.encode_frame(2, 100, 100)
                native.request(100, 100)
                self.assertTrue(native.snapshot()["connected"])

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
        plugin = m20.M20DevicePlugin(FakeNodes())
        lights = plugin.dispatch("lights", {"front": True, "rear": False})
        self.assertEqual((1101, 2, {"Front": 1, "Back": 0}), (lights["type"], lights["command"], lights["items"]))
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
        nodes.rtsp_streams = {"camera_front": {"url": "rtsp://robot/front", "format": "video/h265"}}
        nodes.diagnostic_topics = {name: [{"topic": f"/host/lynx_m20/{name}", "format": "data/json"}]
                                   for name in m20.DIAGNOSTICS}
        nodes.motion_event_topic = "/host/lynx_m20/motion_events"
        plugins = [m20.M20StatePlugin(nodes), m20.M20MotionPlugin(nodes),
                   m20.M20MotionEventsPlugin(nodes), m20.M20ChargePlugin(nodes),
                   m20.M20DevicePlugin(nodes), m20.M20ProNavigationPlugin(nodes)]
        bundle = DriverBundle(plugins)
        for definition in bundle.get_all_tools():
            name = definition["name"]
            with self.subTest(card=name):
                nodes.reset_mock()
                if definition["type"] == "resource":
                    self.assertIn("urdf", bundle.dispatch(name, {}))
                    continue
                self.assertEqual("ready", bundle.dispatch(name, {"action": "info"})["state"])
                expected = "running" if definition["type"] == "sensor" else "ready"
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
        for cls in (m20.M20DevicePlugin, m20.M20ProNavigationPlugin):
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
        self.assertIn("COPY resource/ /work/deep_robotics/lynx_m20/resource/", dockerfile)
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
        self.nodes.robot = Mock()
        self.nodes.core = SimpleNamespace(errors=dict)
        self.nodes.native = protocol.BasicServerClient({})
        self.nodes.streams = {"lidar": {"topic": "/core/lidar", "robot_topic": "/LIDAR/POINTS"}}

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

    def test_joints_callback_publishes_each_calibrated_frame_and_raw_feedback(self):
        nodes = self.nodes
        nodes.skeleton_pub = Mock()
        raw_pub = Mock()
        callback = nodes._callback("joints", raw_pub, as_json=True, string_type=SimpleNamespace)

        for knee_position in (0.3061, 0.4061):
            raw = {"data": {"joints_data": [
                {"name": [50, 0, 0, 0], "position": knee_position, "velocity": 0.5,
                 "torque": -0.25, "motion_temp": 34.0},
                {"name": [49, 0, 0, 0], "position": 1.335},
            ]}}
            callback(raw)
            hip, knee = json.loads(nodes.skeleton_pub.publish.call_args.args[0].data)["joints"][1:3]
            self.assertAlmostEqual(hip["q"], 1.335 - math.radians(131))
            self.assertAlmostEqual(knee["q"], math.radians(160) - knee_position)
            self.assertEqual((knee["name"], knee["dq"], knee["tau"], knee["temperature"]),
                             ("fl_knee_joint", -0.5, 0.25, 34.0))
            self.assertEqual(json.loads(raw_pub.publish.call_args.args[0].data), raw)
            self.assertEqual(nodes.values["joints"], raw)
            self.assertIn("joints", nodes._received_at)
        self.assertEqual(nodes.skeleton_pub.publish.call_count, 2)

    def test_bad_joint_keeps_raw_cache_and_other_angles_fresh(self):
        nodes = self.nodes
        nodes.skeleton_pub, raw = Mock(), Mock()
        receive = nodes._callback("joints", raw, as_json=True, string_type=SimpleNamespace)
        nodes.streams["joints"] = {"topic": "/raw", "robot_topic": "/JOINTS_DATA"}
        for bad in ({}, {"name": [256]}, {"name": "1", "position": "bad"}, {"name": "1", "position": math.nan}):
            receive({"data": {"joints_data": [{"name": "3", "position": 0.0}, bad]}})
            frame = json.loads(nodes.skeleton_pub.publish.call_args.args[0].data)
            self.assertIsNone(frame["joints"][1]["q"])
            self.assertEqual(0, frame["joints"][3]["q"])
            self.assertEqual(json.loads(raw.publish.call_args.args[0].data), nodes.values["joints"])
            self.assertEqual("fresh", nodes.snapshot()["stream_status"]["joints"]["state"])
        self.assertEqual(4, nodes.skeleton_pub.publish.call_count)

    def test_malformed_joint_frames_are_counted_and_recover(self):
        nodes = self.nodes
        nodes.skeleton_pub = Mock()
        receive = nodes._callback("joints", Mock(), as_json=True, string_type=SimpleNamespace)
        with patch("builtins.print") as log:
            for _ in range(100):
                receive({})
            self.assertEqual(2, log.call_count)
            self.assertIn("count=100", log.call_args.args[0])
        nodes.skeleton_pub.publish.assert_not_called()
        receive({"data": {"joints_data": [{"name": "0", "position": 0.0}]}})
        nodes.skeleton_pub.publish.assert_called_once()
        self.assertIn("joints", nodes._received_at)

    def test_either_joints_output_failure_marks_the_stream(self):
        nodes = self.nodes
        nodes.streams = {"joints": dict(robot_topic="/JOINTS_DATA", topic="/raw", skeleton_topic="/skeleton")}
        nodes._received_at = {"joints": 1.0}
        for topic in ("/raw", "/skeleton"):
            status = nodes._stream_status("joints", 1.1, {topic: "failed"})
            self.assertEqual("publish_error", status["state"])
        self.assertEqual("fresh", nodes._stream_status("joints", 1.1, {})["state"])

    def test_motion_json_keeps_payload_and_normalizes_nonfinite_values(self):
        pub = Mock()
        self.nodes._last_motion_state = self.nodes._last_gait = None
        receive = self.nodes._callback("motion_info", pub, as_json=True, string_type=SimpleNamespace)
        for load in (0.0, 6.25):
            receive({"data": {"payload": load, "vel_x": float("nan")}})
            wire = json.loads(pub.publish.call_args.args[0].data)
            self.assertEqual({"payload": load, "vel_x": None}, wire["data"])
            cached = self.nodes.snapshot()["motion_info"]["data"]
            self.assertIsNone(cached["vel_x"])
            self.assertEqual(load or None, cached.get("payload"))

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
        with patch.object(time, "monotonic", return_value=time.monotonic()):
            robot.create_timer.call_args.args[1]()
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

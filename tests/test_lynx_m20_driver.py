from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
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

import yaml


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
DRIVER_CONFIG = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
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


def make_nodes(*, pro=False, config=None, with_feedback=True):
    """Use the real motion worker and protocol, replacing only hardware and ROS I/O."""
    nodes = object.__new__(m20.M20Nodes)
    nodes.config = config if config is not None else DRIVER_CONFIG
    nodes.is_pro = pro
    nodes.lock = threading.Lock()
    nodes.values, nodes._received_at = {}, {}
    nodes._init_motion()
    client = nodes.native = protocol.BasicServerClient({})
    client.requests, client.velocity_calls = [], []
    client._tcp, client._udp = Mock(), Mock()

    def tcp_send(frame):
        message_id, payload = protocol.decode_frame(frame)
        body = payload["PatrolDevice"]
        client.requests.append((body["Type"], body["Command"], body["Items"]))
        client._tcp.recv.return_value = protocol.encode_frame(message_id, body["Type"], body["Command"], {"ErrorCode": 0})

    def udp_send(frame, address):
        _, payload = protocol.decode_frame(frame)
        body = payload["PatrolDevice"]
        client.velocity_calls.append((body["Command"], body["Items"]))

    def feedback(state, *, age=0.0, **fields):
        data = {"motion_state": {"state": state}, "vel_x": 0., "vel_y": 0., "vel_yaw": 0., **fields}
        nodes._record_stream("motion_info", {"data": data}, time.monotonic() - age)

    def settled(**fields):
        for age in (0.10, 0.05, 0.0):
            feedback(17, age=age, **fields)

    def basic(status, **extra):
        items = {"BasicStatus": status, **extra}
        nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": items}})

    def publish_state(state):
        nodes.states.append(state)
        return {"state": "published", "motion_state": state}

    client._tcp.sendall.side_effect = tcp_send
    client._udp.sendto.side_effect = udp_send
    nodes.feedback, nodes.settled, nodes.basic = feedback, settled, basic
    nodes.motion_event_topic = "/host/lynx_m20/motion_events"
    nodes.events, nodes.nav_frames, nodes.states = [], [], []
    nodes.publish_motion_event = lambda event, **data: nodes.events.append({"event": event, **data})
    nodes.publish_motion_state = publish_state
    nodes.publish_gait = lambda gait: {"state": "published", "gait": gait}
    nodes._publish_nav_cmd = nodes.nav_frames.append
    if with_feedback:
        settled()
    return nodes


class LynxM20ContractTests(unittest.TestCase):
    def make_stream_nodes(self):
        nodes = make_nodes()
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
        for action, command, items in (("stand", 22, {"MotionParam": 1}), ("lie", 22, {"MotionParam": 4}),
                                       ("soft_estop", 22, {"MotionParam": 2}), ("gait", 23, {"GaitParam": 0x3002})):
            nodes = make_nodes()
            if action == "stand":
                nodes.feedback(4)
            result = m20.M20LocoPlugin(nodes).dispatch(action, {"gait": "agile_flat"} if action == "gait" else {})
            self.assertEqual([(2, command, items)], nodes.native.requests)
            self.assertEqual("acknowledged", result["state"])
            self.assertFalse(result["physical_state_confirmed"])
        nodes = make_nodes()
        plugin = m20.M20LocoPlugin(nodes)
        axis = plugin.dispatch("axis", {"x": 0.5, "y": 0, "yaw": -0.2})
        self.assertEqual(21, axis["command"])
        timed = plugin.dispatch("axis", {"x": 0.1, "y": 0, "yaw": 0, "duration": 2})
        self.assertEqual((2, True), (timed["duration"], timed["auto_stop"]))
        safe_default = plugin.dispatch("axis", {"x": 0.1, "y": 0, "yaw": 0})
        self.assertEqual((1.0, True), (safe_default["duration"], safe_default["auto_stop"]))
        continuous = plugin.dispatch("velocity", {"x": 0.1, "duration": 0})
        self.assertEqual((0, False), (continuous["duration"], continuous["auto_stop"]))
        self.assertNotIn("action_id", continuous)
        stopped = plugin.dispatch("stopmotion", {"transport": "native"})
        self.assertEqual({"state": "stopped"}, stopped)
        self.assertEqual([(25, nodes._native_zero())] * 3, nodes.native.velocity_calls[-3:])
        with self.assertRaises(ValueError): plugin.dispatch("axis", {"x": 1.1, "y": 0, "yaw": 0})
        with self.assertRaises(ValueError): plugin.dispatch("velocity", {"duration": 61})

    def test_motion_rejects_missing_or_invalid_acknowledgements(self):
        for items, expected in (({}, "unconfirmed"), ({"ErrorCode": False}, "invalid_reply"),
                                ({"ErrorCode": 57352}, "rejected")):
            with self.subTest(items=items):
                nodes = make_nodes()
                nodes.native._tcp.recv.side_effect = [protocol.encode_frame(1, 2, 22, items)]
                result = m20.M20LocoPlugin(nodes).dispatch("lie", {})
                self.assertEqual(expected, result["state"])
                self.assertFalse(result["physical_state_confirmed"])
                self.assertEqual("motion_command_failed", nodes.events[-1]["event"])

    def test_heartbeat_reads_status_before_motion_feedback_expires(self):
        client = make_nodes(with_feedback=False).native
        report = protocol.encode_frame(9, 1002, 6, {"BasicStatus": {"MotionState": 17}})
        client._tcp.recv.side_effect = [protocol.encode_frame(1, 100, 100) + report]
        client._stop.wait = Mock(side_effect=[False, True])
        client.start()
        client._thread.join(1)
        self.assertFalse(client._thread.is_alive())
        self.assertLess(client._stop.wait.call_args.args[0], m20.MOTION_FEEDBACK_MAX_AGE_S)
        self.assertEqual(17, client.basic_status()["MotionState"])

    def test_hard_estop_requires_explicit_release_even_with_unknown_gait(self):
        nodes = make_nodes()
        nodes.basic({"HES": 1, "Gait": 12290})
        nodes.basic({"HES": 0}, ErrorCode=57352)
        nodes.basic({"MotionState": 17})
        nodes.basic({"HES": False})
        nodes.native._close_tcp()
        plugin = m20.M20LocoPlugin(nodes)
        with self.assertRaisesRegex(ValueError, "急停"):
            plugin.dispatch("velocity", {"x": 0.2})
        nodes.basic({"MotionState": 17, "Gait": 0, "HES": 0, "ControlUsageMode": 1})
        self.assertEqual({"MotionState": 17, "HES": 0, "ControlUsageMode": 1}, nodes.native.basic_status())
        with self.assertRaisesRegex(ValueError, "ControlUsageMode"):
            plugin.dispatch("axis", {"x": 0.2})
        self.assertFalse(nodes.native.velocity_calls)

    @patch.object(time, "monotonic", return_value=10.0)
    def test_ros_stand_waits_for_feedback_and_can_be_cancelled(self, now):
        for cancel in (True, False):
            nodes = make_nodes()
            nodes.feedback(4)
            plugin = m20.M20LocoPlugin(nodes)
            plugin.dispatch("stand", {"transport": "ros2"})
            now.return_value += 0.1
            nodes.feedback(1)
            if cancel:
                plugin.dispatch("stopmotion", {})
            else:
                with nodes._motion_condition:
                    nodes._advance_stand_locked()
            self.assertIsNone(nodes._stand_started)
            self.assertEqual([1] if cancel else [1, 17], nodes.states)

    def test_stopmotion_cancels_queued_stand_but_preserves_soft_estop(self):
        for action, expected in (("stand", "cancelled"), ("soft_estop", "acknowledged")):
            with self.subTest(action=action), ThreadPoolExecutor(2) as pool:
                nodes = make_nodes()
                nodes.feedback(4)
                plugin = m20.M20LocoPlugin(nodes)
                queued = threading.Event()
                request = nodes.native.request

                def submit(*args, **kwargs):
                    queued.set()
                    return request(*args, **kwargs)

                nodes.native.request = submit
                with nodes.native._tcp_lock:
                    pending = pool.submit(plugin.dispatch, action, {})
                    self.assertTrue(queued.wait(1))
                    pool.submit(plugin.dispatch, "stopmotion", {}).result(timeout=1)
                self.assertEqual(expected, pending.result(timeout=1)["state"])
                sent = [(2, 22, {"MotionParam": 2})] if action == "soft_estop" else []
                self.assertEqual(sent, nodes.native.requests)

    @patch.object(time, "monotonic", return_value=10.0)
    def test_lie_and_gait_require_fresh_measured_standstill(self, now):
        for action, transport in (("lie", "native"), ("gait", "ros2")):
            for fields, error in (({"vel_x": 0.6}, "超限"), ({"vel_yaw": 0.25}, "超限"),
                                  ({"vel_y": float("nan")}, "无效"), ({}, "过期")):
                nodes = make_nodes()
                nodes.settled(**fields)
                if not fields:
                    now.return_value += 0.5
                with self.assertRaisesRegex(ValueError, error):
                    m20.M20LocoPlugin(nodes).dispatch(action, {"transport": transport, "gait": "basic"})
                self.assertFalse(nodes.native.requests or nodes.states)

    def test_pro_rest_bias_requires_matching_native_feedback(self):
        nodes = make_nodes(pro=True)
        plugin = m20.M20LocoPlugin(nodes)
        nodes.settled(gait_state={"gait": 12290}, vel_x=0.031, vel_y=-0.004)
        nodes.basic({"MotionState": 17, "ControlUsageMode": 0, "Gait": 4097})
        with self.assertRaisesRegex(ValueError, "静止"):
            plugin.dispatch("lie", {})
        nodes.basic({"Gait": 12290})
        self.assertEqual("acknowledged", plugin.dispatch("lie", {})["state"])

    def test_velocity_replacement_rechecks_after_zero_frames(self):
        nodes = make_nodes()
        plugin = m20.M20LocoPlugin(nodes)
        plugin.dispatch("axis", {"x": 0.4})
        nodes.native._udp.sendto.side_effect = lambda *_: nodes.basic({"HES": 1})
        with self.assertRaisesRegex(ValueError, "急停"):
            plugin.dispatch("velocity", {"transport": "ros2", "x": 0.8})
        self.assertEqual(4, nodes.native._udp.sendto.call_count)
        self.assertFalse(nodes.nav_frames)
        self.assertIsNone(nodes._motion_command)

    @patch.object(time, "monotonic", return_value=10.0)
    def test_gait_change_requires_confirmation_before_another_request(self, now):
        nodes = make_nodes()
        plugin = m20.M20LocoPlugin(nodes)
        plugin.dispatch("gait", {"gait": "agile_flat", "transport": "ros2"})
        now.return_value += 0.2
        nodes.settled(gait_state={"gait": 12290})
        nodes.basic({"Gait": 4097})
        for action in ("lie", "gait"):
            with self.assertRaisesRegex(ValueError, "步态"):
                plugin.dispatch(action, {"gait": "basic"})
        self.assertFalse(nodes.native.requests)
        nodes.basic({"Gait": 12290})
        self.assertEqual("acknowledged", plugin.dispatch("gait", {"gait": "basic"})["state"])

    def test_loco_card_exposes_contextual_parameters(self):
        loco = m20.M20LocoPlugin(make_nodes()).get_tool()
        self.assertEqual(("loco", "actuator"), (loco["name"], loco["type"]))
        schema = loco["inputSchema"]
        self.assertEqual("base", schema["x-resource"])
        self.assertEqual({"axis", "velocity"}, set(schema["x-completion"]["actions"]))
        self.assertGreater(schema["x-completion"]["timeout"], schema["properties"]["duration"]["maximum"])
        for hook in ("on_interrupt_motion", "on_interrupt_all"):
            self.assertEqual({"action": "stopmotion"}, schema["x-hooks"][hook])
        self.assertEqual(["transport"], schema["x-action-params"]["stand"]["params"])
        self.assertEqual(["transport", "x", "y", "yaw", "duration"], schema["x-action-params"]["velocity"]["params"])
        self.assertEqual([], schema["x-action-params"]["stopmotion"]["params"])
        self.assertNotIn("stop", schema["x-action-params"])
        self.assertEqual((1, 60), (schema["properties"]["duration"]["default"], schema["properties"]["duration"]["maximum"]))

    def test_timed_loco_reports_the_stop_outcome_after_the_mcp_reply(self):
        from common.vendor_runtime import DriverBundle, marked_strings

        for cause, expected in (("expiry", "completed"), ("stop", "cancelled"), ("zero_failed", "error")):
            nodes = make_nodes()
            bundle = DriverBundle([m20.M20LocoPlugin(nodes)])
            sent = threading.Event()
            with self.subTest(cause=cause), patch.object(m20, "acp_notify") as notify:
                notify.side_effect = lambda *args, **kwargs: sent.set()
                reply = bundle.dispatch("loco", {"action": "velocity", "transport": "ros2", "x": 0.2, "duration": 5})
                self.assertEqual([reply["action_id"]], marked_strings(reply))
                if cause == "stop":
                    bundle.dispatch("loco", {"action": "stopmotion"})
                else:
                    if cause == "zero_failed":
                        nodes._publish_nav_cmd = Mock(side_effect=RuntimeError("DDS down"))
                    with nodes._motion_condition:
                        nodes._motion_command["deadline"] = 0
                        nodes._refresh_velocity_locked(nodes._motion_command, watchdog=0.5)
                notify.assert_not_called()
                bundle.action_response_sent(reply["action_id"])
                self.assertTrue(sent.wait(1))
                notify.assert_called_once()
                self.assertEqual((reply["action_id"], expected), notify.call_args.args[:2])
                self.assertEqual("loco", notify.call_args.args[3])
                self.assertFalse(notify.call_args.args[2]["physical_state_confirmed"])

    def test_axis_schema_exposes_safe_hardware_guidance_without_motion_defaults(self):
        properties = m20.M20LocoPlugin(make_nodes()).get_tool()["inputSchema"]["properties"]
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
        tool_def = m20.M20MotionEventsPlugin(make_nodes()).get_tool()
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

        for name in (*FakeStateNodes.streams, *FakeStateNodes.rtsp_streams):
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
        nodes = make_nodes()
        plugin = m20.M20LocoPlugin(nodes)
        plugin.dispatch("gait", {"transport": "native", "gait": "basic"})
        self.assertEqual(["motion_requested", "gait_requested"], [event["event"] for event in nodes.events])
        self.assertNotIn("gait_changed", [event["event"] for event in nodes.events])

    def test_motion_failure_is_published_and_reraised(self):
        nodes = make_nodes()
        plugin = m20.M20LocoPlugin(nodes)
        with self.assertRaises(ValueError):
            plugin.dispatch("axis", {"x": 2, "y": 0, "yaw": 0})
        self.assertEqual("motion_command_failed", nodes.events[-1]["event"])

    def test_failed_zero_during_posture_change_reports_disarmed_stream(self):
        nodes = make_nodes()
        plugin = m20.M20LocoPlugin(nodes)
        plugin.dispatch("velocity", {"transport": "ros2", "x": 0})
        nodes._publish_nav_cmd = Mock(side_effect=RuntimeError("DDS down"))
        with self.assertRaisesRegex(RuntimeError, "DDS down"):
            plugin.dispatch("lie", {})
        self.assertEqual(3, nodes._publish_nav_cmd.call_count)
        self.assertFalse(nodes.native.requests)
        stopped = [e for e in nodes.events if e["event"] == "motion_stopped"]
        self.assertEqual(["DDS down"], [e["stop_error"] for e in stopped])
        self.assertEqual("ros2", stopped[0]["previous"]["transport"])
        self.assertEqual("motion_command_failed", nodes.events[-1]["event"])

    def test_running_stream_disarms_on_loss_of_feedback(self):
        nodes = self.make_stream_nodes()
        self.addCleanup(self.stop_stream_nodes, nodes)
        m20.M20LocoPlugin(nodes).dispatch("axis", {"x": 0.2, "duration": 0})
        with nodes._motion_condition:
            nodes.feedback(17, age=1.1)
            self.assertTrue(nodes._motion_condition.wait_for(lambda: nodes._motion_command is None, timeout=1))
        self.assertEqual([(21, nodes._native_zero())] * 3, nodes.native.velocity_calls[-3:])
        self.assertTrue(nodes._motion_thread.is_alive())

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
            runtime.run_driver(__file__, "test", "test", lambda *_: [m20.M20LocoPlugin(nodes)],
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
        self.assertIn('name="m20-loco-stream"', source)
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
        nodes = make_nodes()
        m20.M20LightsPlugin(nodes).dispatch("lights", {"front": "on", "rear": "off"})
        self.assertEqual((1101, 2, {"Front": 1, "Back": 0}), nodes.native.requests[-1])
        plugin = m20.M20DevicePlugin(nodes)
        plugin.dispatch("mode", {"mode": "assist"})
        self.assertEqual({"Mode": 2}, nodes.native.requests[-1][2])
        plugin.dispatch("auto_sleep", {"enabled": True, "minutes": 10})
        self.assertEqual({"Auto": True, "Sleep": False, "Time": 10}, nodes.native.requests[-1][2])

    def test_all_card_lifecycle_dispatch_is_separate_from_business_commands(self):
        from unittest.mock import Mock
        from common.vendor_runtime import DriverBundle

        nodes = Mock()
        nodes.state_output = [{"topic": "/host/lynx_m20/state", "format": "data/json"}]
        nodes.streams = {"imu": {"topic": "/host/lynx_m20/imu", "format": "data/json"},
                         "odometry": {"topic": "/host/lynx_m20/odometry", "format": "data/odometry"}}
        nodes.rtsp_streams = {"camera_front": {"url": "rtsp://robot/front", "format": "video/h265"}}
        nodes.motion_event_topic = "/host/lynx_m20/motion_events"
        plugins = [m20.M20StatePlugin(nodes), m20.M20LocoPlugin(nodes),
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
                if name == "loco":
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
        self.nodes.is_pro = False
        self.nodes._init_motion()
        self.nodes.lock = threading.Lock()
        self.nodes.values, self.nodes._received_at = {}, {}
        self.nodes._publish_errors = {}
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
        self.nodes._last_motion_state = self.nodes._last_gait = None
        receive = self.nodes._callback("motion_info", None)
        for load in (0.0, 6.25):
            receive({"data": {"payload": load, "vel_x": float("nan")}})
            cached = self.nodes.snapshot()["motion_info"]["data"]
            self.assertIsNone(cached["vel_x"])
            self.assertEqual(load or None, cached.get("payload"))

    def test_compose_model_selection(self):
        config = DRIVER_CONFIG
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

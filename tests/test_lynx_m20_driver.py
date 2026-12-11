from __future__ import annotations

import importlib.util
import json
import os
import queue
import sys
import tempfile
import threading
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch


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
domain_bridge = load("lynx_m20_domain_bridge_contract", DRIVER / "domain_bridge.py")
main = load("lynx_m20_main_contract", DRIVER / "main.py")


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


class FakeObservationNodes(FakeNodes):
    streams = {
        "hard_estop": {
            "robot_topic": "/HES_STATUS",
            "topic": "/host/lynx_m20/hard_estop",
            "format": "data/json",
        },
        "charge_status": {
            "robot_topic": "/CHARGE_STATUS",
            "topic": "/host/lynx_m20/charge_status",
            "format": "data/json",
        },
        "gps": {
            "robot_topic": "/GPS",
            "topic": "/host/lynx_m20/gps",
            "format": "data/json",
        },
    }

    def __init__(self):
        super().__init__()
        self.observations = {}
        self.observation_calls = []

    def stream_observation(self, name):
        self.observation_calls.append(name)
        return self.observations[name]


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

    def test_motion_events_exposes_canvas_info_lifecycle_and_feedback_observation(self):
        nodes = FakeObservationNodes()
        observation = {
            "data_status": "received",
            "publisher_count": 1,
            "sample_age_sec": 0.2,
            "sample": {"data": {"motion_state": {"state": 0}}},
        }
        nodes.observations["motion_info"] = observation
        plugin = m20.M20MotionEventsPlugin(nodes)

        info = plugin.dispatch("info", {"_tool_name": "motion_events"})
        self.assertEqual("running", info["state"])
        self.assertEqual(plugin.get_tool()["topic_out"], info["topic_out"])

        self.assertEqual("running", plugin.dispatch("start", {"_tool_name": "motion_events"})["state"])
        self.assertEqual("idle", plugin.dispatch("stop", {"_tool_name": "motion_events"})["state"])

        read = plugin.dispatch("motion_events", {"_tool_name": "motion_events"})
        self.assertEqual(info["topic_out"], read["topic_out"])
        self.assertEqual(["motion_info"], nodes.observation_calls)
        self.assertEqual(observation, read["feedback"])

    def test_motion_events_publish_common_type_and_keep_existing_event_name(self):
        nodes = object.__new__(m20.M20Nodes)
        nodes._event_lock = threading.Lock()
        nodes._motion_event_seq = 0
        messages = []
        nodes.motion_event_pub = SimpleNamespace(publish=lambda msg: messages.append(json.loads(msg.data)))
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}):
            for event in ("motion_started", "motion_updated", "motion_stopped", "gait_changed"):
                nodes.publish_motion_event(event)

        self.assertEqual(["motion_start", "new_command", "motion_stop", "gait_changed"],
                         [message["type"] for message in messages])
        self.assertEqual(["motion_started", "motion_updated", "motion_stopped", "gait_changed"],
                         [message["event"] for message in messages])
        self.assertEqual([1, 2, 3, 4], [message["seq"] for message in messages])

    def test_core_bridge_keeps_event_fifo_bounded_and_state_latest_only(self):
        class FakeMessage:
            pass

        class FakeContext:
            def __init__(self):
                self.queues = []

            def Queue(self, maxsize):
                pending = queue.Queue(maxsize=maxsize)
                self.queues.append(pending)
                return pending

        bridge = object.__new__(domain_bridge.CoreBridge)
        bridge._context = FakeContext()
        bridge._stop = SimpleNamespace(is_set=lambda: False)
        bridge._lanes = []

        serialization = SimpleNamespace(serialize_message=lambda message: message)
        with patch.dict(sys.modules, {
            "rclpy": SimpleNamespace(),
            "rclpy.serialization": serialization,
        }):
            state_pub = bridge.create_publisher(FakeMessage, "/MOTION_STATE", 8)
            event_pub = bridge.create_publisher(FakeMessage, "/MOTION_INFO", 2, latest_only=False)
            state_pub.publish("state-old")
            state_pub.publish("state-new")
            event_pub.publish("motion_state_changed:0->1")
            event_pub.publish("gait_changed:0->2")
            event_pub.publish("motion_state_changed:1->0")

        state_pending, _, _, state_event_depth = bridge._lanes[0]
        event_pending, _, _, event_depth = bridge._lanes[1]
        self.assertIsNone(state_event_depth)
        self.assertEqual(2, event_depth)
        self.assertEqual(1, state_pending.maxsize)
        self.assertEqual(2, event_pending.maxsize)
        self.assertEqual("state-new", state_pending.get_nowait())
        self.assertEqual(
            ["motion_state_changed:0->1", "gait_changed:0->2"],
            [event_pending.get_nowait(), event_pending.get_nowait()],
        )
        with self.assertRaises(queue.Empty):
            event_pending.get_nowait()

    def test_hard_estop_requests_retained_feedback_for_standard_and_pro(self):
        def messages(names):
            return SimpleNamespace(**dict.fromkeys(names.split(), object))

        profile = "/opt/phanthy-motus/dds-local.xml"
        reliability = SimpleNamespace(RELIABLE="reliable", BEST_EFFORT="best_effort")
        durability = SimpleNamespace(TRANSIENT_LOCAL="transient_local")
        modules = {
            "drdds.msg": messages("Gait JointsData MotionInfo MotionState NavCmd NavSat StdMsgInt32 StdStatus"),
            "nav_msgs.msg": messages("Odometry"),
            "sensor_msgs.msg": messages("Imu PointCloud2"),
            "std_msgs.msg": messages("String"),
            "rclpy.node": SimpleNamespace(Node=lambda *args, **kwargs: Mock()),
            "rclpy.qos": SimpleNamespace(
                QoSProfile=SimpleNamespace, ReliabilityPolicy=reliability, DurabilityPolicy=durability,
            ),
        }
        ros = SimpleNamespace(ctx_robot=object(), executor_robot=Mock())
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": profile}):
            with patch.object(m20.threading, "Thread"), patch.object(m20, "CoreBridge") as bridge:
                for variant in ("standard", "pro"):
                    with self.subTest(variant=variant):
                        nodes = m20.M20Nodes({"model_variant": variant}, "test", ros)
                        qos = {c.args[1]: c.args[3] for c in nodes.robot.create_subscription.call_args_list}
                        self.assertEqual(reliability.RELIABLE, qos["/HES_STATUS"].reliability)
                        self.assertEqual(durability.TRANSIENT_LOCAL, qos["/HES_STATUS"].durability)
                        self.assertEqual(reliability.BEST_EFFORT, qos["/GPS"].reliability)
                        bridge.assert_called_with(profile, 42, nodes.robot.get_clock.return_value)

    def test_body_dds_whitelist_uses_loopback_and_the_robot_route(self):
        route = MagicMock()
        route.__enter__.return_value = route
        route.getsockname.return_value = ("192.0.2.12", 45678)
        robot = ("192.0.2.34", 31001)
        config = {"basic_server": {"host": robot[0], "tcp_port": robot[1]}}

        with tempfile.TemporaryDirectory() as scratch, patch.dict(os.environ, {}):
            profile = Path(scratch) / "robot-dds.xml"
            with patch.object(main, "load_config", return_value=config):
                with patch.object(main.socket, "socket", return_value=route) as socket:
                    main.configure_body_dds(profile)
            socket.assert_called_once_with(main.socket.AF_INET, main.socket.SOCK_DGRAM)
            route.connect.assert_called_once_with(robot)
            root = ET.parse(profile).getroot()
            addresses = root.findall(".//{*}interfaceWhiteList/{*}address")
            self.assertCountEqual(["127.0.0.1", "192.0.2.12"], [node.text for node in addresses])
            self.assertEqual("false", root.findtext(".//{*}useBuiltinTransports"))
            self.assertEqual(str(profile), os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])

    def test_core_publish_child_installs_logsafe_and_selects_its_profile_before_ros_initialization(self):
        trace = []

        class Stop:
            def __init__(self):
                self.wait_calls = 0

            def is_set(self):
                return self.wait_calls > 0

            def wait(self, _timeout):
                self.wait_calls += 1

        class Ready:
            def set(self):
                trace.append("ready")

        class FakeNode:
            def __init__(self, name):
                trace.append(("node", name))

            def destroy_node(self):
                trace.append("destroy")

        logsafe = SimpleNamespace(install=lambda: trace.append("logsafe"))
        rclpy = SimpleNamespace(
            init=lambda **kwargs: trace.append((
                "rclpy.init", kwargs, os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"),
                os.environ.get("ROS_DOMAIN_ID"),
            )),
            ok=lambda: False,
            shutdown=lambda: trace.append("rclpy.shutdown"),
        )
        modules = {
            "common": SimpleNamespace(logsafe=logsafe),
            "common.logsafe": logsafe,
            "rclpy": rclpy,
            "rclpy.node": SimpleNamespace(Node=FakeNode),
            "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=SimpleNamespace(depth=10)),
            "rclpy.serialization": SimpleNamespace(deserialize_message=lambda data, msg_type: data),
            "rosidl_runtime_py": SimpleNamespace(),
            "rosidl_runtime_py.utilities": SimpleNamespace(get_message=lambda name: object),
        }
        profile = "/opt/phanthy-motus/dds-local.xml"
        with patch.dict(os.environ, {
            "FASTRTPS_DEFAULT_PROFILES_FILE": "/tmp/body-fastdds.xml",
            "M20_CORE_FASTDDS_PROFILE": profile,
            "ROS_DOMAIN_ID": "0",
        }), patch.dict(sys.modules, modules):
            domain_bridge._publish_core(os.environ["M20_CORE_FASTDDS_PROFILE"], 42, [], Stop(), Ready())

        self.assertEqual("logsafe", trace[0])
        self.assertEqual(("rclpy.init", {"domain_id": 42}, profile, "42"), trace[1])
        self.assertEqual(("node", "lynx_m20_driver_core"), trace[2])
        self.assertEqual("ready", trace[3])
        self.assertEqual("destroy", trace[4])

    def test_motion_feedback_first_sample_sets_baseline_and_zero_is_a_real_transition(self):
        nodes = object.__new__(m20.M20Nodes)
        nodes.lock = threading.Lock()
        nodes._event_lock = threading.Lock()
        nodes.values = {}
        nodes._stream_received_at = {}
        nodes._last_motion_state = None
        nodes._last_gait = None
        nodes.events = []
        nodes.publish_motion_event = lambda event, **data: nodes.events.append({"event": event, **data})

        class FakeString:
            def __init__(self):
                self.data = ""

        class FakePublisher:
            def publish(self, message):
                self.message = message

        callback = nodes._callback(
            "motion_info",
            FakePublisher(),
            as_json=True,
            string_type=FakeString,
        )

        callback(SimpleNamespace(data=SimpleNamespace(
            motion_state=SimpleNamespace(state=0),
            gait_state=SimpleNamespace(gait=0),
        )))
        self.assertEqual([], nodes.events)

        callback(SimpleNamespace(data=SimpleNamespace(
            motion_state=SimpleNamespace(state=0),
            gait_state=SimpleNamespace(gait=0),
        )))
        self.assertEqual([], nodes.events)

        callback(SimpleNamespace(data=SimpleNamespace(
            motion_state=SimpleNamespace(state=1),
            gait_state=SimpleNamespace(gait=0),
        )))
        self.assertEqual(["motion_state_changed"], [event["event"] for event in nodes.events])
        self.assertEqual((0, 1), (nodes.events[0]["previous"], nodes.events[0]["current"]))

        callback(SimpleNamespace(data=SimpleNamespace(
            motion_state=SimpleNamespace(state=1),
            gait_state=SimpleNamespace(gait=2),
        )))
        callback(SimpleNamespace(data=SimpleNamespace(
            motion_state=SimpleNamespace(state=0),
            gait_state=SimpleNamespace(gait=0),
        )))
        self.assertEqual(
            ["motion_state_changed", "gait_changed", "motion_state_changed", "gait_changed"],
            [event["event"] for event in nodes.events],
        )
        self.assertEqual((1, 0), (nodes.events[2]["previous"], nodes.events[2]["current"]))
        self.assertEqual((2, 0), (nodes.events[3]["previous"], nodes.events[3]["current"]))

    def test_stream_callback_records_monotonic_receive_time_and_preserves_zero_payload(self):
        nodes = object.__new__(m20.M20Nodes)
        nodes.lock = threading.Lock()
        nodes.values = {}
        nodes._stream_received_at = {}
        publisher = SimpleNamespace(publish=lambda message: None)

        class FakeString:
            def __init__(self):
                self.data = ""

        callback = nodes._callback("hard_estop", publisher, as_json=True, string_type=FakeString)
        with patch.object(m20.time, "monotonic", return_value=123.5):
            callback(SimpleNamespace(value=0))

        self.assertEqual({"value": 0}, nodes.values["hard_estop"])
        self.assertEqual(123.5, nodes._stream_received_at["hard_estop"])

    def test_status_cards_report_unsubscribed_waiting_and_raw_zero_samples(self):
        publisher_counts = {"/HES_STATUS": 1, "/CHARGE_STATUS": 0, "/GPS": 1}
        nodes = object.__new__(m20.M20Nodes)
        nodes.lock = threading.Lock()
        nodes.native = protocol.BasicServerClient({})
        nodes.robot = SimpleNamespace(count_publishers=publisher_counts.__getitem__)
        nodes.streams = FakeObservationNodes.streams
        nodes._stream_received_at = {
            "hard_estop": 100.0,
            "gps": 100.0,
        }
        nodes.values = {
            "hard_estop": {"value": 0},
            "gps": {"data": {"fixquality": 0}},
        }
        plugin = m20.M20StatePlugin(nodes)

        with patch.object(m20.time, "monotonic", return_value=100.1):
            hard_estop = plugin.dispatch("hard_estop", {"_tool_name": "hard_estop"})
            charge_status = plugin.dispatch("charge_status", {"_tool_name": "charge_status"})
            gps = plugin.dispatch("gps", {"_tool_name": "gps"})
            for name, read in (("hard_estop", hard_estop), ("charge_status", charge_status), ("gps", gps)):
                args = {"_tool_name": name}
                with self.subTest(card=name):
                    self.assertEqual({"state": "running"}, plugin.dispatch("start", args))
                    self.assertEqual({"state": "idle"}, plugin.dispatch("stop", args))
                    info = plugin.dispatch("info", args)
                    self.assertEqual("running", info["state"])
                    self.assertEqual(read["topic_out"], info["topic_out"])
                    self.assertEqual(read["data_status"], info["data_status"])
                    self.assertEqual(read["sample"], info["sample"])

        self.assertEqual("received", hard_estop["data_status"])
        self.assertEqual(1, hard_estop["publisher_count"])
        self.assertEqual({"value": 0}, hard_estop["sample"])

        self.assertEqual("no_publisher", charge_status["data_status"])
        self.assertEqual(0, charge_status["publisher_count"])
        self.assertIsNone(charge_status["sample"])

        self.assertEqual("received", gps["data_status"])
        self.assertEqual({"data": {"fixquality": 0}}, gps["sample"])
        self.assertEqual("no_fix", gps["fix_status"])

        nodes.values["gps"] = {"data": {"fixquality": 2}}
        with patch.object(m20.time, "monotonic", return_value=100.2):
            reported = plugin.dispatch("gps", {"_tool_name": "gps"})
        self.assertEqual("reported", reported["fix_status"])

        nodes._stream_received_at.pop("gps")
        gps_sample = nodes.values.pop("gps")
        with patch.object(m20.time, "monotonic", return_value=100.3):
            waiting = plugin.dispatch("gps", {"_tool_name": "gps"})
        self.assertEqual("waiting_for_sample", waiting["data_status"])
        self.assertEqual("unknown", waiting["fix_status"])
        self.assertIsNone(waiting["sample"])

        nodes._stream_received_at["gps"] = 100.0
        nodes.values["gps"] = gps_sample
        with patch.object(m20.time, "monotonic", return_value=106.0):
            stale = plugin.dispatch("gps", {"_tool_name": "gps"})
        self.assertEqual("stale", stale["data_status"])
        self.assertEqual("unknown", stale["fix_status"])

    def test_monitor_publishes_robot_reports_and_observed_motion_with_no_control(self):
        nodes = object.__new__(m20.M20Nodes)
        nodes.lock = threading.Lock()
        nodes._event_lock = threading.Lock()
        nodes._closed = False
        nodes._last_motion_event_at = None
        nodes.native = protocol.BasicServerClient({})
        nodes.robot = SimpleNamespace(count_publishers=lambda topic: int(topic in ("/HES_STATUS", "/MOTION_INFO")))
        nodes.streams = {**FakeObservationNodes.streams, "motion_info": {"robot_topic": "/MOTION_INFO"}}
        nodes.values = {
            "hard_estop": {"value": 0},
            "motion_info": {"data": {"motion_state": {"state": 0}, "gait_state": {"gait": 0}}},
        }
        nodes._stream_received_at = {"hard_estop": 100.0, "motion_info": 100.0}
        frames = {}

        def publisher(name):
            return SimpleNamespace(publish=lambda msg: frames.update({name: json.loads(msg.data)}))

        nodes._status_publishers = {name: publisher(name) for name in m20.STATUS_SENSORS}
        nodes.motion_event_pub = publisher("motion_events")
        with patch.object(m20.time, "monotonic", return_value=100.0):
            for command, items in (
                (6, {"BasicStatus": {"HES": 1, "Charge": 0}}),
                (5, {"GPS": {"FixQuality": 0, "NumSatellites": 0, "Latitude": 0.0, "Longitude": 0.0}}),
                (6, {"ErrorCode": 57347, "ErrorMessage": "Unsupported protocol type"}),
            ):
                nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": command, "Items": items}})

        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}):
            with patch.object(m20.time, "monotonic", return_value=101.0):
                nodes._publish_monitor_frames()

            self.assertEqual(0, frames["hard_estop"]["value"])
            self.assertEqual("/HES_STATUS", frames["hard_estop"]["source"])
            self.assertEqual(0, frames["charge_status"]["state"])
            self.assertIsNone(frames["charge_status"]["error_code"])
            self.assertEqual("basic_server:1002:6", frames["charge_status"]["source"])
            self.assertEqual("no_fix", frames["gps"]["fix_status"])
            self.assertIsNone(frames["gps"]["data"]["latitude"])
            self.assertIsNone(frames["gps"]["data"]["longitude"])
            self.assertEqual(0, frames["gps"]["data"]["fixquality"])
            self.assertEqual("basic_server:1002:5", frames["gps"]["source"])
            self.assertEqual("motion_feedback", frames["motion_events"]["type"])
            self.assertEqual({"state": 0}, frames["motion_events"]["motion_state"])
            self.assertNotIn("event", frames["motion_events"])

            frames.clear()
            nodes._last_motion_event_at = 106.0
            with patch.object(m20.time, "monotonic", return_value=106.1):
                nodes._publish_monitor_frames()
            self.assertNotIn("motion_events", frames)
            self.assertEqual("no_publisher", frames["charge_status"]["data_status"])
            self.assertNotIn("state", frames["charge_status"])
            self.assertEqual("unknown", frames["gps"]["fix_status"])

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


if __name__ == "__main__":
    unittest.main()

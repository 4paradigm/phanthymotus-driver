from __future__ import annotations

import importlib.util
import json
import os
import queue
import struct
import sys
import threading
import time
import unittest
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory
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
        self.motion_monitor_topic = "/host/lynx_m20/monitor/motion_events"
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


class M20MonitorTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.clock = stack.enter_context(patch("time.monotonic", return_value=100.0))
        stack.enter_context(patch.dict(sys.modules, {
            "drdds.msg": Mock(), "nav_msgs.msg": Mock(Odometry=type("Odometry", (), {})), "sensor_msgs.msg": Mock(PointCloud2=object),
            "std_msgs.msg": Mock(String=SimpleNamespace, UInt8MultiArray=object), "rclpy.node": Mock(), "rclpy.qos": Mock(),
            "rclpy.qos_event": Mock(SubscriptionEventCallbacks=SimpleNamespace),
            "rclpy.serialization": Mock(serialize_message=lambda msg: json.loads(msg.data, parse_constant=self.fail)),
        }))
        context = SimpleNamespace(Queue=queue.Queue, Event=threading.Event, RawValue=lambda _, v: SimpleNamespace(value=v))
        robot = sys.modules["rclpy.node"].Node.return_value
        self.writers = robot.get_publishers_info_by_topic
        self.connected = [SimpleNamespace(endpoint_gid=[1], qos_profile=SimpleNamespace(durability=0))]
        self.writers.return_value = self.connected
        self.receive = {}

        def subscribe(kind, topic, callback, qos, **kwargs):
            if "event_callbacks" in kwargs:
                self.receive[topic] = callback
            sub = SimpleNamespace(handle=MagicMock(), msg_type=kind, topic_name=topic, qos_profile=SimpleNamespace(depth=10))
            sub.handle.take_message.return_value = None
            return sub

        robot.create_subscription.side_effect = subscribe
        with (patch("multiprocessing.get_context", return_value=context), patch("threading.Thread"),
              patch.object(Path, "is_file", return_value=True)):
            self.nodes = m20.M20Nodes({"model_variant": "pro"}, "test", Mock())
        self.writers.reset_mock()
        self.queues = {topic.removeprefix("/test/lynx_m20/"): q for q, topic, *_ in self.nodes.core._lanes}
        self.observe = self.nodes.stream_observation

    def test_query_does_not_invalidate_or_republish(self):
        def no_writers(topic):
            self.assertFalse(self.nodes.lock.locked())
            return []

        self.receive["/HES_STATUS"]({"value": 0})
        self.assertEqual({"value": 0}, self.queues["hard_estop"].get_nowait())
        self.writers.side_effect = no_writers
        before = self.nodes.snapshot()
        for action in ("info", "read"):
            result = m20.M20StatePlugin(self.nodes).dispatch(action, {"_tool_name": "hard_estop"})
            self.assertEqual("no_publisher", result["data_status"])
        self.assertEqual(before, self.nodes.snapshot())
        self.receive["/HES_STATUS"]({"value": 0})
        self.assertEqual(1, self.queues["monitor/hard_estop"].qsize())

    def report(self, **fields):
        self.nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"BasicStatus": fields}}})
        self.nodes._drain_status_changes()

    def test_state_and_monitor_agree_on_estop_age_and_native_fallback(self):
        self.receive["/HES_STATUS"]({"value": 0})
        self.clock.return_value += 4
        for state, expected, value in (("last_known", "last_known", 0), ("fresh", "received", 1)):
            if value:
                self.report(HES=1)
            frame = self.nodes._publish_monitor_frames()["hard_estop"]
            snapshot = self.nodes.snapshot()
            status = snapshot["stream_status"]["hard_estop"]
            self.assertEqual((state, expected, value), (status["state"], frame["data_status"], snapshot["hard_estop"]["value"]))
            self.assertEqual((frame["data_status"], frame["source"], frame["sample_age_sec"]),
                             (status["data_status"], status["source"], status["age_s"]))

    def test_older_native_report_cannot_override_disconnected_dds(self):
        self.report(HES=0)
        self.clock.return_value += 1
        self.receive["/HES_STATUS"]({"value": 1})
        self.clock.return_value += 1
        self.writers.return_value = []
        frame = self.observe("hard_estop")
        self.assertEqual(("no_publisher", None, None), (frame["data_status"], frame["source"], frame["sample"]))
        self.assertNotIn("hard_estop", self.nodes.snapshot())

    def test_retained_estop_never_becomes_a_live_transition(self):
        self.connected[0].qos_profile.durability = sys.modules["rclpy.qos"].DurabilityPolicy.TRANSIENT_LOCAL
        self.report(HES=1)
        self.nodes._publish_monitor_frames()
        self.nodes._history_sub.handle.take_message.return_value = ({"value": 0}, {})
        frame = self.nodes._publish_monitor_frames()["hard_estop"]
        self.assertEqual(("basic_server:1002:6", {"value": 1}), (frame["source"], frame["sample"]))
        self.clock.return_value += 4
        frame = self.observe("hard_estop")
        self.assertEqual(("last_known", None, {"value": 0}), (frame["data_status"], frame["sample_age_sec"], frame["sample"]))
        self.assertTrue(self.queues["hard_estop"].empty())

    def test_tcp_batch_cannot_overtake_dds_while_processing_an_earlier_frame(self):
        native = self.nodes.native
        frames = protocol.encode_frame(1, 100, 100)
        for fields in ({"Charge": 1}, {"HES": 0}):
            frames += protocol.encode_frame(2, 1002, 6, {"BasicStatus": fields})
        native._tcp = Mock(recv=Mock(side_effect=[frames]))
        remember = native._remember

        def interleave(payload, received_at):
            remember(payload, received_at)
            if "Charge" in payload["PatrolDevice"]["Items"].get("BasicStatus", {}):
                self.clock.return_value += .01
                self.receive["/HES_STATUS"]({"value": 1})
                self.clock.return_value += .01
                self.writers.return_value = []

        with patch.object(native, "_remember", interleave):
            native.request(100, 100)
        self.nodes._drain_status_changes()
        self.assertEqual("no_publisher", self.observe("hard_estop")["data_status"])
        self.assertEqual(1, self.queues["monitor/hard_estop"].qsize())

    def test_subsecond_reconnect_keeps_newer_native_until_next_sample(self):
        self.receive["/HES_STATUS"]({"value": 0})
        self.clock.return_value += .2
        self.writers.return_value = []
        self.report(HES=1)
        self.clock.return_value += .6
        self.writers.return_value = self.connected
        self.nodes._publish_monitor_frames()
        self.assertEqual({"value": 1}, self.observe("hard_estop")["sample"])
        self.receive["/HES_STATUS"]({"value": 0})
        self.assertEqual("/HES_STATUS", self.observe("hard_estop")["source"])

    def test_replaced_publisher_with_unchanged_count_needs_new_sample(self):
        self.receive["/HES_STATUS"]({"value": 1})
        handle = self.nodes._readers["hard_estop"].live.handle
        handle.take_message.side_effect = [({"value": 1}, {}), None]
        self.writers.return_value = [SimpleNamespace(endpoint_gid=[2], qos_profile=SimpleNamespace(durability=0))]
        self.assertEqual("waiting_for_sample", self.observe("hard_estop")["data_status"])
        self.receive["/HES_STATUS"]({"value": 1})
        self.assertEqual(2, handle.take_message.call_count)
        handle.take_message.side_effect = None
        self.nodes._publish_monitor_frames()
        self.assertIsNone(self.observe("hard_estop")["sample"])
        self.receive["/HES_STATUS"]({"value": 0})
        self.assertEqual({"value": 0}, self.observe("hard_estop")["sample"])
        # A queued sample cannot be attributed to another writer between ticks.
        self.writers.return_value = self.connected
        self.receive["/HES_STATUS"]({"value": 0})
        self.assertEqual("waiting_for_sample", self.nodes._publish_monitor_frames()["hard_estop"]["data_status"])

    def test_liveliness_loss_invalidates_dds_without_poll_or_native_report(self):
        self.receive["/HES_STATUS"]({"value": 1})
        sub = next(c for c in self.nodes.robot.create_subscription.call_args_list if c.args[1] == "/HES_STATUS")
        for delta in (-1, 1):
            sub.kwargs["event_callbacks"].liveliness(SimpleNamespace(alive_count_change=delta))
        self.assertEqual("waiting_for_sample", self.observe("hard_estop")["data_status"])
        self.nodes._writers("hard_estop", refresh=True)
        self.receive["/HES_STATUS"]({"value": 1})
        self.assertEqual("received", self.observe("hard_estop")["data_status"])
        self.assertEqual(2, self.queues["monitor/hard_estop"].qsize())

    def test_native_changes_between_ticks_preserve_order(self):
        self.writers.return_value = []
        frames = protocol.encode_frame(2, 1002, 5, {"GPS": {"FixQuality": 0}})
        for v in (0, 1, 1, 0):
            frames += protocol.encode_frame(2, 1002, 6, {"BasicStatus": {"HES": v, "Charge": v}})
        self.nodes.native._tcp = Mock(recv=Mock(side_effect=[frames, protocol.encode_frame(1, 100, 100)]))
        self.nodes.native.request(100, 100)
        self.writers.assert_not_called()
        self.nodes._drain_status_changes()
        self.assertEqual(["/HES_STATUS", "/CHARGE_STATUS"], [c.args[0] for c in self.writers.call_args_list])
        for key, field in (("hard_estop", "value"), ("charge_status", "state")):
            q = self.queues["monitor/" + key]
            self.assertEqual([0, 1, 0], [q.get_nowait()["sample"][field] for _ in range(q.qsize())])
            self.assertTrue(self.queues[key].empty())

    def test_monitor_errors_do_not_break_raw_or_other_monitors(self):
        self.writers.side_effect = RuntimeError("graph")
        self.receive["/HES_STATUS"]({"value": 0})
        self.assertEqual({"value": 0}, self.queues["hard_estop"].get_nowait())
        self.writers.side_effect = None
        self.nodes._monitor_publishers["hard_estop"].publish = Mock(side_effect=RuntimeError("monitor"))
        self.receive["/HES_STATUS"]({"value": 1})
        self.assertEqual({"value": 1}, self.queues["hard_estop"].get_nowait())
        self.nodes._publish_monitor_frames()
        self.assertFalse(self.queues["monitor/gps"].empty())

    def test_graph_error_preserves_ports_and_read_only_status(self):
        from common.vendor_runtime import DriverBundle

        bundle = DriverBundle([m20.M20StatePlugin(self.nodes), m20.M20MotionEventsPlugin(self.nodes)])
        self.receive["/HES_STATUS"]({"value": 1})
        self.writers.side_effect = RuntimeError("graph")
        for key in (*m20.STATUS_SENSORS, "motion_events"):
            ports = bundle.dispatch(key, {"action": "start"})["topic_out"]
            for action in ("info", "read"):
                result = bundle.dispatch(key, {"action": action})
                self.assertEqual(ports, result["topic_out"])
                if key == "motion_events" and action == "info":
                    continue
                frame = result.get("feedback", result)
                self.assertEqual("graph_error", frame["data_status"])
                self.assertIsNone(frame["publisher_count"])
                self.assertIsNone(frame["sample"])
        self.writers.side_effect = None
        self.assertEqual({"value": 1}, self.observe("hard_estop")["sample"])

    def test_graph_outage_is_not_proof_of_a_writer_change(self):
        self.receive["/HES_STATUS"]({"value": 1})
        monitor = self.queues["monitor/hard_estop"]
        monitor.get_nowait()
        for writers, expected in ((self.connected, "received"), ([], "no_publisher")):
            self.writers.side_effect = RuntimeError("graph")
            self.nodes._publish_monitor_frames()
            self.assertEqual("graph_error", monitor.get_nowait()["data_status"])
            self.writers.side_effect = None
            self.writers.return_value = writers
            self.nodes._publish_monitor_frames()
            self.assertEqual(expected, monitor.get_nowait()["data_status"])
        self.writers.return_value = self.connected
        self.assertEqual("waiting_for_sample", self.observe("hard_estop")["data_status"])

    def test_monitor_logs_only_failure_and_recovery(self):
        pub = self.nodes._monitor_publishers["hard_estop"]
        self.receive["/HES_STATUS"]({"value": 0})
        with patch.object(pub, "publish", side_effect=RuntimeError("monitor")), patch("builtins.print") as log:
            for i in range(20):
                self.receive["/HES_STATUS"]({"value": (i + 1) % 2})
            self.assertEqual(1, log.call_count)
            pub.publish.side_effect = None
            self.nodes._publish_monitor_frames()
            self.nodes._publish_monitor_frames()
            self.assertEqual(2, log.call_count)
            self.assertIn("recovered", log.call_args.args[0])

    def test_motion_reuses_writers_until_replacement_and_requires_a_new_sample(self):
        motion = self.receive["/MOTION_INFO"]
        for i in range(20):
            motion({"data": {"vel_x": i}})
        self.writers.assert_called_once_with("/MOTION_INFO")
        self.writers.reset_mock()
        for i in range(20):
            self.receive["/GPS"]({"data": {"speed": i}})
        self.writers.assert_called_once_with("/GPS")
        self.assertEqual(19, self.observe("motion_info")["sample"]["data"]["vel_x"])
        self.writers.return_value = [SimpleNamespace(endpoint_gid=[2])]
        self.nodes._publish_monitor_frames()
        frame = self.queues["monitor/motion_events"].get_nowait()
        self.assertEqual("waiting_for_sample", frame["data_status"])
        self.assertIsNone(frame["sample"])
        self.receive["/MOTION_INFO"]({"data": {"vel_x": 0}})
        self.assertEqual("received", self.observe("motion_info")["data_status"])

    def test_estop_reconnect_and_partial_reports(self):
        self.receive["/HES_STATUS"]({"value": 0})
        self.nodes._publish_monitor_frames()
        frames = self.queues["monitor/hard_estop"]
        self.assertEqual(frames.get_nowait(), frames.get_nowait())
        self.clock.return_value += 50
        self.assertEqual("last_known", self.observe("hard_estop")["data_status"])
        self.report(HES=1, Charge=0)
        self.assertEqual({"value": 1}, self.observe("hard_estop")["sample"])
        self.writers.return_value = []
        self.nodes._publish_monitor_frames()
        self.assertEqual({"value": 1}, self.nodes.snapshot()["hard_estop"])
        self.clock.return_value += 1
        self.writers.return_value = self.connected
        self.nodes._publish_monitor_frames()
        self.report(Charge=1)
        self.report()
        self.assertEqual({"value": 1}, self.observe("hard_estop")["sample"])
        self.clock.return_value += 2.5
        self.assertEqual("waiting_for_sample", self.observe("hard_estop")["data_status"])
        self.assertEqual(1, self.observe("charge_status")["sample"]["state"])
        self.receive["/HES_STATUS"]({"value": 0})
        self.assertEqual("/HES_STATUS", self.observe("hard_estop")["source"])

    def test_charge_fault_and_recovery_before_timer(self):
        for code in (35, 35, 0):
            self.receive["/CHARGE_STATUS"]({"state": 2, "error_code": code})
        frames = self.queues["monitor/charge_status"]
        self.assertEqual([35, 0], [frames.get_nowait()["sample"]["error_code"] for _ in range(2)])
        self.assertTrue(frames.empty())
        self.assertEqual({"state": 2, "error_code": 0}, self.queues["charge_status"].get_nowait())

    def test_partial_gps_after_heartbeat_reply_and_dds_recovery(self):
        gps = {"FixQuality": 0, "Latitude": 0.0, "Longitude": 0.0, "Altitude": float("inf")}
        frames = protocol.encode_frame(1, 100, 100)
        for items in ({"GPS": gps}, {"GPS": {}}, {"ErrorCode": 57347}):
            frames += protocol.encode_frame(2, 1002, 5, items)
        self.nodes.native._tcp = Mock(recv=Mock(side_effect=[frames]))
        self.nodes.native.request(100, 100)
        self.nodes._publish_monitor_frames()
        self.assertTrue(self.queues["gps"].empty())
        frame = self.queues["monitor/gps"].get_nowait()
        self.assertEqual(("no_fix", "basic_server:1002:5"), (frame["fix_status"], frame["source"]))
        self.assertIsNone(frame["sample"]["data"]["latitude"])
        self.assertEqual(0.0, self.observe("gps")["sample"]["data"]["latitude"])
        self.receive["/GPS"]({"data": {"fixquality": 2, "speed": 0.0, "altitude": float("-inf")}})
        sample = m20.M20StatePlugin(self.nodes).dispatch("gps", {"_tool_name": "gps"})["sample"]
        self.assertEqual({"data": {"fixquality": 2, "speed": 0.0, "altitude": None}}, sample)
        self.assertEqual(sample, self.queues["gps"].get_nowait())
        self.clock.return_value += 6
        self.assertEqual("stale", self.observe("gps")["data_status"])

    def test_invalid_fix_replaces_old_coordinates_without_merging(self):
        def gps(**fields):
            self.nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 5, "Items": {"GPS": fields}}})
            self.nodes._publish_monitor_frames()
            return self.queues["monitor/gps"].get_nowait()

        self.assertEqual("reported", gps(FixQuality=2, Latitude=31.1, Longitude=120.0)["fix_status"])
        self.clock.return_value += 1
        self.assertEqual(1, gps()["sample_age_sec"])
        self.assertEqual("unknown", gps(Latitude=31.2)["fix_status"])
        for quality in (None, True, "2", -1):
            frame = gps(FixQuality=quality, Latitude=31.1)
            self.assertEqual("unknown", frame["fix_status"])
            self.assertIsNone(frame["sample"]["data"]["latitude"])
            self.assertIsNone(frame["sample"]["data"]["longitude"])
            self.assertNotIn("longitude", self.observe("gps")["sample"]["data"])
        self.assertEqual("no_fix", gps(FixQuality=0)["fix_status"])

    def test_event_summary_extracts_action_without_copying_command(self):
        for event, field in (("motion_started", "current"), ("motion_stopped", "previous")):
            self.nodes.publish_motion_event(event, **{field: {"action": "velocity", "transport": "ros2"}})
            summary = self.observe("motion_info")["last_event"]
            self.assertEqual("velocity", summary["action"])
            self.assertNotIn(field, summary)

    def test_motion_first_graph_failure_and_reconnect_reset_event_baseline(self):
        def motion(value):
            self.receive["/MOTION_INFO"]({"data": {"motion_state": {"state": value}, "gait_state": {"gait": value}}})

        self.writers.side_effect = RuntimeError("graph")
        motion(0)
        self.writers.side_effect = None
        motion(1)
        self.assertEqual("received", self.observe("motion_info")["data_status"])
        self.writers.return_value = [SimpleNamespace(endpoint_gid=[2], qos_profile=SimpleNamespace(durability=0))]
        self.nodes._publish_monitor_frames()
        motion(3)
        self.assertTrue(self.queues["motion_events"].empty())
        motion(4)
        self.assertEqual(2, self.queues["motion_events"].qsize())

    def test_motion_feedback_and_simultaneous_events_use_fifo(self):
        events = self.queues["motion_events"]
        motion = self.receive["/MOTION_INFO"]
        motion({"data": {"motion_state": {"state": 1}, "gait_state": {"gait": 2}, "source": "vendor", "vel_x": float("nan")}})
        self.nodes._publish_monitor_frames()
        monitor = self.queues["monitor/motion_events"]
        self.assertIsNone(monitor.get_nowait()["last_event"])
        feedback = m20.M20MotionEventsPlugin(self.nodes).dispatch("read", {})["feedback"]
        self.assertEqual("/MOTION_INFO", feedback["source"])
        self.assertEqual("vendor", feedback["sample"]["data"]["source"])
        self.assertIsNone(feedback["sample"]["data"]["vel_x"])
        motion({"data": {"motion_state": {"state": 0}, "gait_state": {"gait": 0}}})
        self.clock.return_value += 2
        self.nodes._publish_monitor_frames()
        self.assertEqual(2, monitor.get_nowait()["last_event"]["seq"])
        for seq, name in enumerate(("motion_state_changed", "gait_changed"), 1):
            event = events.get_nowait()
            self.assertEqual((seq, name, 0), (event["seq"], event["event"], event["current"]))
            self.assertEqual({"event", "seq", "timestamp", "previous", "current", "confirmed"}, set(event))
        self.assertTrue(events.empty())


@unittest.skipUnless(os.getenv("ROS_LOCALHOST_ONLY") == "1", "requires local ROS 2 loopback")
class M20DDSQueueTests(unittest.TestCase):
    def test_retained_history_and_queued_samples_do_not_become_live(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Int32, String

        context = Context()
        rclpy.init(context=context)
        self.addCleanup(context.shutdown)
        nodes = object.__new__(m20.M20Nodes)
        robot = nodes.robot = rclpy.create_node("test_m20_queue", context=context)
        self.addCleanup(robot.destroy_node)
        nodes._history_node = nodes._retained_estop = None
        self.addCleanup(nodes._close_history)
        executor = MultiThreadedExecutor(num_threads=2, context=context)
        executor.add_node(robot)
        self.addCleanup(executor.shutdown)
        key, topic = "hard_estop", f"/m20_test_{os.getpid()}/hes"
        nodes.streams = {key: {"robot_topic": topic}}
        nodes.lock, nodes._closed = threading.Lock(), False
        nodes._received_at, nodes.values, nodes._sample_writers = {}, {}, {}
        nodes._monitor_errors, nodes._last_status, nodes._monitor_publishers = {}, {}, {key: Mock()}
        nodes.native = protocol.BasicServerClient({})
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        writer = robot.create_publisher(Int32, topic, qos)
        for value in (1, 0, 1, 0):
            writer.publish(Int32(data=value))
        raw = Mock()
        callback = nodes._callback(key, raw, as_json=True, string_type=String)
        nodes._readers = {key: m20._StreamReader(nodes, key, Int32, callback, QoSProfile(depth=10))}
        nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"BasicStatus": {"HES": 1}}}})

        def spin(seconds, until=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=.02)
                if until and until():
                    return

        timer = robot.create_timer(.05, nodes._publish_monitor_frames)
        # Drain an already scheduled timer callback before Humble destroys its handle.
        self.addCleanup(spin, .05)
        self.addCleanup(timer.cancel)
        # Discovery and retained delivery are asynchronous. Keep the native report fresh.
        spin(2, until=lambda: nodes._retained_estop is not None)
        self.assertIsNotNone(nodes._retained_estop)
        self.assertEqual("basic_server:1002:6", nodes.stream_observation(key)["source"])
        nodes.native.close()
        frame = nodes.stream_observation(key)
        self.assertEqual(("last_known", None, {"data": 0}), (frame["data_status"], frame["sample_age_sec"], frame["sample"]))
        raw.publish.assert_not_called()
        writer.publish(Int32(data=1))
        time.sleep(.05)  # Let DDS queue the sample without spinning the executor.
        robot.destroy_publisher(writer)
        replacement = robot.create_publisher(Int32, topic, qos)
        self.assertEqual("waiting_for_sample", nodes.stream_observation(key)["data_status"])
        spin(.4)
        self.assertEqual("waiting_for_sample", nodes.stream_observation(key)["data_status"])
        raw.publish.assert_not_called()
        for value in (1, 0, 1, 0):
            replacement.publish(Int32(data=value))
        spin(.3)
        self.assertEqual([1, 0, 1, 0], [json.loads(c.args[0].data)["data"] for c in raw.publish.call_args_list])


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
            [{"topic": "/host/lynx_m20/monitor/motion_events", "format": "data/json"}],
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
        nodes.motion_monitor_topic = "/host/lynx_m20/monitor/motion_events"
        plugins = [m20.M20StatePlugin(nodes), m20.M20MotionPlugin(nodes),
                   m20.M20MotionEventsPlugin(nodes), m20.M20ChargePlugin(nodes),
                   m20.M20DevicePlugin(nodes), m20.M20ProNavigationPlugin(nodes)]
        bundle = DriverBundle(plugins)
        for definition in bundle.get_all_tools():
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

    def test_motion_json_keeps_payload_and_normalizes_nonfinite_values(self):
        pub = Mock()
        self.nodes._feedback_baseline = {}
        self.nodes._sample_writers = {}
        self.nodes._update_monitor = Mock()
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
        robot.get_publishers_info_by_topic.return_value = []
        core.create_publisher.side_effect = lambda cls, topic, depth, *, latest_only=None: outputs.setdefault(topic, Mock())
        modules = {name: Mock() for name in ("drdds.msg", "nav_msgs.msg", "sensor_msgs.msg", "rclpy.qos")}
        modules["rclpy.qos_event"] = Mock(SubscriptionEventCallbacks=SimpleNamespace)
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
        with patch.dict(sys.modules, modules), patch.object(time, "monotonic", return_value=time.monotonic()):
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
            with (patch.dict(sys.modules, modules), patch("common.logsafe.install") as install,
                  patch.dict(os.environ, {"FASTDDS_DEFAULT_PROFILES_FILE": robot})):
                worker["target"](*worker["args"])
                install.assert_called_once_with(check_fd=False)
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

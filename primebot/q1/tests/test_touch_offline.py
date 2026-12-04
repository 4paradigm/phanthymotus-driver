"""Test head contact cycles and the Q1 MCP bundle without ROS or hardware."""
import json
import os
import sys
import time
import unittest
from contextlib import contextmanager
from pathlib import Path
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock, patch


DRIVER = Path(__file__).resolve().parents[1]
CONTACT = "/test_q1/head_contact"
SDK_TOUCH = "/aima/hal/touch/state"
BMS = "/aima/hal/bms/state"


def make_node(*args, **kwargs):
    node = Mock()
    node.create_publisher.side_effect = lambda message_type, topic, qos: Mock(name=topic)
    return node


@contextmanager
def isolated_driver_imports(stubs, reload_names=()):
    # Restore only the modules this fixture replaces. A full sys.modules
    # rollback unloads multiprocessing.resource_tracker while live SemLocks
    # still depend on the tracker that registered them.
    missing = object()
    previous = {name: sys.modules.get(name, missing) for name in (*stubs, *reload_names)}
    try:
        for name in reload_names:
            sys.modules.pop(name, None)
        sys.modules.update(stubs)
        yield
    finally:
        for name, module in previous.items():
            if module is missing:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module


class TouchTest(unittest.TestCase):
    def build(self, topic=CONTACT, clock=None):
        config = {"ros": {"robot_domain_id": 89}}
        if topic is not None:
            config["ros"]["head_contact_topic"] = topic
        bool_type = type("Bool", (), {})
        touch_type = type("TouchState", (), {})
        modules = {
            "rclpy.node": SimpleNamespace(Node=make_node),
            "std_msgs.msg": SimpleNamespace(String=SimpleNamespace, Bool=bool_type),
        }
        driver_modules = ("main", "battery", "touch", "robot")
        with patch.object(sys, "path", [str(DRIVER), str(DRIVER.parents[1]), *sys.path]), \
                isolated_driver_imports(modules, driver_modules):
            from main import build_plugins
            from robot import read_robot
            from common.vendor_runtime import DriverBundle
            if clock is not None:
                # Exercise multiple edges at one timestamp while leaving the
                # battery reader's independent retry clock alone.
                driver_time = SimpleNamespace(monotonic=clock)
                for name in ("robot", "touch"):
                    override = patch.object(sys.modules[name], "time", driver_time)
                    override.start()
                    self.addCleanup(override.stop)
            plugins = build_plugins(config, "test_q1", Mock())
            self.bundle = DriverBundle(plugins)
        cards = {card.PREFIX: card for card in plugins}
        self.battery, self.touch = cards["battery"], cards["touch"]
        self.battery.reader = Mock()
        self.battery.reader.is_alive.return_value = True
        self.addCleanup(self.bundle.stop_all)
        self.touch.start()

        # Run the actual vendor subscription setup with an in-memory handoff.
        # The DDS test covers multiprocessing; deterministic ticks let us assert
        # what was published after each transition, even when that number is zero.
        self.handoff = deque()
        self.battery.receiver = Mock(poll=lambda: bool(self.handoff), recv=self.handoff.popleft)
        self.subscriptions = {}
        self.writer = SimpleNamespace(topic_type="std_msgs/msg/Bool", endpoint_gid=bytes([1]) * 16)
        self.vendor = Mock()
        self.vendor.get_publishers_info_by_topic.return_value = [self.writer]

        def subscribe(message_type, name, callback, qos):
            if name == CONTACT:
                self.assertIs(message_type, bool_type)
            elif name == SDK_TOUCH:
                self.assertIs(message_type, touch_type)
            self.subscriptions[name] = callback

        self.vendor.create_subscription.side_effect = subscribe
        ros = Mock()
        ros.ok.return_value = False
        ros.create_node.return_value = self.vendor
        modules.update({
            "rclpy": ros, "rclpy.qos": Mock(), "rclpy.executors": Mock(),
            "aimdk_msgs.msg": SimpleNamespace(Bms=object(), McCommonState=object(), TouchState=touch_type),
            "ament_index_python.packages": SimpleNamespace(get_package_share_directory=lambda _: "."),
        })
        with patch.object(sys, "path", [str(DRIVER.parents[1]), *sys.path]), \
                isolated_driver_imports(modules), patch.dict(os.environ), patch("common.logsafe.install"):
            read_robot(89, Mock(send=self.handoff.append), self.battery.stopping, True, topic)

    def tick(self):
        self.battery.tick()

    def level(self, *levels):
        for contact in levels:
            self.subscriptions[CONTACT](SimpleNamespace(data=contact))
        self.tick()

    def raw_touch(self, sequence):
        stamp = SimpleNamespace(sec=123, nanosec=789 + sequence)
        header = SimpleNamespace(sequence=sequence, stamp=stamp)
        self.subscriptions[SDK_TOUCH](SimpleNamespace(sensor_id=1, event_type=1, header=header))

    def raw_frames(self):
        return [json.loads(call.args[0].data)["touch_raw"]
                for call in self.touch.raw_publisher.publish.call_args_list]

    def info(self):
        return self.bundle.dispatch("touch", {"action": "info"})

    def assert_count(self, expected):
        self.assertEqual(self.info()["data"]["published_count"], expected)
        self.assertEqual(self.touch.publisher.publish.call_count, expected)

    def test_only_completed_contact_cycles_increment(self):
        self.build()
        tools = {item["name"]: item for item in self.bundle.get_all_tools()}
        self.assertEqual(set(tools), {"battery", "touch"})
        self.assertEqual(tools["touch"]["type"], "sensor")
        ports = [{"topic": "/test_q1/touch", "format": "data/json"},
                 {"topic": "/test_q1/touch/raw", "format": "data/json"}]
        self.assertEqual(self.info()["topic_out"], ports)
        self.assertEqual(tools["touch"]["topic_out"], ports)
        self.bundle.dispatch("battery", {"action": "stop"})

        self.level(True, True, False, False)  # Already held at startup.
        self.assert_count(0)
        self.level(True, True, True)
        self.raw_touch(101)
        self.raw_touch(102)
        self.tick()
        self.assertEqual([entry["sequence"] for entry in self.raw_frames()], [101, 102])
        self.assert_count(0)
        self.tick()                          # Silence leaves the open cycle unchanged.
        self.assert_count(0)
        self.level(False, False)
        self.assert_count(1)
        self.level(True, False)
        self.assert_count(2)
        events = [json.loads(call.args[0].data)["touch"]
                  for call in self.touch.publisher.publish.call_args_list]
        self.assertEqual([event["count"] for event in events], [1, 2])
        for event in events:
            self.assertEqual((event["location"], event["gesture"], event["contact"]),
                             ("head", "touch_cycle", False))
        self.assertEqual(self.info()["data"]["last_event"], events[-1])
        self.assertEqual(len(self.raw_frames()), 2)

    def test_pause_drops_open_and_buffered_cycles(self):
        clock = Mock(return_value=10)
        self.build(clock=clock)
        self.level(False)
        clock.return_value = 11
        self.subscriptions[CONTACT](SimpleNamespace(data=True))
        self.subscriptions[CONTACT](SimpleNamespace(data=False))  # Completed, still queued.
        self.bundle.dispatch("touch", {"action": "stop"})
        clock.return_value = 12
        self.subscriptions[CONTACT](SimpleNamespace(data=True))  # Begins while paused.
        clock.return_value = 13
        self.bundle.dispatch("touch", {"action": "start"})
        self.level(False)
        self.assert_count(0)
        self.level(True, False, True, False)  # Two cycles at the same clock instant.
        self.assert_count(2)

    def test_sdk_clicks_are_visible_without_release_input(self):
        self.build(None)
        self.assertEqual(set(self.subscriptions), {BMS, SDK_TOUCH})
        stopped = self.bundle.dispatch("touch", {"action": "stop"})
        self.assertEqual((stopped["state"], stopped["data"]["raw"]["state"]), ("idle", "idle"))
        started = self.bundle.dispatch("touch", {"action": "start"})
        self.assertEqual((started["state"], started["data"]["raw"]["state"]), ("running", "waiting"))
        for result in (stopped, started):
            cycle = result["data"]["cycle"]
            self.assertEqual(cycle["state"], "unavailable")
            self.assertIn("松手", cycle["reason"])
            self.assertEqual(cycle["reason"], result["data"]["reason"])
        self.raw_touch(15)
        self.raw_touch(16)
        self.tick()
        self.assertEqual(self.info()["state"], "running")
        self.assertEqual(self.info()["data"]["cycle"], started["data"]["cycle"])
        self.assert_count(0)
        self.assertIsNone(self.info()["data"]["last_event"])
        events = self.raw_frames()
        self.assertEqual([entry["sequence"] for entry in events], [15, 16])
        for seq, event in zip((15, 16), events):
            self.assertEqual((event["sensor_id"], event["event_type"], event["stamp_sec"], event["stamp_nanosec"]),
                             (1, 1, 123, 789 + seq))
            self.assertEqual((event["location"], event["gesture"]), ("head", "single_click"))
        raw = self.info()["data"]["raw"]
        self.assertEqual((raw["state"], raw["published_count"], raw["last_event"]), ("running", 2, events[-1]))
        self.handoff.append((0, {"percentage": 61}))
        self.tick()
        self.assertEqual(self.battery.dispatch("info", {})["data"]["battery"]["percentage"], 61)

    def test_raw_stream_drops_paused_and_buffered_clicks(self):
        clock = Mock(return_value=10)
        self.build(None, clock=clock)
        self.raw_touch(1)
        clock.return_value = 11
        self.bundle.dispatch("touch", {"action": "stop"})
        self.raw_touch(2)
        self.tick()
        self.assertEqual(self.raw_frames(), [])
        self.raw_touch(3)  # Still queued when the card resumes.
        clock.return_value = 12
        self.bundle.dispatch("touch", {"action": "start"})
        self.raw_touch(4)
        self.tick()
        self.assertEqual([entry["sequence"] for entry in self.raw_frames()], [4])
        self.assert_count(0)

    def test_writer_change_and_ambiguous_writers_require_new_baseline(self):
        self.build()
        self.level(False, True)
        other = SimpleNamespace(topic_type=self.writer.topic_type, endpoint_gid=bytes([2]) * 16)
        self.vendor.get_publishers_info_by_topic.return_value = [other]
        self.level(False)  # Writer 2 releases while writer 1 last reported pressed.
        self.assert_count(0)
        self.level(True)
        self.vendor.get_publishers_info_by_topic.return_value = [self.writer, other]
        self.level(False, True, False)
        self.vendor.get_publishers_info_by_topic.return_value = [other]
        self.level(True, False)  # Writer 2 must establish a new released baseline.
        self.assert_count(0)
        self.level(True, False)
        self.assert_count(1)

    def test_invalid_source_never_completes_a_cycle(self):
        self.build()
        for publishers in ([], [SimpleNamespace(topic_type="std_msgs/msg/Bool", endpoint_gid=bytes(16))],
                           [SimpleNamespace(topic_type="aimdk_msgs/msg/TouchState", endpoint_gid=b"1")]):
            with self.subTest(publishers=publishers):
                self.vendor.get_publishers_info_by_topic.return_value = publishers
                self.level(False, True, False)
                self.assert_count(0)

    def test_burst_is_delivered_exactly_once(self):
        self.build()
        callback = self.subscriptions[CONTACT]
        callback(SimpleNamespace(data=False))
        for _ in range(96):
            callback(SimpleNamespace(data=True))
            callback(SimpleNamespace(data=False))
        self.tick()
        self.assert_count(96)
        counts = [json.loads(call.args[0].data)["touch"]["count"]
                  for call in self.touch.publisher.publish.call_args_list]
        self.assertEqual(counts, list(range(1, 97)))

    def test_reader_exit(self):
        self.build()
        self.tick()
        self.battery.receiver.poll = Mock(return_value=True)
        self.battery.receiver.recv = Mock(side_effect=EOFError)
        self.tick()
        info = self.info()
        self.assertEqual(info["state"], "running")
        self.assertEqual(info["data"]["cycle"]["state"], "error")
        self.assertEqual(info["data"]["cycle"]["reason"], info["data"]["reason"])
        self.assertEqual(info["data"]["raw"]["state"], "error")
        self.battery.receiver.poll = lambda: bool(self.handoff)
        self.battery.receiver.recv = self.handoff.popleft
        self.handoff.append(("ready", None, None))
        self.raw_touch(1)
        self.tick()
        self.assertEqual(self.info()["state"], "running")
        self.assertEqual(self.info()["data"]["cycle"], {"state": "running"})
        self.assertEqual(len(self.raw_frames()), 1)


if __name__ == "__main__":
    unittest.main()

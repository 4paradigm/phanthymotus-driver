"""Offline deadline and required PNC subscription checks for the A3 ROS bridge."""
from collections import deque
from contextlib import contextmanager
from itertools import count
import io
import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3 import teleop_bridge as bridge
from agibot.A3.teleop_kinematics import JOINT_NAMES


def joint_message():
    return SimpleNamespace(header=SimpleNamespace())


@patch.dict("os.environ", A3_TELEOP_MDU_HOST="192.168.5.12")
class LiveBridgeTest(unittest.TestCase):
    def test_latest_state_precedes_all_input_edges(self):
        b = object.__new__(bridge.PreviewBridge)
        b.lock, b.events = threading.Lock(), deque(maxlen=128)
        b.children, b.latest, b.sequence, b.fault = [], {}, 0, None
        kinds = ("feedback", "input", "estop", "authority", "input", "mode", "feedback", "estop")
        data = "".join(json.dumps({"kind": k, "id": i}) + "\n" for i, k in enumerate(kinds))
        stream = io.StringIO(data)
        b.closed = SimpleNamespace(is_set=lambda: stream.tell() == len(data))
        b._read(None, "robot_live", stream)
        events = b.drain()
        self.assertEqual([e["id"] for e in events], [5, 3, 7, 6, 1, 4])
        self.assertEqual(events[3]["sequence"], 2)
        self.assertEqual(b.drain(), [])

    def test_parent_forwards_original_deadline_and_rejects_expired_or_missing(self):
        b = object.__new__(bridge.PreviewBridge)
        child = SimpleNamespace(stdin=io.StringIO(), poll=lambda: None)
        b.live, b.children, b.closed, b.fault = True, [child, child], threading.Event(), None
        b.arm_write_lock = threading.Lock()
        with patch.object(bridge.time, "monotonic_ns", return_value=100):
            b.send_arm_reference([], [], [], [], deadline_ns=101)
            for deadline in (None, 99, 100, 101., True):
                with self.assertRaisesRegex(ValueError, "arm_command_expired"):
                    b.send_arm_reference([], [], [], [], deadline_ns=deadline)
        self.assertEqual(json.loads(child.stdin.getvalue())["deadline_ns"], 101)

    def mock_ros(self):
        self.node, ros = Mock(), Mock()
        ros.ok.return_value = False
        modules = {"rclpy": ros, "rclpy.node": SimpleNamespace(Node=lambda name: self.node),
                   "rclpy.qos": SimpleNamespace(QoSProfile=dict, ReliabilityPolicy=Mock()),
                   "std_msgs.msg": SimpleNamespace(String=str),
                   "sensor_msgs.msg": SimpleNamespace(JointState=joint_message),
                   "ros2_plugin_proto.msg": SimpleNamespace(RosMsgWrapper=object)}
        self.events = []
        self.protocol = SimpleNamespace(sendall=lambda data: self.events.append(json.loads(data)))
        return patch.dict(sys.modules, modules)

    def test_mode_and_authority_poll_the_same_configured_mdu_without_redirects(self):
        def thread(target, **kwargs):
            return SimpleNamespace(start=target if target.__name__ == "mode_poll" else lambda: None)

        for status in (200, 302):
            stop = Mock()
            stop.is_set.side_effect = [False, True]
            threads = SimpleNamespace(Event=lambda: stop, Thread=thread, Lock=threading.Lock,
                                      Condition=threading.Condition)
            with self.subTest(status=status), self.mock_ros(), patch("common.logsafe.install"), \
                    patch.object(bridge, "subscribe_pnc_raw_monitor"), patch.object(bridge, "threading", threads), \
                    patch.object(bridge.http.client, "HTTPConnection") as connect, \
                    patch.object(bridge, "verify_motion_player_stopped") as probe:
                conn = connect.return_value
                response = conn.getresponse.return_value.__enter__.return_value
                response.status = status
                response.read.return_value = b'{"action":"MOTION"}'
                bridge.serve("robot_live", self.protocol)
                connect.assert_called_once_with("192.168.5.12", 56322, timeout=1.)
                self.assertEqual(conn.request.call_args.args,
                                 ("POST", "/rpc/aimdk.protocol.MotionControlActionService/GetAction"))
                probe.assert_called_once_with("192.168.5.12")
                mode = next(item for item in self.events if item["kind"] == "mode")
                self.assertEqual(mode["value"], {"action": "MOTION"} if status == 200 else {})
                conn.close.assert_called_once_with()

    def test_missing_pnc_blocks_live_before_arm_reader_but_not_preview(self):
        with self.mock_ros(), patch.dict("os.environ"), patch("common.logsafe.install"), \
                patch.object(bridge, "subscribe_pnc_raw_monitor", return_value=None) as monitor, \
                patch.object(bridge.threading, "Thread") as thread:
            bridge.serve("robot_live", self.protocol)
            bridge.serve("robot", self.protocol)
        self.assertEqual([e["kind"] for e in self.events], ["startup_error", "ready"])
        self.assertEqual(self.events[0]["reason"], "pnc_raw_monitor_unavailable")
        monitor.assert_called_once()
        self.node.create_publisher.assert_not_called()
        thread.assert_not_called()

    @contextmanager
    def arm_reader(self, sequence):
        # Stub both ROS and child threads. Only run arm_reader, synchronously.
        def thread(target, **kwargs):
            return SimpleNamespace(start=target if target.__name__ == "arm_reader" else lambda: None)
        stream = io.StringIO("".join(json.dumps(cmd) + "\n" for cmd in sequence))
        with self.mock_ros(), patch.dict("os.environ"), patch("common.logsafe.install"), \
                patch.object(bridge, "subscribe_pnc_raw_monitor"), patch("sys.stdin", stream), \
                patch.object(bridge.threading, "Thread", thread), \
                patch.object(bridge, "time", SimpleNamespace(monotonic=count().__next__,
                             monotonic_ns=Mock(return_value=100), sleep=bridge.time.sleep)):
            yield bridge.time.monotonic_ns

    def command(self, deadline=300):
        return {"kind": "arm_command", "names": JOINT_NAMES, "positions": [0.] * 14,
                "velocities": [0.] * 14, "efforts": [0.] * 14, "deadline_ns": deadline}

    def test_live_writer_rechecks_expiry_before_publish_and_still_acknowledges_stop(self):
        calls = []
        commands = [self.command(), self.command(200), self.command(), {"kind": "arm_stop", "seq": 1}]
        with self.arm_reader(commands) as clock:
            self.node.create_publisher.return_value.publish = lambda msg: calls.append("arm")
            # Between validation and publish, time advances to the second frame's deadline.
            def build_stamp():
                clock.return_value += 50
                return Mock()
            self.node.get_clock.return_value.now.side_effect = build_stamp
            bridge.serve("robot_live", self.protocol)
        self.assertEqual(calls, ["arm"])
        self.assertEqual(self.events[0]["reason"], "arm_command_write_failed: arm_command_expired")
        timing = self.events[0]["deadline_timing"]
        self.assertEqual(timing["stage"], "before_publish")
        self.assertEqual((timing["decoded_ns"], timing["checked_ns"]), (150, 200))
        self.assertEqual(self.events[1]["kind"], "arm_stop_ack")
        self.assertEqual(self.events[1]["write_error"], "arm_command_expired")

    def test_blocked_previous_publish_expires_queued_command_and_latches_until_cut(self):
        # The first publish occupies the reader through the second command's deadline.
        queued = dict(self.command(30_000_101), submitted_ns=11_000_100)
        commands = [self.command(), queued, self.command(80_000_000), {"kind": "arm_stop", "seq": 2}]
        with self.arm_reader(commands) as clock:
            publish = self.node.create_publisher.return_value.publish
            publish.side_effect = lambda msg: setattr(clock, "return_value", 35_000_100)
            with patch.object(bridge.ArmSettle, "cut_and_wait", return_value=(True, 0.)):
                bridge.serve("robot_live", self.protocol)
        publish.assert_called_once()
        fault, ack = self.events[:2]
        self.assertEqual(fault["reason"], "arm_command_write_failed: arm_command_expired")
        self.assertEqual(fault["deadline_timing"], {
            "stage": "after_decode", "submitted_ns": 11_000_100, "deadline_ns": 30_000_101,
            "read_ns": 35_000_100, "decoded_ns": None, "checked_ns": 35_000_100,
            "previous_publish_ns": 100, "previous_return_ns": 35_000_100})
        self.assertTrue(ack["confirmed"])
        self.assertEqual(ack["write_error"], "arm_command_expired")

    def test_live_cut_destroys_writer_before_ack_and_reopens_only_on_new_claim(self):
        order = []
        with self.arm_reader([self.command(), {"kind": "arm_stop", "seq": 1}, self.command()]):
            self.protocol.sendall = lambda data: order.append(json.loads(data)["kind"])
            self.node.create_publisher.return_value.publish = lambda msg: order.append("arm")
            self.node.destroy_publisher.side_effect = lambda pub: order.append("cut")
            bridge.serve("robot_live", self.protocol)
        self.assertEqual(order[:4], ["arm", "cut", "arm_stop_ack", "fault"])
        self.assertEqual(order.count("arm"), 1)

    def test_failed_cut_acknowledges_only_its_own_stop_and_blocks_further_writes(self):
        with self.arm_reader([]):
            self.node.destroy_publisher.side_effect = [False, True]
            commands = ('{"kind":"arm_stop","seq":7}\n{bad json\n'
                        '{"kind":"arm_begin"}\n' + json.dumps(self.command()) + "\n")
            with patch("sys.stdin", io.StringIO(commands)):
                bridge.serve("robot_live", self.protocol)
        self.node.create_publisher.return_value.publish.assert_not_called()
        self.assertEqual([e["kind"] for e in self.events], ["arm_stop_ack", "fault", "fault", "ready"])
        ack = self.events[0]
        self.assertEqual(ack["seq"], 7)
        self.assertIs(ack["confirmed"], False)
        self.assertEqual(ack["reason"], "arm_stop_failed: arm_publisher_cut_failed")

    def test_settle_exception_preserves_the_first_write_error(self):
        with self.arm_reader([self.command(100), {"kind": "arm_stop", "seq": 8}]), \
                patch.object(bridge.ArmSettle, "cut_and_wait", side_effect=RuntimeError("observe_failed")):
            bridge.serve("robot_live", self.protocol)
        ack, = (e for e in self.events if e["kind"] == "arm_stop_ack")
        self.assertEqual(ack["seq"], 8)
        self.assertIs(ack["confirmed"], False)
        self.assertEqual(ack["write_error"], "arm_command_expired")
        self.assertEqual(ack["reason"], "arm_stop_failed: observe_failed")


if __name__ == "__main__":
    unittest.main()

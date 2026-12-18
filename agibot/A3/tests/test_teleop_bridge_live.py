"""Offline deadline and required PNC subscription checks for the A3 ROS bridge."""
from collections import deque
from contextlib import contextmanager
import io
from itertools import count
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


def mode_event(stamp, status="RUNNING"):
    return {"kind": "mode", "received_ns": stamp,
            "value": {"header": {"code": 0}, "info": {
                "current_action": "MotionControlAction_MOTION",
                "status": "MotionControlActionStatus_" + status}}}


class LiveBridgeTest(unittest.TestCase):
    def test_feedback_keeps_last_completed_wait_until_an_unsaturated_frame(self):
        rate = bridge._ReferenceRate()
        sampled = []
        stamps = [0, 1_000_000, 10_500_000, 10_600_000, 21_000_000, 22_000_000]
        with patch.object(bridge.time, "monotonic_ns", side_effect=stamps), \
                patch.object(bridge.time, "sleep", side_effect=lambda _: sampled.append(rate.wait_ns)):
            for q in (0., .005, .010):
                rate.check([q], 30_000_000)
            self.assertEqual(sampled, [0, 9_500_000])
            self.assertEqual(rate.wait_ns, 10_400_000)
            rate.check([.010], 30_000_000)
            self.assertEqual(rate.wait_ns, 0)

    def test_early_wake_does_not_admit_a_fast_frame(self):
        rate = bridge._ReferenceRate()
        with patch.object(bridge.time, "monotonic_ns", side_effect=[0, 100, 9_999_999]), \
                patch.object(bridge.time, "sleep"):
            rate.check([0.], 20_000_000)
            with self.assertRaises(bridge._RateLimit) as error:
                rate.check([.005], 20_000_000)
        self.assertEqual(error.exception.stage, "early_wake")
        self.assertEqual(error.exception.earliest_ns, 10_000_000)
        self.assertEqual(rate.previous, (0, [0.]))

    def test_mdu_mode_and_probe_use_one_target_and_original_probe_time(self):
        host = "192.0.2.23"
        with patch.object(bridge, "HTTPConnection") as connection:
            client = connection.return_value
            client.getresponse.return_value = io.BytesIO(b'{"info": {}}')
            client.getresponse.return_value.status = 200
            self.assertEqual(bridge._get_action(host), {"info": {}})
            connection.assert_called_once_with(host, 56322, timeout=.4)
            client.close.assert_called_once()
        stop = Mock()
        stop.is_set.side_effect = [False, False, True]
        events = []
        with patch.object(bridge.time, "monotonic_ns", side_effect=[10, 200_000_010]), \
                patch.object(bridge, "require_closed_listener", side_effect=[True, ValueError("busy")]) as probe:
            bridge._poll_authority(host, stop, events.append)
        self.assertEqual([c.args for c in probe.call_args_list], [(host,), (host,)])
        self.assertEqual([c.args for c in stop.wait.call_args_list], [(.2,), (.2,)])
        self.assertEqual([(e["received_ns"], e["motion_player_stopped"]) for e in events],
                         [(10, True), (200_000_010, False)])

    def test_mode_polls_use_request_start_and_reject_late_and_failed_responses(self):
        stop, events = Mock(), []
        stop.is_set.side_effect = [False] * 4 + [True]
        times = [10, 50_000_010, 50_000_010,
                 500_000_010, 900_000_010, 900_000_010,
                 1_000_000_010, 1_600_000_010,
                 1_600_000_010, 1_610_000_010, 1_610_000_010]
        ok = mode_event(0)["value"]
        with patch.object(bridge.time, "monotonic_ns", side_effect=times), \
                patch.object(bridge, "_get_action", side_effect=[ok, ok, OSError("offline"), ok]):
            bridge._poll_mode("192.0.2.23", stop, events.append)
        self.assertEqual([call.args[0] for call in stop.wait.call_args_list], [.45, .1, 0., .49])
        self.assertEqual(events[0], mode_event(10))
        self.assertEqual(events[1], dict(mode_event(500_000_010), value={}, error="motion_mode_timeout"))
        self.assertEqual(events[2], dict(mode_event(1_000_000_010), value={}, error="offline"))
        self.assertEqual(events[3], mode_event(1_600_000_010))

    def test_listener_restart_revokes_handoff_even_if_the_port_closes_again(self):
        events = []
        stop = Mock()
        stop.is_set.side_effect = [False, False, False, True]
        with patch("agibot.A3.teleop_motion_player._probe", side_effect=["closed", "active", "closed"]) as probe:
            bridge._poll_authority("192.0.2.23", stop, events.append)
        self.assertTrue(events[0]["motion_player_stopped"])
        self.assertEqual(events[1], {"kind": "fault", "reason": "motion_player_handoff_revoked"})
        self.assertEqual(probe.call_count, 2)

    def test_queued_positions_cannot_exceed_teleop_rate_or_deadline(self):
        rate = bridge._ReferenceRate()
        with patch.object(bridge.time, "monotonic_ns", side_effect=[0, 8_000_000, 10_000_000, 11_000_000]), \
                patch.object(bridge.time, "sleep") as sleep:
            rate.check([0.], 30_000_000)
            rate.check([.02], 30_000_000, rate_limit_rad_s=2.)
            sleep.assert_called_once_with(.002)
            self.assertEqual(rate.peak, 2.)
            with self.assertRaisesRegex(ValueError, "arm_command_rate_limit"):
                rate.check([.04], 20_000_000, rate_limit_rad_s=2.)
        with patch.object(bridge.time, "monotonic_ns", side_effect=[12_000_000, 25_000_000]), \
                patch.object(bridge.time, "sleep"), self.assertRaisesRegex(ValueError, "arm_command_expired"):
            rate.check([.04], 25_000_000, rate_limit_rad_s=2.)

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

    def test_mode_loss_survives_a_new_good_reply_before_drain(self):
        b = object.__new__(bridge.PreviewBridge)
        b.lock, b.events = threading.Lock(), deque(maxlen=128)
        b.children, b.latest, b.fault = [], {}, None
        events = [mode_event(1), mode_event(2, "PREPARE"), mode_event(3)]
        stream = io.StringIO("".join(json.dumps(e) + "\n" for e in events))
        b.closed = SimpleNamespace(is_set=lambda: stream.tell() == len(stream.getvalue()))
        b._read(None, "robot_live", stream)
        pending, = b.drain()
        self.assertEqual(pending["received_ns"], 2)

    def test_parent_forwards_original_deadline_and_rejects_expired_or_missing(self):
        b = object.__new__(bridge.PreviewBridge)
        child = SimpleNamespace(stdin=io.StringIO(), poll=lambda: None)
        b.live, b.children, b.closed, b.fault = True, [child, child], threading.Event(), None
        b.arm_write_lock = threading.Lock()
        with patch.object(bridge.time, "monotonic_ns", return_value=100):
            b.send_arm_reference([], [], [], [], deadline_ns=101, rate_limit_rad_s=.1)
            for deadline in (None, 99, 100, 101., True):
                with self.assertRaisesRegex(ValueError, "arm_command_expired"):
                    b.send_arm_reference([], [], [], [], deadline_ns=deadline, rate_limit_rad_s=.5)
        payload = json.loads(child.stdin.getvalue())
        self.assertEqual(payload["deadline_ns"], 101)
        self.assertEqual(payload["rate_limit_rad_s"], .1)
        b.begin_arm_output(replay=True)
        b.begin_arm_output()
        begins = [json.loads(line) for line in child.stdin.getvalue().splitlines()[1:]]
        self.assertEqual(begins, [{"kind": "arm_begin", "replay": True}, {"kind": "arm_begin", "replay": False}])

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

    def test_missing_pnc_blocks_live_before_arm_reader_but_not_preview(self):
        with self.mock_ros(), patch.dict("os.environ", {bridge.MDU_ENV: "192.0.2.23"}), patch("common.logsafe.install"), \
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
            if target is bridge._poll_mode:
                self.report_mode = kwargs["args"][2]
                def start():
                    with patch.object(self.protocol, "sendall"):
                        self.report_mode(mode_event(100))
                        self.report_estop = next(call.args[2] for call in self.node.create_subscription.call_args_list
                                                 if "/emergency/" in call.args[1])
                        self.clear_estop = {"data": {"wired_emergency_stop": False, "wireless_emergency_stop": False,
                                                    "software_emergency_stop": False, "reason": "Reason_UNDEFINED"}}
                        self.report_estop(self.clear_estop)
                return SimpleNamespace(start=start)
            if target is bridge._poll_authority:
                self.report_authority = kwargs["args"][2]
                def start():
                    with patch.object(self.protocol, "sendall"):
                        self.report_authority({"kind": "authority", "motion_player_stopped": True,
                                               "received_ns": bridge.time.monotonic_ns()})
                return SimpleNamespace(start=start)
            return SimpleNamespace(start=target if target.__name__ == "arm_reader" else lambda: None)
        stream = io.StringIO("".join(json.dumps(cmd) + "\n" for cmd in sequence))
        with self.mock_ros(), patch.dict("os.environ", {bridge.MDU_ENV: "192.0.2.23"}), patch("common.logsafe.install"), \
                patch.object(bridge, "subscribe_pnc_raw_monitor") as pnc, patch("sys.stdin", stream), \
                patch.object(bridge, "decode_emergency", side_effect=lambda msg: msg), \
                patch.object(bridge.threading, "Thread", thread), \
                patch.object(bridge, "time", SimpleNamespace(monotonic=count().__next__,
                             monotonic_ns=Mock(return_value=100), sleep=bridge.time.sleep)):
            self.pnc = pnc
            yield bridge.time.monotonic_ns

    def command(self, deadline=300):
        return {"kind": "arm_command", "names": JOINT_NAMES, "positions": [0.] * 14,
                "velocities": [0.] * 14, "efforts": [0.] * 14, "deadline_ns": deadline,
                "rate_limit_rad_s": .5}

    def test_compressed_ipc_preserves_per_frame_rate_at_publication(self):
        # A queued update arrives just 3.5 ms after the previous publish. Use
        # the incoming frame's phase, even when changing phase on this tick.
        for limit, delta in ((.1, .001), (.5, .005), (2., .02)):
            second = dict(self.command(30_000_100), positions=[delta] * 14, rate_limit_rad_s=limit)
            with self.subTest(limit=limit), self.arm_reader([
                    self.command(), second, {"kind": "arm_stop", "seq": 9}]) as clock:
                stamps = []
                def publish(msg):
                    stamps.append(clock.return_value)
                    clock.return_value += 3_500_000
                def wait(seconds):
                    clock.return_value += round(seconds * 1e9)
                self.node.create_publisher.return_value.publish = publish
                with patch.object(bridge.time, "sleep", side_effect=wait), \
                        patch.object(bridge.ArmSettle, "cut_and_wait", return_value=(True, 0.)):
                    bridge.serve("robot_live", self.protocol)
                self.assertEqual(stamps, [100, 10_000_100])
                ack, = (e for e in self.events if e["kind"] == "arm_stop_ack")
                self.assertEqual(ack["peak_reference_rad_s"], limit)
                self.assertIsNone(ack["write_error"])

    def test_missing_or_invalid_rate_latches_a_write_fault_before_first_publish(self):
        for value in (..., None, True, "2", 0, 1., 2.1, float("nan"), float("inf")):
            bad = self.command()
            if value is ...:
                del bad["rate_limit_rad_s"]
            else:
                bad["rate_limit_rad_s"] = value
            with self.subTest(rate=value), self.arm_reader([bad, self.command()]):
                bridge.serve("robot_live", self.protocol)
                self.node.create_publisher.return_value.publish.assert_not_called()
                self.assertEqual(self.events[0]["kind"], "fault")

    def test_normal_replay_rejects_frame_if_earliest_publish_is_at_deadline(self):
        second = dict(self.command(10_000_100), positions=[.005] * 14, submitted_ns=90)
        with self.arm_reader([self.command(), second]), patch.object(bridge.time, "sleep") as sleep:
            bridge.serve("robot_live", self.protocol)
            self.node.create_publisher.return_value.publish.assert_called_once()
            sleep.assert_not_called()
            self.assertIn("arm_command_rate_limit", self.events[0]["reason"])
            self.assertEqual(self.events[0]["deadline_timing"], {
                "stage": "deadline_conflict", "submitted_ns": 90, "deadline_ns": 10_000_100,
                "read_ns": 100, "decoded_ns": 100, "checked_ns": 100, "earliest_ns": 10_000_100,
                "previous_publish_ns": 100, "previous_return_ns": 100, "previous_wait_ns": 0,
                "rate_limit_rad_s": .5})

    def test_feedback_reports_only_rate_wait_for_current_lease(self):
        for restart in (False, True):
            commands = [self.command(), dict(self.command(30_000_100), positions=[.005] * 14)]
            if restart:
                commands.extend([{"kind": "arm_stop", "seq": 8}, {"kind": "arm_begin"}])
            with self.subTest(restart=restart), self.arm_reader(commands) as clock, \
                    patch.object(bridge.ArmSettle, "cut_and_wait", return_value=(True, 0.)), \
                    patch.object(bridge.JointSamples, "snapshot", return_value={"kind": "feedback"}):
                sys.modules["rclpy"].ok.side_effect = [True, False]
                with patch.object(bridge.time, "sleep", side_effect=lambda _: setattr(clock, "return_value", 10_000_100)):
                    bridge.serve("robot_live", self.protocol)
                feedback, = (e for e in self.events if e["kind"] == "feedback")
                self.assertEqual(feedback["rate_wait_ns"], 0 if restart else 10_000_000)

    def test_new_negative_probe_blocks_a_frame_already_queued_in_the_writer(self):
        with self.arm_reader([self.command(), self.command(), {"kind": "arm_stop", "seq": 12}]):
            publish = self.node.create_publisher.return_value.publish
            publish.side_effect = lambda msg: self.report_authority({
                "kind": "authority", "motion_player_stopped": False, "received_ns": 100})
            bridge.serve("robot_live", self.protocol)
        publish.assert_called_once()
        self.assertEqual(self.events[1]["reason"], "arm_command_write_failed: motion_player_status_unverifiable")
        self.assertEqual(self.events[2]["kind"], "arm_stop_ack")

    def test_mode_loss_blocks_queued_frame_and_allows_cut_before_coordinator_drain(self):
        for bad in (mode_event(101, "PREPARE"), dict(mode_event(101), value={}, error="offline")):
            with self.subTest(event=bad), self.arm_reader([self.command(), self.command(),
                                                           {"kind": "arm_stop", "seq": 13}]):
                publish = self.node.create_publisher.return_value.publish
                publish.side_effect = lambda msg: self.report_mode(bad)
                with patch.object(bridge.ArmSettle, "cut_and_wait", return_value=(True, 0.)):
                    bridge.serve("robot_live", self.protocol)
                publish.assert_called_once()
                self.assertEqual(self.events[1]["reason"], "arm_command_write_failed: motion_mode_unverified")
                self.assertEqual(self.events[2]["kind"], "arm_stop_ack")
                self.assertTrue(self.events[2]["confirmed"])

    def test_estop_during_rate_wait_vetoes_queued_frame_even_after_clear(self):
        second = dict(self.command(30_000_100), positions=[.005] * 14, submitted_ns=100)
        for state in ("active", "cleared", "missing", "invalid"):
            with self.subTest(state=state), self.arm_reader([self.command(), second]) as clock:
                def stop_during_wait(seconds):
                    clock.return_value += round(seconds * 1e9)
                    event = {"data": {"wired_emergency_stop": True}}
                    if state == "invalid":
                        bridge.decode_emergency.side_effect = ValueError("bad wrapper")
                    self.report_estop({} if state == "missing" else event)
                    if state == "cleared":
                        self.report_estop(self.clear_estop)
                with patch.object(bridge.time, "sleep", side_effect=stop_during_wait):
                    bridge.serve("robot_live", self.protocol)
                self.node.create_publisher.return_value.publish.assert_called_once()
                self.assertIn("arm_estop_unverified", self.events[-2]["reason"])

    def test_mode_expiry_during_position_rate_wait_is_checked_before_publish(self):
        second = dict(self.command(1_050_000_100), positions=[.02] * 14, rate_limit_rad_s=2.)
        with self.arm_reader([self.command(1_050_000_100), second]) as clock:
            def expire_mode(interval):
                self.assertAlmostEqual(interval, .01)
                clock.return_value = 1_000_000_100
            clock.return_value = 990_000_100
            publish = self.node.create_publisher.return_value.publish
            with patch.object(bridge.time, "sleep", side_effect=expire_mode):
                bridge.serve("robot_live", self.protocol)
        publish.assert_called_once()
        self.assertEqual(self.events[0]["reason"], "arm_command_write_failed: motion_mode_unverified")

    def test_both_external_command_streams_inhibit_queued_writes_before_parent_drain(self):
        for raw in (False, True):
            with self.subTest(raw=raw), self.arm_reader([self.command(), self.command(),
                                                          {"kind": "arm_stop", "seq": 6}]):
                def competing_write(msg):
                    if raw:
                        self.pnc.call_args.args[2]({"kind": "external_command"})
                    else:
                        callback = next(c.args[2] for c in self.node.create_subscription.call_args_list
                                        if c.args[1] == "/motion/control/arm_joint_command")
                        callback(joint_message())
                    self.report_authority({"kind": "authority", "motion_player_stopped": True, "received_ns": 101})
                publish = self.node.create_publisher.return_value.publish
                publish.side_effect = competing_write
                with patch.object(bridge.ArmSettle, "cut_and_wait", return_value=(True, 0.)):
                    bridge.serve("robot_live", self.protocol)
                publish.assert_called_once()
                self.assertEqual(self.events[2]["reason"], "arm_command_write_failed: external_arm_command_detected")
                self.assertEqual(self.events[3]["kind"], "arm_stop_ack")
                self.assertIs(self.events[3]["confirmed"], False)

    def test_competing_command_during_settle_prevents_a_false_release(self):
        with self.arm_reader([self.command(), {"kind": "arm_stop", "seq": 6}]):
            def settle(*args):
                self.pnc.call_args.args[2]({"kind": "external_command"})
                return True, 0.
            with patch.object(bridge.ArmSettle, "cut_and_wait", side_effect=settle):
                bridge.serve("robot_live", self.protocol)
            ack, = (e for e in self.events if e["kind"] == "arm_stop_ack")
            self.assertIs(ack["confirmed"], False)
            self.assertEqual(ack["reason"], "external_arm_command_active_during_stop")

    def test_revocation_blocks_queued_write_and_preserves_stop_receipt(self):
        with self.arm_reader([self.command(), self.command(), {"kind": "arm_stop", "seq": 18}]):
            publish = self.node.create_publisher.return_value.publish
            publish.side_effect = lambda msg: self.report_authority({
                "kind": "fault", "reason": "motion_player_handoff_revoked"})
            with patch.object(bridge.ArmSettle, "cut_and_wait", return_value=(True, 0.)):
                bridge.serve("robot_live", self.protocol)
            publish.assert_called_once()
            self.assertEqual(self.events[1]["reason"], "arm_command_write_failed: motion_player_status_unverifiable")
            self.assertEqual(self.events[2]["seq"], 18)
            self.assertTrue(self.events[2]["confirmed"])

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

    def test_replay_separates_scheduler_jitter_from_publication_gap(self):
        # Relative to the preceding tick. The first two pairs reproduce
        # the December 17 rejection checks (before_publish, after_decode).
        for previous, checked in ((14_490_905, 30_395_765), (10_047_100, 32_530_201),
                                  (10_000_000, 40_000_000), (1_000_000, 31_000_001),
                                  (20_000_000, 40_000_001)):
            commands = [{"kind": "arm_begin", "replay": True}, self.command(40_000_001),
                        self.command(40_000_001), {"kind": "arm_stop", "seq": 1}]
            with self.subTest(previous=previous, checked=checked), self.arm_reader(commands) as clock, \
                    patch.object(bridge.ArmSettle, "cut_and_wait", return_value=(True, 0.)):
                clock.return_value = previous
                publish = self.node.create_publisher.return_value.publish
                publish.side_effect = lambda msg: setattr(clock, "return_value", checked)
                bridge.serve("robot_live", self.protocol)
                ack, = (e for e in self.events if e["kind"] == "arm_stop_ack")
                deadline = min(40_000_001, previous + 30_000_001)
                if checked < deadline:
                    self.assertEqual(publish.call_count, 2)
                    self.assertIsNone(ack["write_error"])
                else:
                    publish.assert_called_once()
                    self.assertEqual(ack["write_error"], "arm_command_expired")
                    timing = self.events[0]["deadline_timing"]
                    self.assertEqual(timing["deadline_ns"], deadline)
                    if deadline < 40_000_001:
                        self.assertEqual(timing["requested_deadline_ns"], 40_000_001)

    def test_replay_publication_gap_is_rechecked_after_rate_wait(self):
        commands = [{"kind": "arm_begin", "replay": True}, self.command(),
                    dict(self.command(40_000_101), positions=[.005] * 14)]
        with self.arm_reader(commands) as clock, patch.object(bridge.time, "sleep") as sleep:
            sleep.side_effect = lambda _: setattr(clock, "return_value", 30_000_101)
            bridge.serve("robot_live", self.protocol)
            self.node.create_publisher.return_value.publish.assert_called_once()
            timing = self.events[0]["deadline_timing"]
            self.assertEqual((timing["stage"], timing["deadline_ns"]), ("before_publish", 30_000_101))

    def test_replay_rejects_descheduling_between_rate_check_and_publish(self):
        commands = [{"kind": "arm_begin", "replay": True}, self.command(), self.command(40_000_101)]
        check = bridge._ReferenceRate.check
        def delayed(rate, *args):
            stamp = check(rate, *args)
            if rate.peak is not None:
                clock.return_value += 1_000_000
            return stamp
        with self.arm_reader(commands) as clock, patch.object(bridge._ReferenceRate, "check", delayed):
            publish = self.node.create_publisher.return_value.publish
            publish.side_effect = lambda msg: setattr(clock, "return_value", 30_000_099)
            bridge.serve("robot_live", self.protocol)
            publish.assert_called_once()
            timing = self.events[0]["deadline_timing"]
            self.assertEqual((timing["stage"], timing["checked_ns"]), ("before_publish", 31_000_099))

    def test_replay_gap_and_timestamp_do_not_leak_across_cut(self):
        for begin in ({"kind": "arm_begin"}, {"kind": "arm_begin", "replay": True}):
            commands = [{"kind": "arm_begin", "replay": True}, self.command(), {"kind": "arm_stop", "seq": 1},
                        begin, self.command(100_000_000), self.command(100_000_000)]
            with self.subTest(begin=begin), self.arm_reader(commands) as clock, \
                    patch.object(bridge.ArmSettle, "cut_and_wait", return_value=(True, 0.)):
                publish = self.node.create_publisher.return_value.publish
                publish.side_effect = lambda msg: setattr(clock, "return_value", clock.return_value + 35_000_000)
                bridge.serve("robot_live", self.protocol)
                self.assertEqual(publish.call_count, 2 if begin.get("replay") else 3)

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

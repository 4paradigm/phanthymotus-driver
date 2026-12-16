"""Deterministic execution experiment checks, fake output only."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
import types
import threading
import queue
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.engineering.teleop_behavior import (
    Experiment, Journal, recorder, subscribe_pnc_monitor, record_recorder_exit,
    subscribe_decoded, command_graph_clear,
)
from agibot.A3.teleop_executor import OfflineBus
from agibot.A3.teleop_kinematics import JOINT_NAMES


class ExperimentTests(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        self.bus = OfflineBus()
        self.experiment = Experiment(bus=self.bus, observation=lambda: None,
                                    clock_id="fixture", clock=lambda: self.now)
        self.addCleanup(self.experiment.executor.close)

    def snapshot(self):
        return {"arm": {"names": list(JOINT_NAMES), "positions": [0.]*14,
                        "received_ns": self.now, "source_stamp_ns": self.now}}

    def step(self):
        self.now += 10_000_000
        self.experiment.tick(self.snapshot())

    def test_constructor_and_readiness_do_not_output(self):
        self.experiment.tick(self.snapshot())
        self.assertEqual(len(self.bus.frames), 0)

    def test_first_reference_is_current_measured_pose(self):
        self.experiment.start(self.snapshot(), 2.)
        self.step()
        self.step()
        self.assertEqual(self.bus.frames[-1].positions, (0.,)*14)

    def test_move_is_single_joint_absolute_offset_not_accumulated(self):
        self.experiment.start(self.snapshot(), 2.)
        self.experiment.move(JOINT_NAMES[0], .02)
        self.experiment.move(JOINT_NAMES[0], .02)
        self.assertEqual(self.experiment.target[0], .02)
        self.assertEqual(self.experiment.target[1:], (0.,)*13)
        with self.assertRaises(ValueError):
            self.experiment.move(JOINT_NAMES[0], .03)

    def test_hold_freezes_last_successful_reference(self):
        self.experiment.start(self.snapshot(), 2.)
        self.experiment.move(JOINT_NAMES[0], .02)
        self.step()
        self.step()
        reference = self.experiment.executor.reference
        self.experiment.hold()
        self.step()
        self.assertEqual(self.experiment.executor.reference, reference)

    def test_cut_has_no_late_writes_and_cannot_restart(self):
        self.experiment.start(self.snapshot(), 2.)
        self.step()
        self.step()
        self.experiment.cut()
        count = len(self.bus.frames)
        self.step()
        self.assertEqual(len(self.bus.frames), count)
        with self.assertRaises(ValueError):
            self.experiment.start(self.snapshot(), 2.)
        self.experiment.cut("later_cleanup")
        self.assertEqual(self.experiment.status()["end_reason"], "manual_cut")
        self.assertFalse(self.experiment.status()["physical_stop_verified"])

    def test_phase_is_explicit_and_hold_does_not_mean_home(self):
        self.experiment.start(self.snapshot(), 2.)
        self.assertEqual(self.experiment.phase, "same_pose_reference")
        self.experiment.move(JOINT_NAMES[0], .02)
        self.step()
        self.step()
        emitted = self.experiment.executor.reference
        self.experiment.hold()
        self.assertEqual(self.experiment.phase, "last_reference_hold")
        self.assertEqual(self.experiment.target, emitted)
        self.assertNotEqual(self.experiment.target, self.experiment.initial)

    def test_finite_budget_never_renews_itself(self):
        self.experiment.start(self.snapshot(), .05)
        for _ in range(7):
            self.step()
        self.assertTrue(self.experiment.cut_done)
        self.assertFalse(self.experiment.executor.status()["local_lease_held"])

    def test_measured_reference_divergence_aborts_new_writes(self):
        self.experiment.start(self.snapshot(), 2.)
        self.step()
        self.step()
        snapshot = self.snapshot()
        snapshot["arm"]["positions"][0] = .2
        with self.assertRaisesRegex(ValueError, "measured_reference_error"):
            self.experiment.tick(snapshot)
        self.assertTrue(self.experiment.cut_done)

    def test_journal_is_exclusive_json_and_persists_records(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"events.jsonl"
            journal = Journal(path)
            journal.write("phase", name="read_only")
            journal.close()
            self.assertEqual(json.loads(path.read_text())["kind"], "phase")
            with self.assertRaises(FileExistsError):
                Journal(path)


class RecorderTests(unittest.TestCase):
    def test_discovered_external_writer_vetoes_quiet_stream(self):
        self.assertFalse(command_graph_clear({}, 100))
        graph = {"received_ns": 100, "external_endpoints": [{"node_name": "policy"}]}
        self.assertFalse(command_graph_clear({"command_graph": graph}, 200))
        graph["external_endpoints"] = []
        self.assertTrue(command_graph_clear({"command_graph": graph}, 200))
        self.assertFalse(command_graph_clear({"command_graph": graph}, 2_000_000_000))

    def test_graph_is_recorded_but_zero_observed_flow_controls_quiet_gate(self):
        # Pre-created vendor publishers can remain in the graph while idle.
        self.assertTrue(command_graph_clear({"command_graph": {
            "received_ns": 100, "external_endpoints": [{"node_name": "idle_policy"}]}}, 200)
            is False)

    def test_raw_receive_decodes_before_callback_and_propagates_invalid_cdr(self):
        registered = []
        node = types.SimpleNamespace(create_subscription=lambda *a, **kw: registered.append((a, kw)))
        received = []
        def decode(raw, kind):
            if raw == b"bad":
                raise ValueError("invalid_cdr")
            return (raw, kind)
        subscribe_decoded(node, object, "topic", received.append, "qos", decode)
        args, kwargs = registered[0]
        self.assertTrue(kwargs["raw"])
        args[2](b"valid")
        self.assertEqual(received, [(b"valid", object)])
        with self.assertRaisesRegex(ValueError, "invalid_cdr"):
            args[2](b"bad")

    def test_recorder_crash_invalidates_otherwise_successful_summary(self):
        summary = {"error": None}
        record_recorder_exit(summary, -11)
        self.assertEqual(summary["error"], "independent_recorder_exitcode_-11")
        self.assertEqual(summary["recorder_exitcode"], -11)

    def test_recorder_crash_preserves_first_sender_error(self):
        summary = {"error": "sender_failed"}
        record_recorder_exit(summary, -11)
        self.assertEqual(summary["error"], "sender_failed")
        self.assertEqual(summary["recorder_error"], "independent_recorder_exitcode_-11")

    def test_pnc_raw_monitor_counts_external_activity_without_field_assumptions(self):
        registered = []
        node = types.SimpleNamespace(create_subscription=lambda *a, **kw: registered.append((a, kw)))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"monitor.jsonl"
            journal = Journal(path)
            state = {"last_external_command_ns": None}
            subscribe_pnc_monitor(node, lambda name: object, "qos", journal, state)
            args, kwargs = registered[0]
            self.assertEqual(args[1], "/motion/control/pnc/arm_joint_command")
            self.assertTrue(kwargs["raw"])
            args[2](b"opaque-versioned-cdr")
            self.assertIsNotNone(state["last_external_command_ns"])
            journal.close()
            record = json.loads(path.read_text())
            self.assertEqual(record["kind"], "observed_external_pnc_command")
            self.assertEqual(record["serialized_bytes"], 20)

    def test_pnc_missing_type_does_not_register_a_false_monitor(self):
        node = types.SimpleNamespace(create_subscription=lambda *a, **kw: self.fail("must not subscribe"))
        def missing(name):
            raise ModuleNotFoundError("joint_msgs")
        with self.assertRaises(ModuleNotFoundError):
            subscribe_pnc_monitor(node, missing, None, None, {})

    def test_independent_recording_path_has_no_ros_publisher(self):
        callbacks = []
        finished = threading.Event()
        class Node:
            def __init__(self, name):
                pass
            def create_subscription(self, kind, topic, callback, qos, **kwargs):
                callbacks.append((topic, callback))
                return object()
            def destroy_node(self):
                pass
            def destroy_subscription(self, subscription):
                pass
            def get_publishers_info_by_topic(self, topic):
                return []
        def spin(node, timeout_sec):
            for topic, callback in callbacks:
                if topic.endswith("arm_joint_state"):
                    callback(types.SimpleNamespace(header=types.SimpleNamespace(
                        stamp=types.SimpleNamespace(sec=10, nanosec=0), frame_id="module_mc"),
                        name=list(JOINT_NAMES), position=[0.]*14, velocity=[0.]*14))
            finished.set()
        modules = {}
        for name, fields in {
            "rclpy": {"init": lambda: None, "shutdown": lambda: None, "spin_once": spin},
            "rclpy.node": {"Node": Node},
            "rclpy.serialization": {"deserialize_message": lambda raw, kind: raw},
            "rclpy.qos": {"QoSProfile": lambda **kw: kw, "ReliabilityPolicy": types.SimpleNamespace(BEST_EFFORT=1)},
            "sensor_msgs.msg": {"JointState": object}, "ros2_plugin_proto.msg": {"RosMsgWrapper": object},
            "rosidl_runtime_py.utilities": {"get_message": lambda name: object}}.items():
            module = types.ModuleType(name)
            module.__dict__.update(fields)
            modules[name] = module
        with tempfile.TemporaryDirectory() as directory:
            profile = Path(directory)/"dds.xml"
            profile.write_text("<dds/>")
            with patch.dict(sys.modules, modules), patch("common.logsafe.install"), \
                 patch("urllib.request.urlopen", side_effect=OSError("fixture_mode_unavailable")), \
                 patch.dict("os.environ", {}, clear=False):
                recorder(queue.Queue(maxsize=1), finished, directory, str(profile), "own", .01)
            records = [json.loads(line) for line in (Path(directory)/"observations.jsonl").read_text().splitlines()]
        self.assertEqual(records[-1]["kind"], "recorder_cleanup_complete")
        self.assertTrue(any(item["kind"] == "recorder_end" for item in records))
        self.assertEqual([item["stage"] for item in records if item["kind"] == "recorder_cleanup"],
                         ["subscriptions_begin", "subscriptions_done", "destroy_node_begin",
                          "destroy_node_done", "shutdown_begin", "shutdown_done"])
        self.assertTrue(any(item["kind"] == "arm" for item in records))


if __name__ == "__main__":
    unittest.main()

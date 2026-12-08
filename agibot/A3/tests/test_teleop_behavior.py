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
from agibot.A3.teleop_behavior import Experiment, Journal, recorder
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
    def test_independent_recording_path_has_no_ros_publisher(self):
        callbacks = []
        finished = threading.Event()
        class Node:
            def __init__(self, name):
                pass
            def create_subscription(self, kind, topic, callback, qos):
                callbacks.append((topic, callback))
                return object()
            def destroy_node(self):
                pass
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
        self.assertEqual(records[-1]["kind"], "recorder_end")
        self.assertTrue(any(item["kind"] == "arm" for item in records))


if __name__ == "__main__":
    unittest.main()

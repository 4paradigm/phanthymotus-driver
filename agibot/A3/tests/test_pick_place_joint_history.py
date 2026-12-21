"""Check capture-time association and ROS ingress without ROS installed."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place.joint_history import JointHistory
from agibot.A3.pick_place.model import A3Model
from agibot.A3.pick_place.samples import synthetic_files, decode
from agibot.A3.pick_place.ros_inputs import frame_packet, joint_packet
from agibot.A3.pick_place.ros_observe import LatestWork


class JointAssociationTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.2
        self.history = JointHistory(lambda: self.now)
        self.groups = decode(synthetic_files()["joints.json"])["groups"]
        self.model = A3Model()

    def test_old_source_not_latest(self):
        for key, group in self.groups.items():
            self.history.push(key, group)
            self.history.push(key, {**group, "captured_at_s": 100.19})
        result = self.history.match(100., self.model)
        self.assertEqual(result["max_image_skew_ms"], 0.)
        self.assertEqual(result["captured_at_s"], 100.)
        self.assertEqual(len(result["joint_state"]), 63)
        self.assertIsNone(self.history.match(100.1, self.model))
        self.now = 101.
        self.assertIsNone(self.history.match(100., self.model))

    def test_missing_group_and_ambiguous(self):
        for key, group in self.groups.items():
            if key != "waist": self.history.push(key, group)
        self.assertIsNone(self.history.match(100., self.model))
        self.history.push("waist", {**self.groups["waist"], "captured_at_s": 99.99})
        self.history.push("waist", {**self.groups["waist"], "captured_at_s": 100.01})
        self.assertIsNone(self.history.match(100., self.model))

    def test_source_headers_and_explicit_units(self):
        header = SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=123000000), frame_id="O10Hand")
        msg = SimpleNamespace(header=header, data=b"jpg", name=["x"], position=[1.])
        self.assertAlmostEqual(frame_packet("rgb", msg)["captured_at_s"], 100.123)
        self.assertEqual(joint_packet("hand", msg, {"unit": "count_4096"})["group"]["unit"], "count_4096")
        with self.assertRaises(ValueError): joint_packet("hand", msg, {})
        header.stamp.sec = header.stamp.nanosec = 0
        with self.assertRaises(ValueError): frame_packet("rgb", msg)

    def test_latest_queue_is_bounded_and_cancel_clears(self):
        queue = LatestWork()
        queue.put("rgb", "stream_frame", {"n": 1})
        queue.put("rgb", "stream_frame", {"n": 2})
        self.assertEqual(queue.replaced, 1)
        self.assertEqual(queue.take()[1]["n"], 2)
        queue.put("depth", "stream_frame", {})
        queue.close()
        self.assertIsNone(queue.take())


if __name__ == "__main__":
    unittest.main()

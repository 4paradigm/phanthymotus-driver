"""双臂轨迹兼容性、完整性和时长边界。"""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_trajectory import Capture, trajectory_store


class TrajectoryFiles(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.store = trajectory_store(tmp.name)
        self.capture = Capture()
        self.path = self.store.directory / self.capture.filename
        self.capture.append(10, (0.,)*14)
        self.capture.append(10_000_010, (.005,) + (0.,)*13)

    def test_rejects_wrong_model_even_with_recomputed_checksum(self):
        self.store.save(self.capture)
        payload = json.loads(self.path.read_text())
        payload.pop("sha256")
        payload["model_sha256"] = "0" * 64
        self.path.write_text(json.dumps(payload))
        with self.assertRaisesRegex(ValueError, "trajectory_checksum_mismatch"):
            self.store.load(self.path.name)
        payload["sha256"] = hashlib.sha256(json.dumps(payload, separators=(",", ":")).encode()).hexdigest()
        self.path.write_text(json.dumps(payload))
        with self.assertRaisesRegex(ValueError, "trajectory_model_mismatch"):
            self.store.load(self.path.name)

    def test_rejects_traversal_symlink_and_directory(self):
        self.store.save(self.capture)
        link = self.path.parent / Capture().filename
        link.symlink_to(self.path)
        folder = self.path.parent / Capture().filename
        folder.mkdir()
        self.assertEqual(self.store.names(), [self.path.name])
        with self.assertRaisesRegex(ValueError, "invalid_trajectory_filename"):
            self.store.load("../" + self.path.name)
        with self.assertRaises(OSError):
            self.store.load(link.name)
        with self.assertRaisesRegex(ValueError, "invalid_trajectory_file"):
            self.store.load(folder.name)

    def test_preserves_cumulative_motion_and_stops_after_30_seconds(self):
        for i in range(2, 3002):
            self.capture.append(10 + i * 10_000_000, (min(.005*i, .6),) + (0.,)*13)
        self.assertEqual(self.capture.reason, "recording_limit")
        saved = self.store.save(self.capture)
        self.assertEqual(saved["frames"], 3001)
        self.assertEqual(saved["duration_s"], 30.)
        self.assertEqual(self.store.load(self.path.name), self.capture.frames)
        inspected = self.store.inspect(self.path.name)
        self.assertLessEqual(len(inspected["preview"]), 181)
        self.assertEqual(inspected["preview"][-1]["target_q"][0], .6)

    def test_invalid_gaps_and_steps_do_not_replace_saved_recording(self):
        self.store.save(self.capture)
        original = self.path.read_bytes()
        for gap, value, reason in ((0, 0., "time_gap"), (30_000_001, .001, "time_gap"),
                                   (300_000_001, 0., "time_gap"), (10_000_000, .011, "joint_step")):
            with self.subTest(gap=gap):
                self.capture.frames[1] = (gap, (value,) + (0.,)*13)
                with self.assertRaisesRegex(ValueError, "trajectory_" + reason):
                    self.store.save(self.capture)
                self.assertEqual(self.path.read_bytes(), original)

"""双臂轨迹兼容性、完整性和时长边界。"""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_trajectory import Capture, MAX_BYTES, SCHEMA, trajectory_store
from unitree.g1.skill_workbench.package import pack, unpack


class TrajectoryFiles(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.store = trajectory_store(tmp.name)
        self.capture = Capture()
        self.path = self.store.directory / self.capture.filename
        self.capture.append(10, (0.,)*14)
        self.capture.append(10_000_010, (.005,) + (0.,)*13)

    def test_workbench_package_round_trip_uses_fresh_local_names(self):
        self.store.save(self.capture)
        original = self.store.inspect(self.path.name)
        data = self.store.export_recording(original)
        self.assertEqual(data, self.path.read_bytes())
        self.assertNotIn(self.path.name.encode(), data)
        compatibility = self.store.compatibility()
        self.assertEqual(compatibility["variant"], "A3_ULTRA_T3D0")
        self.assertEqual(compatibility["joint_names"], original["joint_names"])
        self.assertEqual(compatibility["tool"], "a3_teaching")
        self.assertTrue(compatibility["requires_local_trial"])
        compatibility.update(labels=["旧版显示名称"], driver_version="old")
        _, package = pack({"name": "双臂", "description": "测试", "conditions": "空旷", "phrase": "示范"},
                          compatibility, data, compatibility["recording_schema"])
        manifest, recording = unpack(package)
        first = self.store.import_recording(manifest, recording)
        second = self.store.import_recording(manifest, recording)
        self.assertEqual(len({first, second, self.path.name}), 3)
        self.assertEqual(self.store.inspect(first), {**original, "filename": first})
        self.assertEqual(self.store.load(second), self.capture.frames)
        self.assertEqual(self.path.read_bytes(), data)

    def test_export_refuses_valid_recording_changed_since_inspection(self):
        self.store.save(self.capture)
        inspected = self.store.inspect(self.path.name)
        self.capture.append(20_000_010, (0.,)*14)
        self.store.save(self.capture)
        with self.assertRaisesRegex(ValueError, "recording_changed_record_again"):
            self.store.export_recording(inspected)

    def test_export_checksum_covers_written_field_order(self):
        self.store.save(self.capture)
        original = json.loads(self.path.read_bytes())
        original.pop("sha256")
        value = {"frames": original.pop("frames"), **original}
        value["sha256"] = hashlib.sha256(json.dumps(value, separators=(",", ":")).encode()).hexdigest()
        self.path.write_text(json.dumps(value))
        data = self.store.export_recording(self.store.inspect(self.path.name))
        manifest = {"compatibility": self.store.compatibility(), "recording": {"schema": SCHEMA}}
        self.assertEqual(self.store.load(self.store.import_recording(manifest, data)), self.capture.frames)

    def test_package_rejects_wrong_robot_or_schema_before_saving(self):
        self.store.save(self.capture)
        data = self.path.read_bytes()
        current = self.store.compatibility()
        manifest = {"compatibility": current, "recording": {"schema": SCHEMA}}
        for key, value in (("variant", "G1_23"), ("joint_names", current["joint_names"][::-1]),
                           ("model_sha256", "0" * 64), ("requires_local_trial", False)):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "incompatible_robot_" + key):
                self.store.import_recording({**manifest, "compatibility": {**current, key: value}}, data)
        with self.assertRaisesRegex(ValueError, "invalid_package_compatibility"):
            self.store.import_recording({**manifest, "compatibility": {}}, data)
        with self.assertRaisesRegex(ValueError, "incompatible_recording_schema"):
            self.store.import_recording({**manifest, "recording": {"schema": "other"}}, data)
        self.assertEqual(self.store.names(), [self.path.name])

    def test_import_applies_local_integrity_and_motion_limits_before_saving(self):
        self.store.save(self.capture)
        manifest = {"compatibility": self.store.compatibility(), "recording": {"schema": SCHEMA}}
        with self.assertRaisesRegex(ValueError, "trajectory_file_too_large"):
            self.store.import_recording(manifest, b" " * (MAX_BYTES + 1))
        payload = json.loads(self.path.read_bytes())
        payload["frames"][1][1][0] = .02
        with self.assertRaisesRegex(ValueError, "trajectory_checksum_mismatch"):
            self.store.import_recording(manifest, json.dumps(payload).encode())
        payload.pop("sha256")
        payload["sha256"] = hashlib.sha256(json.dumps(payload, separators=(",", ":")).encode()).hexdigest()
        with self.assertRaisesRegex(ValueError, "trajectory_joint_step"):
            self.store.import_recording(manifest, json.dumps(payload).encode())
        self.assertEqual(self.store.names(), [self.path.name])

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

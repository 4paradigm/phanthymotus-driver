"""双臂轨迹兼容性、完整性和时长边界。"""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_trajectory import Capture, MAX_DURATION_NS, trajectory_store
from common.skill_workbench.package import pack, unpack


class TrajectoryFixture(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.store = trajectory_store(tmp.name)
        self.capture = Capture()
        self.path = self.store.directory / self.capture.filename
        self.capture.append(10, (0.,)*14)
        self.capture.append(10_000_010, (.005,) + (0.,)*13)

    def assert_invalid(self, reason, operation, *args):
        with self.assertRaisesRegex(ValueError, reason):
            operation(*args)


class TrajectoryFiles(TrajectoryFixture):
    def setUp(self):
        super().setUp()
        self.store.save(self.capture)

    def test_workbench_package_round_trip_uses_fresh_local_names(self):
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

    def test_new_import_checks_both_arms_before_writing_but_legacy_files_stay_readable(self):
        manifest = {"compatibility": self.store.compatibility(),
                    "recording": {"schema": self.store.compatibility()["recording_schema"]}}
        for index in (0, 13):
            for gap_ns in (5_000_000, 4_999_999):
                with self.subTest(joint=index, gap=gap_ns):
                    q = [0.] * 14
                    q[index] = .01
                    self.capture.frames[1] = (gap_ns, tuple(q))
                    self.store.save(self.capture)
                    original = self.store.inspect(self.path.name)
                    self.assertEqual(original["max_speed_scale"], 1.)
                    data = self.store.export_recording(original)
                    before = self.store.names()
                    if gap_ns == 5_000_000:
                        name = self.store.import_recording(manifest, data)
                        self.assertEqual(self.store.load(name), self.capture.frames)
                    else:
                        self.assert_invalid("imported_trajectory_speed_limit", self.store.import_recording, manifest, data)
                        self.assertEqual(self.store.names(), before)

    def test_invalid_gaps_and_steps_do_not_replace_saved_recording(self):
        original = self.path.read_bytes()
        for gap, value, reason in ((0, 0., "time_gap"), (30_000_001, .001, "time_gap"),
                                   (300_000_001, 0., "time_gap"), (10_000_000, .011, "joint_step")):
            with self.subTest(gap=gap):
                self.capture.frames[1] = (gap, (value,) + (0.,)*13)
                self.assert_invalid("trajectory_" + reason, self.store.save, self.capture)
                self.assertEqual(self.path.read_bytes(), original)

    def test_rejects_traversal_symlink_and_directory(self):
        link = self.path.parent / Capture().filename
        link.symlink_to(self.path)
        folder = self.path.parent / Capture().filename
        folder.mkdir()
        self.assertEqual(self.store.names(), [self.path.name])
        self.assert_invalid("invalid_trajectory_filename", self.store.load, "../" + self.path.name)
        with self.assertRaises(OSError):
            self.store.load(link.name)
        self.assert_invalid("invalid_trajectory_file", self.store.load, folder.name)

    def _named_copy(self, title):
        path = self.path.with_name(f"a3-{title}-{Capture().filename[3:]}")
        path.write_bytes(self.path.read_bytes())
        return path

    def test_overwrite_rechecks_source_and_target_after_conflict_scan(self):
        target = self._named_copy("示范")
        scan = self.store._names
        for path in (self.path, target):
            args = self.path.name, target.name, self.store.identity(self.path.name), self.store.identity(target.name)
            def replace_after_scan(*a, **kw):
                result = scan(*a, **kw)
                self._named_copy("替换").replace(path)
                return result
            with patch.object(self.store, "_names", side_effect=replace_after_scan), \
                    self.assertRaisesRegex(ValueError, "recording_changed"):
                self.store.overwrite(*args)
            self.assertTrue(self.path.exists() and target.exists())


class CaptureTests(TrajectoryFixture):
    def test_ten_minutes_at_100hz_with_long_grip_pause_round_trip(self):
        self.assertEqual(MAX_DURATION_NS, 600_000_000_000)
        offset = 10
        for i in range(2, 60_001):
            if i == 30_001:
                self.capture.pause()
                self.assertTrue(self.capture.paused)
                self.assertEqual(self.capture.status()["duration_s"], 300.)
                offset += 1_200_000_000_000  # 松开握把 20 分钟，不占用录制时间。
            self.capture.append(offset + i * 10_000_000, (min(.005*i, .6),) + (0.,)*13)
        self.assertIsNone(self.capture.reason)
        self.capture.append(offset + MAX_DURATION_NS + 1, (0.,)*14)
        self.assertEqual(self.capture.reason, "recording_limit")
        saved = self.store.save(self.capture)
        self.assertEqual(saved["frames"], 60_001)
        self.assertEqual(saved["transition_frames"], 0)
        self.assertEqual(saved["duration_s"], 600.)
        self.assertGreater(self.path.stat().st_size, 2 * 1024 * 1024)
        self.assertEqual(self.store.load(self.path.name), self.capture.frames)

    def test_pause_excludes_idle_time_and_keeps_original_gaps_after_regrip(self):
        capture = Capture(teaching_mapping=17)
        capture.pause()
        self.assertFalse(capture.paused)
        capture.append(100, (0.,) * 14)
        capture.pause()
        capture.pause()
        self.assertTrue(capture.status()["paused"])
        self.assertTrue(capture.status()["active"])
        capture.append(90_000_000_000, (.005,) + (0.,) * 13)
        capture.append(90_012_345_678, (.006,) + (0.,) * 13)
        capture.pause()
        capture.append(180_000_000_000, (.006,) + (0.,) * 13)
        self.assertFalse(capture.paused)
        self.assertEqual([stamp for stamp, _ in capture.frames], [0, 10_000_000, 22_345_678, 32_345_678])
        self.assertEqual(capture.status()["transition_frames"], 0)
        self.assertEqual(capture.teaching_mapping, 17)
        self.store.save(capture)
        self.assertEqual(self.store.load(capture.filename), capture.frames)
        self.assertNotIn(b"teaching_mapping", (self.store.directory / capture.filename).read_bytes())

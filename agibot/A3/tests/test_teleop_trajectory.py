"""双臂轨迹兼容性、完整性和时长边界。"""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3 import teleop_trajectory as trajectory
from agibot.A3.teleop_trajectory import Capture, MAX_BYTES, MAX_DURATION_NS, MAX_FRAMES, SCHEMA, trajectory_store
from agibot.A3.skill_workbench.package import pack, unpack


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

    def test_rename_preserves_real_file_identity_contents_and_id_then_delete_only_it(self):
        self.store.save(self.capture)
        old = self.path.name
        original = self.store.identity(old)
        raw = self.path.read_bytes()
        self.assertEqual(self.store.title(old), "")
        other = self.path.parent / Capture().filename
        other.write_bytes(raw)
        for title in ("左臂 示范-01_test", "练" * 48):
            name = self.store.rename(old, title, self.store.identity(old))
            self.assertEqual(name, f"a3-{title}-{self.path.name[3:]}")
            self.assertEqual(self.store.title(name), title)
            self.assertEqual(self.store.identity(name)[:2], original[:2])
            self.assertEqual(self.store.load(name), self.capture.frames)
            self.assertFalse((self.path.parent / old).exists())
            self.assertEqual(self.store.rename(name, title, self.store.identity(name)), name)
            old = name
        self.store.delete(old, self.store.identity(old))
        self.assertEqual(self.store.names(), [other.name])
        self.assertEqual(other.read_bytes(), raw)

    def _named_copy(self, title):
        path = self.path.with_name(f"a3-{title}-{Capture().filename[3:]}")
        path.write_bytes(self.path.read_bytes())
        return path

    def test_conflicts_use_trimmed_case_sensitive_titles_and_exclude_self_and_links(self):
        self.store.save(self.capture)
        first, second = self._named_copy(" 测试A "), self._named_copy("测试A")
        lower = self._named_copy("测试a")
        link = self.path.with_name("a3-测试A-" + Capture().filename[3:])
        link.symlink_to(first)
        name = self.path.name
        self.assertEqual(self.store.conflicts(name, "  测试A  "), sorted([first.name, second.name]))
        self.assertEqual(self.store.conflicts(name, "测试a"), [lower.name])
        self.assertEqual(self.store.conflicts(second.name, "测试A"), [first.name])
        original = self.store.identity(first.name)
        self.assertEqual(self.store.rename(first.name, "测试A", original), first.name)
        self.assertEqual(self.store.identity(first.name), original)
        with self.assertRaisesRegex(ValueError, "recording_name_exists"):
            self.store.rename(name, "测试A", self.store.identity(name))
        with self.assertRaisesRegex(ValueError, "recording_name_exists"):
            self.store.overwrite(name, second.name, self.store.identity(name), self.store.identity(second.name))
        new = self.store.rename(name, "  新名  ", self.store.identity(name))
        self.assertEqual(new, "a3-新名-" + name[3:])
        self.assertEqual(self.store.conflicts(new, "新名"), [])

    def test_two_stores_cannot_create_the_same_title_concurrently(self):
        self.store.save(self.capture)
        other = self._named_copy("旧名")
        ready = threading.Barrier(2)

        def rename(filename):
            store = trajectory_store(self.path.parent)
            identity = store.identity(filename)
            ready.wait(2)
            try:
                return store.rename(filename, "同名", identity)
            except ValueError as exc:
                return str(exc)

        with ThreadPoolExecutor(max_workers=2) as pool:
            results = list(pool.map(rename, (self.path.name, other.name)))
        names = self.store.names()
        self.assertEqual(len(names), 2)
        winner, = [name for name in names if self.store.title(name) == "同名"]
        self.assertCountEqual(results, [winner, "recording_name_exists"])

    def test_overwrite_keeps_target_name_and_moves_source_only_on_success(self):
        self.store.save(self.capture)
        target = self._named_copy("抬臂")
        self.capture.append(20_000_010, (.008,) + (0.,) * 13)
        self.store.save(self.capture)
        source_id, target_id = self.store.identity(self.path.name), self.store.identity(target.name)
        args = self.path.name, target.name, source_id, target_id
        with patch.object(trajectory.os, "replace", side_effect=PermissionError), self.assertRaises(PermissionError):
            self.store.overwrite(*args)
        self.assertEqual(self.store.identity(self.path.name), source_id)
        self.assertEqual(self.store.identity(target.name), target_id)
        self.assertEqual(self.store.overwrite(*args), target.name)
        self.assertEqual(self.store.names(), [target.name])
        self.assertEqual(self.store.identity(target.name)[:2], source_id[:2])
        self.assertEqual(self.store.load(target.name), self.capture.frames)

    def test_overwrite_rechecks_source_and_target_after_conflict_scan(self):
        self.store.save(self.capture)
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

    def test_overwrite_rejects_bad_paths_unnamed_targets_and_link_swaps(self):
        self.store.save(self.capture)
        target = self._named_copy("示范")
        src, dst = self.path.name, target.name
        ids = self.store.identity(src), self.store.identity(dst)
        for a, b in ((src, "../" + dst), ("../" + src, dst), (dst, dst), (dst, src)):
            with self.subTest(a=a, b=b), self.assertRaises(ValueError):
                self.store.overwrite(a, b, *ids)
        for path in (self.path, target):
            for symlink in (True, False):
                ids = self.store.identity(src), self.store.identity(dst)
                backup = path.with_suffix(".backup")
                path.rename(backup)
                if symlink:
                    path.symlink_to(backup)
                else:
                    os.link(backup, path)
                with self.assertRaisesRegex(ValueError, "invalid_trajectory_file"):
                    self.store.overwrite(src, dst, *ids)
                self.assertTrue(self.path.exists() and target.exists() and backup.exists())
                path.unlink()
                backup.rename(path)

    def test_mutations_reject_invalid_names_stale_confirmation_and_occupied_target(self):
        self.store.save(self.capture)
        name = self.path.name
        original = self.store.identity(name)
        for title in (None, "", "  ", "../别的", "a/b", "x\\y", "a\nb", "a" * 49, "⭐"):
            with self.subTest(title=title), self.assertRaisesRegex(ValueError, "invalid_recording_title"):
                self.store.rename(name, title, original)
            with self.assertRaisesRegex(ValueError, "invalid_recording_title"):
                self.store.conflicts(name, title)
        for invalid in ("../" + name, str(self.path), "a3-   -" + name[3:]):
            with self.assertRaisesRegex(ValueError, "invalid_trajectory_filename"):
                self.store.delete(invalid, original)
        target = self.path.with_name("a3-demo-" + name[3:])
        target.write_bytes(b"occupied")
        with self.assertRaisesRegex(ValueError, "recording_name_exists"):
            self.store.rename(name, "demo", original)
        self.assertEqual(target.read_bytes(), b"occupied")
        self.store.save(self.capture)  # Identical bytes, but a different file since confirmation.
        with self.assertRaisesRegex(ValueError, "recording_changed"):
            self.store.rename(name, "new", original)
        with self.assertRaisesRegex(ValueError, "recording_changed"):
            self.store.delete(name, original)
        self.assertEqual(self.store.load(name), self.capture.frames)

    def test_mutations_reject_links_and_roll_back_failed_unlink(self):
        self.store.save(self.capture)
        name = self.path.name
        identity = self.store.identity(name)
        link = self.path.with_name("a3-demo-" + name[3:])
        link.symlink_to(self.path)
        for action in (lambda: self.store.identity(link.name), lambda: self.store.delete(link.name, identity),
                       lambda: self.store.rename(link.name, "new", identity),
                       lambda: self.store.rename(name, "demo", identity)):
            with self.assertRaises(ValueError):
                action()
        self.assertTrue(link.is_symlink())
        unlink = os.unlink
        def fail_source(path, *, dir_fd):
            if path == name:
                raise PermissionError("simulated failure")
            unlink(path, dir_fd=dir_fd)
        with patch.object(trajectory.os, "unlink", side_effect=fail_source), self.assertRaises(PermissionError):
            self.store.rename(name, "new", identity)
        self.assertEqual(self.store.names(), [name])
        self.assertEqual(self.store.load(name), self.capture.frames)
        hard = self.path.with_name(Capture().filename)
        os.link(self.path, hard)
        with self.assertRaisesRegex(ValueError, "invalid_trajectory_file"):
            self.store.delete(hard.name, identity)
        self.assertTrue(hard.exists())
        self.assertTrue(self.path.exists())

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

    def test_frame_cap_is_independent_of_time_and_includes_transition_frames(self):
        self.assertEqual(MAX_FRAMES, 120_000)
        capture = Capture()
        pose = (0.,) * 14
        for i in range(MAX_FRAMES):
            capture.append(i * 5_000_000, pose)
        self.assertIsNone(capture.reason)
        self.assertEqual(len(capture.frames), MAX_FRAMES)
        self.assertLess(capture.frames[-1][0], MAX_DURATION_NS)
        capture.append(MAX_DURATION_NS, pose)
        self.assertEqual(capture.reason, "recording_limit")
        self.assertEqual(len(capture.frames), MAX_FRAMES)
        with self.assertRaisesRegex(ValueError, "trajectory_frame_count"):
            self.store._validate_frames(capture.frames + [(MAX_DURATION_NS, pose)])
        with self.assertRaisesRegex(ValueError, "trajectory_time$"):
            self.store._validate_frames([(0, pose), (MAX_DURATION_NS + 1, pose)])

    def test_file_limit_includes_checksum_and_applies_before_read_or_replace(self):
        self.assertEqual(MAX_BYTES, 64 * 1024 * 1024)
        self.store.save(self.capture)
        raw = self.path.read_bytes()
        manifest = {"compatibility": self.store.compatibility(), "recording": {"schema": SCHEMA}}
        # 用小文件覆盖恰好等于上限、超出一个字节以及临时文件清理。
        with patch.object(trajectory, "MAX_BYTES", len(raw)):
            self.store.save(self.capture)
            self.assertEqual(self.store.load(self.path.name), self.capture.frames)
        with patch.object(trajectory, "MAX_BYTES", len(raw) - 1):
            with self.assertRaisesRegex(ValueError, "trajectory_file_too_large"):
                self.store.load(self.path.name)
            with self.assertRaisesRegex(ValueError, "trajectory_file_too_large"):
                self.store.save(self.capture)
            with self.assertRaisesRegex(ValueError, "trajectory_file_too_large"):
                self.store.import_recording(manifest, raw)
        self.assertEqual(list(self.store.directory.iterdir()), [self.path])
        self.assertEqual(self.path.read_bytes(), raw)

    def test_batched_encoding_preserves_existing_checksum_and_bounded_preview(self):
        for i in range(2, 514):
            self.capture.append(10 + i * 10_000_000, (min(.005*i, .6),) + (0.,)*13)
        self.store.save(self.capture)
        value = {**self.store._header(), "frames": self.capture.frames}
        value["sha256"] = hashlib.sha256(json.dumps(value, separators=(",", ":")).encode()).hexdigest()
        self.assertEqual(self.path.read_bytes(), json.dumps(value, separators=(",", ":")).encode())
        inspected = self.store.inspect(self.path.name)
        self.assertLessEqual(len(inspected["preview"]), 181)
        self.assertEqual(inspected["preview"][-1]["target_q"][0], .6)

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

    def test_only_pause_boundaries_are_interpolated_and_saved_counts_match(self):
        capture = self.capture
        endpoints = [(.215,) + (0.,) * 6 + (-.11,) + (0.,) * 6, (-.042,) + (0.,) * 13]
        for i, q in enumerate(endpoints, 1):
            capture.pause()
            capture.append(i * 50_000_000_000, q)
        actual = list(capture.frames)
        self.assertEqual(len(actual), 4)
        capture.finish("recording_stopped")
        status = capture.status()
        self.assertGreater(status["transition_frames"], 0)
        self.assertEqual(status["sent_frames"], 4)
        self.assertEqual(status["frames"], status["transition_frames"] + len(actual))
        saved = self.store.save(capture)
        frames = self.store.load(capture.filename)
        preview = self.store.inspect(capture.filename)
        self.assertEqual(len(frames), saved["frames"])
        self.assertEqual(len(frames), preview["frames"])
        self.assertEqual(saved["duration_s"], preview["duration_seconds"])
        self.assertEqual([row["target_q"] for row in preview["preview"]], [list(q) for _, q in frames])
        self.assertEqual(capture.frames, actual)
        for frame in actual:
            self.assertIn(frame, frames)
        for (t0, q0), (t1, q1) in zip(frames, frames[1:]):
            self.assertEqual(t1 - t0, 10_000_000)
            self.assertLessEqual(max(abs(a-b) for a, b in zip(q0, q1)), .005 + 1e-12)
        for a, b in zip(actual[1:], actual[2:]):
            section = frames[frames.index(a):frames.index(b)+1]
            steps = [abs(y[1][0] - x[1][0]) for x, y in zip(section, section[1:])]
            self.assertLess(steps[0], max(steps))
            self.assertLess(steps[-1], max(steps))
        self.store.save(capture)  # Retrying a disk write cannot add a second transition.
        self.assertEqual(self.store.load(capture.filename), frames)

    def test_a_pause_does_not_mask_a_subsequent_data_gap_or_jump(self):
        for dt, q, code in ((30_000_001, .006, "time_gap"), (10_000_000, .03, "joint_step")):
            capture = Capture()
            capture.append(0, (0.,) * 14)
            capture.pause()
            capture.append(1_000_000_000, (.005,) + (0.,) * 13)
            capture.append(1_000_000_000 + dt, (q,) + (0.,) * 13)
            with self.assertRaisesRegex(ValueError, "trajectory_" + code):
                self.store.save(capture)

    def test_oversized_transition_keeps_complete_prefix_and_never_partially_appends(self):
        for cap in ({"MAX_FRAMES": 31}, {"MAX_DURATION_NS": 309_999_999}):
            with self.subTest(**cap), patch.multiple(trajectory, **cap):
                capture = Capture()
                capture.append(0, (0.,) * 14)
                capture.append(10_000_000, (0.,) * 14)
                before = list(capture.frames)
                capture.pause()
                capture.append(700_000_000_000, (.1,) + (0.,) * 13)
                self.assertEqual(capture.reason, "recording_limit")
                self.assertFalse(capture.paused)
                self.assertEqual(capture.status()["transition_frames"], 0)
                self.assertEqual(capture.frames_for_save(), before)

    def test_pause_cannot_hide_clock_regression(self):
        before = list(self.capture.frames)
        self.capture.pause()
        self.capture.append(5, (0.,) * 14)
        self.assertEqual(self.capture.reason, "recording_resume_time_invalid")
        self.assertEqual(self.capture.frames, before)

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

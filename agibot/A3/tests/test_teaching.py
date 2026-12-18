"""Exercise the A3 workbench using a simulated controller."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teaching import teaching_plugin
from agibot.A3.teleop_process import _AdmittedReplay, TeleopProcessCard
from agibot.A3.teleop_trajectory import Capture, trajectory_store
from common.vendor_runtime import DriverBundle

DELETE_ERRORS = (ValueError, RuntimeError, OSError)


class FakeControl(TeleopProcessCard):
    def __init__(self, directory):
        super().__init__()
        self.store = trajectory_store(directory)
        self.status = dict(state="ready", mode="live", session_id="epoch",
                           session={"mapped": True, "mapping_epoch": 7, "offline_engaged": False},
                           input_fresh=True, feedback_fresh=True, control_ready=True,
                           recording=None, last_recording=None, last_action=None,
                           output_active=False, output_fault=None, replay=None)
        self.calls = []
        self.plays = []
        self.delta = .01

    def info(self):
        return dict(self.status)

    def reconnect(self):
        self.status.update(state="ready", session_id="next", session={"mapped": True, "mapping_epoch": 8})

    def teaching(self, action, session_id, **args):
        self.calls.append((action, session_id, args))
        if session_id != self.status["session_id"] or (
                "expected_mapping" in args and args["expected_mapping"] != self.status["session"]["mapping_epoch"]):
            return {"state": "error", "error": "teaching_session_changed"}
        if action == "record_start":
            self.capture = Capture()
            self.capture.append(0, (0.,)*14)
            self.capture.append(10_000_000, (.005,) + (0.,)*13)
            self.status["recording"] = self.capture.status()
            return {"recording": self.capture.status()}
        if action == "finish":
            if args["filename"] != self.capture.filename:
                return {"state": "error", "error": "teaching_recording_changed"}
            self.capture.finish("recording_stopped")
            self.status["recording"] = self.capture.status()
            self.status["session"]["mapped"] = False
            try:
                saved = self.store.save(self.capture)
            except OSError as exc:
                return {"state": "error", "error": str(exc)}
            self.last_recording = saved
            self.status.update(recording=None, last_recording=saved)
            return saved
        if action == "start_difference":
            start = self.store.load(args["filename"])[0][1]
            delta = [self.delta, -self.delta] + [0.]*12
            return {"ready": abs(self.delta) <= .05, "joint_delta_rad": delta,
                    "target_q": start, "current_q": [q+d for q, d in zip(start, delta)]}
        if action == "play":
            self.plays.append(args)
            action_id = _AdmittedReplay(f"replay-{len(self.plays)}")
            self.last_action = self.status["last_action"] = {"action_id": action_id, "status": "running"}
            return {"state": "running", **self.status["last_action"]}
        raise AssertionError(action)

    def dispatch(self, action, args):
        current = self.status["last_action"]
        if action == "action_status":
            if current and current["action_id"] == args["action_id"]:
                return dict(current)
            return {"state": "error", "error": "unknown_action_id"}
        raise AssertionError(action)

    def stop_teaching(self):
        self.cancel.set()
        self.cancel = threading.Event()
        self.calls.append(("stop_teaching", None, {}))
        if self.status["recording"]:
            self.capture.finish("stopped")
            saved = (self.store.save(self.capture) if len(self.capture.frames) >= 2 else
                     {**self.capture.status(), "complete": False, "reason": "recording_too_short"})
            self.status["last_recording"] = saved
        if self.last_action and self.last_action["status"] == "running":
            self.last_action.update(status="cancelled", result={"reason": "stopped"})
        self.status.update(state="idle", recording=None, session_id=None, session=None, output_active=False)
        return self.info()


class TeachingFixture(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.control = FakeControl(Path(tmp.name) / "recordings")
        self.load_service()

    def load_service(self):
        self.service = teaching_plugin(self.control)
        self.addCleanup(self.service.stop)


class TeachingTests(TeachingFixture):
    def load_service(self):
        super().load_service()
        self.store = self.control.store
        self.service.start()
        self.bundle = DriverBundle([self.service])

    def call(self, action, **args):
        return self.bundle.dispatch("a3_teaching", {"action": action, **args})

    def assert_rejected(self, action, reason, **args):
        with self.assertRaisesRegex(ValueError, reason):
            self.call(action, **args)

    def test_start_check_explains_the_last_failure_without_retrying_play(self):
        self.control.status.update(state="error", error="arm_command_write_failed: arm_command_expired")
        with patch.object(self.control, "teaching", return_value={
                "state": "error", "error": "start_teleop_before_recording_or_replay"}):
            result = self.service.adapter.start_difference("clip")
            self.assertFalse(result["can_trial"])
            self.assertIn("指令过期", result["message"])
            self.control.status["error"] = "arm_stop_unconfirmed"
            self.assertIn("尚未确认", self.service.adapter.start_difference("clip")["message"])
        self.assertFalse(self.control.plays)

    def begin_recording(self):
        self.draft_id = self.call("new")["id"]
        self.call("record", draft_id=self.draft_id)
        return self.control.capture.filename

    def record(self):
        return self.finish_recording(self.begin_recording())

    def finish_recording(self, filename):
        result = self.call("finish", draft_id=self.draft_id)
        self.assertTrue(result["complete"])
        self.assertEqual(result["filename"], filename)
        return filename

    def preview(self):
        result = self.call("trial", draft_id=self.draft_id, execute=False)
        self.assertFalse(result["executed"])
        return dict(draft_id=self.draft_id, preview_id=result["preview_id"],
                    execute=True, workspace_clear=True, take_control=True)

    def complete(self):
        self.control.status["last_action"].update(status="completed", result={"reason": "replay_completed"})
        self.service.observer.join(2)
        self.assertFalse(self.call("info")["busy"])

    def trial_and_save(self, name, conditions):
        self.call("trial", **self.preview())
        self.complete()
        return self.call("save", draft_id=self.draft_id, name=name, conditions=conditions, effect_confirmed=True)

    def delete_args(self, filename):
        preview = self.call("delete_recording", filename=filename, execute=False)
        self.assertFalse(preview["executed"])
        self.assertEqual(preview["filename"], filename)
        self.assertEqual((preview["duration_seconds"], preview["frames"]), (.01, 2))
        return dict(filename=filename, execute=True, preview_id=preview["preview_id"])

    def asset_field(self):
        tool, = self.bundle.get_all_tools()
        return tool["inputSchema"]["properties"]["asset_id"]

    def test_asset_picker_is_empty_until_saved_and_never_autoselects(self):
        self.assertEqual(self.asset_field()["enum"], [""])
        self.record()
        self.assertEqual(self.asset_field()["enum"], [""])
        first = self.trial_and_save("左臂演示", "空场")["asset_id"]
        self.assertEqual(self.asset_field()["enum"], ["", first])
        self.draft_id = self.call("new", draft_id=self.draft_id)["id"]
        self.control.status["session"].update(mapped=True, mapping_epoch=8)
        self.call("record", draft_id=self.draft_id)
        self.finish_recording(self.control.capture.filename)
        second = self.trial_and_save("左臂演示", "空场")["asset_id"]
        self.load_service()
        field = self.asset_field()
        self.assertEqual(field["enum"], ["", *sorted([first, second])])
        labels = {item["const"]: item["title"] for item in field["oneOf"]}
        self.assertEqual(set(labels), set(field["enum"]))
        self.assertNotEqual(labels[first], labels[second])
        self.assertIn("左臂演示", labels[first])
        self.assert_rejected("preview", "missing_asset_id", asset_id="")
        preview = self.call("preview", asset_id=first)
        self.assertFalse(preview["executed"])
        self.assert_rejected("run", "teaching_preview_expired", asset_id=second,
                             preview_id=preview["preview_id"], execute=True,
                             workspace_clear=True, take_control=True)
        self.assertEqual(len(self.control.plays), 2)

    def test_asset_picker_ignores_broken_manifests_and_does_not_scan_on_stop(self):
        self.record()
        valid = self.trial_and_save("抬手", "空场")["asset_id"]
        folder = self.service.directory
        original = folder / (valid + ".json")
        (folder / ("1" * 32 + ".json")).write_text("{")
        (folder / ("2" * 32 + ".json")).symlink_to(original)
        for n, change in enumerate(({"adapter": "other"}, {"metadata": None},
                                    {"effect_confirmed": False}, {"trial": {"status": "error"}},
                                    {"recording": {"filename": "missing.json"}}), 3):
            ident = str(n) * 32
            data = dict(json.loads(original.read_text()), id=ident, **change)
            (folder / (ident + ".json")).write_text(json.dumps(data))
        with patch.object(self.store, "inspect", side_effect=AssertionError("read trajectory")):
            self.load_service()
            self.assertEqual(self.asset_field()["enum"], ["", valid])
        with patch.object(self.store, "names", side_effect=AssertionError("scanned recordings")), \
                patch.object(self.service, "_asset_metadata", side_effect=AssertionError("read manifest")):
            self.asset_field()["enum"].clear()
            self.assertEqual(self.asset_field()["enum"], ["", valid])
            self.call("stop")

    def test_package_import_and_manual_execution_contract(self):
        tool, = self.bundle.get_all_tools()
        schema = tool["inputSchema"]
        package = schema["properties"]["package"]
        self.assertEqual((package["format"], package["uploadTo"]), ("file", "mcp"))
        self.assertEqual(schema["x-action-params"]["import"]["required"], ["package"])
        self.assertEqual(schema["x-skill-package"], {"schema": "motus.teaching.package/1", "persistent_execution": False})
        self.assertNotIn("execution_binding", schema["x-workbench"]["actions"])
        self.assertEqual(set(schema["x-action-params"]), {"start", "info", "preview", "run", "stop", "import", "export"})
        page = self.call("ui")
        self.assertEqual(page["protocol"], schema["x-workbench"]["protocol"])
        shared = Path(__file__).resolve().parents[3] / "common/skill_workbench/workbench.html"
        self.assertEqual(page["html"], shared.read_text(encoding="utf-8"))
        info = self.call("info")
        self.assertIs(info["presentation"]["manage_recordings"], True)
        self.assertIs(info["presentation"]["trial_speed"], True)
        self.assertIs(info["execution_policy"]["supported"], False)
        self.assertIn('id="trial-speed"', page["html"])
        self.assertIn('id="delete-recording-btn"', page["html"])
        for action in ("name_recording", "delete_recording"):
            self.assertIn(action, schema["x-workbench"]["actions"])
            self.assertIn(action, schema["properties"]["action"]["enum"])
        with self.assertRaisesRegex(ValueError, "invalid_teaching_argument_auto_execute_verified"):
            self.call("info", auto_execute_verified=True)

    def test_saved_skill_run_requires_the_previewed_speed_and_manual_confirmation(self):
        self.record()
        saved = self.trial_and_save("抬臂", "路径畅通")
        self.assertNotIn("自动执行", saved["skill"]["instruction"])
        request = dict(asset_id=saved["asset_id"], speed_scale=2.)
        preview = self.call("preview", **request)
        self.assertTrue(preview["confirmation_required"])
        self.assertEqual(preview["execution_arguments"]["speed_scale"], 2.)
        confirmed = dict(preview["execution_arguments"], workspace_clear=True, take_control=True)
        self.assert_rejected("run", "teaching_preview_expired", **dict(confirmed, speed_scale=1.))
        self.assert_rejected("run", "teaching_preview_expired", **confirmed)
        self.assertEqual(len(self.control.plays), 1)
        fresh = self.call("preview", **request)
        self.call("run", **dict(fresh["execution_arguments"], workspace_clear=True, take_control=True))
        self.assertEqual(self.control.plays[-1]["speed_scale"], 2.)
        self.complete()

    def test_next_skill_starts_empty_and_preserves_saved_recording(self):
        first = self.record()
        saved = self.trial_and_save("抬臂", "路径畅通")
        self.assertEqual(self.call("info")["draft"]["recording"]["filename"], first)
        previous = self.draft_id
        self.draft_id = self.call("new", draft_id=previous)["id"]
        self.assertNotEqual(self.draft_id, previous)
        self.assert_rejected("new", "teaching_draft_changed_reload", draft_id=previous)
        info = self.call("info")
        self.assertIsNone(info["saved"])
        self.assertEqual(info["draft"], {"id": self.draft_id, "recording": None, "trial": None})
        self.assert_rejected("record", "live_mapped_teleop_required", draft_id=self.draft_id)
        self.control.status["session"].update(mapped=True, mapping_epoch=8)
        self.call("record", draft_id=self.draft_id)
        second = self.finish_recording(self.control.capture.filename)
        self.assertNotEqual(first, second)
        self.assertNotEqual(saved["asset_id"], self.trial_and_save("放下", "路径畅通")["asset_id"])
        self.assertCountEqual(self.store.names(), [first, second])
        self.assertEqual(self.call("package_definition", asset_id=saved["asset_id"])["skill"], saved["skill"])

    def test_record_name_inspect_trial_save_reload_and_run(self):
        original = self.record()
        renamed = self.call("name_recording", draft_id=self.draft_id, name="抬右臂")
        filename = "a3-抬右臂-" + original.removeprefix("a3-")
        self.assertEqual((renamed["filename"], renamed["name"]), (filename, "抬右臂"))
        self.assertEqual(self.store.names(), [filename])
        self.assertEqual(self.control.last_recording["filename"], filename)
        info = self.call("info")
        self.assertFalse(info["busy"])
        self.assertEqual([(r["filename"], r["name"]) for r in info["recordings"] if r["complete"]],
                         [(filename, "抬右臂")])
        review = self.call("inspect", draft_id=self.draft_id)
        recording = review["recording"]
        self.assertEqual(recording["filename"], filename)
        self.assertEqual(recording["duration_seconds"], .01)
        joints = recording["preview"][-1]["joints"]
        self.assertEqual(len(joints), 14)
        self.assertAlmostEqual(joints[0], math.degrees(.005))
        self.assertAlmostEqual(review["start"]["joint_delta_deg"][0], math.degrees(.01))
        args = self.preview()
        self.assertFalse(self.control.plays)
        save = dict(draft_id=self.draft_id, name="双臂演示", conditions="活动空间畅通")
        self.assert_rejected("save", "successful_trial_required", **save, effect_confirmed=True)
        result = self.call("trial", **args)
        self.assertIsInstance(result["action_id"], _AdmittedReplay)
        expected = {"filename": filename, "execute": True, "expected_mapping": 7, "expected_checksum": recording["sha256"]}
        self.assertEqual(self.control.plays, [expected])
        self.assertTrue(self.call("info")["busy"])
        self.assertIs(type(self.call("info")["draft"]["trial"]["action_id"]), str)
        self.complete()
        trial = self.call("info")["draft"]["trial"]
        self.assertEqual((trial["action_id"], trial["status"]), (result["action_id"], "completed"))
        self.assert_rejected("trial", "preview", **args)
        self.assertEqual(len(self.control.plays), 1)
        self.assert_rejected("save", "user_effect_confirmation_required", **save)
        saved = self.call("save", **save, effect_confirmed=True)
        self.assertEqual(saved["skill"]["requiredTools"], ["a3_teaching"])
        self.assertIn(saved["asset_id"], saved["skill"]["instruction"])
        self.load_service()
        reopened = self.call("new", filename=filename)
        with self.assertRaises((ValueError, RuntimeError)):
            self.call("name_recording", draft_id=reopened["id"], name="改名")
        with self.assertRaises(DELETE_ERRORS):
            self.call("delete_recording", **self.delete_args(filename))
        preview = self.call("preview", asset_id=saved["asset_id"])
        self.assertFalse(preview["executed"])
        self.assertTrue(preview["confirmation_required"])
        self.assertFalse(preview["execution_policy"]["supported"])
        for consent in ("workspace_clear", "take_control"):
            self.assert_rejected("run", "user_confirmation_required", **{**preview["execution_arguments"], consent: True})
        self.assertEqual(len(self.control.plays), 1)
        run = self.call("run", asset_id=saved["asset_id"], preview_id=preview["preview_id"],
                        execute=True, workspace_clear=True, take_control=True)
        self.complete()
        self.assertEqual(self.call("info")["last_run"]["action_id"], run["action_id"])
        self.assertEqual(self.control.plays, [expected, expected])

    def test_package_scan_skips_invalid_recording_and_trial(self):
        self.record()
        saved = self.trial_and_save("双臂演示", "活动空间畅通")
        ident = saved["asset_id"]
        package = self.call("export", asset_id=ident)
        path = self.service.directory / (ident + ".json")
        original = json.loads(path.read_text())
        for field in ("recording", "trial"):
            with self.subTest(field=field):
                path.write_text(json.dumps(dict(original, **{field: None})))
                result = self.call("import", package=package["path"])
                self.assertTrue(result["requires_local_trial"])
                self.assertFalse(result["executed"])
        self.assertEqual(len(self.control.plays), 1)

    def test_imported_package_requires_a_local_trial(self):
        filename = self.record()
        saved = self.trial_and_save("双臂演示", "活动空间畅通")
        package = self.call("export", asset_id=saved["asset_id"])
        original = self.store.load(filename)
        # The shared importer may reuse only the local trial receipt.
        reused = self.call("import", package=package["path"])
        self.assertEqual(reused["asset_id"], saved["asset_id"])
        self.assertTrue(reused["reused"])
        self.assertFalse(reused["executed"])
        self.assertEqual(len(self.control.plays), 1)
        self.control = FakeControl(self.store.directory.parent / "other" / "recordings")
        self.load_service()
        imported = self.call("import", package=package["path"])
        draft = imported["draft"]
        self.assertTrue(imported["requires_local_trial"])
        self.assertIsNone(draft["trial"])
        self.assertEqual(self.store.load(draft["recording"]["filename"]), original)
        with self.assertRaises((ValueError, RuntimeError)):
            self.call("name_recording", draft_id=draft["id"], name="改名")
        self.assert_rejected("save", "successful_trial_required", draft_id=draft["id"], effect_confirmed=True)
        self.assertFalse(self.control.plays)
        self.load_service()
        with self.assertRaises(DELETE_ERRORS):
            self.call("delete_recording", **self.delete_args(draft["recording"]["filename"]))
        pending, = self.call("draft_list")["drafts"]
        self.assertEqual(pending["id"], draft["id"])
        reopened = self.call("draft_open", draft_id=pending["id"])["draft"]
        self.assertEqual(reopened["recording"], draft["recording"])
        self.assertIsNone(reopened["trial"])
        self.assertFalse(self.control.plays)
        self.assertEqual(self.store.load(draft["recording"]["filename"]), original)

    def save_clip(self, frames, filename=None):
        clip = Capture()
        if filename:
            clip.filename = filename
        clip.frames = frames
        self.store.save(clip)
        return clip

    def duplicate_title(self):
        source = self.record()
        original = self.save_clip([(0, (0.,)*14), (10_000_000, (0.,)*14)])
        target = self.store.rename(original.filename, "抬手", self.store.identity(original.filename))
        self.name_args = dict(name="抬手", draft_id=self.draft_id)
        return source, target

    def test_recording_edits_ignore_unrelated_json(self):
        _, target = self.duplicate_title()
        root = self.service.directory
        (root / "drafts").mkdir(parents=True)
        (root / "notes.json").write_text("{")
        (root / "drafts" / "settings.json").write_text("[]")
        self.call("name_recording", draft_id=self.draft_id, name="新录制")
        preview = self.call("name_recording", **self.name_args)
        self.call("name_recording", **self.name_args, execute=True, preview_id=preview["preview_id"])
        self.assertEqual(self.store.names(), [target])
        self.call("delete_recording", **self.delete_args(target))
        self.assertFalse(self.store.names())

    def test_recording_edits_report_unreadable_manifest_and_preserve_clips(self):
        source, target = self.duplicate_title()
        clips = {name: self.store.load(name) for name in (source, target)}
        delete = self.delete_args(target)
        preview = self.call("name_recording", **self.name_args)
        overwrite = dict(self.name_args, execute=True, preview_id=preview["preview_id"])
        root, ident = self.service.directory, "a" * 32
        (root / "drafts").mkdir(parents=True)
        asset = root / (ident + ".json")
        draft = root / "drafts" / asset.name
        imported = dict(id=ident, imported=True)
        missing_clip = dict(id=ident, imported={"metadata": {"name": "缺少录制"}, "compatibility": {}})
        for path, body in ((asset, "{"), (asset, "[]"), (draft, "null"), (draft, json.dumps(imported)),
                           (draft, json.dumps(missing_clip)), (draft, json.dumps(dict(missing_clip, recording=None))),
                           (draft, json.dumps(dict(imported, recording={"filename": None})))):
            path.write_text(body)
            with self.subTest(path=path, body=body):
                reason = f"{path.parent.name}/{path.name}"
                self.assertEqual(self.call("draft_list"), {"drafts": []})
                self.assert_rejected("name_recording", reason, draft_id=self.draft_id, name="改名")
                self.assert_rejected("name_recording", reason, **overwrite)
                self.assert_rejected("delete_recording", reason, **delete)
                self.assertEqual({name: self.store.load(name) for name in self.store.names()}, clips)
            path.unlink()

    def test_delete_requires_readable_manifest_directory_and_files(self):
        filename = self.record()
        root = self.service.directory
        root.mkdir()
        (root / "drafts").write_text("not a directory")
        self.assert_rejected("delete_recording", "目录 drafts", filename=filename)
        link = root / ("b" * 32 + ".json")
        link.symlink_to("missing")
        self.assert_rejected("delete_recording", link.name, filename=filename)

    def test_overwrite_requires_fresh_confirmation_and_updates_draft_and_playback(self):
        source, target = self.duplicate_title()
        frames = self.store.load(source)
        self.assert_rejected("name_recording", "覆盖确认", **self.name_args, execute=True)
        preview = self.call("name_recording", **self.name_args)
        confirm = dict(self.name_args, execute=True, preview_id=preview["preview_id"])
        self.assert_rejected("name_recording", "覆盖确认", **dict(confirm, preview_id="stale"))
        self.assertCountEqual(self.store.names(), [source, target])
        result = self.call("name_recording", **confirm)
        self.assertTrue(result["overwritten"])
        self.assertEqual(result["filename"], target)
        self.assertEqual(self.store.names(), [target])
        self.assertEqual(self.store.load(target), frames)
        self.assertEqual(self.control.last_recording["filename"], target)
        self.assertEqual(self.call("inspect", draft_id=self.draft_id)["recording"]["filename"], target)
        self.assert_rejected("name_recording", "覆盖确认", **confirm)
        self.assertFalse(self.control.plays)

    def test_delete_requires_single_use_confirmation_and_clears_only_matching_draft(self):
        filename = self.record()
        other = self.save_clip(self.store.load(filename))
        self.control.calls.clear()
        wrong_file = self.delete_args(other.filename)
        with self.assertRaises(DELETE_ERRORS):
            self.call("delete_recording", **{**wrong_file, "filename": filename})
        args = self.delete_args(other.filename)
        self.assertCountEqual(self.store.names(), [other.filename, filename])
        result = self.call("delete_recording", **args)
        self.assertTrue(result["deleted"])
        self.assertEqual(result["filename"], other.filename)
        self.assertEqual(self.store.names(), [filename])
        self.assertEqual(self.call("info")["draft"]["id"], self.draft_id)
        self.store.save(other)  # Same name and digest must not make a consumed token valid.
        with self.assertRaises(DELETE_ERRORS):
            self.call("delete_recording", **args)
        self.call("delete_recording", **self.delete_args(filename))
        self.assertEqual(self.store.names(), [other.filename])
        self.assertFalse(self.call("info")["draft"])
        self.assertIsNone(self.control.last_recording)
        self.assertFalse(self.control.calls)

    def test_stop_cancels_edit_under_validation_and_queued_workbench_edit(self):
        filename = self.record()
        delete = self.delete_args(filename)
        entered, release, waiting = threading.Event(), threading.Event(), threading.Event()
        inspect = self.store.inspect
        operation = self.control.recording_operation

        def slow_inspect(name):
            entered.set()
            self.assertTrue(release.wait(6.))
            return inspect(name)

        def queued_operation():
            pending = operation()
            waiting.set()
            return pending

        with patch.object(self.store, "inspect", side_effect=slow_inspect), ThreadPoolExecutor(3) as pool:
            renaming = pool.submit(self.call, "name_recording", draft_id=self.draft_id, name="改名")
            try:
                self.assertTrue(entered.wait(2.))
                with patch.object(self.control, "recording_operation", side_effect=queued_operation):
                    deleting = pool.submit(self.call, "delete_recording", **delete)
                    self.assertTrue(waiting.wait(2.))
                    self.assertEqual(pool.submit(self.call, "stop").result(2.)["state"], "idle")
            finally:
                release.set()
            for edit in (renaming, deleting):
                with self.assertRaisesRegex(ValueError, "coordinator_request_cancelled"):
                    edit.result(2.)
        self.assertEqual(self.store.names(), [filename])
        self.assertEqual(self.call("info")["draft"]["recording"]["filename"], filename)

    def test_empty_capture_can_restart_in_a_new_controller_session(self):
        original = self.begin_recording()
        self.control.capture.frames.clear()
        self.call("stop")
        self.control.reconnect()
        info = self.call("info")
        self.assertEqual(info["draft"]["teleop_id"], "epoch")
        self.assertTrue(info["can_record"])
        self.call("record", draft_id=self.draft_id)
        self.assertEqual(self.control.calls[-1], ("record_start", "next", {"expected_mapping": 8}))
        self.assertEqual(self.call("info")["draft"]["teleop_id"], "next")
        self.assertNotEqual(self.control.capture.filename, original)
        self.assertTrue(self.call("finish", draft_id=self.draft_id)["complete"])

    def test_finish_recovers_already_saved_clip_without_touching_new_session(self):
        filename = self.begin_recording()
        self.call("stop")
        other = {"complete": True, "filename": Capture().filename}
        with patch.dict(self.control.status, last_recording=other):
            self.assertFalse(self.call("info")["recording"]["complete"])
        info = self.call("info")
        self.assertFalse(info["busy"])
        self.assertTrue(info["recording"]["complete"])
        self.assertEqual(info["recording"]["filename"], filename)
        self.control.status.update(state="ready", session_id="replacement")
        self.control.calls.clear()
        self.assertEqual(self.call("finish", draft_id=self.draft_id)["filename"], filename)
        self.assertEqual(self.call("info")["draft"]["recording"]["filename"], filename)
        self.assertFalse(self.control.calls)

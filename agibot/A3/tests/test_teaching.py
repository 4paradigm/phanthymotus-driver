"""Exercise the A3 workbench using a simulated controller."""
import math
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teaching import teaching_plugin
from agibot.A3.teleop_process import TeleopProcessCard, _AdmittedReplay
from agibot.A3.teleop_trajectory import Capture, trajectory_store
from common.vendor_runtime import DriverBundle

DELETE_ERRORS = (ValueError, RuntimeError, OSError)


class FakeControl:
    def __init__(self, directory):
        self.store = trajectory_store(directory)
        self.lock = threading.Lock()
        self.last_recording = None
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

    @property
    def last_action(self):
        return self.status["last_action"]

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
            self.status["last_action"] = {"action_id": action_id, "status": "running"}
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

    def begin_recording(self):
        self.draft_id = self.call("new")["id"]
        self.call("record", draft_id=self.draft_id)
        return self.control.capture.filename

    def record(self):
        filename = self.begin_recording()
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

    def delete_args(self, filename):
        preview = self.call("delete_recording", filename=filename, execute=False)
        self.assertFalse(preview["executed"])
        self.assertEqual(preview["filename"], filename)
        self.assertEqual((preview["duration_seconds"], preview["frames"]), (.01, 2))
        return dict(filename=filename, execute=True, preview_id=preview["preview_id"])

    def test_page_checks_and_registration_are_passive(self):
        tool, = self.bundle.get_all_tools()
        self.assertEqual(tool["name"], "a3_teaching")
        for action in ("delete_recording", "name_recording"):
            self.assertIn(action, tool["inputSchema"]["x-workbench"]["actions"])
            self.assertNotIn(action, tool["inputSchema"]["x-action-params"])
        self.assertEqual(tool["inputSchema"]["x-resource"], ["arm_l", "arm_r"])
        self.assertGreater(tool["inputSchema"]["x-completion"]["timeout"], 600)
        self.assertEqual(tool["inputSchema"]["x-completion"]["timeout"], self.service.adapter.completion_timeout)
        self.assertIn("finish-btn", self.call("ui")["html"])
        self.assertFalse(self.call("start")["executed"])
        info = self.call("info")
        pending = info["checks"]
        self.assertEqual([c["id"] for c in pending], ["feedback", "model", "control", "transport"])
        self.assertTrue(all(c["ok"] is None for c in pending))
        checked = self.call("check")
        self.assertTrue(checked["ready"])
        self.assertEqual([c["label"] for c in checked["checks"]], [c["label"] for c in pending])
        with patch.object(self.service.adapter, "compatibility", side_effect=ValueError("missing_model")):
            failed = self.call("check")
            self.assertFalse(failed["ready"])
            self.assertEqual([c["id"] for c in failed["checks"] if not c["ok"]], ["model"])
        presentation = info["presentation"]
        self.assertEqual(presentation["session_start"], "controller")
        self.assertEqual([g["count"] for g in presentation["joint_groups"]], [7, 7])
        self.assertFalse(presentation["grippers"])
        self.assertTrue(info["can_record"])
        self.control.status["input_fresh"] = False
        self.assertFalse(self.call("info")["can_record"])
        with self.assertRaisesRegex(ValueError, "live_mapped"):
            self.begin_recording()
        self.assertFalse(self.control.calls)

    def test_package_import_and_manual_execution_contract(self):
        tool, = self.bundle.get_all_tools()
        schema = tool["inputSchema"]
        package = schema["properties"]["package"]
        self.assertEqual((package["format"], package["uploadTo"]), ("file", "mcp"))
        self.assertEqual(schema["x-action-params"]["import"]["required"], ["package"])
        self.assertEqual(schema["x-skill-package"], {"schema": "motus.teaching.package/1", "persistent_execution": False})
        self.assertNotIn("execution_binding", schema["x-workbench"]["actions"])
        with self.assertRaisesRegex(ValueError, "invalid_teaching_argument_auto_execute_verified"):
            self.call("info", auto_execute_verified=True)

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
        with self.assertRaisesRegex(ValueError, "successful_trial_required"):
            self.call("save", **save, effect_confirmed=True)
        result = self.call("trial", **args)
        self.assertIsInstance(result["action_id"], _AdmittedReplay)
        expected = {"filename": filename, "execute": True, "expected_mapping": 7, "expected_checksum": recording["sha256"]}
        self.assertEqual(self.control.plays, [expected])
        self.assertTrue(self.call("info")["busy"])
        self.complete()
        trial = self.call("info")["draft"]["trial"]
        self.assertEqual((trial["action_id"], trial["status"]), (result["action_id"], "completed"))
        with self.assertRaisesRegex(ValueError, "preview"):
            self.call("trial", **args)
        self.assertEqual(len(self.control.plays), 1)
        with self.assertRaisesRegex(ValueError, "user_effect_confirmation_required"):
            self.call("save", **save)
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
            with self.assertRaisesRegex(ValueError, "user_confirmation_required"):
                self.call("run", **{**preview["execution_arguments"], consent: True})
        self.assertEqual(len(self.control.plays), 1)
        run = self.call("run", asset_id=saved["asset_id"], preview_id=preview["preview_id"],
                        execute=True, workspace_clear=True, take_control=True)
        self.complete()
        self.assertEqual(self.call("info")["last_run"]["action_id"], run["action_id"])
        self.assertEqual(self.control.plays, [expected, expected])

    def test_imported_package_requires_a_local_trial(self):
        filename = self.record()
        self.call("trial", **self.preview())
        self.complete()
        saved = self.call("save", draft_id=self.draft_id, name="双臂演示",
                          conditions="活动空间畅通", effect_confirmed=True)
        package = self.call("export", asset_id=saved["asset_id"])
        original = self.store.load(filename)
        self.control = FakeControl(self.store.directory.parent / "other" / "recordings")
        self.load_service()
        imported = self.call("import", package=package["path"])
        draft = imported["draft"]
        self.assertTrue(imported["requires_local_trial"])
        self.assertIsNone(draft["trial"])
        self.assertEqual(self.store.load(draft["recording"]["filename"]), original)
        with self.assertRaises((ValueError, RuntimeError)):
            self.call("name_recording", draft_id=draft["id"], name="改名")
        with self.assertRaisesRegex(ValueError, "successful_trial_required"):
            self.call("save", draft_id=draft["id"], effect_confirmed=True)
        self.assertFalse(self.control.plays)
        self.load_service()
        with self.assertRaises(DELETE_ERRORS):
            self.call("delete_recording", **self.delete_args(draft["recording"]["filename"]))
        self.assertEqual(self.store.load(draft["recording"]["filename"]), original)

    def duplicate_title(self):
        source = self.record()
        original = Capture()
        original.frames = [(0, (0.,)*14), (10_000_000, (0.,)*14)]
        self.store.save(original)
        target = self.store.rename(original.filename, "抬手", self.store.identity(original.filename))
        self.name_args = dict(name="抬手", draft_id=self.draft_id)
        return source, target

    def test_duplicate_title_can_be_changed_without_losing_either_recording(self):
        source, target = self.duplicate_title()
        before = [self.store.identity(f) for f in (source, target)]
        warning = self.call("name_recording", **self.name_args)
        self.assertTrue(warning["conflict"])
        self.assertFalse(warning["executed"])
        self.assertEqual((warning["filename"], warning["frames"], warning["duration_seconds"]), (target, 2, .01))
        self.assertEqual([self.store.identity(f) for f in (source, target)], before)
        renamed = self.call("name_recording", draft_id=self.draft_id, name="另一次抬手")
        self.assertFalse(renamed["overwritten"])
        self.assertCountEqual(self.store.names(), [target, renamed["filename"]])
        with self.assertRaisesRegex(ValueError, "覆盖确认"):
            self.call("name_recording", **self.name_args, execute=True, preview_id=warning["preview_id"])
        self.assertEqual(self.store.identity(target), before[1])

    def test_overwrite_requires_fresh_confirmation_and_updates_draft_and_playback(self):
        source, target = self.duplicate_title()
        frames = self.store.load(source)
        with self.assertRaisesRegex(ValueError, "覆盖确认"):
            self.call("name_recording", **self.name_args, execute=True)
        preview = self.call("name_recording", **self.name_args)
        confirm = dict(self.name_args, execute=True, preview_id=preview["preview_id"])
        with self.assertRaisesRegex(ValueError, "覆盖确认"):
            self.call("name_recording", **dict(confirm, preview_id="stale"))
        self.assertCountEqual(self.store.names(), [source, target])
        result = self.call("name_recording", **confirm)
        self.assertTrue(result["overwritten"])
        self.assertEqual(result["filename"], target)
        self.assertEqual(self.store.names(), [target])
        self.assertEqual(self.store.load(target), frames)
        self.assertEqual(self.control.last_recording["filename"], target)
        self.assertEqual(self.call("inspect", draft_id=self.draft_id)["recording"]["filename"], target)
        with self.assertRaisesRegex(ValueError, "覆盖确认"):
            self.call("name_recording", **confirm)
        self.assertFalse(self.control.plays)

    def test_overwrite_rechecks_both_files_and_cannot_turn_into_a_rename(self):
        source, target = self.duplicate_title()
        for change in (source, target, "expired", "removed"):
            preview = self.call("name_recording", **self.name_args)
            if change == "removed":
                self.store.delete(target, self.store.identity(target))
            elif change != "expired":
                same = Capture()
                same.filename, same.frames = change, self.store.load(change)
                self.store.save(same)
            offset = 61 if change == "expired" else 0
            with self.subTest(change=change), patch("agibot.A3.teaching.time.monotonic",
                    return_value=time.monotonic()+offset), self.assertRaisesRegex(ValueError, "覆盖确认"):
                self.call("name_recording", **self.name_args, execute=True, preview_id=preview["preview_id"])
            self.assertIn(source, self.store.names())
            if change != "removed":
                self.assertNotEqual(self.store.load(source), self.store.load(target))

    def test_older_clip_replaces_latest_recording_metadata_until_deleted_or_superseded(self):
        def latest_recording():
            # The live worker still returns the original unnamed capture after a workbench rename.
            return TeleopProcessCard._latest_recording(self.control, self.control.status["last_recording"])

        older = self.record()
        self.control.status["session"]["mapped"] = True
        self.begin_recording()
        self.control.capture.append(20_000_000, (0.,)*14)
        self.call("finish", draft_id=self.draft_id)
        target = self.call("name_recording", draft_id=self.draft_id, name="抬手")["filename"]
        self.assertEqual(self.control.last_recording["frames"], 3)

        args = dict(draft_id=self.call("new", filename=older)["id"], name="抬手")
        preview = self.call("name_recording", **args)
        self.call("name_recording", **args, execute=True, preview_id=preview["preview_id"])
        latest = latest_recording()
        self.assertEqual((latest["filename"], latest["frames"], latest["duration_s"]), (target, 2, .01))
        self.assertNotIn("sent_frames", latest)
        self.assertNotIn("transition_frames", latest)
        self.call("delete_recording", **self.delete_args(target))
        self.assertIsNone(latest_recording())
        self.control.status["session"]["mapped"] = True
        self.assertEqual(self.record(), latest_recording()["filename"])

    def test_skill_reference_and_ambiguous_old_names_offer_no_overwrite(self):
        source, target = self.duplicate_title()
        old = self.call("new", filename=target)
        self.draft_id = old["id"]
        self.call("trial", **self.preview())
        self.complete()
        self.call("save", draft_id=old["id"], name="已有技能", conditions="路径畅通", effect_confirmed=True)
        draft = self.call("new", filename=source)
        args = dict(name="抬手", draft_id=draft["id"])
        blocked = self.call("name_recording", **args)
        self.assertIn("引用", blocked["reason"])
        self.assertNotIn("preview_id", blocked)
        second = Capture()
        second.filename = "a3-抬手-" + second.filename[3:]
        second.frames = self.store.load(target)
        self.store.save(second)
        ambiguous = self.call("name_recording", **args)
        self.assertIn("多段同名", ambiguous["reason"])
        self.assertNotIn("preview_id", ambiguous)
        self.assertCountEqual(self.store.names(), [source, target, second.filename])

    def test_delete_requires_single_use_confirmation_and_clears_only_matching_draft(self):
        filename = self.record()
        other = Capture()
        other.frames = self.store.load(filename)
        self.store.save(other)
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

    def test_delete_rechecks_activity_and_digest_at_confirmation(self):
        filename = self.record()
        args = self.delete_args(filename)
        with patch("agibot.A3.teaching.time.monotonic", return_value=time.monotonic() + 61):
            with self.assertRaises(DELETE_ERRORS):
                self.call("delete_recording", **args)
        for state in ({"recording": {"active": True}}, {"replay": {"active": True}},
                      {"last_action": {"status": "running"}}):
            args = self.delete_args(filename)
            with self.subTest(state=state), patch.dict(self.control.status, state):
                with self.assertRaises(DELETE_ERRORS):
                    self.call("delete_recording", **args)
        args = self.delete_args(filename)
        self.control.capture.frames[-1] = (10_000_000, (0.,)*14)
        self.store.save(self.control.capture)
        with self.assertRaises(DELETE_ERRORS):
            self.call("delete_recording", **args)
        self.assertEqual(self.store.load(filename), self.control.capture.frames)
        self.assertEqual(self.call("info")["draft"]["id"], self.draft_id)

    def test_delete_rejects_traversal_and_symlinks(self):
        filename = self.record()
        path = self.store.directory / filename
        link = path.with_name(Capture().filename)
        link.symlink_to(path)
        for invalid in (f"../recordings/{filename}", str(path), link.name):
            with self.subTest(invalid=invalid), self.assertRaises(DELETE_ERRORS):
                self.call("delete_recording", filename=invalid, execute=False)
        self.assertTrue(link.is_symlink() and path.is_file())

    def test_auto_finished_capture_stays_available_to_page_until_saved(self):
        filename = self.begin_recording()
        self.control.capture.finish("released")
        self.control.status["recording"] = self.control.capture.status()
        info = self.call("info")
        self.assertFalse(info["recording"]["recording"])
        self.assertTrue(info["recording"]["complete"])
        self.assertEqual(info["recording"]["filename"], filename)
        self.assertTrue(self.call("finish", draft_id=self.draft_id)["complete"])
        self.assertFalse(self.call("info")["busy"])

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

    def test_failed_start_does_not_bind_draft_or_retry_on_a_new_controller(self):
        draft_id = self.call("new")["id"]
        original = self.control.teaching

        def restart(action, session_id, **args):
            self.control.status.update(session_id="next")
            return original(action, session_id, **args)

        with patch.object(self.control, "teaching", side_effect=restart):
            with self.assertRaisesRegex(ValueError, "teaching_session_changed"):
                self.call("record", draft_id=draft_id)
        self.assertEqual(self.control.calls, [("record_start", "epoch", {"expected_mapping": 7})])
        self.assertNotIn("teleop_id", self.call("info")["draft"])
        self.call("record", draft_id=draft_id)
        self.assertEqual(self.call("info")["draft"]["teleop_id"], "next")

    def test_saved_capture_has_priority_over_new_session_and_completed_draft_is_immutable(self):
        filename = self.begin_recording()
        self.call("stop")
        self.control.reconnect()
        self.control.calls.clear()
        self.assertFalse(self.call("info")["can_record"])
        with self.assertRaises(ValueError):
            self.call("record", draft_id=self.draft_id)
        self.assertEqual(self.call("finish", draft_id=self.draft_id)["filename"], filename)
        with self.assertRaises(ValueError):
            self.call("record", draft_id=self.draft_id)
        self.assertFalse(self.control.calls)
        self.assertEqual(self.call("info")["draft"]["recording"]["filename"], filename)
        self.begin_recording()
        self.assertEqual(self.control.calls[-1], ("record_start", "next", {"expected_mapping": 8}))

    def test_new_draft_cannot_finish_an_older_capture(self):
        filename = self.begin_recording()
        self.call("stop")
        self.control.reconnect()
        new = self.call("new")
        self.assertTrue(self.call("info")["can_record"])
        with self.assertRaisesRegex(ValueError, "draft_changed"):
            self.call("record", draft_id=self.draft_id)
        with self.assertRaisesRegex(ValueError, "no_teaching_recording"):
            self.call("finish", draft_id=new["id"])
        self.call("record", draft_id=new["id"])
        self.assertIn(filename, self.store.names())

    def test_finish_retry_preserves_original_session_and_filename(self):
        filename = self.begin_recording()
        self.assertEqual(self.control.calls[-1], ("record_start", "epoch", {"expected_mapping": 7}))
        with patch.object(self.store, "save", side_effect=OSError("disk_full")):
            with self.assertRaisesRegex(ValueError, "disk_full"):
                self.call("finish", draft_id=self.draft_id)
        self.assertIsNone(self.call("info")["draft"].get("recording"))
        saved = self.call("finish", draft_id=self.draft_id)
        self.assertTrue(saved["complete"])
        self.assertEqual(saved["filename"], filename)
        self.assertEqual(self.control.calls[-1], ("finish", "epoch", {"filename": filename, "expected_mapping": 7}))

    def test_finish_cannot_stop_a_different_recording(self):
        self.begin_recording()
        self.control.capture = Capture()
        self.control.status["recording"] = self.control.capture.status()
        with self.assertRaisesRegex(ValueError, "recording_changed"):
            self.call("finish", draft_id=self.draft_id)
        self.assertIsNone(self.control.capture.reason)
        self.assertFalse(self.store.names())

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

    def test_start_difference_is_display_only_but_movement_still_needs_confirmation(self):
        self.record()
        self.control.delta = .45
        start = self.call("inspect", draft_id=self.draft_id)["start"]
        self.assertFalse(start["ready"])
        self.assertTrue(start["can_trial"])
        self.assertEqual(start["mode"], "move_to_start")
        self.assertNotIn("tolerance_label", start)
        self.assertIn("低速", start["message"])
        args = self.preview()
        for flag in ("take_control", "workspace_clear"):
            with self.subTest(flag=flag), self.assertRaisesRegex(ValueError, "confirmation"):
                self.call("trial", **{**args, flag: False})
        self.assertFalse(self.control.plays)
        self.call("trial", **args)
        self.assertEqual(len(self.control.plays), 1)
        self.complete()

    def test_session_change_or_replaced_file_invalidates_preview(self):
        filename = self.record()
        args = self.preview()
        self.control.status["session_id"] = "replacement"
        with self.assertRaisesRegex(ValueError, "preview|session_changed"):
            self.call("trial", **args)
        args = self.preview()
        replacement = Capture()
        replacement.filename = filename
        replacement.append(0, (0.,)*14)
        replacement.append(10_000_000, (0.,)*14)
        self.store.save(replacement)
        with self.assertRaisesRegex(ValueError, "recording_changed"):
            self.call("trial", **args)
        self.assertFalse(self.control.plays)

    def test_replaced_trial_observer_does_not_stop_its_successor(self):
        self.record()
        old = self.call("trial", **self.preview())
        self.control.status["last_action"] = {"action_id": "new", "status": "running"}
        self.service.observer.join(2)
        trial = self.call("info")["draft"]["trial"]
        self.assertEqual((trial["action_id"], trial["status"]), (old["action_id"], "cancelled"))
        self.assertEqual(self.control.status["last_action"]["status"], "running")

    def test_stop_and_plugin_shutdown_use_only_the_teaching_stop(self):
        self.control.status["motion_player"] = {"state": "stopped", "error": None}
        result = self.call("stop")
        self.assertEqual(result, self.control.info())
        self.assertEqual(result["motion_player"]["state"], "stopped")
        self.service.stop()
        self.assertEqual(self.control.calls, [("stop_teaching", None, {})] * 2)

    def test_stop_invalidates_preview_and_cancels_only_active_trial(self):
        self.record()
        args = self.preview()
        self.call("stop")
        with self.assertRaisesRegex(ValueError, "preview"):
            self.call("trial", **args)
        self.assertFalse(self.control.plays)
        self.control.reconnect()
        result = self.call("trial", **self.preview())
        self.call("stop")
        self.service.observer.join(2)
        trial = self.call("info")["draft"]["trial"]
        self.assertEqual((trial["action_id"], trial["status"]), (result["action_id"], "cancelled"))
        with self.assertRaisesRegex(ValueError, "successful_trial_required"):
            self.call("save", draft_id=self.draft_id, effect_confirmed=True)

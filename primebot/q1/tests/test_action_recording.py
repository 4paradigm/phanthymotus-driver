"""Core contract and session regressions. No ROS or hardware access."""
from pathlib import Path
import sys
from threading import Event, Thread
import unittest
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1.parents[1]))
sys.path.insert(0, str(Q1))

from action_recording import ActionRecordingCard
from common.vendor_runtime import DriverBundle, marked_strings
from preset_postures import BODY


END = {"resource_name": "demo-1", "task_type": 4, "is_playing": False,
       "start_time_ms": 1200, "finish_time_ms": 3200, "finish_reason": 4}


class Vendor:
    def __init__(self):
        self.records = [{"resource_key": "demo-1", "name": "友好问候", "timestamp": 1, "duration": 2}]
        self.writes = []

    def list_recordings(self):
        return list(self.records)

    def start_recording(self, name=""):
        self.writes.append("record")
        return {"accepted": True, "_baseline": frozenset()}

    def finish_recording(self, baseline):
        self.writes.append("save")
        saved = {"resource_key": "unnamed", "name": "unnamed_1234_15.csv", "timestamp": 1234, "duration": 15}
        return {"accepted": True, "save_confirmed": True, "_catalog": [*self.records, saved]}

    def play_recording(self, key):
        if not any(entry["resource_key"] == key for entry in self.records):
            return {"accepted": False, "message": "The recording no longer exists."}
        self.writes.append(("play", key))
        return {"accepted": True, "_playback_after_ms": 1000}

    def stop_playback(self, key):
        self.writes.append(("stop", key))
        return {"accepted": True}

    def close(self):
        pass


class RecordingCardTests(unittest.TestCase):
    def setUp(self):
        self.vendor = Vendor()
        self.link = Mock()
        self.link.reserve_teaching.return_value = True
        self.tools_changed = Mock(spec=Event)
        self.card = ActionRecordingCard(0, motion_link=self.link, robot=self.vendor,
                                        tools_changed=self.tools_changed)
        self.notified = Event()
        self.card._notify = Mock(side_effect=lambda *args, **kwargs: self.notified.set())
        self.bundle = DriverBundle([self.card])
        self.addCleanup(self.bundle.stop_all)

    def call(self, action, instance="test", **args):
        return self.bundle.dispatch("action_recording", {"action": action, "instance_id": instance, **args})

    def test_english_labels_and_hints_with_empty_and_populated_libraries(self):
        # User-supplied recording names are independent of the UI language.
        self.vendor.records[0]["name"] = "demo-1_1_2.csv"
        for records, playback, edit in ((self.vendor.records, "Use card settings", "Select a recording"),
                                        ([], "No recordings yet", "No recordings yet")):
            with self.subTest(records=records):
                self.vendor.records = records
                result = self.call("list_recordings")
                tool = self.card.get_tool()
                props = tool["inputSchema"]["properties"]
                self.assertEqual(props["resource_key"]["oneOf"][0]["title"], playback)
                self.assertEqual(props["target_recording"]["oneOf"][0]["title"], edit)
                self.assertNotRegex(str((tool, result["help"])), r"[\u3400-\u9fff]")

    def test_only_session_starts_require_motion_confirmation(self):
        tool = self.card.get_tool()
        schema = tool["inputSchema"]
        confirm = schema["properties"]["confirm"]
        self.assertEqual(confirm["type"], "boolean")
        self.assertNotIn("default", confirm)
        self.assertNotIn("confirm", tool["configSchema"]["properties"])
        self.assertNotIn("confirm", schema["required"])
        starts = {"start_recording", "play_recording"}
        for action, spec in schema["x-action-params"].items():
            self.assertEqual("confirm" in spec["params"], action in starts)
            if action in starts:
                self.assertEqual(spec["required"], ["confirm"])
        condition = next(rule for rule in schema["allOf"] if "confirm" in rule["then"]["required"])
        self.assertEqual(set(condition["if"]["properties"]["action"]["enum"]), starts)
        self.assertIs(condition["then"]["properties"]["confirm"]["const"], True)

    def test_unconfirmed_starts_never_contact_the_worker(self):
        self.card.robot = Mock(wraps=self.vendor)
        self.call("config", resource_key="demo-1", confirm=True)
        for action in ("start_recording", "play_recording"):
            for args in ({}, {"confirm": False}, {"confirm": None}, {"confirm": "true"},
                         {"confirm": 1}, {"confirm": []}, {"confirm": {}}, {"confirm_delete": True}):
                with self.subTest(action=action, args=args):
                    result = self.call(action, **args)
                    self.assertEqual(result["state"], "rejected")
                    self.assertEqual(result["code"], "CONFIRM_REQUIRED")
                    self.assertIs(result["accepted"], False)
                    self.assertNotIn("action_id", result)
        self.assertIsNone(self.call("info")["session"])
        self.assertEqual(self.card.robot.mock_calls, [])
        self.link.reserve_teaching.assert_not_called()

    def test_confirmation_is_per_call_and_does_not_gate_save_or_stop(self):
        self.assertTrue(self.call("start_recording", confirm=True)["accepted"])
        self.assertTrue(self.call("finish_and_save_recording")["accepted"])
        self.assertEqual(self.call("play_recording", resource_key="demo-1")["code"], "CONFIRM_REQUIRED")
        self.assertTrue(self.call("play_recording", resource_key="demo-1", confirm=True)["accepted"])
        self.assertTrue(self.call("stop_playback")["accepted"])
        self.assertEqual(self.vendor.writes, ["record", "save", ("play", "demo-1"), ("stop", "demo-1")])

    def test_gear_detection_returns_current_options_without_selecting_first(self):
        self.assertEqual(self.call("start")["state"], "ready")
        field = self.card.get_tool()["configSchema"]["properties"]["resource_key"]
        self.assertEqual(field["x-options-action"], "list_recordings")
        fresh = self.call(field["x-options-action"])
        options = fresh["options"]["resource_key"]
        self.assertEqual([item["const"] for item in options], ["demo-1"])
        self.assertEqual(options[0]["title"], "demo-1")
        self.assertEqual(self.card.get_tool()["configSchema"]["properties"]["resource_key"]["oneOf"], options)
        self.assertFalse(self.call("play_recording", confirm=True)["accepted"])
        self.call("list_recordings")
        self.tools_changed.set.assert_called_once_with()
        self.vendor.records.clear()
        self.assertEqual(self.call("list_recordings")["count"], 0)
        self.assertEqual(self.tools_changed.set.call_count, 2)
        self.assertEqual(self.call("stop")["state"], "idle")
        self.assertEqual(self.vendor.writes, [])

    def test_start_warms_playback_only_without_selecting_or_authorizing_edits(self):
        with patch("action_recording.Thread") as launch:
            self.bundle.start_all()
            launch.return_value.start.assert_called_once()
            launch.call_args.kwargs["target"]()
        props = self.card.get_tool()["inputSchema"]["properties"]
        self.assertEqual(props["resource_key"]["enum"], ["", "demo-1"])
        self.assertNotIn("enum", props["target_recording"])
        self.tools_changed.set.assert_called_once_with()
        self.assertFalse(self.call("play_recording", confirm=True)["accepted"])
        self.assertEqual(self.vendor.writes, [])

    def test_late_startup_read_cannot_replace_detected_edit_choices(self):
        self.vendor.list_recordings = Mock(wraps=self.vendor.list_recordings)
        with patch("action_recording.Thread") as launch:
            self.bundle.start_all()
            self.call("list_recordings")
            launch.call_args.kwargs["target"]()
        self.vendor.list_recordings.assert_called_once_with()
        self.tools_changed.set.assert_called_once_with()
        props = self.card.get_tool()["inputSchema"]["properties"]
        self.assertEqual(props["target_recording"]["enum"], ["", "友好问候"])

    def test_playback_and_edit_choices_show_user_names_and_keep_edit_identity(self):
        self.vendor.records = [{"resource_key": "问好", "name": "问好_1234_15.csv", "timestamp": 1234, "duration": 15}]
        response = self.call("list_recordings")
        choice = {"const": "问好", "title": "问好"}
        self.assertEqual(response["options"]["resource_key"], [choice])
        tool = self.card.get_tool()
        self.assertEqual(tool["configSchema"]["properties"]["resource_key"]["oneOf"], [choice])
        schema = tool["inputSchema"]
        field = schema["properties"]["resource_key"]
        self.assertEqual(field["enum"], ["", "问好"])
        self.assertEqual(field["oneOf"][1], choice)
        target = schema["properties"]["target_recording"]
        edit_choice = {"const": "问好_1234_15.csv", "title": "问好"}
        self.assertEqual(response["options"]["target_recording"], [edit_choice])
        self.assertEqual(target["enum"], ["", edit_choice["const"]])
        self.assertEqual(target["oneOf"][1:], [edit_choice])

    def test_teaching_holds_body_until_owner_confirms_save(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(schema["x-resource"], BODY)
        self.assertEqual(set(schema["x-completion"]["actions"]), {"start_recording", "play_recording"})
        self.assertGreater(schema["x-completion"]["timeout"], 300)
        start = self.call("start_recording", confirm=True)
        token = start["action_id"]
        self.assertEqual(marked_strings(start), [token])
        self.link.reserve_teaching.assert_called_once_with(token)
        self.bundle.action_response_sent(token)
        info = self.call("info")
        self.assertEqual(info["running_action_id"], token)
        self.assertEqual(marked_strings(info), [])
        self.assertFalse(self.call("finish_and_save_recording", instance="other")["accepted"])
        self.assertFalse(self.call("confirm_session_ended")["accepted"])
        self.card._notify.assert_not_called()
        self.link.release_teaching.assert_not_called()
        result = self.call("finish_and_save_recording")
        self.assertEqual(result["state"], "saved")
        self.assertNotIn("action_id", result)
        self.assertNotIn("_catalog", result)
        props = self.bundle.get_all_tools()[0]["inputSchema"]["properties"]
        self.assertEqual(props["resource_key"]["enum"], ["", "demo-1", "unnamed"])
        self.assertEqual(props["target_recording"]["enum"][-1], "unnamed_1234_15.csv")
        self.tools_changed.set.assert_called_once_with()
        self.assertTrue(self.notified.wait(1))
        self.card._notify.assert_called_once_with(token, "completed", result, "action_recording",
                                                retries=2, verify_ack=True)
        self.link.release_teaching.assert_called_once_with(token)
        self.assertIsNone(self.call("info")["running_action_id"])

    def test_teaching_rejection_never_registers_a_pending_action(self):
        self.link.reserve_teaching.return_value = False
        self.assertFalse(self.call("start_recording", confirm=True)["accepted"])
        self.assertEqual(self.vendor.writes, [])
        self.link.release_teaching.assert_not_called()
        self.link.reserve_teaching.return_value = True
        self.vendor.start_recording = Mock(return_value={"accepted": False})
        rejected = self.call("start_recording", confirm=True)
        self.assertNotIn("action_id", rejected)
        self.link.release_teaching.assert_called_once_with(self.link.reserve_teaching.call_args.args[0])
        self.assertIsNone(self.call("info")["session"])

    def test_save_racing_start_response_delivers_one_terminal_event(self):
        start = self.call("start_recording", confirm=True)
        self.vendor.finish_recording = Mock(side_effect=[{"accepted": False},
                                                        {"accepted": True, "save_confirmed": True}])
        self.assertFalse(self.call("finish_and_save_recording")["accepted"])
        self.link.release_teaching.assert_not_called()
        self.assertTrue(self.call("finish_and_save_recording")["save_confirmed"])
        self.card._notify.assert_not_called()
        self.bundle.action_response_sent(start["action_id"])
        self.bundle.action_response_sent(start["action_id"])
        self.assertTrue(self.notified.wait(1))
        self.card._notify.assert_called_once()
        self.assertEqual(self.card._notify.call_args.args[:2], (start["action_id"], "completed"))

    def test_pending_save_never_releases_body_or_renames_until_operator_recovery(self):
        start = self.call("start_recording", recording_name="问好", confirm=True)
        self.bundle.action_response_sent(start["action_id"])
        self.vendor.finish_recording = Mock(return_value={"accepted": True, "status": 200, "save_confirmed": False})
        self.vendor.rename_saved = Mock()
        result = self.call("finish_and_save_recording")
        self.assertEqual(result["state"], "unknown")
        self.assertFalse(result["execution_confirmed"])
        self.assertFalse(self.call("finish_and_save_recording")["accepted"])
        self.vendor.finish_recording.assert_called_once_with(frozenset())
        self.vendor.rename_saved.assert_not_called()
        self.link.release_teaching.assert_not_called()
        self.card._notify.assert_not_called()
        self.assertFalse(self.call("confirm_session_ended", instance="other")["accepted"])
        self.assertEqual(self.call("confirm_session_ended")["state"], "idle")
        self.assertTrue(self.notified.wait(1))
        self.assertEqual(self.card._notify.call_args.args[:2], (start["action_id"], "cancelled"))
        self.link.release_teaching.assert_called_once_with(start["action_id"])

    def test_teaching_timeout_is_not_proof_of_stop(self):
        token = self.call("start_recording", confirm=True)["action_id"]
        with patch("action_recording.RECORDING_TIMEOUT", 0):
            self.bundle.action_response_sent(token)
            self.assertTrue(self.notified.wait(1))
        self.assertEqual(self.card._notify.call_args.args[:2], (token, "error"))
        self.assertTrue(self.call("info")["result_unknown"])
        self.link.release_teaching.assert_not_called()
        self.assertEqual(self.call("confirm_session_ended")["state"], "idle")
        self.link.release_teaching.assert_called_once_with(token)
        self.card._notify.assert_called_once()

    def test_delete_by_display_name_rejects_stale_selection_after_name_reuse(self):
        self.vendor.delete_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True})
        self.vendor.records = [{"resource_key": "test3", "name": "test3_1234_15.csv", "timestamp": 1234, "duration": 15}]
        self.call("list_recordings")
        old = self.card.get_tool()["inputSchema"]["properties"]["target_recording"]["oneOf"][1]
        self.vendor.records[0] = dict(self.vendor.records[0], name="test3_5678_15.csv", timestamp=5678)
        new = self.call("list_recordings")["options"]["target_recording"][0]
        self.assertEqual((old["title"], new["title"]), ("test3", "test3"))
        self.assertFalse(self.call("delete_recording", target_recording=old["const"], confirm_delete=True)["accepted"])
        self.vendor.delete_recording.assert_not_called()
        self.assertTrue(self.call("delete_recording", target_recording=new["const"], confirm_delete=True)["accepted"])
        self.vendor.delete_recording.assert_called_once_with(self.vendor.records[0])

    def _observe(self, receipt, *samples, timeout=5):
        done = Event()
        self.card._notify.side_effect = lambda *args, **kwargs: done.set()
        self.vendor.playback_info = Mock(side_effect=samples)
        with patch("action_recording.PLAYBACK_POLL", 0.001), patch("action_recording.PLAYBACK_TIMEOUT", timeout):
            self.bundle.action_response_sent(receipt["action_id"])
            self.assertTrue(done.wait(1), "no playback completion")
        self.assertEqual(self.vendor.playback_info.call_count, len(samples))
        action_id, status, result, tool = self.card._notify.call_args.args
        self.assertEqual((action_id, tool), (receipt["action_id"], "action_recording"))
        return status, result

    def test_matching_native_end_releases_session_and_same_key_replay_ignores_old_result(self):
        first = self.call("play_recording", confirm=True, resource_key="demo-1")
        self.assertNotIn("_playback_after_ms", first)
        self.assertFalse(first["execution_confirmed"])
        self.card._notify.assert_not_called()
        self.assertFalse(self.call("confirm_session_ended")["accepted"])
        running = dict(END, is_playing=True, finish_time_ms=0, finish_reason=0)
        status, result = self._observe(first, None, dict(END, resource_name=""), dict(END, task_type=3),
                                       dict(END, start_time_ms=500), dict(END, resource_name="other"),
                                       running, dict(END, start_time_ms=1250), END)
        self.assertEqual(status, "completed")
        self.assertTrue(result["execution_confirmed"])
        self.assertIsNone(self.call("info")["session"])
        second = self.call("play_recording", confirm=True, resource_key="demo-1")
        self.assertNotEqual(first["action_id"], second["action_id"])
        self.bundle.action_response_sent(first["action_id"])
        status, _ = self._observe(second, END, dict(END, start_time_ms=4200, finish_time_ms=6200))
        self.assertEqual(status, "completed")
        self.assertEqual(self.card._notify.call_count, 2)
        self.assertEqual(self.call("info")["last_playback"]["finish_time_ms"], 6200)
        self.vendor.records.append(dict(self.vendor.records[0], resource_key="other", name="other_1_2.csv"))
        self.assertTrue(self.call("play_recording", confirm=True, resource_key="other")["accepted"])
        self.assertEqual(self.vendor.writes, [("play", "demo-1")] * 2 + [("play", "other")])

    def test_failure_is_not_success_and_timeout_never_automatically_unlocks(self):
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        status, result = self._observe(receipt, dict(END, finish_reason=3))
        self.assertEqual(status, "error")
        self.assertFalse(result["execution_confirmed"])
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        status, result = self._observe(receipt, timeout=0)
        self.assertEqual((status, result["state"]), ("error", "unknown"))
        self.assertFalse(self.call("play_recording", confirm=True, resource_key="demo-1")["accepted"])
        self.assertTrue(self.call("info")["result_unknown"])
        self.assertEqual(self.call("confirm_session_ended")["state"], "idle")

    def test_named_teaching_uses_the_name_from_start_only_after_save(self):
        named = {"resource_key": "挥手问好", "name": "挥手问好_1234_15.csv", "timestamp": 1234, "duration": 15}
        self.vendor.rename_saved = Mock(return_value={"accepted": True, "catalog_confirmed": True,
                                                       "_catalog": [*self.vendor.records, named]})
        schema = self.card.get_tool()["inputSchema"]
        self.assertIn("recording_name", schema["x-action-params"]["start_recording"]["params"])
        result = self.call("start_recording", confirm=True, recording_name=" 挥手问好 ")
        self.assertNotIn("_baseline", result)
        self.assertEqual(self.call("info")["recording_name"], "挥手问好")
        self.assertFalse(self.call("finish_and_save_recording", instance="other")["accepted"])
        self.vendor.rename_saved.assert_not_called()
        result = self.call("finish_and_save_recording", recording_name="wrong")
        self.vendor.rename_saved.assert_called_once_with("挥手问好", frozenset())
        self.assertEqual(result["recording_name"], "挥手问好")
        self.assertNotIn("_catalog", result)
        self.assertNotIn("_catalog", result["naming"])
        self.tools_changed.set.assert_called_once_with()
        props = self.bundle.get_all_tools()[0]["inputSchema"]["properties"]
        self.assertEqual(props["resource_key"]["enum"], ["", "demo-1", "挥手问好"])
        self.assertEqual(props["target_recording"]["enum"], ["", "友好问候", named["name"]])
        self.assertEqual(self.vendor.writes, ["record", "save"])

    def test_invalid_names_and_failed_rename_do_not_cause_extra_writes(self):
        for name in ("   ", "UNNAMED", "../x", "a\\b", "a\n名", "名" * 33, True):
            self.assertFalse(self.call("start_recording", confirm=True, recording_name=name)["accepted"])
        self.vendor.rename_saved = Mock(side_effect=TimeoutError("timeout"))
        self.call("list_recordings")
        self.call("start_recording", confirm=True, recording_name="问好")
        result = self.call("finish_and_save_recording")
        self.assertTrue(result["accepted"])
        self.assertIsNone(result["naming"]["accepted"])
        self.assertNotIn("recording_name", result)
        self.assertNotIn("_catalog", result)
        self.assertNotIn("enum", self.card.get_tool()["inputSchema"]["properties"]["resource_key"])
        self.assertFalse(self.call("finish_and_save_recording")["accepted"])
        self.assertEqual(self.vendor.writes, ["record", "save"])

    def test_delete_requires_its_own_selection_and_explicit_true_and_clears_stale_choices(self):
        self.vendor.delete_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True,
                                                           "_catalog": []})
        self.call("config", resource_key="demo-1")
        self.call("list_recordings")
        prop = self.card.get_tool()["inputSchema"]["properties"]["target_recording"]
        self.assertEqual(prop["enum"], ["", "友好问候"])
        for confirm in (False, 1, "true", None):
            self.assertFalse(self.call("delete_recording", target_recording="友好问候",
                                       confirm_delete=confirm)["accepted"])
        for target in ("", "demo-1", ["友好问候"], "../x"):
            self.assertFalse(self.call("delete_recording", target_recording=target, confirm_delete=True)["accepted"])
        self.vendor.delete_recording.assert_not_called()
        args = {"target_recording": "友好问候", "confirm_delete": True}
        deleted = self.call("delete_recording", **args)
        self.assertEqual(deleted["state"], "deleted")
        self.assertNotIn("_catalog", deleted)
        self.call("config", resource_key="demo-1")
        self.assertIsNone(self.call("info")["selected_resource_key"])
        tool = self.bundle.get_all_tools()[0]
        for field in ("resource_key", "target_recording"):
            self.assertEqual(tool["inputSchema"]["properties"][field]["enum"], [""])
        self.assertEqual(tool["configSchema"]["properties"]["resource_key"]["oneOf"], [])
        self.assertFalse(self.call("delete_recording", **args)["accepted"])
        self.vendor.delete_recording.assert_called_once_with(self.vendor.records[0])

    def test_delete_then_rename_publish_remaining_choices_without_another_read(self):
        keep = dict(self.vendor.records[0], resource_key="test2", name="test2_1_2.csv")
        self.vendor.records.append(keep)
        self.call("list_recordings")
        self.call("config", resource_key="test2")
        self.tools_changed.reset_mock()
        self.vendor.list_recordings = Mock(side_effect=AssertionError("unexpected extra read"))
        self.vendor.delete_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True,
                                                           "_catalog": [keep]})
        self.call("delete_recording", target_recording="友好问候", confirm_delete=True)
        self.tools_changed.set.assert_called_once_with()
        tool = self.bundle.get_all_tools()[0]
        self.assertEqual(tool["inputSchema"]["properties"]["resource_key"]["enum"], ["", "test2"])
        self.assertEqual(tool["configSchema"]["properties"]["resource_key"]["oneOf"],
                         [{"const": "test2", "title": "test2"}])
        self.assertEqual(self.call("info")["selected_resource_key"], "test2")
        renamed = dict(keep, resource_key="问好", name="问好_1_2.csv")
        self.vendor.rename_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True,
                                                           "_catalog": [renamed]})
        result = self.call("rename_recording", target_recording=keep["name"], recording_name="问好")
        self.assertEqual(result["state"], "renamed")
        self.assertNotIn("_catalog", result)
        props = self.bundle.get_all_tools()[0]["inputSchema"]["properties"]
        self.assertEqual(props["resource_key"]["enum"], ["", "问好"])
        self.assertEqual(props["target_recording"]["oneOf"][1:], [{"const": renamed["name"], "title": "问好"}])
        self.assertIsNone(self.call("info")["selected_resource_key"])
        self.assertEqual(self.tools_changed.set.call_count, 2)
        self.vendor.list_recordings.assert_not_called()

    def test_edits_blocked_during_session_and_rename_uses_detected_item(self):
        self.vendor.rename_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True})
        self.vendor.delete_recording = Mock()
        self.call("list_recordings")
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        args = {"target_recording": "友好问候", "recording_name": "新名字"}
        self.assertFalse(self.call("rename_recording", **args)["accepted"])
        self.assertFalse(self.call("delete_recording", target_recording="友好问候", confirm_delete=True)["accepted"])
        self.vendor.delete_recording.assert_not_called()
        self.call("stop_playback")
        self.assertFalse(self.call("rename_recording", **args)["accepted"])
        status, result = self._observe(receipt, dict(END, finish_reason=2))
        self.assertEqual(status, "cancelled")
        self.assertFalse(result["execution_confirmed"])
        self.assertEqual(self.call("rename_recording", **args)["state"], "renamed")
        self.vendor.rename_recording.assert_called_once_with(self.vendor.records[0], "新名字")

    def test_selection_and_stop_belong_to_originating_instance(self):
        self.assertTrue(self.call("config", resource_key="demo-1")["adapter_ok"])
        self.assertFalse(self.call("play_recording", confirm=True, instance="other")["accepted"])
        self.assertTrue(self.call("play_recording", confirm=True)["accepted"])
        self.assertFalse(self.call("start_recording", confirm=True)["accepted"])
        self.assertFalse(self.call("stop_playback", instance="other")["accepted"])
        self.call("config", resource_key="")
        self.call("stop")
        self.assertTrue(self.call("stop_playback")["accepted"])
        self.assertEqual(self.vendor.writes, [("play", "demo-1"), ("stop", "demo-1")])
        self.assertFalse(self.call("stop_playback")["accepted"])

    def test_tool_level_settings_apply_to_canvas_instance(self):
        self.assertTrue(self.call("config", instance="", resource_key="demo-1")["adapter_ok"])
        self.assertTrue(self.call("play_recording", confirm=True, instance="canvas-card")["accepted"])
        self.assertFalse(self.call("stop_playback", instance="other-card")["accepted"])

    def test_deleted_selection_yields_vendor_rejection_and_allows_recording(self):
        self.call("config", resource_key="demo-1")
        self.vendor.records.clear()
        self.assertFalse(self.call("play_recording", confirm=True)["accepted"])
        self.assertTrue(self.call("start_recording", confirm=True)["accepted"])
        self.assertFalse(self.call("finish_and_save_recording", instance="other")["accepted"])
        self.assertTrue(self.call("finish_and_save_recording")["accepted"])
        self.assertEqual(self.vendor.writes, ["record", "save"])

    def test_lost_reply_does_not_retry_or_stop_someone_elses_recording(self):
        def lost_reply():
            self.vendor.writes.append("record")
            raise TimeoutError("lost response")

        self.vendor.start_recording = lost_reply
        receipt = self.call("start_recording", confirm=True)
        self.assertIsNone(receipt["accepted"])
        self.bundle.action_response_sent(receipt["action_id"])
        self.assertTrue(self.call("info")["result_unknown"])
        self.assertFalse(self.call("start_recording", confirm=True)["accepted"])
        self.assertFalse(self.call("finish_and_save_recording")["accepted"])
        self.assertFalse(self.call("confirm_session_ended", instance="other")["accepted"])
        self.link.release_teaching.assert_not_called()
        self.call("confirm_session_ended")
        self.assertTrue(self.notified.wait(1))
        self.assertEqual(self.card._notify.call_args.args[:2], (receipt["action_id"], "cancelled"))
        self.link.release_teaching.assert_called_once_with(receipt["action_id"])
        self.assertEqual(self.vendor.writes, ["record"])
        self.assertIsNone(self.call("info")["session"])

    def test_concurrent_writes_are_rejected_instead_of_queued(self):
        entered, release = Event(), Event()
        def start():
            self.vendor.writes.append("record")
            entered.set()
            release.wait(2)
            return {"accepted": True}

        self.vendor.start_recording = start
        caller = Thread(target=lambda: self.call("start_recording", confirm=True))
        caller.start()
        try:
            self.assertTrue(entered.wait(2))
            self.assertFalse(self.call("play_recording", confirm=True, resource_key="demo-1")["accepted"])
            self.assertEqual(self.call("start")["state"], "ready")
        finally:
            release.set()
            caller.join()
        self.assertEqual(self.vendor.writes, ["record"])


if __name__ == "__main__":
    unittest.main()

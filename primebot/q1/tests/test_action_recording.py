"""Core contract and session regressions. No ROS or hardware access."""
from pathlib import Path
import sys
from threading import Event, Thread
import time
import unittest
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1.parents[1]))
sys.path.insert(0, str(Q1))

from action_recording import ActionRecordingCard
from common.vendor_runtime import DriverBundle, marked_strings
from preset_postures import BODY
from vendor_link import VendorLink


END = {"resource_name": "demo-1", "task_type": 4, "is_playing": False,
       "start_time_ms": 1200, "finish_time_ms": 3200, "finish_reason": 4}


class Vendor:
    def __init__(self):
        self.records = [{"resource_key": "demo-1", "name": "demo-1_1_2.csv", "timestamp": 1, "duration": 2}]
        self.writes = []

    def list_recordings(self):
        return list(self.records)

    def start_recording(self, name=""):
        self.writes.append("record")
        return {"accepted": True, "code": 0, "status": 1, "_baseline": frozenset()}

    def abort_capture(self):
        self.writes.append("abort_capture")
        return {"accepted": True, "code": 0, "status": 1}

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
        self.card = ActionRecordingCard(0, motion_link=self.link, robot=self.vendor)
        self.notified = Event()
        self.card._notify = Mock(side_effect=lambda *args, **kwargs: self.notified.set())
        self.bundle = DriverBundle([self.card])
        self.addCleanup(self.bundle.stop_all)

    def call(self, action, instance="test", **args):
        return self.bundle.dispatch("action_recording", {"action": action, "instance_id": instance, **args})

    def test_action_menu_and_manual_name_fields_do_not_change_with_library(self):
        tool = self.card.get_tool()
        schema = tool["inputSchema"]
        props = schema["properties"]
        self.assertEqual(set(props["action"]["enum"]), set(schema["x-action-params"]))
        default = tool["configSchema"]["properties"]["resource_key"]
        self.assertNotIn("x-sensitive", default)
        self.assertNotEqual(default.get("format"), "password")
        for field in (props["resource_key"], props["target_recording"], props["recording_name"],
                      tool["configSchema"]["properties"]["resource_key"]):
            self.assertEqual(field["type"], "string")
            self.assertTrue({"oneOf", "enum", "x-options-action"}.isdisjoint(field))
        self.assertNotRegex(str(tool), r"[\u3400-\u9fff]")
        for records in (self.vendor.records, []):
            with self.subTest(records=records):
                self.vendor.records = records
                result = self.call("list_recordings")
                self.assertEqual(result, {"state": "ready", "recordings": records, "count": len(records)})
                self.assertEqual(self.card.get_tool(), tool)
                self.assertFalse(self.call("play_recording", confirm=True)["accepted"])
        self.assertEqual(self.vendor.writes, [])

    def test_non_object_arguments_are_rejected_before_dispatch(self):
        self.card.robot = Mock(wraps=self.vendor)
        for action in self.card.get_tool()["inputSchema"]["properties"]["action"]["enum"]:
            for args in (None, [], "invalid", 42):
                with self.subTest(action=action, args=args):
                    result = self.card.dispatch(action, args)
                    self.assertEqual(result["state"], "rejected")
                    self.assertIs(result["accepted"], False)
        self.assertEqual(self.card.robot.mock_calls, [])
        self.link.reserve_teaching.assert_not_called()

    def test_only_session_starts_require_motion_confirmation(self):
        tool = self.card.get_tool()
        schema = tool["inputSchema"]
        confirm = schema["properties"]["confirm"]
        self.assertEqual(confirm["type"], "boolean")
        self.assertEqual(confirm["enum"], [False, True])
        self.assertNotIn("default", confirm)
        self.assertEqual(schema["properties"]["confirm_delete"]["enum"], [False, True])
        self.assertNotIn("confirm", tool["configSchema"]["properties"])
        self.assertNotIn("confirm", schema["required"])
        starts = {"start_recording", "play_recording", "play_replay", "start_replay", "switch_replay_mode"}
        for action, spec in schema["x-action-params"].items():
            self.assertEqual("confirm" in spec["params"], action in starts)
            if action == "switch_replay_mode":
                self.assertEqual(spec["required"], ["replay_mode", "confirm"])
            elif action in starts:
                self.assertEqual(spec["required"], ["confirm"])
        condition = next(rule for rule in schema["allOf"] if "confirm" in rule["then"]["required"])
        self.assertEqual(set(condition["if"]["properties"]["action"]["enum"]), starts)
        self.assertIs(condition["then"]["properties"]["confirm"]["const"], True)

    def test_unconfirmed_starts_never_contact_the_worker(self):
        self.card.robot = Mock(wraps=self.vendor)
        self.call("config", resource_key="demo-1", confirm=True)
        for action in ("start_recording", "play_recording", "play_replay", "start_replay", "switch_replay_mode"):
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

    def test_start_does_not_read_the_library(self):
        self.vendor.list_recordings = Mock()
        with patch("action_recording.Thread") as launch:
            self.bundle.start_all()
            launch.assert_not_called()
        self.assertEqual(self.call("start")["state"], "ready")
        self.assertEqual(self.call("stop")["state"], "idle")
        self.vendor.list_recordings.assert_not_called()

    def test_typed_name_overrides_default_and_invalid_inputs_never_play_it(self):
        self.call("config", resource_key="demo-1")
        self.vendor.records.append(dict(self.vendor.records[0], resource_key="问好", name="问好_1_2.csv"))
        self.vendor.play_recording = Mock(wraps=self.vendor.play_recording)
        for key in (" ", " demo-1", "demo-1 ", "../demo-1", "dir\\demo-1", "demo-1_1_2.csv", ["demo-1"]):
            with self.subTest(key=key):
                self.assertFalse(self.call("play_recording", resource_key=key, confirm=True)["accepted"])
        self.vendor.play_recording.assert_not_called()
        self.assertFalse(self.call("play_recording", resource_key="DEMO-1", confirm=True)["accepted"])
        self.assertTrue(self.call("play_recording", resource_key="问好", confirm=True)["accepted"])
        self.assertEqual(self.vendor.writes, [("play", "问好")])

    def test_manual_default_can_reference_a_recording_added_since_last_query(self):
        self.call("list_recordings")
        self.vendor.records.append(dict(self.vendor.records[0], resource_key="Wave", name="Wave_1_2.csv"))
        for key in (" ", " Wave", "Wave ", "Wave_1_2.csv", "../Wave"):
            with self.subTest(key=key):
                self.assertFalse(self.call("config", resource_key=key)["adapter_ok"])
        self.assertTrue(self.call("config", resource_key="Wave")["adapter_ok"])
        self.assertTrue(self.call("play_recording", resource_key="", confirm=True)["accepted"])
        self.assertEqual(self.vendor.writes, [("play", "Wave")])

    def test_missing_instance_default_never_plays_a_different_shared_recording(self):
        self.call("config", instance="", resource_key="demo-1")
        self.call("config", resource_key="removed")
        self.call("list_recordings")
        self.assertFalse(self.call("play_recording", confirm=True)["accepted"])
        self.assertEqual(self.vendor.writes, [])

    def test_teaching_holds_body_until_owner_confirms_save(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(schema["x-resource"], BODY)
        self.assertEqual(set(schema["x-completion"]["actions"]), {"start_recording", "play_recording", "play_replay"})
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
        self.assertEqual(self.card.get_tool()["inputSchema"], schema)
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
        self.assertTrue(self.call("info")["body_control_reserved"])
        self.assertIn("confirm_session_ended", self.call("info")["message"])
        self.assertEqual(self.call("stop")["state"], "rejected")
        self.link.release_teaching.assert_not_called()
        self.assertEqual(self.call("confirm_session_ended")["state"], "idle")
        self.assertFalse(self.call("info")["body_control_reserved"])
        self.link.release_teaching.assert_called_once_with(token)
        self.card._notify.assert_called_once()

    def test_delete_checks_last_observed_version_and_rejects_old_filenames(self):
        self.vendor.delete_recording = Mock(return_value={"accepted": False})
        self.vendor.records = [{"resource_key": "test3", "name": "test3_1234_15.csv", "timestamp": 1234, "duration": 15}]
        old = self.call("list_recordings")["recordings"][0]
        self.vendor.records[0] = dict(old, name="test3_5678_15.csv", timestamp=5678)
        self.assertFalse(self.call("delete_recording", target_recording=old["name"], confirm_delete=True)["accepted"])
        self.vendor.delete_recording.assert_not_called()
        self.call("delete_recording", target_recording="test3", confirm_delete=True)
        self.vendor.delete_recording.assert_called_once_with("test3", expected=old)
        self.call("list_recordings")
        self.call("delete_recording", target_recording="test3", confirm_delete=True)
        self.vendor.delete_recording.assert_called_with("test3", expected=self.vendor.records[0])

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

    def test_playback_blocks_shared_link_motion_until_stop_is_confirmed(self):
        link = VendorLink(93)
        link._ready, link._conn = True, Mock()
        self.card._motion_link = link
        # Only the child idle probe is stubbed. Other cards call the real link.
        with patch.object(link, "request", return_value={"body_idle": True}) as probe:
            receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
            probe.assert_called_once_with("reserve_teaching", receipt["action_id"], 1.0)
        for kind, payload in (("motion", ("wave", "m")), ("stop_motion", None),
                              ("locomotion", ("move", {}))):
            with self.subTest(kind=kind):
                self.assertEqual(link.request(kind, payload, .1)["state"], "busy")
        self.assertTrue(self.call("stop_playback")["accepted"])
        self.assertEqual(link.request("motion", ("wave", "m"), .1)["state"], "busy")
        link._conn.send.assert_not_called()
        status, _ = self._observe(receipt, dict(END, finish_reason=2))
        self.assertEqual(status, "cancelled")
        with patch.object(link, "request", return_value={"body_idle": True}):
            self.assertTrue(link.reserve_teaching("next"))
        link.release_teaching("next")

    def test_external_stop_releases_only_the_matching_playback_without_claiming_completion(self):
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        running = dict(END, is_playing=True, finish_time_ms=0, finish_reason=0)
        stopped = dict(END, finish_reason=2)
        status, result = self._observe(receipt, running, dict(stopped, resource_name="other"),
                                       dict(stopped, start_time_ms=1100), dict(stopped, task_type=3), stopped)
        self.assertEqual((status, result["state"]), ("cancelled", "stopped"))
        self.assertFalse(result["execution_confirmed"])
        self.assertEqual(result["finish_reason"], 2)
        self.link.release_teaching.assert_called_once_with(receipt["action_id"])
        info = self.call("info")
        self.assertFalse(info["body_control_reserved"])
        self.assertFalse(info["result_unknown"])
        self.assertIsNone(info["session"])
        self.assertTrue(self.call("play_recording", confirm=True, resource_key="demo-1")["accepted"])
        self.assertEqual(self.vendor.writes, [("play", "demo-1")] * 2)

    def test_firmware_stop_after_lost_stop_reply_resolves_the_original_action(self):
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        self.vendor.stop_playback = Mock(side_effect=TimeoutError("lost stop reply"))
        self.assertEqual(self.call("stop")["state"], "unknown")
        self.link.release_teaching.assert_not_called()
        status, result = self._observe(receipt, dict(END, finish_reason=2))
        self.assertEqual((status, result["state"]), ("cancelled", "stopped"))
        self.assertFalse(result["execution_confirmed"])
        self.vendor.stop_playback.assert_called_once_with("demo-1")
        self.link.release_teaching.assert_called_once_with(receipt["action_id"])

    def test_stop_acknowledgement_cannot_make_an_unknown_end_reason_safe(self):
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        self.assertTrue(self.call("stop_playback")["accepted"])
        status, result = self._observe(receipt, dict(END, finish_reason=999))
        self.assertEqual((status, result["state"]), ("error", "unknown"))
        self.link.release_teaching.assert_not_called()
        self.assertEqual(self.call("confirm_session_ended")["state"], "idle")
        self.link.release_teaching.assert_called_once_with(receipt["action_id"])

    def test_playback_checks_body_before_dispatch_and_releases_on_rejection(self):
        self.vendor.play_recording = Mock(return_value={"accepted": False})
        self.link.reserve_teaching.return_value = False
        self.assertFalse(self.call("play_recording", resource_key="demo-1", confirm=True)["accepted"])
        self.vendor.play_recording.assert_not_called()
        self.link.release_teaching.assert_not_called()
        self.link.reserve_teaching.return_value = True
        rejected = self.call("play_recording", resource_key="demo-1", confirm=True)
        self.assertNotIn("action_id", rejected)
        self.assertIsNone(self.call("info")["session"])
        self.link.release_teaching.assert_called_once_with(self.link.reserve_teaching.call_args.args[0])

    def test_lost_playback_reply_keeps_body_until_owner_recovers(self):
        self.vendor.play_recording = Mock(side_effect=TimeoutError("lost reply"))
        receipt = self.call("play_recording", resource_key="demo-1", confirm=True)
        token = self.link.reserve_teaching.call_args.args[0]
        self.assertEqual(receipt["state"], "unknown")
        self.assertNotIn("action_id", receipt)
        self.assertFalse(self.call("confirm_session_ended", instance="other")["accepted"])
        self.assertFalse(self.call("start_recording", confirm=True)["accepted"])
        self.link.release_teaching.assert_not_called()
        self.assertEqual(self.call("confirm_session_ended")["state"], "idle")
        self.call("confirm_session_ended")
        self.link.release_teaching.assert_called_once_with(token)
        self.vendor.play_recording.assert_called_once_with("demo-1")
        self.card._notify.assert_not_called()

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
        self.link.release_teaching.assert_called_once_with(first["action_id"])
        second = self.call("play_recording", confirm=True, resource_key="demo-1")
        self.assertNotEqual(first["action_id"], second["action_id"])
        self.bundle.action_response_sent(first["action_id"])
        self.link.release_teaching.assert_called_once_with(first["action_id"])
        status, _ = self._observe(second, END, dict(END, start_time_ms=4200, finish_time_ms=6200))
        self.assertEqual(status, "completed")
        self.link.release_teaching.assert_called_with(second["action_id"])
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
        self.link.release_teaching.assert_called_once_with(receipt["action_id"])
        self.link.release_teaching.reset_mock()
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        status, result = self._observe(receipt, timeout=0)
        self.assertEqual((status, result["state"]), ("error", "unknown"))
        self.assertFalse(self.call("play_recording", confirm=True, resource_key="demo-1")["accepted"])
        self.assertTrue(self.call("info")["result_unknown"])
        self.assertFalse(self.call("confirm_session_ended", instance="other")["accepted"])
        self.link.release_teaching.assert_not_called()
        self.assertEqual(self.call("confirm_session_ended")["state"], "idle")
        self.link.release_teaching.assert_called_once_with(receipt["action_id"])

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
        self.assertEqual(self.card.get_tool()["inputSchema"], schema)
        self.vendor.rename_recording = Mock(return_value={"accepted": False})
        self.call("rename_recording", target_recording="挥手问好", recording_name="Wave")
        self.vendor.rename_recording.assert_called_once_with("挥手问好", "Wave", expected=named)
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

    def test_direct_delete_requires_its_own_name_and_explicit_true(self):
        self.vendor.delete_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True,
                                                           "_catalog": []})
        self.call("config", resource_key="demo-1")
        self.assertFalse(self.call("delete_recording", confirm_delete=True)["accepted"])
        for confirm in (False, 1, "true", None):
            self.assertFalse(self.call("delete_recording", target_recording="demo-1",
                                       confirm_delete=confirm)["accepted"])
        for target in ("", " ", " demo-1", "demo-1 ", ["demo-1"], "../x", "demo-1_1_2.csv"):
            self.assertFalse(self.call("delete_recording", target_recording=target, confirm_delete=True)["accepted"])
        self.vendor.delete_recording.assert_not_called()
        deleted = self.call("delete_recording", target_recording="demo-1", confirm_delete=True)
        self.assertEqual(deleted["state"], "deleted")
        self.assertNotIn("_catalog", deleted)
        self.assertIsNone(self.call("info")["selected_resource_key"])
        self.vendor.delete_recording.assert_called_once_with("demo-1", expected=None)

    def test_direct_rename_never_inherits_the_playback_name(self):
        self.call("config", resource_key="demo-1")
        self.vendor.rename_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True})
        self.assertFalse(self.call("rename_recording", recording_name="Wave")["accepted"])
        self.vendor.rename_recording.assert_not_called()
        result = self.call("rename_recording", target_recording="unnamed", recording_name="Wave")
        self.assertEqual(result["state"], "renamed")
        self.vendor.rename_recording.assert_called_once_with("unnamed", "Wave", expected=None)

    def test_delete_then_rename_preserves_unrelated_default_and_does_not_change_schema(self):
        keep = dict(self.vendor.records[0], resource_key="test2", name="test2_1_2.csv")
        self.vendor.records.append(keep)
        self.call("list_recordings")
        self.call("config", resource_key="test2")
        tool = self.card.get_tool()
        self.vendor.list_recordings = Mock(side_effect=AssertionError("unexpected extra read"))
        self.vendor.delete_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True,
                                                           "_catalog": [keep]})
        self.call("delete_recording", target_recording="demo-1", confirm_delete=True)
        self.vendor.delete_recording.assert_called_once_with("demo-1", expected=self.vendor.records[0])
        self.assertEqual(self.card.get_tool(), tool)
        self.assertEqual(self.call("info")["selected_resource_key"], "test2")
        renamed = dict(keep, resource_key="问好", name="问好_1_2.csv")
        self.vendor.rename_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True,
                                                           "_catalog": [renamed]})
        result = self.call("rename_recording", target_recording="test2", recording_name="问好")
        self.assertEqual(result["state"], "renamed")
        self.assertNotIn("_catalog", result)
        self.assertEqual(self.card.get_tool(), tool)
        self.vendor.rename_recording.assert_called_once_with("test2", "问好", expected=keep)
        self.assertEqual(self.call("info")["selected_resource_key"], "问好")
        self.vendor.list_recordings.assert_not_called()

    def test_unconfirmed_rename_does_not_redirect_playback(self):
        self.call("config", resource_key="demo-1")
        self.vendor.rename_recording = Mock(return_value={"accepted": None})
        result = self.call("rename_recording", target_recording="demo-1", recording_name="Wave")
        self.assertEqual(result["state"], "unknown")
        self.assertIsNone(self.call("info")["selected_resource_key"])
        self.assertFalse(self.call("play_recording", confirm=True)["accepted"])
        self.assertEqual(self.vendor.writes, [])

    def test_edits_blocked_during_session_and_rename_uses_detected_item(self):
        self.vendor.rename_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True})
        self.vendor.delete_recording = Mock()
        self.call("list_recordings")
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        args = {"target_recording": "demo-1", "recording_name": "新名字"}
        self.assertFalse(self.call("rename_recording", **args)["accepted"])
        self.assertFalse(self.call("delete_recording", target_recording="demo-1", confirm_delete=True)["accepted"])
        self.vendor.delete_recording.assert_not_called()
        self.call("stop_playback")
        self.assertFalse(self.call("rename_recording", **args)["accepted"])
        status, result = self._observe(receipt, dict(END, finish_reason=2))
        self.assertEqual(status, "cancelled")
        self.assertFalse(result["execution_confirmed"])
        self.assertEqual(self.call("rename_recording", **args)["state"], "renamed")
        self.vendor.rename_recording.assert_called_once_with("demo-1", "新名字", expected=self.vendor.records[0])

    def test_interrupt_hooks_stop_only_the_current_playback_without_an_instance(self):
        hooks = self.card.get_tool()["inputSchema"]["x-hooks"]
        for index, event in enumerate(("on_interrupt_motion", "on_interrupt_all")):
            with self.subTest(event=event):
                self.assertEqual(hooks[event], {"action": "stop_playback"})
                receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
                response = self.bundle.dispatch("action_recording", hooks[event])
                self.assertTrue(response["accepted"])
                self.assertFalse(response["execution_confirmed"])
                self.assertNotIn("action_id", response)
                self.assertTrue(self.call("info")["body_control_reserved"])
                self.assertTrue(self.call("info")["stop_requested"])
                self.assertEqual(self.call("stop")["state"], "stopping")
                self.assertEqual(self.link.release_teaching.call_count, index)
                status, result = self._observe(receipt, dict(END, finish_reason=2,
                                              start_time_ms=1200 + index * 3000, finish_time_ms=3200 + index * 3000))
                self.assertEqual((status, result["state"]), ("cancelled", "stopped"))
                self.assertFalse(self.call("info")["body_control_reserved"])
                self.assertEqual(self.call("stop")["state"], "idle")
        self.assertEqual(self.vendor.writes, [("play", "demo-1"), ("stop", "demo-1")] * 2)

    def test_project_stop_tracks_anonymous_canvas_playback_until_confirmed(self):
        rules = self.card.get_tool()["inputSchema"]["x-stop"]
        self.assertEqual(set(rules["failed_states"]), {"rejected", "unknown"})
        self.assertEqual(rules["pending_flags"], {"body_control_reserved": True})
        receipt = self.bundle.dispatch("action_recording", {"action": "play_recording",
                                                             "resource_key": "demo-1", "confirm": True})
        self.assertEqual(self.call("stop", instance="canvas-card")["state"], "stopping")
        self.assertEqual(self.call("info", instance="canvas-card")["state"], "stopping")
        self.assertFalse(self.call("confirm_session_ended", instance="canvas-card")["accepted"])
        self.link.release_teaching.assert_not_called()
        status, _ = self._observe(receipt, dict(END, finish_reason=2))
        self.assertEqual(status, "cancelled")
        info = self.call("info", instance="canvas-card")
        self.assertEqual(info["state"], "ready")
        self.assertFalse(info["body_control_reserved"])
        self.assertFalse(info["stop_requested"])

    def test_interrupt_during_play_request_waits_for_the_same_action(self):
        entered, release = Event(), Event()
        play = self.vendor.play_recording

        def delayed_play(key):
            entered.set()
            release.wait(2)
            return play(key)

        self.vendor.play_recording = delayed_play
        results = {}
        caller = Thread(target=lambda: results.update(
            play=self.call("play_recording", resource_key="demo-1", confirm=True)))
        caller.start()
        try:
            self.assertTrue(entered.wait(1))
            self.assertTrue(self.call("info")["body_control_reserved"])
            interrupt = Thread(target=lambda: results.update(
                stop=self.bundle.dispatch("action_recording", {"action": "stop_playback"})))
            interrupt.start()
        finally:
            release.set()
            caller.join(2)
        interrupt.join(2)
        self.assertTrue(results["stop"]["accepted"])
        self.assertEqual(self.vendor.writes, [("play", "demo-1"), ("stop", "demo-1")])
        self.assertEqual(self._observe(results["play"], dict(END, finish_reason=2))[0], "cancelled")

    def test_stop_and_interrupt_never_save_or_clear_teaching(self):
        self.assertFalse(self.bundle.dispatch("action_recording", {"action": "stop_playback"})["accepted"])
        self.call("start_recording", confirm=True)
        self.assertEqual(self.call("stop")["state"], "rejected")
        self.assertFalse(self.bundle.dispatch("action_recording", {"action": "stop_playback"})["accepted"])
        self.assertEqual(self.vendor.writes, ["record"])
        self.assertTrue(self.call("info")["body_control_reserved"])
        self.link.release_teaching.assert_not_called()
        self.assertTrue(self.call("finish_and_save_recording")["save_confirmed"])

    def test_project_stop_and_info_stay_pending_while_tracking_a_lost_stop_reply(self):
        polling, finish = Event(), Event()

        def playback_info():
            polling.set()
            finish.wait(3)
            return dict(END, finish_reason=2)

        self.vendor.playback_info = playback_info
        self.vendor.stop_playback = Mock(side_effect=TimeoutError("lost stop reply"))
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        self.bundle.action_response_sent(receipt["action_id"])
        try:
            self.assertTrue(polling.wait(1))
            for _ in range(2):
                response = self.call("stop")
                self.assertEqual(response["state"], "stopping")
                self.assertIsNone(response["accepted"])
                self.assertFalse(response["execution_confirmed"])
                info = self.call("info")
                self.assertEqual(info["state"], "stopping")
                self.assertTrue(info["stop_requested"])
                self.assertTrue(info["result_unknown"])
                self.assertTrue(info["body_control_reserved"])
                self.assertIn("Waiting", info["message"])
                self.assertNotIn("confirm_session_ended", info["message"])
            self.assertFalse(self.call("stop", instance="other")["accepted"])
            self.assertFalse(self.call("confirm_session_ended")["accepted"])
            self.vendor.stop_playback.assert_called_once_with("demo-1")
            self.link.release_teaching.assert_not_called()
        finally:
            finish.set()
        self.assertTrue(self.notified.wait(1))
        self.assertEqual(self.card._notify.call_args.args[:2], (receipt["action_id"], "cancelled"))
        self.link.release_teaching.assert_called_once_with(receipt["action_id"])
        self.assertEqual(self.call("stop")["state"], "idle")

    def test_lost_interrupt_reply_does_not_repeat_or_unlock(self):
        receipt = self.call("play_recording", confirm=True, resource_key="demo-1")
        self.vendor.stop_playback = Mock(side_effect=TimeoutError("lost stop reply"))
        response = self.bundle.dispatch("action_recording", {"action": "stop_playback", "resource_key": "other"})
        self.assertEqual(response["state"], "unknown")
        self.assertFalse(self.call("stop")["accepted"])
        self.vendor.stop_playback.assert_called_once_with("demo-1")
        self.assertTrue(self.call("info")["body_control_reserved"])
        self.link.release_teaching.assert_not_called()
        status, _ = self._observe(receipt, timeout=0)
        self.assertEqual(status, "error")
        self.assertEqual(self.call("info")["state"], "unknown")
        self.assertIn("confirm_session_ended", self.call("info")["message"])
        self.assertEqual(self.call("stop")["state"], "rejected")
        self.vendor.stop_playback.assert_called_once_with("demo-1")
        self.assertFalse(self.bundle.dispatch("action_recording", {"action": "confirm_session_ended"})["accepted"])
        self.link.release_teaching.assert_not_called()
        self.assertEqual(self.call("confirm_session_ended")["state"], "idle")

    def test_selection_and_stop_belong_to_originating_instance(self):
        self.assertTrue(self.call("config", resource_key="demo-1")["adapter_ok"])
        self.assertFalse(self.call("play_recording", confirm=True, instance="other")["accepted"])
        self.assertTrue(self.call("play_recording", confirm=True)["accepted"])
        self.assertFalse(self.call("start_recording", confirm=True)["accepted"])
        self.assertFalse(self.call("stop_playback", instance="other")["accepted"])
        self.assertFalse(self.call("stop", instance="other")["accepted"])
        self.call("config", resource_key="")
        response = self.call("stop")
        self.assertEqual(response["state"], "stopping")
        self.assertFalse(response["execution_confirmed"])
        self.assertTrue(self.call("info")["body_control_reserved"])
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
        def lost_reply(name):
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
        def start(name):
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


class FakeReplayLink:
    def __init__(self, responses=None):
        self.calls = []
        self.state = "idle"
        self.output_enabled = True
        self.responses = dict(responses or {})

    def request(self, channel, payload, timeout=1):
        action, args = payload
        self.calls.append((channel, action, dict(args)))
        if action in self.responses:
            value = self.responses[action]
            return value(args) if callable(value) else dict(value)
        if action == "info":
            return {"state": self.state, "frames": 10 if self.state != "idle" else 0,
                    "output_enabled": self.output_enabled, "execution_confirmed": False}
        if action == "capture":
            self.state = "capturing"
            return {"state": "capturing", "execution_confirmed": False}
        if action == "finish":
            self.state = "ready"
            return {"state": "ready", "frames": 10, "execution_confirmed": False}
        if action == "play":
            self.state = "playing"
            return {"state": "playing", "action_id": args["_action_id"], "execution_confirmed": False}
        if action == "stop":
            self.state = "stopped"
            return {"state": "stopped", "execution_confirmed": False}
        if action == "list_clips":
            return {"state": "ready", "clips": [{"clip_name": "Wave-1", "frames": 10, "duration_s": 2.0,
                                                 "max_speed_scale": 2.0, "persisted": True}], "count": 1}
        if action == "delete_clip":
            return {"state": "deleted", "clip_name": args.get("clip_name"), "saved_clips": 0,
                    "execution_confirmed": True}
        return {"state": "error", "error": "unknown_action"}


class ActionRecordingReplayMergeTests(unittest.TestCase):
    def setUp(self):
        from replay_controller import ReplayController

        self.vendor = Vendor()
        self.link = Mock()
        self.link.reserve_teaching.return_value = True
        self.replay_link = FakeReplayLink()
        self.replay = ReplayController(self.replay_link)
        self.replay._poll = 0.01
        self.card = ActionRecordingCard(0, motion_link=self.link, robot=self.vendor, replay=self.replay)
        self.card._capture_poll = 0.01
        self.notified = Event()
        self.card._notify = Mock(side_effect=lambda *args, **kwargs: self.notified.set())
        self.bundle = DriverBundle([self.card])
        self.addCleanup(self.bundle.stop_all)

    def call(self, action, instance="test", **args):
        return self.bundle.dispatch("action_recording", {"action": action, "instance_id": instance, **args})

    def test_replay_unavailable_when_controller_not_attached(self):
        card = ActionRecordingCard(0, motion_link=self.link, robot=self.vendor)
        bundle = DriverBundle([card])
        self.addCleanup(bundle.stop_all)
        for action, extra in (
            ("start_replay", {"confirm": True}),
            ("finish_and_save_replay", {}),
            ("list_replays", {}),
            ("play_replay", {"confirm": True}),
            ("delete_replay", {"clip_name": "Wave-1", "confirm_delete": True}),
            ("stop_replay", {}),
        ):
            with self.subTest(action=action):
                result = bundle.dispatch("action_recording", {"action": action, **extra})
                self.assertEqual(result["error"], "replay_unavailable")
                self.assertIs(result["accepted"], False)
                self.assertIs(result["execution_confirmed"], False)
        self.assertNotIn("replay", bundle.dispatch("action_recording", {"action": "info"}))

    def test_replay_lifecycle_and_completion_notification_use_action_recording_prefix(self):
        started = self.call("start_replay", confirm=True)
        self.assertEqual(started["state"], "capturing")
        self.assertEqual(started["teaching"], "vendor_upper")
        self.assertEqual(self.vendor.writes, ["record"])
        finished = self.call("finish_and_save_replay")
        self.assertEqual(finished["state"], "ready")
        self.assertEqual(finished["teaching"], "ended")
        self.assertEqual(self.vendor.writes, ["record", "abort_capture"])
        self.link.release_teaching.assert_called_once()
        self.assertEqual(self.call("play_replay", confirm=True, speed_scale=1.5)["state"], "rejected")
        played = self.call("play_replay", confirm=True)
        self.assertEqual(played["state"], "playing")
        play_calls = [item for item in self.replay_link.calls if item[1] == "play"]
        self.assertNotIn("speed_scale", play_calls[-1][2])
        self.bundle.action_response_sent(played["action_id"])
        self.replay_link.state = "commands_sent"
        self.assertTrue(self.notified.wait(1))
        args = self.card._notify.call_args.args
        self.assertEqual(args[0], str(played["action_id"]))
        self.assertEqual(args[1], "completed")
        self.assertEqual(args[3], "action_recording")

    def test_replay_busy_and_unknown_block_library_writes_and_edits(self):
        self.vendor.rename_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True})
        self.vendor.delete_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True})
        for state in ("capturing", "playing", "unknown"):
            with self.subTest(state=state):
                self.replay_link.state = state
                for action, extra in (
                    ("start_recording", {"confirm": True}),
                    ("play_recording", {"resource_key": "demo-1", "confirm": True}),
                    ("rename_recording", {"target_recording": "demo-1", "recording_name": "demo-2"}),
                    ("delete_recording", {"target_recording": "demo-1", "confirm_delete": True}),
                ):
                    result = self.call(action, **extra)
                    self.assertEqual(result["state"], "rejected")
                    self.assertIs(result["accepted"], False)
        self.assertEqual(self.vendor.writes, [])
        self.vendor.rename_recording.assert_not_called()
        self.vendor.delete_recording.assert_not_called()

    def test_replay_error_state_does_not_lock_library_actions(self):
        self.replay_link.state = "error"
        info = self.call("info")
        self.assertEqual(info["state"], "ready")
        self.assertFalse(info["body_control_reserved"])
        self.assertFalse(info["result_unknown"])
        self.assertEqual(info["replay"]["state"], "error")
        self.assertTrue(self.call("start_recording", confirm=True)["accepted"])
        self.assertTrue(self.call("finish_and_save_recording")["save_confirmed"])

    def test_active_library_session_blocks_replay_actions(self):
        self.assertTrue(self.call("start_recording", confirm=True)["accepted"])
        self.replay_link.calls.clear()
        for action, extra in (
            ("start_replay", {"confirm": True}),
            ("finish_and_save_replay", {}),
            ("play_replay", {"confirm": True}),
        ):
            with self.subTest(action=action):
                result = self.call(action, **extra)
                self.assertEqual(result["state"], "rejected")
                self.assertIs(result["accepted"], False)
        self.assertEqual(self.replay_link.calls, [])
        self.assertTrue(self.call("finish_and_save_recording")["save_confirmed"])

    def test_stop_actions_and_info_reflect_local_replay_state(self):
        played = self.call("play_replay", confirm=True)
        self.bundle.action_response_sent(played["action_id"])
        self.replay_link.responses["info"] = {"state": "playing", "action_id": str(played["action_id"])}
        info = self.call("info")
        self.assertEqual(info["state"], "ready")
        self.assertTrue(info["body_control_reserved"])
        self.assertFalse(info["result_unknown"])
        self.assertEqual(info["running_action_id"], str(played["action_id"]))
        self.assertEqual(info["replay"]["state"], "playing")

        self.replay_link.responses["info"] = {"state": "unknown", "error": "lost"}
        unknown_info = self.call("info")
        self.assertEqual(unknown_info["state"], "unknown")
        self.assertTrue(unknown_info["result_unknown"])
        self.assertTrue(unknown_info["body_control_reserved"])
        self.assertIn("stop_replay", unknown_info["message"])

        self.replay_link.responses["info"] = {"state": "idle"}
        self.replay._active.timed_out = True
        timed_out_info = self.call("info")
        self.assertEqual(timed_out_info["state"], "unknown")
        self.assertTrue(timed_out_info["result_unknown"])
        self.assertTrue(timed_out_info["body_control_reserved"])
        self.assertIn("stop_replay", timed_out_info["message"])

        stopped = self.call("stop_replay")
        self.assertEqual(stopped["scope"], "replay")
        self.assertEqual(stopped["state"], "idle")

        for stop_action in ("stop", "stop_playback"):
            self.replay_link.responses["info"] = {"state": "playing"}
            result = self.call(stop_action)
            self.assertEqual(result["scope"], "replay")
            self.assertEqual(result["state"], "idle")

        hooks = self.card.get_tool()["inputSchema"]["x-hooks"]
        for event in ("on_interrupt_motion", "on_interrupt_all"):
            with self.subTest(event=event):
                self.replay_link.responses["info"] = {"state": "playing"}
                result = self.bundle.dispatch("action_recording", hooks[event])
                self.assertEqual(result["scope"], "replay")
                self.assertEqual(result["state"], "idle")

    def test_stop_replay_is_not_blocked_by_in_flight_operation_lock(self):
        self.assertTrue(self.card._operation.acquire(blocking=False))
        try:
            result = self.call("stop_replay")
            self.assertEqual(result["scope"], "replay")
            self.assertEqual(result["state"], "idle")
        finally:
            self.card._operation.release()

    def test_card_stop_calls_replay_stop_and_closes_robot(self):
        self.vendor.close = Mock()
        self.card.stop()
        self.assertTrue(any(item[1] == "stop" for item in self.replay_link.calls))
        self.vendor.close.assert_called_once()

    def test_named_replay_list_play_and_delete_forward_clip_name(self):
        self.assertEqual(self.call("start_replay", clip_name="Wave-1", confirm=True)["state"], "capturing")
        self.assertEqual(self.call("finish_and_save_replay", clip_name="Wave-1")["state"], "ready")
        listed = self.call("list_replays")
        self.assertEqual(listed["count"], 1)
        self.assertEqual(listed["clips"][0]["clip_name"], "Wave-1")
        played = self.call("play_replay", clip_name="Wave-1", confirm=True)
        self.assertEqual(played["state"], "playing")
        play_call = [item for item in self.replay_link.calls if item[1] == "play"][-1]
        self.assertEqual(play_call[2]["clip_name"], "Wave-1")
        self.assertEqual(self.call("delete_replay", clip_name="Wave-1")["state"], "rejected")
        self.assertEqual(self.call("delete_replay", clip_name="Wave-1", confirm_delete=True)["state"], "deleted")

    def test_switch_replay_mode_forwards_target_and_respects_busy_sessions(self):
        self.link.request = Mock(return_value={"state": "ready", "accepted": True, "mode_value": 1014})
        self.assertEqual(self.call("switch_replay_mode", replay_mode="passive", confirm=True)["state"], "rejected")
        self.link.request.assert_not_called()
        res = self.call("switch_replay_mode", replay_mode="custom_upper", confirm=True)
        self.assertEqual(res["state"], "ready")
        self.assertEqual(self.link.request.call_args.args[:2], ("replay_mode", 1014))
        res_back = self.call("switch_replay_mode", replay_mode="walk_run", confirm=True)
        self.assertEqual(res_back["state"], "ready")
        self.assertEqual(self.link.request.call_args.args[:2], ("replay_mode", 1002))
        self.replay_link.state = "playing"
        self.assertEqual(self.call("switch_replay_mode", replay_mode="walk_run", confirm=True)["state"], "rejected")
        self.replay_link.state = "idle"
        self.assertTrue(self.call("start_recording", confirm=True)["accepted"])
        self.assertEqual(self.call("switch_replay_mode", replay_mode="custom_upper", confirm=True)["state"], "rejected")
        self.assertTrue(self.call("finish_and_save_recording")["save_confirmed"])

    def test_start_replay_rejects_when_output_disabled_without_starting_vendor(self):
        self.replay_link.output_enabled = False
        result = self.call("start_replay", confirm=True)
        self.assertEqual(result["state"], "rejected")
        self.assertIs(result["accepted"], False)
        self.assertEqual(self.vendor.writes, [])
        self.link.reserve_teaching.assert_not_called()

    def test_start_replay_invalid_finish_clip_name_keeps_capture_active(self):
        self.assertEqual(self.call("start_replay", confirm=True)["state"], "capturing")
        bad = self.call("finish_and_save_replay", clip_name="../bad")
        self.assertEqual(bad["error"], "invalid_clip_name")
        self.assertIs(bad["accepted"], False)
        self.assertEqual(self.vendor.writes, ["record"])
        self.assertEqual(self.call("info")["session"], "capture")
        self.assertEqual(self.call("finish_and_save_replay", clip_name="Good-1")["teaching"], "ended")
        self.assertEqual(self.vendor.writes, ["record", "abort_capture"])

    def test_start_replay_stop_variants_and_card_stop_exit_vendor_teaching(self):
        for stop_action, instance, start_instance in (
            ("stop_replay", "test", "test"),
            ("stop", "proj", ""),
            ("stop_playback", "test", "test"),
        ):
            with self.subTest(stop_action=stop_action):
                self.vendor.writes.clear()
                self.link.release_teaching.reset_mock()
                self.assertEqual(self.call("start_replay", instance=start_instance, confirm=True)["state"], "capturing")
                stopped = self.call(stop_action, instance=instance)
                self.assertEqual(stopped["teaching"], "ended")
                self.assertEqual(self.vendor.writes, ["record", "abort_capture"])
                self.assertIsNone(self.call("info")["session"])
                self.link.release_teaching.assert_called_once()
        self.vendor.writes.clear()
        self.vendor.close = Mock()
        self.assertEqual(self.call("start_replay", confirm=True)["state"], "capturing")
        self.card.stop()
        self.assertEqual(self.vendor.writes, ["record", "abort_capture"])
        self.vendor.close.assert_called_once()

    def test_start_replay_auto_finish_exits_vendor_teaching_and_allows_late_name(self):
        self.assertEqual(self.call("start_replay", confirm=True)["state"], "capturing")
        self.replay_link.state = "ready"
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and "abort_capture" not in self.vendor.writes:
            time.sleep(0.01)
        self.assertEqual(self.vendor.writes, ["record", "abort_capture"])
        self.assertIsNone(self.call("info")["session"])
        self.assertEqual(self.call("finish_and_save_replay", clip_name="LateName")["state"], "ready")

    def test_start_replay_abort_failure_or_exception_marks_unknown_until_confirmed(self):
        for outcome in ({"accepted": False, "code": 1, "status": 2}, RuntimeError("pipe lost")):
            with self.subTest(outcome=outcome):
                self.vendor.writes.clear()
                self.card._session = None
                self.replay_link.state = "idle"
                self.vendor.abort_capture = Mock(side_effect=outcome) if isinstance(outcome, Exception) else Mock(return_value=outcome)
                self.assertEqual(self.call("start_replay", confirm=True)["state"], "capturing")
                ended = self.call("finish_and_save_replay")
                self.assertEqual(ended["state"], "unknown")
                self.assertEqual(ended["error"], "upper_teaching_unconfirmed")
                self.assertEqual(self.call("status")["state"], "unknown")
                info = self.call("info")
                self.assertEqual(info["state"], "unknown")
                self.assertTrue(info["body_control_reserved"])
                self.assertEqual(self.call("play_replay", confirm=True)["state"], "rejected")
                self.assertEqual(self.call("confirm_session_ended")["state"], "idle")
                self.assertIsNone(self.call("info")["session"])

    def test_active_capture_blocks_mode_switch_library_recording_and_replay(self):
        self.link.request = Mock(return_value={"state": "ready", "accepted": True, "mode_value": 1002})
        self.assertEqual(self.call("start_replay", confirm=True)["state"], "capturing")
        self.assertEqual(self.call("switch_replay_mode", replay_mode="custom_upper", confirm=True)["state"], "rejected")
        self.link.request.assert_not_called()
        self.assertEqual(self.call("start_recording", confirm=True)["state"], "rejected")
        self.assertEqual(self.call("play_replay", confirm=True)["state"], "rejected")
        self.assertEqual(self.call("confirm_session_ended")["state"], "rejected")
        self.assertEqual(self.call("finish_and_save_replay")["teaching"], "ended")

    def test_capture_watcher_never_blocks_immediate_play_after_manual_finish(self):
        in_info = Event()
        release_info = Event()
        blocked_once = False

        def info_reply(_args):
            nonlocal blocked_once
            if self.replay_link.state == "capturing" and not blocked_once:
                blocked_once = True
                in_info.set()
                release_info.wait(2)
                return {"state": "ready", "output_enabled": True, "execution_confirmed": False}
            return {"state": self.replay_link.state, "output_enabled": True, "execution_confirmed": False}

        self.replay_link.responses["info"] = info_reply
        self.assertEqual(self.call("start_replay", confirm=True)["state"], "capturing")
        self.assertTrue(in_info.wait(1))
        finished = self.call("finish_and_save_replay")
        self.assertEqual(finished["teaching"], "ended")
        release_info.set()
        for _ in range(5):
            played = self.call("play_replay", confirm=True)
            self.assertEqual(played["state"], "playing")
        self.assertEqual(self.vendor.writes.count("abort_capture"), 1)

    def test_exit_capture_normalizes_failure_or_unknown_after_confirmed_abort(self):
        for reply in (
            {"error": "capture_too_short", "accepted": False},
            {"state": "unknown", "error": "capture_link_unavailable", "accepted": False},
        ):
            with self.subTest(reply=reply):
                self.vendor.writes.clear()
                self.replay_link.responses["finish"] = reply
                self.assertEqual(self.call("start_replay", confirm=True)["state"], "capturing")
                ended = self.call("finish_and_save_replay")
                self.assertEqual(ended["state"], "error")
                self.assertEqual(ended["teaching"], "ended")
                self.assertIs(ended["body_control_reserved"], False)
                self.assertEqual(self.vendor.writes, ["record", "abort_capture"])
                info = self.call("info")
                self.assertEqual(info["state"], "ready")
                self.assertIsNone(info["session"])

    def test_busy_or_failed_replay_poll_does_not_mark_idle_robot_unknown(self):
        self.link.request = Mock(return_value={"state": "ready", "accepted": True, "mode_value": 1014})
        for outcome in (
            {"state": "busy", "error": "replay_status_busy", "execution_confirmed": False},
            RuntimeError("poll timeout"),
        ):
            with self.subTest(outcome=outcome):
                if isinstance(outcome, Exception):
                    self.replay_link.responses["info"] = Mock(side_effect=outcome)
                else:
                    self.replay_link.responses["info"] = outcome
                info = self.call("info")
                self.assertEqual(info["state"], "ready")
                self.assertIs(info["result_unknown"], False)
                self.assertIs(info["body_control_reserved"], False)
                self.assertEqual(info["replay"]["state"], "busy")
                self.assertEqual(info["replay"]["error"], "replay_status_busy")

                switched = self.call("switch_replay_mode", replay_mode="custom_upper", confirm=True)
                self.assertEqual(switched["state"], "ready")
                started = self.call("start_recording", confirm=True)
                self.assertTrue(started["accepted"])
                self.assertTrue(self.call("finish_and_save_recording")["save_confirmed"])


if __name__ == "__main__":
    unittest.main()

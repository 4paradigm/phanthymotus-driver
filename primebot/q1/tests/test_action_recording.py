"""Core contract and session regressions. No ROS or hardware access."""
from pathlib import Path
import sys
from threading import Event, Thread
import unittest
from unittest.mock import Mock

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1.parents[1]))
sys.path.insert(0, str(Q1))

from action_recording import ActionRecordingCard
from common.vendor_runtime import DriverBundle


class Vendor:
    def __init__(self):
        self.records = [{"resource_key": "demo-1", "name": "友好问候", "timestamp": 1, "duration": 2}]
        self.writes = []

    def list_recordings(self):
        return list(self.records)

    def start_recording(self, name=""):
        self.writes.append("record")
        return {"accepted": True, "_baseline": frozenset()} if name else {"accepted": True}

    def finish_recording(self):
        self.writes.append("save")
        return {"accepted": True}

    def play_recording(self, key):
        if not any(entry["resource_key"] == key for entry in self.records):
            return {"accepted": False, "message": "动作已不存在"}
        self.writes.append(("play", key))
        return {"accepted": True}

    def stop_playback(self, key):
        self.writes.append(("stop", key))
        return {"accepted": True}

    def close(self):
        pass


class RecordingCardTests(unittest.TestCase):
    def setUp(self):
        self.vendor = Vendor()
        self.card = ActionRecordingCard(0, robot=self.vendor)
        self.bundle = DriverBundle([self.card])

    def call(self, action, instance="test", **args):
        return self.bundle.dispatch("action_recording", {"action": action, "instance_id": instance, **args})

    def test_gear_detection_returns_current_options_without_selecting_first(self):
        self.bundle.start_all()
        self.assertEqual(self.call("start")["state"], "ready")
        field = self.card.get_tool()["configSchema"]["properties"]["resource_key"]
        self.assertEqual(field["x-options-action"], "list_recordings")
        fresh = self.call(field["x-options-action"])
        options = fresh["options"]["resource_key"]
        self.assertEqual([item["const"] for item in options], ["demo-1"])
        self.assertIn("友好问候", options[0]["title"])
        self.assertEqual(self.card.get_tool()["configSchema"]["properties"]["resource_key"]["oneOf"], options)
        self.assertFalse(self.call("play_recording")["accepted"])
        self.vendor.records.clear()
        self.assertEqual(self.call("list_recordings")["count"], 0)
        self.assertEqual(self.call("stop")["state"], "idle")
        self.bundle.stop_all()
        self.assertEqual(self.vendor.writes, [])

    def test_named_teaching_uses_the_name_from_start_only_after_save(self):
        self.vendor.rename_saved = Mock(return_value={"accepted": True, "catalog_confirmed": True})
        schema = self.card.get_tool()["inputSchema"]
        self.assertIn("recording_name", schema["x-action-params"]["start_recording"]["params"])
        result = self.call("start_recording", recording_name=" 挥手问好 ")
        self.assertNotIn("_baseline", result)
        self.assertEqual(self.call("info")["recording_name"], "挥手问好")
        self.assertFalse(self.call("finish_and_save_recording", instance="other")["accepted"])
        self.vendor.rename_saved.assert_not_called()
        result = self.call("finish_and_save_recording", recording_name="wrong")
        self.vendor.rename_saved.assert_called_once_with("挥手问好", frozenset())
        self.assertEqual(result["recording_name"], "挥手问好")
        self.assertEqual(self.vendor.writes, ["record", "save"])

    def test_invalid_names_and_failed_rename_do_not_cause_extra_writes(self):
        for name in ("   ", "UNNAMED", "../x", "a\\b", "a\n名", "名" * 33, True):
            self.assertFalse(self.call("start_recording", recording_name=name)["accepted"])
        self.vendor.rename_saved = Mock(side_effect=TimeoutError("timeout"))
        self.call("start_recording", recording_name="问好")
        result = self.call("finish_and_save_recording")
        self.assertTrue(result["accepted"])
        self.assertIsNone(result["naming"]["accepted"])
        self.assertNotIn("recording_name", result)
        self.assertFalse(self.call("finish_and_save_recording")["accepted"])
        self.assertEqual(self.vendor.writes, ["record", "save"])

    def test_delete_requires_its_own_selection_and_explicit_true_and_clears_stale_choices(self):
        self.vendor.delete_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True})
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
        self.assertEqual(self.call("delete_recording", **args)["state"], "deleted")
        self.assertIsNone(self.call("info")["selected_resource_key"])
        self.assertFalse(self.call("delete_recording", **args)["accepted"])
        self.vendor.delete_recording.assert_called_once_with(self.vendor.records[0])

    def test_edits_blocked_during_session_and_rename_uses_detected_item(self):
        self.vendor.rename_recording = Mock(return_value={"accepted": True, "catalog_confirmed": True})
        self.vendor.delete_recording = Mock()
        self.call("list_recordings")
        self.call("play_recording", resource_key="demo-1")
        args = {"target_recording": "友好问候", "recording_name": "新名字"}
        self.assertFalse(self.call("rename_recording", **args)["accepted"])
        self.assertFalse(self.call("delete_recording", target_recording="友好问候", confirm_delete=True)["accepted"])
        self.vendor.delete_recording.assert_not_called()
        self.call("stop_playback")
        self.assertEqual(self.call("rename_recording", **args)["state"], "renamed")
        self.vendor.rename_recording.assert_called_once_with(self.vendor.records[0], "新名字")

    def test_selection_and_stop_belong_to_originating_instance(self):
        self.assertTrue(self.call("config", resource_key="demo-1")["adapter_ok"])
        self.assertFalse(self.call("play_recording", instance="other")["accepted"])
        self.assertTrue(self.call("play_recording")["accepted"])
        self.assertFalse(self.call("start_recording")["accepted"])
        self.assertFalse(self.call("stop_playback", instance="other")["accepted"])
        self.call("config", resource_key="")
        self.call("stop")
        self.assertTrue(self.call("stop_playback")["accepted"])
        self.assertEqual(self.vendor.writes, [("play", "demo-1"), ("stop", "demo-1")])
        self.assertFalse(self.call("stop_playback")["accepted"])

    def test_tool_level_settings_apply_to_canvas_instance(self):
        self.assertTrue(self.call("config", instance="", resource_key="demo-1")["adapter_ok"])
        self.assertTrue(self.call("play_recording", instance="canvas-card")["accepted"])
        self.assertFalse(self.call("stop_playback", instance="other-card")["accepted"])

    def test_deleted_selection_yields_vendor_rejection_and_allows_recording(self):
        self.call("config", resource_key="demo-1")
        self.vendor.records.clear()
        self.assertFalse(self.call("play_recording")["accepted"])
        self.assertTrue(self.call("start_recording")["accepted"])
        self.assertFalse(self.call("finish_and_save_recording", instance="other")["accepted"])
        self.assertTrue(self.call("finish_and_save_recording")["accepted"])
        self.assertEqual(self.vendor.writes, ["record", "save"])

    def test_lost_reply_does_not_retry_or_stop_someone_elses_recording(self):
        def lost_reply():
            self.vendor.writes.append("record")
            raise TimeoutError("lost response")

        self.vendor.start_recording = lost_reply
        self.assertIsNone(self.call("start_recording")["accepted"])
        self.assertTrue(self.call("info")["result_unknown"])
        self.assertFalse(self.call("start_recording")["accepted"])
        self.assertFalse(self.call("finish_and_save_recording")["accepted"])
        self.assertFalse(self.call("confirm_session_ended", instance="other")["accepted"])
        self.call("confirm_session_ended")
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
        caller = Thread(target=lambda: self.call("start_recording"))
        caller.start()
        try:
            self.assertTrue(entered.wait(2))
            self.assertFalse(self.call("play_recording", resource_key="demo-1")["accepted"])
            self.assertEqual(self.call("start")["state"], "ready")
        finally:
            release.set()
            caller.join()
        self.assertEqual(self.vendor.writes, ["record"])


if __name__ == "__main__":
    unittest.main()

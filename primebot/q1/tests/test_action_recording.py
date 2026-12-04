"""Core contract and session regressions. No ROS or hardware access."""
from pathlib import Path
import sys
from threading import Event, Thread
import unittest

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

    def start_recording(self):
        self.writes.append("record")
        return {"accepted": True}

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

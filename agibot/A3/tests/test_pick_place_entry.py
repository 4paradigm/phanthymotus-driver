from copy import deepcopy
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place import PickPlacePlugin
from agibot.A3.pick_place.pipeline import checked_demo_files
from agibot.A3.pick_place.samples import record_sample


class OfflineEntryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.root = Path(cls.temp.name)
        record_sample(cls.root / "case1", checked_demo_files(), origin="synthetic")

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.card = PickPlacePlugin({"sample_root": str(self.root)})
        self.addCleanup(self.card.stop)

    def call(self, operation, **args):
        return self.card.dispatch("offline", {"operation": operation, **args})

    def test_prepare_step_status_complete_and_no_restart(self):
        self.assertEqual(self.call("prepare", sample_id="case1")["state"], "prepared")
        result = self.call("step", ticks=100)
        for _ in range(10):
            if result["state"] != "running":
                break
            result = self.call("step", ticks=100)
        self.assertEqual(result["state"], "simulation_completed")
        self.assertEqual(result["hardware_commands_sent"], 0)
        count = result["sent_frames"]
        self.assertEqual(self.call("step")["sent_frames"], count)
        self.assertIsNone(self.call("status")["physical_stop_confirmed"])

    def test_cancel_hold_and_exclusion_with_legacy(self):
        self.call("prepare", sample_id="case1")
        for _ in range(300):
            result = self.call("step")
            if result["phase"] == "lift":
                break
        else:
            self.fail("lift not reached")
        stopped = self.call("cancel")
        self.assertEqual(stopped["state"], "simulation_cancelled")
        self.assertEqual(stopped["control_state"], "simulated_holding")
        self.assertEqual(self.call("prepare", sample_id="case1")["code"], "BUSY")
        self.assertEqual(self.card.dispatch("preview", {})["code"], "BUSY")
        held = self.call("step", ticks=3)
        self.assertEqual(held["trajectory_index"], stopped["trajectory_index"])
        self.assertEqual(held["sent_frames"], stopped["sent_frames"] + 3)
        self.assertEqual(self.call("reset")["state"], "idle")

    def test_cancel_prepared_does_not_start(self):
        self.call("prepare", sample_id="case1")
        self.call("cancel")
        self.assertEqual(self.call("step")["code"], "PREPARE_REQUIRED")

    def test_paths_root_and_tick_limits(self):
        missing = PickPlacePlugin()
        self.assertEqual(missing.dispatch("offline", {"operation": "prepare", "sample_id": "case1"})["code"], "SAMPLE_ROOT_NOT_CONFIGURED")
        self.assertEqual(self.call("prepare", sample_id="../case1")["code"], "INVALID_INPUT")
        self.assertEqual(self.call("step", ticks=101)["code"], "INVALID_INPUT")

    def test_stop_closes_without_hardware_unlock(self):
        self.call("prepare", sample_id="case1")
        self.call("step")
        self.assertEqual(self.card.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(self.call("status")["state"], "simulation_cancelled")
        self.assertEqual(self.call("step")["code"], "PLUGIN_STOPPED")
        self.assertEqual(self.card.dispatch("execute", {})["code"], "HARDWARE_EXECUTION_UNAVAILABLE")

    def test_reset_running_refused_and_schema_contains_unified_entry(self):
        self.call("prepare", sample_id="case1")
        self.call("step")
        self.assertEqual(self.call("reset")["code"], "INVALID_INPUT")
        schema = self.card.get_tool()["inputSchema"]
        self.assertIn("offline", schema["x-action-params"])
        self.assertEqual(self.card.dispatch("inspect", {})["recommended_entry"], "offline")


if __name__ == "__main__":
    unittest.main()

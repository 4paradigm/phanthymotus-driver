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
        record_sample(cls.root / "left_case", checked_demo_files("left"), origin="synthetic")

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.card = PickPlacePlugin({"sample_root": str(self.root)})
        self.addCleanup(self.card.stop)

    def call(self, operation, **args):
        return self.card.dispatch("offline", {"operation": operation, **args})

    def test_prepare_step_status_complete_and_no_restart(self):
        prepared = self.call("prepare", sample_id="case1")
        self.assertEqual(prepared["state"], "prepared")
        self.assertEqual(prepared["side"], "right")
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

    def test_prepare_matches_recorded_vop_class(self):
        result = self.call("prepare", sample_id="case1", target_label="fixture")
        self.assertEqual(result["state"], "prepared")
        result = self.call("prepare", sample_id="case1", target_label="cup")
        self.assertEqual(result["code"], "TARGET_NOT_FOUND")

    def test_prepare_left_arm_through_completion(self):
        prepared = self.call("prepare", sample_id="left_case", side="left")
        self.assertEqual((prepared["state"], prepared["side"]), ("prepared", "left"))
        plan = self.card.offline_session.plan
        start = plan["start"]
        frames = plan["frames"]
        self.assertTrue(any(f["q"]["left_shoulder_pitch_joint"] != start["left_shoulder_pitch_joint"]
                            for f in frames))
        self.assertTrue(all(f["q"]["right_shoulder_pitch_joint"] == start["right_shoulder_pitch_joint"]
                            for f in frames))
        for _ in range((len(frames) + 99) // 100 + 1):
            result = self.call("step", ticks=100)
            if result["state"] != "running":
                break
        self.assertEqual((result["state"], result["side"]), ("simulation_completed", "left"))
        self.assertEqual(result["hardware_commands_sent"], 0)
        self.assertEqual(self.call("status")["side"], "left")
        self.assertIsNone(self.call("reset")["side"])

    def test_physical_entry_rejects_left_plan_and_mismatched_right_plan(self):
        self.card.config.update(
            hardware_execution_enabled=True,
            right_hand_open_profile=[0] * 10,
            right_hand_soft_close_profile=[500] * 10)
        self.card.arm_control = self.card.hand_control = self.card.mode_control = object()
        self.card.nodes = object()
        left = self.call("prepare", sample_id="left_case", side="left")
        rejected = self.card.dispatch("execute", {
            "trajectory_id": left["trajectory_id"],
            "confirm": "SOFT_OBJECT_SUPERVISED",
        })
        self.assertEqual(rejected["code"], "RIGHT_ARM_ONLY")
        right = self.call("prepare", sample_id="case1", side="right")
        rejected = self.card.dispatch("execute", {
            "trajectory_id": right["trajectory_id"] + "-changed",
            "confirm": "SOFT_OBJECT_SUPERVISED",
        })
        self.assertEqual(rejected["code"], "TRAJECTORY_MISMATCH")

    def test_invalid_side_preserves_prepared_trajectory(self):
        prepared = self.call("prepare", sample_id="case1")
        result = self.call("prepare", sample_id="left_case", side="both")
        self.assertEqual(result["code"], "INVALID_INPUT")
        self.assertEqual(self.call("status")["trajectory_id"], prepared["trajectory_id"])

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
        self.assertEqual(self.card.dispatch("execute", {})["code"], "PLUGIN_STOPPED")

    def test_reset_running_refused_and_schema_contains_unified_entry(self):
        self.call("prepare", sample_id="case1")
        self.call("step")
        self.assertEqual(self.call("reset")["code"], "INVALID_INPUT")
        schema = self.card.get_tool()["inputSchema"]
        offline_params = schema["x-action-params"]["offline"]
        self.assertIn("side", offline_params["params"])
        self.assertEqual(offline_params["required"], ["operation"])
        self.assertEqual(self.card.dispatch("inspect", {})["recommended_entry"], "offline")


if __name__ == "__main__":
    unittest.main()

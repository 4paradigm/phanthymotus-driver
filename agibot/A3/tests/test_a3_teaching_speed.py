"""A3 Teaching previews and fixed playback speeds with a simulated Control card."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teaching import teaching_plugin
from agibot.A3.tests.test_teaching import FakeControl
from common.vendor_runtime import marked_strings


class TeachingSpeedTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.control = FakeControl(Path(tmp.name) / "recordings")
        self.service = teaching_plugin(self.control)
        self.addCleanup(self.service.stop)
        self.call = self.service.dispatch
        self.draft = {"draft_id": self.call("new", {})["id"]}
        self.call("record", self.draft)
        self.call("finish", self.draft)

    def trial(self, **options):
        args = dict(self.draft, **options)
        preview = self.call("trial", dict(args, execute=False))
        return self.call("trial", dict(args, execute=True, preview_id=preview["preview_id"],
                                       workspace_clear=True, take_control=True))

    def save_skill(self):
        self.trial(speed_scale=.75)
        self.control.last_action.update(status="completed", result={"reason": "replay_completed"})
        self.service.observer.join(2)
        self.assertIsNone(self.service.pending)
        saved = self.call("save", dict(self.draft, effect_confirmed=True, name="双臂", conditions="路径畅通"))
        self.assertIn("speed_scale", saved["skill"]["instruction"])
        self.assertNotIn("set_speed", saved["skill"]["instruction"])
        return saved["asset_id"]

    def test_speed_schema_and_validation_before_any_control_call(self):
        schema = self.service.get_tools()[0]["inputSchema"]
        speed = schema["properties"]["speed_scale"]
        self.assertEqual((speed["minimum"], speed["default"], speed["maximum"]), (.5, 1., 2.))
        actions = schema["x-action-params"]
        for name in ("preview", "run"):
            self.assertIn("speed_scale", actions[name]["params"])
            self.assertNotIn("speed_scale", actions[name]["required"])
        self.assertIn("trial", schema["x-workbench"]["actions"])
        self.assertNotIn("action_id", schema["properties"])
        for names in (actions, schema["x-workbench"]["actions"], schema["properties"]["action"]["enum"]):
            self.assertTrue({"speed_info", "set_speed"}.isdisjoint(names))
        with patch.object(self.control, "info") as info, patch.object(self.control, "teaching") as request:
            for action in ("trial", "preview", "run"):
                for value in (True, None, "1", .49, 2.01, float("inf"), float("nan")):
                    with self.subTest(action=action, speed=value), self.assertRaisesRegex(ValueError, "invalid_speed_scale"):
                        self.call(action, {"speed_scale": value})
            request.assert_not_called()
            info.assert_not_called()

    def test_trial_at_full_tracking_speed_can_run_at_double_speed(self):
        self.assertEqual(self.call("inspect", self.draft)["recording"]["max_speed_scale"], 2.)
        trial = self.trial(speed_scale=2.)
        self.assertEqual(trial["speed_scale"], 2.)
        self.assertEqual(self.control.plays[0]["speed_scale"], 2.)

    def test_trial_binds_requested_speed_even_when_limited_to_same_target(self):
        # A legacy clip with a 1.6 rad/s peak is limited to 1.25x.
        self.control.status["session"]["mapped"] = True
        self.draft = {"draft_id": self.call("new", {})["id"]}
        self.call("record", self.draft)
        self.control.capture.append(15_000_000, (.013,) + (0.,)*13)
        self.call("finish", self.draft)
        inspected = self.call("inspect", self.draft)["recording"]
        preview = self.call("trial", dict(self.draft, execute=False, speed_scale=2.))
        self.assertEqual(preview["requested_speed_scale"], 2.)
        self.assertEqual(preview["speed_scale"], inspected["max_speed_scale"])
        self.assertEqual(preview["speed_scale"], 1.25)
        self.assertEqual(preview["min_speed_scale"], inspected["min_speed_scale"])
        for speed in (1.5, 2.):
            with self.assertRaisesRegex(ValueError, "teaching_preview_expired"):
                self.call("trial", dict(self.draft, execute=True, preview_id=preview["preview_id"],
                                        workspace_clear=True, take_control=True, speed_scale=speed))
        self.assertFalse(self.control.plays)
        trial = self.trial(speed_scale=2.)
        self.assertEqual(trial["speed_scale"], preview["speed_scale"])
        self.assertEqual(self.control.plays[0]["speed_scale"], 2.)

    def test_late_confirmation_keeps_the_newer_preview(self):
        first = self.call("trial", dict(self.draft, execute=False, speed_scale=2.))
        second = self.call("trial", dict(self.draft, execute=False, speed_scale=.75))
        args = dict(self.draft, execute=True, workspace_clear=True, take_control=True)
        with self.assertRaisesRegex(ValueError, "teaching_preview_mismatch"):
            self.call("trial", dict(args, preview_id=first["preview_id"], speed_scale=2.))
        self.call("trial", dict(args, preview_id=second["preview_id"], speed_scale=.75))
        self.assertEqual([p["speed_scale"] for p in self.control.plays], [.75])

    def test_skill_speed_requires_fresh_preview_and_does_not_inherit_trial_speed(self):
        asset = {"asset_id": self.save_skill()}
        self.assertEqual(self.call("preview", asset)["speed_scale"], 1.)
        preview = self.call("preview", dict(asset, speed_scale=.5))
        args = dict(preview["execution_arguments"], workspace_clear=True, take_control=True)
        self.assertEqual(args["speed_scale"], .5)
        with self.assertRaisesRegex(ValueError, "teaching_preview_expired"):
            self.call("run", dict(args, speed_scale=1.))
        self.assertEqual(len(self.control.plays), 1)
        args.update(preview_id=self.call("preview", dict(asset, speed_scale=.5))["preview_id"])
        run = self.call("run", args)
        self.assertEqual(run["speed_scale"], .5)
        self.assertEqual(self.control.plays[-1]["speed_scale"], .5)

    def test_status_does_not_release_the_trial_completion_gate(self):
        result = self.trial()
        self.assertEqual(marked_strings(result), [result["action_id"]])
        # The real Control stores a plain ID in last_action and marks only its play reply.
        self.control.last_action["action_id"] = str(result["action_id"])
        self.assertEqual(marked_strings(self.call("info", {})), [])
        self.assertEqual(marked_strings(self.service.pending), [])

    def test_saved_skill_can_preview_and_run_at_double_speed(self):
        preview = self.call("preview", {"asset_id": self.save_skill(), "speed_scale": 2.})
        self.assertEqual(preview["speed_scale"], 2.)
        args = dict(preview["execution_arguments"], workspace_clear=True, take_control=True)
        self.assertEqual(self.call("run", args)["speed_scale"], 2.)
        self.assertEqual(self.control.plays[-1]["speed_scale"], 2.)

    def test_stale_live_speed_actions_cannot_affect_a_running_trial_or_block_stop(self):
        trial = self.trial(speed_scale=.75)
        self.assertNotIn("session_id", self.service.pending)
        with patch.object(self.control, "teaching") as request:
            for action in ("set_speed", "speed_info"):
                with self.assertRaisesRegex(ValueError, "unknown_teaching_action"):
                    self.call(action, {"action_id": trial["action_id"], "speed_scale": 2.})
            request.assert_not_called()
        self.assertEqual([p["speed_scale"] for p in self.control.plays], [.75])
        args = {"speed_scale": "hidden"}
        self.assertTrue(self.call("info", args)["busy"])
        self.assertEqual(args, {"speed_scale": "hidden"})
        self.assertEqual(self.call("stop", args)["state"], "idle")
        self.assertEqual(self.control.last_action["status"], "cancelled")


if __name__ == "__main__":
    unittest.main()

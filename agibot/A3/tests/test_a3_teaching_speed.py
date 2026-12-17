"""A3 Teaching previews and fixed playback speeds with a simulated Control card."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.tests.test_teaching import TeachingFixture


class TeachingSpeedTests(TeachingFixture):
    def setUp(self):
        super().setUp()
        self.call = self.service.dispatch
        self.record()

    def record(self, *frames):
        self.draft = {"draft_id": self.call("new", {})["id"]}
        self.call("record", self.draft)
        for t, q in frames:
            self.control.capture.append(t, q)
        self.call("finish", self.draft)

    def preview(self, **options):
        return self.call("trial", dict(self.draft, execute=False, **options))

    def confirm(self, preview, **options):
        return self.call("trial", dict(self.draft, execute=True, preview_id=preview["preview_id"],
                                       workspace_clear=True, take_control=True, **options))

    def trial(self, **options):
        return self.confirm(self.preview(**options), **options)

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
        # A legacy clip with a 3.2 rad/s peak is limited to 1.25x.
        self.control.status["session"]["mapped"] = True
        self.record((12_500_000, (.013,) + (0.,)*13))
        inspected = self.call("inspect", self.draft)["recording"]
        preview = self.preview(speed_scale=2.)
        self.assertEqual(preview["requested_speed_scale"], 2.)
        self.assertEqual(preview["speed_scale"], inspected["max_speed_scale"])
        self.assertEqual(preview["speed_scale"], 1.25)
        self.assertEqual(preview["min_speed_scale"], inspected["min_speed_scale"])
        for speed in (1.5, 2.):
            with self.assertRaisesRegex(ValueError, "teaching_preview_expired"):
                self.confirm(preview, speed_scale=speed)
        self.assertFalse(self.control.plays)
        trial = self.trial(speed_scale=2.)
        self.assertEqual(trial["speed_scale"], preview["speed_scale"])
        self.assertEqual(self.control.plays[0]["speed_scale"], 2.)


if __name__ == "__main__":
    unittest.main()

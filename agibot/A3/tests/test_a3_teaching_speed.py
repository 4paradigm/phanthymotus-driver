"""A3 Teaching speed controls with temporary recordings and a simulated Control card."""
from contextlib import contextmanager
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
        return saved["asset_id"]

    def test_speed_schema_and_validation_before_any_control_call(self):
        schema = self.service.get_tools()[0]["inputSchema"]
        speed = schema["properties"]["speed_scale"]
        self.assertEqual((speed["minimum"], speed["default"], speed["maximum"]), (.5, 1., 2.))
        actions = schema["x-action-params"]
        for name in ("preview", "run"):
            self.assertIn("speed_scale", actions[name]["params"])
            self.assertNotIn("speed_scale", actions[name]["required"])
        self.assertEqual(actions["set_speed"]["required"], ["speed_scale"])
        self.assertIn("speed_info", actions)
        self.assertTrue({"trial", "speed_info", "set_speed"} <= set(schema["x-workbench"]["actions"]))
        with patch.object(self.control, "info") as info, patch.object(self.control, "teaching") as request:
            with self.assertRaisesRegex(ValueError, "missing_speed_scale"):
                self.call("set_speed", {})
            for action in ("trial", "preview", "run", "set_speed"):
                for value in (True, None, "1", .49, 2.01, float("inf"), float("nan")):
                    with self.subTest(action=action, speed=value), self.assertRaisesRegex(ValueError, "invalid_speed_scale"):
                        self.call(action, {"speed_scale": value})
            request.assert_not_called()
            info.assert_not_called()

    def test_trial_binds_requested_speed_even_when_limited_to_same_target(self):
        # The test recording already moves at 0.5 rad/s at normal speed.
        inspected = self.call("inspect", self.draft)["recording"]
        preview = self.call("trial", dict(self.draft, execute=False, speed_scale=2.))
        self.assertEqual(preview["requested_speed_scale"], 2.)
        self.assertEqual(preview["speed_scale"], inspected["max_speed_scale"])
        self.assertLess(preview["speed_scale"], 1.5)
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
        with patch.object(self.control, "teaching", return_value={"active": False, "speed_scale": 1.}) as request:
            self.assertFalse(self.call("speed_info", {})["active"])
            request.assert_called_once_with("speed_info", "epoch", action_id=run["action_id"])

    def test_status_does_not_release_the_trial_completion_gate(self):
        result = self.trial()
        self.assertEqual(marked_strings(result), [result["action_id"]])
        # The real Control stores a plain ID in last_action and marks only its play reply.
        self.control.last_action["action_id"] = str(result["action_id"])
        self.assertEqual(marked_strings(self.call("info", {})), [])
        self.assertEqual(marked_strings(self.service.pending), [])

    def test_implicit_speed_request_cannot_follow_a_trial_change_while_waiting(self):
        @contextmanager
        def admit_during_wait():
            self.service.pending = {"action_id": "new", "session_id": "epoch"}
            yield

        with patch.object(self.service, "lock", admit_during_wait()), patch.object(self.control, "teaching") as call:
            with self.assertRaisesRegex(ValueError, "teaching_replay_changed"):
                self.call("set_speed", {"speed_scale": 2.})
            call.assert_not_called()
        self.service.pending = None

    def test_live_speed_uses_original_session_and_action_without_extra_queries(self):
        ident = self.trial()["action_id"]
        reply = dict(active=True, action_id=str(ident), speed_scale=.75, current_speed_scale=.92,
                     requested_speed_scale=.75, min_speed_scale=.5, max_speed_scale=1.)
        with patch.object(self.control, "info") as info, patch.object(self.control, "teaching", return_value=reply) as request:
            self.assertEqual(self.call("set_speed", {"action_id": ident, "speed_scale": .75}), reply)
            request.assert_called_once_with("set_speed", "epoch", action_id=ident, speed_scale=.75)
            request.reset_mock()
            self.assertEqual(self.call("speed_info", {"speed_scale": "stale"}), reply)
            request.assert_called_once_with("speed_info", "epoch", action_id=ident)
            request.reset_mock()
            with self.assertRaisesRegex(ValueError, "teaching_replay_changed"):
                self.call("set_speed", {"action_id": "old", "speed_scale": 1.})
            self.assertFalse(self.call("speed_info", {"action_id": "old"})["active"])
            request.assert_not_called()
            info.assert_not_called()

    def test_other_controls_replay_is_out_of_scope_and_hidden_field_is_ignored(self):
        self.control.status["last_action"] = {"status": "running", "action_id": "direct"}
        args = {"speed_scale": "hidden"}
        self.assertTrue(self.call("info", args)["busy"])
        self.assertEqual(args, {"speed_scale": "hidden"})
        with patch.object(self.control, "teaching") as request:
            self.assertEqual(self.call("speed_info", args), {"active": False, "speed_scale": 1.})
            with self.assertRaisesRegex(ValueError, "no_active_teaching_replay"):
                self.call("set_speed", {"speed_scale": 1., "action_id": "direct"})
            request.assert_not_called()
        self.assertEqual(self.call("stop", args)["state"], "idle")


if __name__ == "__main__":
    unittest.main()

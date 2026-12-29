"""Offline end-to-end tests through both Q1 cards, using a synthetic joint stream."""
import sys
import tempfile
import unittest
from pathlib import Path
from threading import Event
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from common.vendor_runtime import DriverBundle
from action_recording import ActionRecordingCard
from arm_gesture import ArmGestureCard
from replay_controller import ReplayController
from upper_replay import NS, UpperReplay
from vendor_link import VendorLink


STAND = (0., 0., 0., .2, 0., 1., 0., -.2, 0., 1.)


class GestureTest(unittest.TestCase):
    def setUp(self):
        self.now = NS
        self.sent = []
        self.child = UpperReplay(Mock(), self.sent.append, lambda: self.now)
        self.child.observe(self.now, STAND)
        self.link = VendorLink(0)
        self.link.registration_refresh = Event()
        self.child.on_catalog = lambda names: self.link._route(("replay_catalog", names))
        self.link.request = Mock(side_effect=lambda kind, payload, timeout: self.child.handle(*payload))
        self.link.reserve_teaching = Mock(return_value=True)
        robot = Mock()
        robot.start_recording.side_effect = lambda: dict(accepted=True, status=1)
        robot.abort_capture.return_value = dict(accepted=True, code=0, status=1)
        self.controller = ReplayController(self.link)
        self.recording = ActionRecordingCard(0, motion_link=self.link, robot=robot, replay=self.controller)
        self.gesture = ArmGestureCard(self.recording, self.link)
        self.bundle = DriverBundle([self.recording, self.gesture])
        self.addCleanup(self.bundle.stop_all)

    def call(self, action, **args):
        return self.bundle.dispatch("arm_gesture", {"action": action, **args})

    def record(self, name, amplitude=.1, *, auto=False):
        start = self.recording.dispatch("start_replay", {"clip_name": name, "confirm": True})
        self.assertEqual(start["state"], "capturing")
        for i in range(1501 if auto else 101):
            self.now += 20_000_000
            pose = list(STAND)
            pose[2] += amplitude * max(0, min(i, 100 - i)) / 50
            self.child.observe(self.now, pose)
        finish = self.recording.dispatch("finish_and_save_replay", {})
        self.assertEqual(finish["state"], "ready")

    def tick(self, n):
        for _ in range(n):
            self.now += 10_000_000
            self.child.observe(self.now, self.sent[-1] if self.sent else STAND)
            self.child.tick()

    def choices(self):
        return self.bundle.get_all_tools()[1]["inputSchema"]["properties"]["clip_name"].get("enum", [])

    def test_canvas_order_and_schema(self):
        recording, gesture = self.bundle.get_all_tools()
        schema = recording["inputSchema"]
        actions = schema["properties"]["action"]["enum"]
        self.assertEqual([a for a in actions if a != "info"], [
            "start", "stop", "config", "rename_recording", "confirm_session_ended",
            "list_recordings", "list_replays", "start_recording", "start_replay",
            "finish_and_save_recording", "finish_and_save_replay", "play_recording", "play_replay",
            "delete_recording", "delete_replay", "stop_playback", "stop_replay", "status", "switch_replay_mode"])
        self.assertEqual(list(schema["x-action-params"]), actions)
        self.assertNotIn("speed_scale", schema["properties"])
        self.assertEqual(gesture["inputSchema"]["x-resource"], schema["x-resource"])
        self.link.request.assert_not_called()
        self.record("welcome")
        schema = self.gesture.get_tool()["inputSchema"]
        self.assertEqual(schema["properties"]["clip_name"]["oneOf"][0]["title"], "welcome.json")
        self.assertEqual(schema["x-completion"]["actions"], ["play", "play_file"])
        try:
            from jsonschema import Draft202012Validator
        except ImportError:
            return
        Draft202012Validator.check_schema(schema)
        validator = Draft202012Validator(schema)
        self.assertTrue(validator.is_valid(dict(action="play", clip_name="welcome", confirm=True)))
        self.assertFalse(validator.is_valid(dict(action="play", clip_name="missing", confirm=True)))
        self.assertFalse(validator.is_valid(dict(action="play_file", file_name="welcome.json", confirm=False)))

    def test_new_overwritten_deleted_and_stale_selection(self):
        self.assertEqual(self.choices(), [])
        self.record("zjy")
        self.assertTrue(self.link.registration_refresh.is_set())
        self.link.registration_refresh.clear()
        self.record("zjy", .2)
        self.assertEqual(self.choices(), ["zjy"])
        self.record("222")
        self.assertEqual(self.choices(), ["222", "zjy"])
        self.assertEqual(self.call("play", clip_name="zjy", confirm=True)["state"], "playing")
        self.tick(200)
        self.assertAlmostEqual(max(q[2] for q in self.sent), .2)
        self.link.registration_refresh.clear()
        self.recording.dispatch("delete_replay", {"clip_name": "zjy", "confirm_delete": True})
        self.assertTrue(self.link.registration_refresh.is_set())
        self.assertEqual(self.choices(), ["222"])
        self.assertEqual(self.call("play", clip_name="zjy", confirm=True)["error"], "replay_clip_not_found")
        self.assertFalse(self.child.playing)

    def test_saved_json_reloads_and_failed_overwrite_keeps_previous_clip(self):
        with tempfile.TemporaryDirectory() as directory:
            self.child.storage_dir = Path(directory)
            self.record("welcome")
            self.assertTrue(self.call("list_replays")["clips"][0]["persisted"])
            prior = self.child.clips["welcome"]
            with patch.object(self.child, "_persist_clip", return_value=False):
                with self.assertRaisesRegex(ValueError, "replay_save_failed"):
                    self.child._save_named("welcome", [], 1.)
            self.assertIs(self.child.clips["welcome"], prior)
            self.link._route(("replay_catalog", ()))
            reloaded = UpperReplay(Mock(), self.sent.append, lambda: self.now, storage_dir=directory)
            reloaded.on_catalog = self.child.on_catalog
            self.child = reloaded
            self.child.publish_catalog()
            self.child.observe(self.now, STAND)
            self.assertEqual(self.choices(), ["welcome"])
            self.assertEqual(self.call("play", clip_name="welcome", confirm=True)["state"], "playing")
            self.tick(200)
            self.assertAlmostEqual(max(q[2] for q in self.sent), .1)

    def test_auto_finish_and_child_restart_snapshot(self):
        self.record("new", auto=True)
        self.assertEqual(self.choices(), ["new"])
        self.link._route(("replay_catalog", ("legacy", "wave1")))
        self.assertEqual(self.choices(), ["legacy", "wave1"])

    def test_named_file_fixed_rate_and_repetitions(self):
        self.record("wave1")
        start = self.call("play_file", file_name="wave1.json", speed_scale=2, cycles=2, confirm=True)
        self.assertEqual(start["speed_scale"], 2.)
        self.assertIn("error", self.call("set_speed", speed_scale=1))
        self.tick(100)
        self.assertEqual(self.call("status")["cycle"], 2)
        self.tick(100)
        self.assertEqual(self.child.state, "commands_sent")
        self.assertEqual(sum(abs(q[2] - .1) < 1e-7 for q in self.sent), 2)
        self.assertEqual(self.sent[-1], STAND)

    def test_uniform_ceiling_includes_slow_segments(self):
        self.record("fast")
        frames = self.child.clips["fast"]["frames"]
        frames[1] = (frames[1][0], (*STAND[:2], .06, *STAND[3:]))
        start = self.call("play", clip_name="fast", speed_scale=2, confirm=True)
        self.assertAlmostEqual(start["speed_scale"], .5)
        self.tick(100)
        status = self.call("status")
        self.assertAlmostEqual(status["position_s"], .5)
        self.assertAlmostEqual(status["speed_scale"], .5)
        self.assertEqual(status["requested_speed_scale"], 2.)

    def test_fail_closed_and_cancel_scope(self):
        self.record("hello")
        for args in ({"clip_name": ""}, {"clip_name": "../hello"}, {"clip_name": "hello.csv"},
                     {"confirm": 1}, {"cycles": True}, {"cycles": 6}, {"speed_scale": .49},
                     {"speed_scale": float("nan")}, {"speed_scale": True}):
            result = self.call("play", **{"confirm": True, "clip_name": "hello", **args})
            self.assertFalse(result["accepted"])
        self.assertFalse(self.child.playing)
        self.recording.dispatch("play_replay", {"confirm": True, "clip_name": "hello"})
        self.call("cancel")
        self.assertTrue(self.child.playing)
        self.assertIn("error", self.call("play", clip_name="hello", confirm=True))
        self.recording.dispatch("stop_replay", {})
        self.assertFalse(self.child.playing)

    def test_completion_and_interrupt_are_owned_by_gesture(self):
        self.record("wave1")
        notified = Event()
        self.recording._notify = Mock(side_effect=lambda *a, **kw: notified.set())
        run = self.call("play", clip_name="wave1", confirm=True)
        hook = self.gesture.get_tool()["inputSchema"]["x-hooks"]["on_interrupt_all"]
        self.assertEqual(self.bundle.dispatch("arm_gesture", hook)["state"], "idle")
        self.assertFalse(notified.is_set())
        self.bundle.action_response_sent(run["action_id"])
        self.assertTrue(notified.wait(1))
        self.recording._notify.assert_called_once()
        args = self.recording._notify.call_args.args
        self.assertEqual((args[1], args[3]), ("cancelled", "arm_gesture"))
        self.assertFalse(args[2]["execution_confirmed"])

    def test_list_replays_uses_explicit_method_and_handles_missing_replay(self):
        self.record("alpha")
        with patch.object(self.recording, "dispatch", wraps=self.recording.dispatch) as spy:
            listed = self.call("list_replays")
        self.assertEqual([row["clip_name"] for row in listed["clips"]], ["alpha"])
        spy.assert_not_called()

        bare_recording = ActionRecordingCard(0, motion_link=self.link, robot=Mock(), replay=None)
        bare_gesture = ArmGestureCard(bare_recording, self.link)
        for action in ("status", "info", "stop", "cancel", "list_replays"):
            result = bare_gesture.dispatch(action, {})
            self.assertEqual(result["error"], "replay_unavailable")
            self.assertFalse(result["accepted"])
            self.assertFalse(result["execution_confirmed"])
            if action in ("status", "info"):
                self.assertFalse(result["body_control_reserved"])

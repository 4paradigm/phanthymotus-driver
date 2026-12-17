import math
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from playback_speed import PlaybackSpeedCard, SPEED_PRESETS, UpperReplayCard
from upper_replay import NS, STAND, UpperReplay


class ReplayTest(unittest.TestCase):
    def setUp(self):
        self.now = NS
        self.commands = []
        self.check = Mock()
        self.replay = UpperReplay(self.check, self.commands.append, lambda: self.now)
        link = Mock()
        link.request.side_effect = lambda kind, payload, timeout: self.replay.handle(*payload)
        self.speed = PlaybackSpeedCard(link)
        self.owner = UpperReplayCard(link)
        self.replay.observe(self.now, STAND)
        self.owner.dispatch("capture", {})
        for i in range(101):
            self.now += 20_000_000
            pose = list(STAND)
            pose[2] += min(i, 100 - i) * .004
            self.replay.observe(self.now, tuple(pose))
        self.assertEqual(self.owner.dispatch("finish", {})["state"], "ready")

    def play(self, speed=1):
        return self.owner.dispatch("play", {"confirm": True, "speed_scale": speed})

    def advance(self, count):
        for _ in range(count):
            self.now += 10_000_000
            self.replay.observe(self.now, self.commands[-1] if self.commands else STAND)
            self.replay.tick()

    def test_retime(self):
        self.play()
        self.advance(50)
        result = self.speed.dispatch("preset", {"preset": "0.5x"})
        self.assertEqual(result["position_s"], .5)
        self.assertEqual(result["current_speed_scale"], 1)
        self.advance(25)
        self.assertAlmostEqual(self.speed.dispatch("info", {})["position_s"], .6875)
        self.speed.dispatch("set_speed", {"speed_scale": 1.5})
        self.advance(50)
        self.assertAlmostEqual(self.replay.info()["position_s"], 1.1875)
        self.assertAlmostEqual(self.commands[-1][2], STAND[2] + .1625)
        self.advance(60)
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertEqual(len(self.commands), 180)
        self.assertEqual(self.commands[-1], STAND)
        self.assertTrue(all(p[:2] == STAND[:2] for p in self.commands))
        self.assertEqual(self.play()["speed_scale"], 1.)

    def test_motion_contract(self):
        from jsonschema import Draft202012Validator
        schema = self.owner.get_tool()["inputSchema"]
        self.assertIs(schema["x-is-dangerous"], True)
        self.assertCountEqual(schema["x-resource"], ["arm_l", "arm_r", "waist"])
        self.assertNotIn("default", schema["properties"]["confirm"])
        self.assertEqual(schema["x-action-params"]["play"]["required"], ["confirm"])
        self.assertEqual(schema["x-completion"], {"actions": ["play"], "timeout": 75})
        Draft202012Validator.check_schema(schema)
        validator = Draft202012Validator(schema)
        for action in ("capture", "finish", "info", "stop"):
            self.assertTrue(validator.is_valid({"action": action}))
        self.assertFalse(validator.is_valid({"action": "play"}))
        for value in (False, 1, "true", None):
            self.assertFalse(validator.is_valid({"action": "play", "confirm": value}))
            self.assertIn("error", self.owner.dispatch("play", {"confirm": value}))
        self.assertTrue(validator.is_valid({"action": "play", "confirm": True}))

    def test_input(self):
        self.assertEqual(self.speed.dispatch("preset", {"preset": "1x"})["error"], "no_adjustable_replay")
        self.assertIn("error", self.owner.dispatch("play", {}))
        self.assertIn("error", self.speed.dispatch("preset", {"preset": []}))
        for value in [True, None, math.nan, .4, 2.1]:
            self.assertIn("error", self.play(value))
        self.play()
        for preset, scale in SPEED_PRESETS.items():
            self.assertEqual(self.speed.dispatch("preset", {"preset": preset})["speed_scale"], scale)

    def test_clamp(self):
        self.replay.maximum = 1.25
        result = self.play(2)
        self.assertEqual((result["requested_speed_scale"], result["speed_scale"]), (2, 1.25))

    def test_stop(self):
        self.play()
        self.advance(10)
        self.owner.stop()
        self.advance(20)
        self.assertEqual(len(self.commands), 10)

    def test_mode_loss(self):
        self.play()
        self.advance(2)
        self.check.side_effect = ValueError("custom_upper_required")
        self.advance(3)
        self.assertEqual(len(self.commands), 2)
        self.assertEqual(self.replay.failure, "custom_upper_required")

    def test_stale(self):
        self.play()
        self.now += NS
        self.replay.tick()
        self.assertFalse(self.commands)
        self.assertEqual(self.replay.failure, "stale_joint_feedback")

    def test_bad_feedback(self):
        self.play()
        self.replay.observe(self.now + 1, (math.nan,) * 10)
        self.advance(2)
        self.assertFalse(self.commands)
        self.assertFalse(self.replay.playing)

    def test_pose_mismatch(self):
        self.now += NS
        self.replay.observe(self.now, (1.,) + STAND[1:])
        self.assertEqual(self.play()["error"], "start_pose_mismatch")
        self.assertFalse(self.commands)


    def test_approach_does_not_jump_or_advance_recording(self):
        initial = list(STAND)
        initial[2] += .012
        self.now += 10_000_000
        self.replay.observe(self.now, tuple(initial))
        self.assertEqual(self.play(2)["phase"], "approach")
        self.advance(4)
        self.assertEqual(self.replay.info()["position_s"], 0.)
        self.assertAlmostEqual(self.commands[-1][2], STAND[2] + .006)
        self.assertEqual(self.speed.dispatch("preset", {"preset": "1x"})["error"], "approach_in_progress")
        self.advance(5)
        self.assertAlmostEqual(self.replay.info()["position_s"], .02, places=7)
        self.assertLessEqual(abs(self.commands[0][2] - initial[2]), .001501)

    def test_fixed_durations(self):
        for speed, count in [(2., 100), (1., 200), (.5, 400)]:
            # Feed the completed pose back before timing the next independent run.
            self.now += 10_000_000
            self.replay.observe(self.now, STAND)
            self.commands.clear()
            self.assertEqual(self.play(speed)["phase"], "trajectory")
            self.advance(count)
            self.assertEqual(self.replay.state, "commands_sent")
            self.assertEqual(len(self.commands), count)

    def test_timing_gap(self):
        self.play()
        self.now += 50_000_000
        self.replay.tick()
        self.assertEqual(self.replay.failure, "command_timing_fault")
        self.assertFalse(self.commands)

    def test_tracking_loss(self):
        self.play()
        self.now += 10_000_000
        self.replay.observe(self.now, STAND[:-1] + (0.,))
        self.replay.tick()
        self.assertEqual(self.replay.failure, "tracking_error")
        self.assertFalse(self.commands)

    def test_shoulder_roll_limit(self):
        self.owner.dispatch("capture", {})
        for i in range(101):
            self.now += 20_000_000
            pose = list(STAND)
            pose[7] += min(i, 100 - i) * .007
            self.replay.observe(self.now, tuple(pose))
        self.assertEqual(self.owner.dispatch("finish", {})["error"], "outside_replay_envelope")

    def test_disabled(self):
        self.check.side_effect = ValueError("upper_replay_disabled")
        self.assertEqual(self.play()["error"], "upper_replay_disabled")
        self.advance(2)
        self.assertFalse(self.commands)

    def test_g1_clock_parity(self):
        import runpy
        g1 = Path(__file__).resolve().parents[3] / "unitree/g1/playback_speed.py"
        if not g1.exists():
            self.skipTest("G1 source only present in the full driver checkout")
        reference = runpy.run_path(str(g1))
        self.assertEqual(reference["SPEED_PRESETS"], SPEED_PRESETS)
        self.play()
        g = reference["ReplayTempo"](self.now, 2.)
        origin = g.position(self.now)
        for i in range(1001):
            if i in (100, 300, 500, 700, 800):
                scale = {100: .5, 300: 1.5, 500: 2., 700: .8, 800: 1.}[i]
                g.set_speed(scale, lambda: self.now)
                self.speed.dispatch("set_speed", {"speed_scale": scale})
            self.assertEqual(g.status(self.now), self.replay.tempo.status(self.now))
            self.assertAlmostEqual(g.position(self.now) - origin, self.replay.tempo.position(self.now))
            self.now += 10_000_000


class CompletionLink:
    def __init__(self, info):
        self.info = info
        self.calls = []
        self.info_seen = threading.Event()

    def request(self, kind, payload, timeout):
        action = payload[0]
        self.calls.append(action)
        if action == "play":
            return {"state": "playing", "frames": 101, "execution_confirmed": False}
        if action == "info":
            self.info_seen.set()
            result = self.info()
            if isinstance(result, Exception):
                raise result
            return result
        if action == "stop":
            return {"state": "stopped"}
        return {"state": "ready"}


class ReplayCompletionTest(unittest.TestCase):
    def make_card(self, info, timeout=1):
        link = CompletionLink(info)
        card = UpperReplayCard(link)
        card._timeout, card._poll = timeout, .002
        events = []
        done = threading.Event()

        def notify(*args, **kwargs):
            events.append((args, kwargs))
            done.set()

        card._notify = notify
        return card, link, events, done

    def wait(self, event):
        self.assertTrue(event.wait(1), "replay completion was not reported")

    def test_success_waits_for_response_and_does_not_claim_execution(self):
        terminal = {"state": "commands_sent", "frames": 101, "execution_confirmed": False}
        card, link, events, done = self.make_card(lambda: terminal)
        reply = card.dispatch("play", {"confirm": True})
        action_id = reply["action_id"]
        self.assertIsInstance(action_id, str)
        self.assertEqual(type(action_id).response_mark, "q1_upper_replay")
        self.assertEqual(link.calls, ["play"])
        self.assertEqual(events, [])
        card.response_sent(str(action_id))  # A plain string is not our receipt.
        card.response_sent(action_id)
        self.wait(done)
        card.response_sent(action_id)
        self.assertEqual(len(events), 1)
        args, kwargs = events[0]
        self.assertEqual(args[:2], (str(action_id), "completed"))
        self.assertEqual(args[3], "upper_replay")
        for key, value in terminal.items():
            self.assertEqual(args[2][key], value)
        self.assertEqual(kwargs, {"retries": 2, "verify_ack": True})
        self.assertFalse(args[2]["execution_confirmed"])
        self.assertIn("不确认", args[2]["message"])

    def test_active_replay_refuses_new_motion_without_sending(self):
        finish = threading.Event()
        playing = {"state": "playing", "frames": 101, "execution_confirmed": False}
        card, link, events, done = self.make_card(
            lambda: {"state": "commands_sent", "frames": 101} if finish.is_set() else playing)
        reply = card.dispatch("play", {"confirm": True})
        card.response_sent(reply["action_id"])
        self.assertTrue(link.info_seen.wait(1))
        for action in ("play", "capture", "finish"):
            refused = card.dispatch(action, {"confirm": True})
            self.assertEqual(refused["error"], "replay_action_pending")
            self.assertFalse(refused["accepted"])
        self.assertEqual(link.calls.count("play"), 1)
        self.assertNotIn("capture", link.calls)
        self.assertEqual(events, [])
        finish.set()
        self.wait(done)
        self.assertEqual(events[0][0][1], "completed")
        self.assertNotIn("playing", [event[0][1] for event in events])

    def test_stop_is_cancelled_and_reported_without_execution_claim(self):
        stopped = threading.Event()
        card, link, events, done = self.make_card(
            lambda: {"state": "stopped", "frames": 3} if stopped.is_set()
            else {"state": "playing", "frames": 101})
        original_request = link.request

        def request(kind, payload, timeout):
            result = original_request(kind, payload, timeout)
            if payload[0] == "stop":
                stopped.set()
            return result

        link.request = request
        reply = card.dispatch("play", {"confirm": True})
        card.response_sent(reply["action_id"])
        self.assertTrue(link.info_seen.wait(1))
        card.dispatch("stop", {})
        self.wait(done)
        args = events[0][0]
        self.assertEqual(args[1], "cancelled")
        self.assertEqual(args[2]["state"], "stopped")
        self.assertFalse(args[2]["execution_confirmed"])

    def test_preempted_status_and_failure_are_distinct_terminal_events(self):
        cases = [
            ({"state": "cancelled", "accepted": False}, "cancelled", "stopped", None),
            ({"state": "error", "error": "tracking_error"}, "error", "error", "tracking_error"),
            ({"state": "idle"}, "error", "unknown", "replay_status_unknown"),
            ({"state": "unknown", "error": "send_failed"}, "error", "unknown", "replay_status_unknown"),
            (RuntimeError("link closed"), "error", "unknown", "replay_status_unavailable: link closed"),
        ]
        for sample, status, state, error in cases:
            with self.subTest(sample=sample):
                card, _, events, done = self.make_card(lambda sample=sample: sample)
                reply = card.dispatch("play", {"confirm": True})
                card.response_sent(reply["action_id"])
                self.wait(done)
                args = events[0][0]
                self.assertEqual((args[1], args[2]["state"], args[2].get("error")),
                                 (status, state, error))
                self.assertFalse(args[2]["execution_confirmed"])

    def test_timeout_stops_best_effort_and_never_reports_completion(self):
        card, link, events, done = self.make_card(lambda: {"state": "playing"}, timeout=.005)
        reply = card.dispatch("play", {"confirm": True})
        card.response_sent(reply["action_id"])
        self.wait(done)
        args = events[0][0]
        self.assertEqual(args[1], "error")
        self.assertEqual(args[2]["state"], "unknown")
        self.assertEqual(args[2]["error"], "completion_timeout")
        self.assertFalse(args[2]["execution_confirmed"])
        self.assertIn("stop", link.calls)

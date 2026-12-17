import math
import sys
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

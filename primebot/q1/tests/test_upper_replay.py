import math
from itertools import groupby
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from action_recording import ActionRecordingCard
from playback_speed import PlaybackSpeedCard, ReplayController, SPEED_PRESETS
from preset_postures import BODY
from upper_replay import (APPROACH_VELOCITY, FEEDBACK_LIMIT_MARGIN, HOLD_ENTER, HOLD_RELEASE, HOLD_TIMEOUT_NS,
                          JOINT_VELOCITIES, LIMITS, MAX_CLIP_FILE_BYTES, NS, TRACKING_LIMIT, UPPER,
                          VELOCITY_FEEDFORWARD_GAIN, WAIST_ROLL_TRACKING_LIMIT, WAIST_ROLL_VELOCITY,
                          WAIST_YAW_VELOCITY, UpperReplay)

# SDK custom-upper example stand pose, radians (2 waist + 8 arm joints).
STAND = (-.01982, -.000216, .01723, .22511, -.00353, 1.01867, .01716, -.22262, .00420, 1.01853)


class ReplayTest(unittest.TestCase):
    def setUp(self):
        self.now = NS
        self.commands = []
        self.check = Mock()
        self.replay = UpperReplay(self.check, self.commands.append, lambda: self.now)
        link = Mock()
        link.request.side_effect = lambda kind, payload, timeout: self.replay.handle(*payload)
        self.speed = PlaybackSpeedCard(link)
        self.owner = ReplayController(link)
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

    def record_samples(self, count, step=20_000_000, jump=0.):
        for i in range(count):
            self.now += step
            pose = list(STAND)
            if i == 1:
                pose[2] += jump
            self.replay.observe(self.now, tuple(pose))

    def test_auto_finish_and_late_finish_at_34_seconds(self):
        self.replay._persist_clip = Mock(return_value=True)
        start = self.owner.dispatch("capture", {"clip_name": "wave"})
        self.assertEqual((start["frames"], start["remaining_s"]), (0, 30))
        self.assertNotIn("persisted", start)
        self.record_samples(501)
        self.assertEqual(self.replay.info()["remaining_s"], 20)
        self.record_samples(1000)
        self.assertEqual(self.replay.info()["state"], "ready")
        self.now += 4 * NS
        reply = self.owner.dispatch("finish", {})
        self.assertTrue(reply["auto_finished"] and reply["persisted"])
        self.assertEqual((reply["duration_s"], reply["clip_name"]), (30, "wave"))
        self.replay._persist_clip.assert_called_once()
        self.assertFalse(self.commands)

    def test_crossing_limit_keeps_last_valid_frame_and_accepts_late_name(self):
        self.owner.dispatch("capture", {})
        self.record_samples(1306, step=23_000_000)
        reply = self.owner.dispatch("finish", {"clip_name": "late"})
        self.assertEqual(reply["clip_name"], "late")
        self.assertTrue(29.97 < reply["duration_s"] <= 30)
        self.assertTrue(reply["auto_finished"])

    def test_fast_clip_retimed_below_ui_minimum_even_after_speed_change(self):
        self.owner.dispatch("capture", {"clip_name": "quick"})
        self.record_samples(51, jump=.1)
        saved = self.owner.dispatch("finish", {})
        self.assertAlmostEqual(saved["max_speed_scale"], .3)
        started = self.owner.dispatch("play", {"confirm": True, "clip_name": "quick"})
        self.assertAlmostEqual(started["speed_scale"], .3)
        self.advance(2)
        self.assertAlmostEqual(self.speed.dispatch("preset", {"preset": "2x"})["speed_scale"], .3)
        self.advance(340)
        self.assertEqual(self.replay.state, "commands_sent")
        for a, b in zip([STAND] + self.commands, self.commands):
            self.assertLessEqual(abs(b[2] - a[2]), .015000001)

    def test_one_fast_swing_no_longer_rejects_a_30_second_clip(self):
        self.owner.dispatch("capture", {"clip_name": "slow"})
        self.record_samples(1501, jump=.4)
        self.assertAlmostEqual(self.play()["speed_scale"], .075)
        self.advance(3100)
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertAlmostEqual(max(q[2] for q in self.commands), STAND[2] + .4)
        self.assertLess(len(self.commands), 3100)
        self.assertEqual(self.replay.info()["position_s"], 30.)

    def test_sustained_excessive_travel_still_rejected_before_motion(self):
        self.owner.dispatch("capture", {})
        for i in range(1501):
            self.now += 20_000_000
            pose = list(STAND)
            pose[2] += (i % 2) * .4
            self.replay.observe(self.now, tuple(pose))
        self.assertEqual(self.play()["error"], "replay_duration_exceeded")
        self.assertEqual(self.replay.info()["state"], "ready")
        self.assertFalse(self.commands)

    def test_finish_preserves_capture_fault(self):
        self.owner.dispatch("capture", {})
        self.now += NS
        self.replay.tick()
        self.assertEqual(self.owner.dispatch("finish", {})["error"], "stale_joint_feedback")

    def test_retime(self):
        action_id = self.play()["action_id"]
        self.advance(50)
        result = self.speed.dispatch("preset", {"preset": "0.5x"})
        self.assertTrue(result["active"])
        self.assertEqual(result["action_id"], action_id)
        self.assertEqual(self.speed.dispatch("info", {})["state"], "ready")
        self.assertEqual(self.speed.dispatch("status", {})["state"], "ready")
        self.assertEqual(result["position_s"], .5)
        self.assertEqual(result["current_speed_scale"], 1)
        self.advance(25)
        self.assertAlmostEqual(self.speed.dispatch("info", {})["position_s"], .6875)
        self.speed.dispatch("set_speed", {"speed_scale": 1.5})
        self.advance(50)
        # Emit the exact peak instead of crossing it within one command tick.
        self.assertAlmostEqual(max(q[2] for q in self.commands), STAND[2] + .2)
        self.assertAlmostEqual(self.replay.info()["position_s"], 1.1781)
        self.assertAlmostEqual(self.commands[-1][2], STAND[2] + .16438)
        self.advance(60)
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertFalse(self.speed.dispatch("info", {})["active"])
        self.assertEqual(len(self.commands), 180)
        self.assertEqual(self.commands[-1], STAND)
        self.assertTrue(all(p[:2] == STAND[:2] for p in self.commands))
        self.assertEqual(self.play()["speed_scale"], 1.)

    def test_motion_contract(self):
        try:
            from jsonschema import Draft202012Validator
        except ImportError:
            Draft202012Validator = None
        card = ActionRecordingCard(0, motion_link=Mock(), robot=Mock(), replay=self.owner)
        schema = card.get_tool()["inputSchema"]
        self.assertIs(schema["x-is-dangerous"], True)
        self.assertCountEqual(schema["x-resource"], BODY)
        self.assertNotIn("default", schema["properties"]["confirm"])
        self.assertEqual(schema["properties"]["confirm"]["enum"], [False, True])
        self.assertEqual(schema["properties"]["confirm_delete"]["enum"], [False, True])
        self.assertEqual(schema["x-action-params"]["play_replay"]["required"], ["confirm"])
        self.assertEqual(schema["x-action-params"]["capture_replay"]["required"], ["confirm"])
        self.assertEqual(schema["x-action-params"]["switch_replay_mode"]["required"], ["replay_mode", "confirm"])
        self.assertIn("play_replay", schema["x-completion"]["actions"])
        self.assertNotIn("capture_replay", schema["x-completion"]["actions"])
        self.assertNotIn("switch_replay_mode", schema["x-completion"]["actions"])
        self.assertGreater(schema["x-completion"]["timeout"], 75)
        self.assertIn("allOf", schema)
        for value in (False, 1, "true", None):
            self.assertEqual(card.dispatch("play_replay", {"confirm": value})["code"], "CONFIRM_REQUIRED")
            self.assertEqual(card.dispatch("capture_replay", {"confirm": value})["code"], "CONFIRM_REQUIRED")
        speed_schema = self.speed.get_tool()["inputSchema"]
        self.assertIn("status", speed_schema["properties"]["action"]["enum"])
        self.assertIn("status", speed_schema["x-action-params"])
        if Draft202012Validator is not None:
            Draft202012Validator.check_schema(schema)
            validator = Draft202012Validator(schema)
            for action in ("finish_replay_capture", "list_replays", "info", "stop_replay"):
                self.assertTrue(validator.is_valid({"action": action}))
            self.assertFalse(validator.is_valid({"action": "capture_replay", "clip_name": "Wave-1"}))
            self.assertTrue(validator.is_valid({"action": "capture_replay", "clip_name": "Wave-1", "confirm": True}))
            self.assertFalse(validator.is_valid({"action": "delete_replay", "clip_name": "Wave-1"}))
            self.assertTrue(validator.is_valid({"action": "delete_replay", "clip_name": "Wave-1", "confirm_delete": True}))
            self.assertFalse(validator.is_valid({"action": "play_replay"}))
            self.assertFalse(validator.is_valid({"action": "switch_replay_mode", "replay_mode": "custom_upper"}))
            self.assertFalse(validator.is_valid({"action": "switch_replay_mode", "replay_mode": "passive", "confirm": True}))
            self.assertTrue(validator.is_valid({"action": "switch_replay_mode", "replay_mode": "custom_upper", "confirm": True}))
            self.assertTrue(validator.is_valid({"action": "switch_replay_mode", "replay_mode": "walk_run", "confirm": True}))
            for value in (False, 1, "true", None):
                self.assertFalse(validator.is_valid({"action": "play_replay", "confirm": value}))
            self.assertTrue(validator.is_valid({"action": "play_replay", "confirm": True}))
            Draft202012Validator.check_schema(speed_schema)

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
        self.owner.dispatch("capture", {})
        self.record_samples(51, jump=.024)
        self.owner.dispatch("finish", {})
        result = self.play(2)
        self.assertEqual(result["requested_speed_scale"], 2)
        self.assertAlmostEqual(result["speed_scale"], 1.25)

    def test_stop(self):
        self.play()
        self.advance(10)
        result = self.owner.stop()
        self.assertEqual((result["state"], result["replay_state"]), ("idle", "stopped"))
        self.assertFalse(result["execution_confirmed"])
        self.advance(20)
        self.assertEqual(len(self.commands), 10)

    def test_mode_loss(self):
        self.play()
        self.advance(2)
        self.check.side_effect = ValueError("custom_upper_required")
        self.advance(3)
        self.assertEqual(len(self.commands), 2)
        self.assertEqual(self.replay.failure, "custom_upper_required")

    def test_arbitrary_start_pose_within_joint_limits_is_accepted(self):
        for offset in (.04210, .25, .45):
            with self.subTest(offset=offset):
                pose = list(STAND)
                pose[5] += offset
                self.owner.dispatch("capture", {})
                for _ in range(51):
                    self.now += 20_000_000
                    self.replay.observe(self.now, tuple(pose))
                result = self.owner.dispatch("finish", {})
                self.assertEqual(result["state"], "ready")
                self.assertEqual(self.play()["state"], "playing")
                self.owner.dispatch("stop", {})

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

    def test_play_rejects_out_of_limit_live_pose(self):
        self.now += NS
        self.replay.observe(self.now, (1.,) + STAND[1:])
        self.assertEqual(self.play()["error"], "joint_limit:waist_roll_joint")
        self.assertFalse(self.commands)


    def test_approach_does_not_jump_or_advance_recording(self):
        initial = list(STAND)
        initial[2] += .032
        self.now += 10_000_000
        self.replay.observe(self.now, tuple(initial))
        self.assertEqual(self.play(2)["phase"], "approach")
        self.advance(4)
        self.assertEqual(self.replay.info()["position_s"], 0.)
        self.assertAlmostEqual(self.commands[-1][2], STAND[2] + .016)
        queued = self.speed.dispatch("preset", {"preset": "1x"})
        self.assertEqual(queued["phase"], "approach")
        self.assertEqual(queued["requested_speed_scale"], 1.)
        self.assertEqual(queued["current_speed_scale"], 0.)
        self.advance(5)
        self.assertAlmostEqual(self.replay.info()["position_s"], .0199, places=7)
        self.assertLessEqual(abs(self.commands[0][2] - initial[2]), APPROACH_VELOCITY * .01 + 1e-6)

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
        self.now += 110_000_000
        self.replay.tick()
        self.assertEqual(self.replay.failure, "command_timing_fault")
        self.assertFalse(self.commands)

    def test_two_full_swings_with_delayed_feedback_and_speed_changes(self):
        self.owner.dispatch("capture", {})
        for i in range(201):
            self.now += 20_000_000
            pose = list(STAND)
            pose[2] += min(i % 100, 100 - i % 100) * .022
            self.replay.observe(self.now, tuple(pose))
        self.owner.dispatch("finish", {})
        self.play(2.)
        positions, scales = [], []
        for i in range(1000):
            self.now += 10_000_000
            if i % 2 == 0:  # 50 Hz, ten command ticks behind
                self.replay.observe(self.now, self.commands[-10] if len(self.commands) >= 10 else STAND)
            if i in (80, 150):
                reply = self.speed.dispatch("preset", {"preset": "0.5x" if i == 80 else "2x"})
                self.assertEqual(reply["state"], "playing")
            self.replay.tick()
            info = self.replay.info()
            positions.append(info["position_s"])
            scales.append(info["tracking_scale"])
            if not self.replay.playing:
                break
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertLess(min(scales), 1.)
        self.assertEqual(positions, sorted(positions))
        self.assertEqual(positions[-1], 4.)
        self.assertLess(self.replay.max_tracking_rad, TRACKING_LIMIT)
        arm = [q[2] - STAND[2] for q in self.commands]
        # A constant target during catch-up is not a direction reversal.
        moving = [angle for angle, _ in groupby(arm)]
        peaks = [b for a, b, c in zip(moving, moving[1:], moving[2:]) if a < b > c]
        self.assertEqual(len(peaks), 2)
        for peak in peaks:
            self.assertAlmostEqual(peak, 1.1, delta=.01)
        self.assertLessEqual(max(abs(a-b) for a, b in zip(arm, arm[1:])), .015000001)
        self.assertAlmostEqual(arm[-1], 0.)

    def test_zjy_excerpt_lag_freezes_then_resumes_without_skipping_peak(self):
        # Left roll from the user's printed trace, in ms and degrees.
        # Remaining joints and feedback latency are synthetic.
        samples = [(9520, 26.66), (9540, 27.39), (9580, 29.24), (9600, 30.24),
                   (9620, 31.41), (9640, 32.44), (9660, 33.61), (9700, 35.92),
                   (9740, 38.35), (9780, 40.94), (9800, 42.29), (9840, 44.89),
                   (9880, 47.36), (9917, 49.56), (9940, 50.84), (9980, 52.99),
                   (10020, 55.14), (10040, 56.01), (10080, 58.06), (10120, 60.35),
                   (10160, 62.43), (10200, 64.70), (10240, 66.96), (10260, 68.10),
                   (10300, 70.35), (10340, 72.47), (10380, 74.69), (10420, 76.84),
                   (10460, 78.76), (10500, 80.63), (10540, 82.42), (10560, 83.15),
                   (10580, 83.61), (10600, 83.87), (10639, 83.82), (10660, 83.61),
                   (10700, 82.85), (10720, 82.24), (10740, 81.65), (10779, 79.72),
                   (10819, 77.10), (10858, 74.11), (10880, 72.49), (10920, 68.81),
                   (10960, 65.63)]
        def pose(angle):
            return STAND[:3] + (math.radians(angle),) + STAND[4:]

        self.owner.dispatch("capture", {})
        start = self.now + 20_000_000
        for t, angle in samples:
            self.now = start + (t - samples[0][0]) * 1_000_000
            self.replay.observe(self.now, pose(angle))
        self.assertEqual(self.owner.dispatch("finish", {})["state"], "ready")
        self.now += 20_000_000
        self.replay.observe(self.now, pose(26.66))
        self.play()
        for i in range(300):
            self.now += 10_000_000
            measured = self.commands[-1] if self.commands else pose(26.66)
            self.replay.observe(self.now, pose(min(63.83, math.degrees(measured[3]))))
            self.replay.tick()
            if self.replay.info().get("tracking_hold") or not self.replay.playing:
                break
        self.assertIsNone(self.replay.failure)
        frozen = self.replay.info()["position_s"]
        target = self.commands[-1]
        reply = self.speed.dispatch("preset", {"preset": "1.5x"})
        self.assertEqual(reply["current_speed_scale"], 0.)
        for _ in range(12):
            self.now += 10_000_000
            self.replay.observe(self.now, pose(63.83))
            self.replay.tick()
            self.assertEqual(self.commands[-1], target)
            self.assertEqual(self.replay.info()["position_s"], frozen)
        self.advance(1)
        self.assertTrue(self.replay.info()["tracking_hold"])
        self.advance(350)
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertAlmostEqual(max(math.degrees(q[3]) for q in self.commands), 83.87)
        self.assertAlmostEqual(math.degrees(self.commands[-1][3]), 65.63)
        self.assertLessEqual(max(abs(a[3] - b[3]) for a, b in zip(self.commands, self.commands[1:])), .015000001)

    def test_stalled_arm_still_trips_and_speed_card_preserves_fault(self):
        self.play()
        for _ in range(500):
            self.now += 10_000_000
            self.replay.observe(self.now, STAND)
            self.replay.tick()
            if not self.replay.playing:
                break
        count = len(self.commands)
        for action, args in [("status", {}), ("preset", {"preset": "2x"})]:
            reply = self.speed.dispatch(action, args)
            self.assertEqual(reply["code"], "tracking_hold_timeout")
            self.assertEqual(reply["tracking_joint"], "left_shoulder_pitch_joint")
            self.assertLess(reply["tracking_rad"], TRACKING_LIMIT)
            self.assertEqual(reply["hold_ms"], HOLD_TIMEOUT_NS / 1_000_000)
            trace = reply["tracking_history"]
            self.assertEqual(trace["joint"], reply["tracking_joint"])
            self.assertLessEqual(len(trace["rows"]), 100)
            self.assertAlmostEqual(trace["rows"][-1][3], reply["tracking_rad"], places=5)
            self.assertLess(reply["position_s"], reply["duration_s"])
            self.assertFalse(reply["active"])
        self.advance(10)
        self.assertEqual(len(self.commands), count)

    def test_fast_step_cannot_create_tracking_fault_from_recoverable_lag(self):
        self.owner.dispatch("capture", {})
        for i in range(51):
            self.now += 20_000_000
            roll = STAND[3] + min(i, 20) * .03
            self.replay.observe(self.now, STAND[:3] + (roll,) + STAND[4:])
        self.owner.dispatch("finish", {})
        self.now += 20_000_000
        self.replay.observe(self.now, STAND)
        self.play()
        self.advance(5)
        last = self.commands[-1]
        self.now += 60_000_000
        # A full 60 ms step formerly added .090 rad, tripping at .255328.
        measured = last[:3] + (last[3] - .165328,) + last[4:]
        self.replay.observe(self.now, measured)
        self.replay.tick()
        info = self.replay.info()
        self.assertEqual(info["state"], "playing")
        self.assertTrue(info["tracking_hold"])
        self.assertAlmostEqual(info["tracking_rad"], HOLD_ENTER)
        self.assertAlmostEqual(info["prior_error_rad"], .165328)
        self.assertAlmostEqual(info["previous_target_rad"], last[3])
        self.assertAlmostEqual(self.commands[-1][3] - measured[3], HOLD_ENTER)
        self.advance(220)
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertAlmostEqual(self.commands[-1][3], STAND[3] + .6)

    def test_feedback_outside_limit_cannot_be_masked_by_next_target(self):
        self.play()
        self.advance(3)
        last = self.commands[-1]
        self.now += 10_000_000
        self.replay.observe(self.now, last[:2] + (last[2] + TRACKING_LIMIT + .001,) + last[3:])
        self.replay.tick()
        self.assertEqual(self.replay.failure, "tracking_error")
        self.assertEqual(len(self.commands), 3)

    def test_stationary_roll_lag_does_not_clip_pitch_travel(self):
        self.play()
        self.now += 10_000_000
        self.replay.observe(self.now, STAND[:3] + (STAND[3] - (HOLD_ENTER - .0001),) + STAND[4:])
        self.replay.tick()
        self.assertAlmostEqual(self.commands[-1][2], STAND[2] + .002)
        self.assertFalse(self.replay.info()["tracking_hold"])

    def test_negative_travel_limited_at_hold_boundary(self):
        self.play()
        self.advance(110)
        last = self.commands[-1]
        self.now += 10_000_000
        self.replay.observe(self.now, last[:2] + (last[2] + (HOLD_ENTER - .001),) + last[3:])
        self.replay.tick()
        self.assertAlmostEqual(self.commands[-1][2], last[2] - .001)
        self.assertTrue(self.replay.info()["tracking_hold"])

    def enter_hold(self):
        self.play()
        self.now += 10_000_000
        self.replay.observe(self.now, STAND[:3] + (STAND[3] - (HOLD_ENTER + .005),) + STAND[4:])
        self.replay.tick()
        self.assertTrue(self.replay.info()["tracking_hold"])

    def test_stop_during_hold_is_immediate(self):
        self.enter_hold()
        self.owner.dispatch("stop", {})
        self.advance(10)
        self.assertEqual(len(self.commands), 1)
        self.assertEqual(self.replay.state, "stopped")
        self.assertFalse(self.replay.info()["tracking_hold"])

    def test_hold_cannot_mask_stale_feedback(self):
        self.enter_hold()
        for _ in range(21):
            self.now += 10_000_000
            self.replay.tick()
        self.assertEqual(self.replay.failure, "stale_joint_feedback")

    def test_hold_cannot_mask_hard_tracking_loss(self):
        self.enter_hold()
        self.now += 10_000_000
        hard_err = TRACKING_LIMIT + .000328
        self.replay.observe(self.now, STAND[:3] + (STAND[3] - hard_err,) + STAND[4:])
        self.replay.tick()
        self.assertEqual(self.replay.failure, "tracking_error")
        self.assertEqual(len(self.commands), 1)
        trace = self.replay.info()["tracking_history"]
        self.assertEqual(trace["joint"], "left_shoulder_roll_joint")
        self.assertAlmostEqual(trace["rows"][-1][3], hard_err)

    def test_same_feedback_cannot_release_hold_twice(self):
        self.enter_hold()
        self.advance(1)
        for _ in range(3):
            self.now += 10_000_000
            self.replay.tick()
        self.assertTrue(self.replay.info()["tracking_hold"])
        self.advance(1)
        self.assertFalse(self.replay.info()["tracking_hold"])
        self.assertEqual(len(set(self.commands)), 1)

    def test_slowdown_does_not_extend_wall_clock_deadline(self):
        self.play()
        self.replay.started_ns -= 300 * NS
        self.advance(1)
        self.assertEqual(self.replay.failure, "replay_duration_exceeded")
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
        self.assertEqual(self.owner.dispatch("finish", {})["error"], "joint_limit:right_shoulder_roll_joint")
        self.assertEqual(self.replay.frames[-1][0], 2 * NS)

    def test_full_arm_range_inside_joint_limits_and_named_persistence(self):
        import json, tempfile
        with tempfile.TemporaryDirectory() as tmp:
            replay = UpperReplay(self.check, self.commands.append, lambda: self.now, storage_dir=tmp)
            link = Mock()
            link.request.side_effect = lambda kind, payload, timeout: replay.handle(*payload)
            owner = ReplayController(link)
            replay.observe(self.now, STAND)
            self.assertEqual(owner.dispatch("capture", {"clip_name": "../bad"})["error"], "invalid_clip_name")
            self.assertEqual(owner.dispatch("capture", {"clip_name": "Wave-Big"})["state"], "capturing")
            for i in range(101):
                self.now += 20_000_000
                pose = list(STAND)
                pose[2] += min(i, 100 - i) * .012  # +0.60 rad (> old 0.30 rad envelope, within SDK limit)
                replay.observe(self.now, tuple(pose))
            finished = owner.dispatch("finish", {})
            self.assertEqual(finished["state"], "ready")
            self.assertEqual(finished["clip_name"], "Wave-Big")
            self.assertTrue(finished["persisted"])
            listed = owner.dispatch("list_clips", {})
            self.assertEqual([c["clip_name"] for c in listed["clips"]], ["Wave-Big"])

            # Tampered out-of-limit clip on disk must be ignored on reload.
            (Path(tmp) / "BadClip.json").write_text(
                json.dumps({"frames": [[0, [9.0] * 8], [NS, [9.0] * 8]]}), encoding="utf-8")
            reloaded = UpperReplay(self.check, self.commands.append, lambda: self.now, storage_dir=tmp)
            reloaded.observe(self.now, STAND)
            self.assertEqual([c["clip_name"] for c in reloaded.list_clips()["clips"]], ["Wave-Big"])
            self.assertEqual(reloaded.handle("play", {"confirm": True, "clip_name": "Missing"})["error"],
                             "replay_clip_not_found")
            started = reloaded.handle("play", {"confirm": True, "clip_name": "Wave-Big", "speed_scale": 1.2})
            self.assertEqual(started["state"], "playing")
            self.assertEqual(started["clip_name"], "Wave-Big")
            reloaded.handle("stop", {})
            deleted = reloaded.handle("delete_clip", {"clip_name": "Wave-Big", "confirm_delete": True})
            self.assertEqual(deleted["state"], "deleted")
            self.assertEqual(reloaded.list_clips()["count"], 0)
            self.assertFalse((Path(tmp) / "Wave-Big.json").exists())

    def test_diagnostics_and_gap_between_callbacks(self):
        self.play()
        self.advance(2)
        self.now += 201_000_000
        self.replay.observe(self.now, STAND)
        self.replay.tick()
        self.assertEqual(len(self.commands), 2)
        info = self.replay.info()
        self.assertEqual(info["error"], "stale_joint_feedback")
        stats = info["diagnostics"]
        self.assertEqual(stats["feedback_gap_bins_ms"], [2, 0, 0, 0, 1])
        self.assertEqual(stats["max_feedback_gap_ms"], 201)
        self.assertEqual(stats["max_tick_ms"], 10)
        self.assertGreater(stats["max_tracking_rad"], 0)

    def test_steady_gravity_sag_never_freezes_or_stalls(self):
        self.play()
        min_scale = 1.
        for _ in range(250):
            self.now += 10_000_000
            ref = self.commands[-1] if self.commands else STAND
            self.replay.observe(self.now, ref[:2] + (ref[2] - .07,) + ref[3:])
            self.replay.tick()
            info = self.replay.info()
            self.assertFalse(info["tracking_hold"])
            min_scale = min(min_scale, info["tracking_scale"])
            if not self.replay.playing:
                break
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertEqual(self.replay.hold_count, 0)
        self.assertEqual(min_scale, 1.)

    def test_pd_damping_lag_slows_smoothly_without_entering_hold(self):
        self.play()
        scales = []
        for _ in range(500):
            self.now += 10_000_000
            ref = self.commands[-1] if self.commands else STAND
            self.replay.observe(self.now, ref[:2] + (ref[2] - .16,) + ref[3:])
            self.replay.tick()
            info = self.replay.info()
            self.assertFalse(info["tracking_hold"])
            scales.append(info["tracking_scale"])
            if not self.replay.playing:
                break
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertEqual(self.replay.hold_count, 0)
        self.assertLess(min(scales), 1.)

    def test_tick_jitter_and_feedback_gap_within_relaxed_bounds_succeed(self):
        self.play()
        self.advance(2)
        self.now += 80_000_000
        self.replay.observe(self.now, self.commands[-1])
        self.replay.tick()
        self.assertEqual(self.replay.state, "playing")
        self.assertIsNone(self.replay.failure)
        for _ in range(15):
            self.now += 10_000_000
            self.replay.tick()
        self.assertEqual(self.replay.state, "playing")
        self.assertIsNone(self.replay.failure)
        self.now += 10_000_000
        self.replay.observe(self.now, self.commands[-1])
        self.now += 101_000_000
        self.replay.tick()
        self.assertEqual(self.replay.failure, "command_timing_fault")

        self.now += 10_000_000
        self.replay.observe(self.now, STAND)
        self.play()
        self.advance(1)
        self.now += 201_000_000
        self.replay.observe(self.now, self.commands[-1])
        self.replay.tick()
        self.assertEqual(self.replay.failure, "stale_joint_feedback")

    def test_10_joint_clip_persists_full_telemetry_but_replays_with_locked_waist(self):
        import json, tempfile
        with tempfile.TemporaryDirectory() as tmp:
            commands = []
            waist_ff = []
            replay = UpperReplay(self.check, commands.append, lambda: self.now, storage_dir=tmp)
            link = Mock()
            link.request.side_effect = lambda kind, payload, timeout: replay.handle(*payload)
            owner = ReplayController(link)
            replay.observe(self.now, STAND)
            self.assertEqual(owner.dispatch("capture", {"clip_name": "WaistTurn"})["state"], "capturing")
            for i in range(101):
                self.now += 20_000_000
                frac = min(i, 100 - i) / 50.
                pose = list(STAND)
                pose[0] += .18 * frac
                pose[1] += .60 * frac
                pose[2] += .20 * frac
                replay.observe(self.now, tuple(pose))
            finished = owner.dispatch("finish", {})
            self.assertEqual(finished["state"], "ready")
            self.assertTrue(finished["persisted"])
            saved = json.loads((Path(tmp) / "WaistTurn.json").read_text(encoding="utf-8"))
            self.assertEqual(saved["version"], 2)
            self.assertEqual(saved["joints"], list(UPPER))
            self.assertEqual(len(saved["frames"][0][1]), 10)
            # Clip speed ceiling is computed over the 8 driven arm joints, not waist movement.
            self.assertEqual(saved["max_speed_scale"], 2.)

            reloaded = UpperReplay(self.check, commands.append, lambda: self.now, storage_dir=tmp)
            self.assertEqual(reloaded.clips["WaistTurn"]["max_speed_scale"], 2.)
            reloaded.observe(self.now, STAND)
            started = reloaded.handle("play", {"confirm": True, "clip_name": "WaistTurn", "speed_scale": 2.})
            self.assertEqual(started["state"], "playing")
            speed_changed = False
            for step in range(400):
                self.now += 10_000_000
                reloaded.observe(self.now, commands[-1] if commands else STAND)
                reloaded.tick()
                waist_ff.append(reloaded.last_velocity[:2])
                if step == 80:
                    reply = PlaybackSpeedCard(Mock(request=Mock(side_effect=lambda k, p, t: reloaded.handle(*p)))).dispatch(
                        "preset", {"preset": "0.5x"})
                    self.assertEqual(reply["state"], "playing")
                    speed_changed = True
                if not reloaded.playing:
                    break
            self.assertTrue(speed_changed)
            self.assertEqual(reloaded.state, "commands_sent")
            self.assertTrue(all(q[:2] == STAND[:2] for q in commands))
            self.assertTrue(all(v == (0., 0.) for v in waist_ff))
            self.assertAlmostEqual(max(q[2] for q in commands), STAND[2] + .20, delta=.01)

    def test_10_joint_replay_aligns_waist_smoothly_to_frame0_neutral_and_locks(self):
        live = STAND[:1] + (STAND[1] + .30,) + STAND[2:]
        self.now += 10_000_000
        self.replay.observe(self.now, live)
        started = self.play()
        self.assertEqual(started["phase"], "approach")
        self.now += 10_000_000
        self.replay.observe(self.now, live)
        self.replay.tick()
        self.assertLessEqual(abs(self.commands[0][1] - live[1]), APPROACH_VELOCITY * .01 + 1e-9)
        for _ in range(500):
            self.now += 10_000_000
            self.replay.observe(self.now, self.commands[-1] if self.commands else live)
            self.replay.tick()
            if not self.replay.playing:
                break
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertEqual(self.commands[-1][:2], STAND[:2])
        self.assertIsNone(self.replay.failure)

    def test_oversized_persisted_clip_is_skipped_on_load(self):
        import json, tempfile
        with tempfile.TemporaryDirectory() as tmp:
            frames = [[i * 20_000_000, list(STAND)] for i in range(60)]
            (Path(tmp) / "Good.json").write_text(
                json.dumps({"version": 2, "clip_name": "Good", "joints": list(UPPER), "frames": frames}),
                encoding="utf-8")
            (Path(tmp) / "Oversized.json").write_bytes(b" " * (MAX_CLIP_FILE_BYTES + 1))
            reloaded = UpperReplay(self.check, self.commands.append, lambda: self.now, storage_dir=tmp)
            self.assertIn("Good", reloaded.clips)
            self.assertNotIn("Oversized", reloaded.clips)

    def test_legacy_8_joint_clip_loads_and_replays_holding_live_waist(self):
        import json, tempfile
        with tempfile.TemporaryDirectory() as tmp:
            frames = []
            for i in range(101):
                q = list(STAND[2:])
                q[0] += min(i, 100 - i) * .004
                frames.append([i * 20_000_000, q])
            (Path(tmp) / "Legacy.json").write_text(
                json.dumps({"version": 1, "clip_name": "Legacy", "joints": list(UPPER[2:]), "frames": frames}),
                encoding="utf-8")
            commands = []
            reloaded = UpperReplay(self.check, commands.append, lambda: self.now, storage_dir=tmp)
            live = (.08, -.35) + STAND[2:]
            reloaded.observe(self.now, live)
            started = reloaded.handle("play", {"confirm": True, "clip_name": "Legacy"})
            self.assertEqual(started["state"], "playing")
            for _ in range(250):
                self.now += 10_000_000
                reloaded.observe(self.now, commands[-1] if commands else live)
                reloaded.tick()
                if not reloaded.playing:
                    break
            self.assertEqual(reloaded.state, "commands_sent")
            self.assertTrue(all(q[:2] == (.08, -.35) for q in commands))
            self.assertAlmostEqual(max(q[2] for q in commands), STAND[2] + .20, delta=.01)

    def test_minor_live_waist_roll_overshoot_during_playback_does_not_abort(self):
        high = LIMITS["waist_roll_joint"][1]
        base = (.25,) + STAND[1:]
        self.now += 10_000_000
        self.replay.observe(self.now, base)
        self.owner.dispatch("capture", {})
        for i in range(101):
            self.now += 20_000_000
            pose = list(base)
            pose[2] += min(i, 100 - i) * .004
            self.replay.observe(self.now, tuple(pose))
        self.assertEqual(self.owner.dispatch("finish", {})["state"], "ready")
        self.commands.clear()
        self.play()
        for _ in range(250):
            self.now += 10_000_000
            ref = self.commands[-1] if self.commands else base
            self.replay.observe(self.now, (high + .02,) + ref[1:])
            self.replay.tick()
            if not self.replay.playing:
                break
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertTrue(all(LIMITS["waist_roll_joint"][0] <= q[0] <= high for q in self.commands))

        self.now += 10_000_000
        self.replay.observe(self.now, base)
        self.play()
        self.now += 10_000_000
        self.replay.observe(self.now, (high + FEEDBACK_LIMIT_MARGIN + .01,) + base[1:])
        self.replay.tick()
        self.assertEqual(self.replay.failure, "joint_limit:waist_roll_joint")

    def test_normal_fast_tracking_lag_at_0135_rad_runs_at_full_requested_speed(self):
        self.play(1.5)
        min_scale = 1.
        for _ in range(250):
            self.now += 10_000_000
            ref = self.commands[-1] if self.commands else STAND
            self.replay.observe(self.now, ref[:2] + (ref[2] - .135,) + ref[3:])
            self.replay.tick()
            info = self.replay.info()
            self.assertFalse(info["tracking_hold"])
            min_scale = min(min_scale, info["tracking_scale"])
            if not self.replay.playing:
                break
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertEqual(self.replay.hold_count, 0)
        self.assertEqual(min_scale, 1.)

    def test_static_waist_roll_offset_does_not_slow_2x_replay_but_trips_above_030(self):
        self.play(2.)
        scales = []
        for _ in range(100):
            self.now += 10_000_000
            ref = self.commands[-1] if self.commands else STAND
            self.replay.observe(self.now, (ref[0] - .16,) + ref[1:])
            self.replay.tick()
            info = self.replay.info()
            self.assertFalse(info["tracking_hold"])
            scales.append(info["tracking_scale"])
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertEqual(len(self.commands), 100)
        self.assertEqual(self.replay.hold_count, 0)
        self.assertEqual(min(scales), 1.)

        self.now += 10_000_000
        self.replay.observe(self.now, STAND)
        self.play()
        self.now += 10_000_000
        self.replay.observe(self.now, (LIMITS["waist_roll_joint"][1] + .04,) + STAND[1:])
        self.replay.tick()
        self.assertEqual(self.replay.failure, "tracking_error")
        info = self.replay.info()
        self.assertEqual(info["tracking_joint"], "waist_roll_joint")
        self.assertEqual(info["tracking_limit_rad"], WAIST_ROLL_TRACKING_LIMIT)

    def test_waist_limit_violation_during_capture_is_rejected(self):
        self.owner.dispatch("capture", {})
        for _ in range(51):
            self.now += 20_000_000
            self.replay.observe(self.now, (.30,) + STAND[1:])
        self.assertEqual(self.owner.dispatch("finish", {})["error"], "joint_limit:waist_roll_joint")

    def test_speed_transport_errors_are_machine_readable(self):
        link = Mock()
        for state in ("busy", "unknown", "cancelled", "initializing"):
            link.request.return_value = {"state": state}
            result = PlaybackSpeedCard(link).dispatch("set_speed", {"speed_scale": .75})
            self.assertEqual(result["state"], "error")
            self.assertEqual(result["code"], "replay_" + state)
            self.assertEqual(result["error"], result["code"])

    def test_disabled(self):
        self.check.side_effect = ValueError("upper_replay_disabled")
        self.assertEqual(self.play()["error"], "upper_replay_disabled")
        self.advance(2)
        self.assertFalse(self.commands)

    def test_replay_tempo_clock_consistency(self):
        import playback_speed
        from replay_tempo import ReplayTempo
        self.assertIs(playback_speed.ReplayTempo, ReplayTempo)
        self.assertEqual(ReplayTempo.MIN_SCALE, .5)
        self.assertEqual(ReplayTempo.MAX_SCALE, 2.)
        self.play()
        g = ReplayTempo(self.now, 2.)
        origin = g.position(self.now)
        for i in range(1001):
            if i in (100, 300, 500, 700, 800):
                scale = {100: .5, 300: 1.5, 500: 2., 700: .8, 800: 1.}[i]
                g.set_speed(scale, lambda: self.now)
                self.speed.dispatch("set_speed", {"speed_scale": scale})
            self.assertEqual(g.status(self.now), self.replay.tempo.status(self.now))
            self.assertAlmostEqual(g.position(self.now) - origin, self.replay.tempo.position(self.now))
            self.now += 10_000_000

    def test_info_exposes_action_id_while_playing(self):
        self.assertEqual(self.replay.handle("play", {"confirm": True, "_action_id": "q1_replay_123"})["action_id"],
                         "q1_replay_123")
        self.assertEqual(self.replay.handle("info", {})["action_id"], "q1_replay_123")
        self.replay.handle("stop", {})
        self.assertNotIn("action_id", self.replay.handle("info", {}))

    def test_velocity_feedforward_is_bounded_and_zeroed_on_hold_and_end(self):
        self.assertGreater(VELOCITY_FEEDFORWARD_GAIN, 0.)
        self.play(1.)
        self.advance(20)
        self.assertGreater(self.replay.last_velocity[2], 0.)
        for vel, vmax in zip(self.replay.last_velocity, JOINT_VELOCITIES, strict=True):
            self.assertLessEqual(abs(vel), vmax + 1e-12)
        lagged = list(self.commands[-1])
        lagged[2] -= HOLD_ENTER + .005
        self.now += 10_000_000
        self.replay.observe(self.now, tuple(lagged))
        self.replay.tick()
        self.assertIsNotNone(self.replay.hold_since)
        self.assertEqual(self.replay.last_velocity, (0.,) * len(UPPER))
        self.advance(300)
        self.assertEqual(self.replay.state, "commands_sent")
        self.assertEqual(self.replay.last_velocity, (0.,) * len(UPPER))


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
    def test_completion_budget_covers_slowest_clip_and_ack_retries(self):
        controller = ReplayController(Mock())
        card = ActionRecordingCard(0, motion_link=Mock(), robot=Mock(), replay=controller)
        deadline = card.get_tool()["inputSchema"]["x-completion"]["timeout"]
        self.assertGreater(controller._timeout, 30 / .5 + .015 / APPROACH_VELOCITY)
        self.assertLess(controller._timeout + 1 + 1 + 3 * 3 + .5 + 1, deadline)

    def make_card(self, info, timeout=1):
        link = CompletionLink(info)
        card = ReplayController(link)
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
        self.assertEqual(args[3], "action_recording")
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

    def test_only_child_terminal_states_end_polling(self):
        cases = [
            ({"state": "stopped"}, "cancelled", "stopped", None),
            ({"state": "error", "error": "tracking_error"}, "error", "error", "tracking_error"),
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

    def test_transient_poll_failure_keeps_the_same_action_pending(self):
        samples = iter([{"state": "unknown"}, {"error": "replay_unavailable"},
                        RuntimeError("link closed"), {"state": "initializing"}, {"state": "idle"},
                        {"state": "cancelled", "accepted": False}, None, {"state": "playing"},
                        {"state": "commands_sent"}])
        card, link, events, done = self.make_card(lambda: next(samples))
        reply = card.dispatch("play", {"confirm": True})
        card.response_sent(reply["action_id"])
        self.wait(done)
        self.assertEqual(link.calls, ["play"] + ["info"] * 9)
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0][0][:2], (reply["action_id"], "completed"))

    def test_lost_play_reply_never_repeats_motion_or_assumes_stop(self):
        link = Mock()
        link.request.side_effect = [{"state": "unknown"}, RuntimeError("link closed"),
                                    {"state": "stopped"}, {"state": "capturing"}]
        card = ReplayController(link)
        result = card.dispatch("play", {"confirm": True})
        self.assertEqual(result["error"], "play_unconfirmed")
        self.assertEqual(result["stop_state"], "unknown")
        self.assertEqual(card.dispatch("capture", {})["error"], "replay_action_pending")
        self.assertEqual(card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(card.dispatch("capture", {})["state"], "capturing")
        self.assertEqual([c.args[1][0] for c in link.request.call_args_list],
                         ["play", "stop", "stop", "capture"])

    def test_unconfirmed_timeout_stop_blocks_new_run_until_confirmed(self):
        card, link, events, done = self.make_card(lambda: {"state": "unknown"}, timeout=.01)
        original = link.request

        def request(kind, payload, timeout):
            result = original(kind, payload, timeout)
            return {"state": "unknown"} if payload[0] == "stop" else result

        link.request = request
        reply = card.dispatch("play", {"confirm": True})
        card.response_sent(reply["action_id"])
        self.wait(done)
        self.assertEqual(events[0][0][2]["error"], "completion_timeout")
        self.assertEqual(card.dispatch("stop", {})["state"], "unknown")
        self.assertEqual(card.dispatch("play", {"confirm": True})["error"], "replay_action_pending")
        link.request = original
        self.assertEqual(card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(card.dispatch("capture", {})["state"], "ready")
        self.assertEqual(len(events), 1)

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

    def test_persistent_link_loss_aborts_watcher_before_full_timeout(self):
        card, link, events, done = self.make_card(lambda: {"state": "initializing"}, timeout=5)
        original = link.request

        def request(kind, payload, timeout):
            result = original(kind, payload, timeout)
            return {"state": "unknown"} if payload[0] == "stop" else result

        link.request = request
        card._link_lost_polls = 3
        reply = card.dispatch("play", {"confirm": True})
        card.response_sent(reply["action_id"])
        self.wait(done)
        args = events[0][0]
        self.assertEqual(args[1], "error")
        self.assertEqual(args[2]["error"], "replay_link_lost")
        self.assertFalse(args[2]["execution_confirmed"])
        self.assertIn("stop", link.calls)
        self.assertTrue(card.is_unconfirmed())

    def test_replay_controller_rpc_does_not_block_is_pending_or_stop(self):
        from types import SimpleNamespace
        for action, extra in (("play", {"confirm": True}), ("capture", {})):
            with self.subTest(action=action):
                entered, release = threading.Event(), threading.Event()

                def request(kind, payload, timeout):
                    op, args = payload
                    if op == action:
                        entered.set()
                        release.wait(2)
                        return {"state": "playing", "action_id": args.get("_action_id")} if op == "play" else {"state": "capturing"}
                    if op == "stop":
                        return {"state": "stopped"}
                    return {"state": "idle"}

                card = ReplayController(SimpleNamespace(request=request))
                result = {}
                caller = threading.Thread(target=lambda: result.setdefault("reply", card.dispatch(action, extra)))
                caller.start()
                try:
                    self.assertTrue(entered.wait(1))
                    # Must not deadlock or block on _lock while the write RPC is in flight.
                    self.assertFalse(card.is_pending())
                    self.assertFalse(card.is_unconfirmed())
                    self.assertEqual(card.stop()["state"], "idle")
                finally:
                    release.set()
                    caller.join(2)
                self.assertFalse(caller.is_alive())
                self.assertIn(result["reply"]["state"], ("playing", "capturing"))

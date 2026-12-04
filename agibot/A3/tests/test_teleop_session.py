"""Offline operator edge and cancellation tests; no robot or ROS imports."""
import copy
from pathlib import Path
import sys
import threading
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from agibot.A3.teleop_session import TeleopSession  # noqa: E402


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.now = 10_000_000_000
        self.sequence = 0
        self.session = TeleopSession(clock_id="boot", clock=lambda: self.now)
        self.session.start()

    def frame(self, *, grips=(0., 0.), buttons=None, epoch=(1, 1)):
        self.sequence += 1
        pose = {"tracked": True, "position": [0., 0., 0.], "orientation_xyzw": [0., 0., 0., 1.]}
        frame = {"schema": "motus.teleop.command/1", "kind": "input",
                 "instance_id": "pico", "device_id": "headset", "clock_id": "boot",
                 "sequence": self.sequence, "connection_epoch": epoch[0], "space_epoch": epoch[1],
                 "received_monotonic_ns": self.now, "source_monotonic_ns": self.now,
                 "tracking_frame": "tracking_x_forward_y_left_z_up", "head_reference": copy.deepcopy(pose)}
        for side, grip in zip(("left", "right"), grips):
            frame[side] = dict(copy.deepcopy(pose), grip=grip, trigger=0.)
            if buttons:
                frame[side]["controls"] = {"buttons": {
                    name: {"available": True, "pressed": True} for name in buttons[side]}}
        return frame

    def send(self, **kwargs):
        frame = self.frame(**kwargs)
        self.session.receive(frame)
        return frame

    def chord(self, name="confirm", **kwargs):
        buttons = {"left": ["x" if name == "confirm" else "y"],
                   "right": ["a" if name == "confirm" else "b"]}
        for _ in range(11):
            self.send(buttons=buttons, **kwargs)
            self.now += 100_000_000

    def engage(self):
        self.chord()
        self.send()
        self.send(grips=(1., 1.))
        self.assertTrue(self.session.info()["offline_engaged"])

    def test_start_and_legacy_frames_never_enable(self):
        for _ in range(3):
            self.send(grips=(1., 1.))
        self.assertFalse(self.session.mapped)
        self.assertIsNone(self.session.intent())

    def test_confirm_requires_button_release_and_new_grip(self):
        self.chord()
        self.assertTrue(self.session.mapped)
        self.send(grips=(1., 1.))
        self.assertIsNone(self.session.intent())
        self.send()
        self.send(grips=(1., 1.))
        token, _ = self.session.intent()
        self.assertTrue(self.session.accepts_result(token))
        self.assertFalse(self.session.info()["output_active"])
        self.assertIsNone(self.session.info()["authority_released"])

    def test_confirm_fires_once_per_hold(self):
        self.chord()
        self.chord()
        self.assertEqual(self.session.mapping_epoch, 1)

    def test_both_chords_and_grips_prevent_confirmation(self):
        both = {"left": ["x", "y"], "right": ["a", "b"]}
        for _ in range(12):
            self.send(buttons=both)
            self.now += 100_000_000
        self.chord(grips=(1., 1.))
        self.assertFalse(self.session.mapped)

    def test_short_hold_and_gap_do_not_accumulate(self):
        buttons = {"left": ["x"], "right": ["a"]}
        self.send(buttons=buttons)
        self.now += 1_100_000_000
        self.send(buttons=buttons)
        self.assertFalse(self.session.mapped)

    def test_single_grip_release_cancels_old_result(self):
        self.engage()
        token, _ = self.session.intent()
        self.send(grips=(0., 1.))
        self.send(grips=(1., 1.))
        self.assertFalse(self.session.accepts_result(token))
        self.assertIsNone(self.session.intent())
        self.send()
        self.send(grips=(1., 1.))
        self.assertIsNotNone(self.session.intent())

    def test_timeout_requires_release_before_resume(self):
        self.engage()
        self.now += 300_000_001
        self.assertEqual(self.session.info()["reason"], "input_stale")
        self.send(grips=(1., 1.))
        self.assertIsNone(self.session.intent())
        self.send()
        self.send(grips=(1., 1.))
        self.assertIsNotNone(self.session.intent())

    def test_tracking_loss_is_latched_across_immediate_new_frame(self):
        self.engage()
        bad = self.frame(grips=(1., 1.))
        bad["left"].update(tracked=False, position=None, orientation_xyzw=None)
        self.session.receive(bad)
        self.send(grips=(1., 1.))
        self.assertIsNone(self.session.intent())

    def test_duplicate_does_not_refresh_timestamp_or_intent(self):
        self.engage()
        token, frame = self.session.intent()
        self.assertFalse(self.session.receive(frame))
        self.now += 300_000_001
        with self.assertRaisesRegex(ValueError, "input_stale"):
            self.session.receive(frame)
        self.assertFalse(self.session.accepts_result(token))

    def test_invalid_input_cancels_without_replacing_snapshot(self):
        self.engage()
        token, old = self.session.intent()
        bad = self.frame(grips=(1., 1.))
        bad["left"]["position"][0] = float("nan")
        with self.assertRaises(ValueError):
            self.session.receive(bad)
        self.assertFalse(self.session.accepts_result(token))
        self.assertEqual(self.session.latest, old)

    def test_clock_and_timestamp_regression_rejected(self):
        self.send()
        bad = self.frame()
        bad["received_monotonic_ns"] -= 1
        with self.assertRaisesRegex(ValueError, "input_time_regressed"):
            self.session.receive(bad)
        bad = self.frame()
        bad["clock_id"] = "other"
        with self.assertRaisesRegex(ValueError, "input_clock_mismatch"):
            self.session.receive(bad)

    def test_new_connection_can_restart_space_and_sequence(self):
        self.engage()
        self.sequence = 0
        self.send(grips=(1., 1.), epoch=(2, 0))
        self.assertFalse(self.session.mapped)
        with self.assertRaisesRegex(ValueError, "old_input_generation"):
            self.send(epoch=(1, 9))

    def test_source_switch_requires_restart(self):
        self.engage()
        other = self.frame()
        other["device_id"] = "other"
        with self.assertRaisesRegex(ValueError, "input_source_changed_restart_required"):
            self.session.receive(other)
        self.assertIsNone(self.session.intent())
        self.assertFalse(self.session.mapped)

    def test_input_snapshot_is_not_mutable_by_caller(self):
        self.engage()
        token, frame = self.session.intent()
        frame["left"]["grip"] = 0.
        self.assertTrue(self.session.accepts_result(token))
        self.assertEqual(self.session.latest["left"]["grip"], 1.)

    def test_stop_before_async_result_rejects_it(self):
        self.engage()
        token, _ = self.session.intent()
        waiting, resume = threading.Event(), threading.Event()
        accepted = []

        def worker():
            waiting.set()
            resume.wait(2)
            accepted.append(self.session.accepts_result(token))

        thread = threading.Thread(target=worker)
        thread.start()
        self.assertTrue(waiting.wait(2))
        self.session.stop()
        resume.set()
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertEqual(accepted, [False])

    def test_missing_or_unavailable_button_cannot_confirm(self):
        for _ in range(12):
            frame = self.frame(buttons={"left": ["x"], "right": ["a"]})
            frame["right"]["controls"]["buttons"]["a"] = {"available": False}
            self.session.receive(frame)
            self.now += 100_000_000
        self.assertFalse(self.session.mapped)

    def test_future_timestamp_is_rejected(self):
        frame = self.frame()
        frame["received_monotonic_ns"] += 1
        with self.assertRaisesRegex(ValueError, "input_stale"):
            self.session.receive(frame)

    def test_space_change_requires_new_confirmation(self):
        self.engage()
        token, _ = self.session.intent()
        self.send(epoch=(1, 2), grips=(1., 1.))
        self.assertFalse(self.session.mapped)
        self.assertFalse(self.session.accepts_result(token))

    def test_pause_and_regrip_cannot_resurrect_token(self):
        self.engage()
        token, _ = self.session.intent()
        self.send()
        self.send(grips=(1., 1.))
        self.assertIsNotNone(self.session.intent())
        self.assertFalse(self.session.accepts_result(token))

    def test_new_session_object_rejects_previous_instance_token(self):
        self.engage()
        token, _ = self.session.intent()
        self.session = TeleopSession(clock_id="boot", clock=lambda: self.now)
        self.session.start()
        self.engage()
        self.assertFalse(self.session.accepts_result(token))

    def test_reset_clears_baseline_without_claiming_handback(self):
        self.engage()
        self.chord("reset")
        self.assertFalse(self.session.mapped)
        self.assertEqual(self.session.info()["reason"], "waiting_baseline_confirmation")
        self.assertFalse(self.session.info()["physical_confirmed"])

    def test_stop_restart_and_new_frame_invalidate_old_results(self):
        self.engage()
        token, _ = self.session.intent()
        self.send(grips=(1., 1.))
        self.assertFalse(self.session.accepts_result(token))
        self.session.stop()
        self.assertFalse(self.session.receive(self.frame()))
        self.session.start()
        self.assertFalse(self.session.mapped)
        self.assertFalse(self.session.accepts_result(token))


if __name__ == "__main__":
    unittest.main()

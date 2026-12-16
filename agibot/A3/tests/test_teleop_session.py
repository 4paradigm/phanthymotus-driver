"""Offline operator edge and cancellation tests; no robot or ROS imports."""
import copy
from pathlib import Path
import sys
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

    def test_pause_and_regrip_cannot_resurrect_token(self):
        self.engage()
        token, _ = self.session.intent()
        self.send()
        self.send(grips=(1., 1.))
        self.assertIsNotNone(self.session.intent())
        self.assertFalse(self.session.accepts_result(token))


if __name__ == "__main__":
    unittest.main()

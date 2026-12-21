"""Visual servo tests using the real A3 URDF and sampled proxy checker."""
import unittest
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place.model import A3Model
from agibot.A3.pick_place.collision import ProxyCollision
from agibot.A3.pick_place.joints import normalize_joints
from agibot.A3.pick_place.pipeline import checked_demo_files
from agibot.A3.pick_place.samples import decode
from agibot.A3.pick_place.visual_servo import VisualServo


class ServoTests(unittest.TestCase):
    def setUp(self):
        files = checked_demo_files()
        model = A3Model()
        q = normalize_joints(decode(files['joints.json']), now=100., model=model)['joint_state']
        self.now = 100.
        self.servo = VisualServo(model, ProxyCollision(model, decode(files['scene.json'])), q, lambda: self.now)
        self.goal = model.forward(q)[0][model.tip][:3, 3] + np.array([.015, 0., 0.])

    def feedback(self):
        return {'ok': True, 'image_stamp': self.now - .12, 'depth_stamp': self.now - .12,
                'target_label': 'fixture', 'preview': {'waypoints_m': {'approach': self.goal.tolist()}}}

    def test_closed_loop_and_duplicate(self):
        first = self.servo.step(self.feedback())
        self.assertTrue(first['ok'], first)
        self.assertEqual(self.servo.step(self.feedback())['steps'], 1)
        for _ in range(40):
            self.now += .2
            result = self.servo.step(self.feedback())
            self.assertTrue(result['ok'], result)
            if result['state'] == 'converged':
                break
        self.assertEqual(result['state'], 'converged', result)
        self.assertLess(result['last_step']['error_m'], first['last_step']['error_m'])
        self.assertEqual(result['hardware_commands_sent'], 0)

    def test_stale_loss_and_cancel(self):
        old = self.feedback()
        self.now += 1.
        self.assertEqual(self.servo.step(old)['state'], 'waiting_for_fresh_frame')
        self.assertEqual(self.servo.step(None)['state'], 'waiting_for_target')
        self.servo.cancel()
        self.assertEqual(self.servo.step(self.feedback())['steps'], 0)

    def test_moving_target_then_loss_and_resume(self):
        self.assertTrue(self.servo.step(self.feedback())["ok"])
        self.now += .2
        self.goal += np.array([.006, 0., 0.])
        result = self.servo.step(self.feedback())
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["last_step"]["target_m"], self.goal.tolist())
        self.now += .2
        before = dict(self.servo.q)
        self.assertEqual(self.servo.step(None)["state"], "waiting_for_target")
        self.assertEqual(before, self.servo.q)
        for _ in range(40):
            self.now += .2
            result = self.servo.step(self.feedback())
            if result["state"] == "converged":
                break
        self.assertEqual(result["state"], "converged", result)

    def test_timeout_and_target_jump(self):
        self.servo.step(self.feedback())
        self.now += .2
        self.goal += np.array([.2, 0., 0.])
        self.assertEqual(self.servo.step(self.feedback())["code"], "TARGET_JUMP")
        self.assertEqual(self.servo.status()["code"], "TARGET_JUMP")

    def test_collision_blocks_joint_update(self):
        before = dict(self.servo.q)
        self.servo.checker.path = lambda *args: {'clear': False, 'hits': ['test obstacle']}
        result = self.servo.step(self.feedback())
        self.assertEqual(result['code'], 'COLLISION')
        self.assertEqual(self.servo.q, before)


if __name__ == '__main__':
    unittest.main()

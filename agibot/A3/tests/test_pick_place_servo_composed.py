"""Offline integration of visual servo with the existing card call contract."""
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place.model import A3Model
from agibot.A3.pick_place.collision import ProxyCollision
from agibot.A3.pick_place.joints import normalize_joints
from agibot.A3.pick_place.samples import decode
from agibot.A3.pick_place.pipeline import checked_demo_files
from agibot.A3.pick_place.servo_composed import ServoCardSession


class ServoCompositionTests(unittest.TestCase):
    def setUp(self):
        files = checked_demo_files()
        model = A3Model()
        initial = normalize_joints(decode(files['joints.json']), now=100., model=model)['joint_state']
        self.now = 100.
        self.session = ServoCardSession.offline(model, ProxyCollision(model, decode(files['scene.json'])), initial, lambda: self.now)
        self.origin = model.forward(initial)[0][model.tip][:3, 3]
        self.goal = self.origin + np.array([.012, 0., 0.])

    def feedback(self, follows=False):
        surface = self.goal.copy()
        if follows and self.session.baseline is not None:
            base, tip, _ = self.session.baseline
            current = self.session.model.forward(self.session.last_command)[0][self.session.model.tip][:3, 3]
            surface = base + current - tip
        return {'ok': True, 'image_stamp': self.now - .12, 'depth_stamp': self.now - .12,
                'target_label': 'fixture', 'preview': {'surface_point_base_m': surface.tolist(),
                  'waypoints_m': {'approach': self.goal.tolist(), 'grasp': self.goal.tolist()}}}

    def run_grasp(self, follows):
        for _ in range(150):
            self.now += .2
            result = self.session.step(self.feedback(follows))
            if result['state'] in ('completed', 'fault'): break
        self.assertEqual(result['state'], 'completed', result)
        self.assertEqual(result['simulated_hand_calls'], 2)
        self.assertGreater(result['simulated_arm_calls'], 0)
        self.assertEqual(result['hardware_commands_sent'], 0)
        self.assertFalse(result['physical_grasp_confirmed'])
        return result

    def test_following_object_and_static_object(self):
        self.assertEqual(self.run_grasp(True)['grasp_verification'], 'simulated_visual_consistent')
        self.setUp()
        self.assertEqual(self.run_grasp(False)['grasp_verification'], 'not_confirmed')

    def test_hold_timeout_cancel(self):
        self.session.step(self.feedback())
        self.now += .2
        result = self.session.step(None)
        self.assertEqual(result['state'], 'holding')
        self.now += 1.1
        self.assertEqual(self.session.step(None)['code'], 'VISUAL_TIMEOUT')
        self.setUp()
        self.session.cancel()
        self.assertEqual(self.session.step(self.feedback())['simulated_arm_calls'], 0)

    def test_tracking_error_blocks_next_move(self):
        self.session.step(self.feedback())
        self.session.adapter.arm.feedback['position'][0] += .1
        self.now += .2
        count = len(self.session.adapter.arm.calls)
        self.assertEqual(self.session.step(self.feedback())['code'], 'TRACKING_ERROR')
        self.assertEqual(len(self.session.adapter.arm.calls), count)

if __name__ == '__main__': unittest.main()

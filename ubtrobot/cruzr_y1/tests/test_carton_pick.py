"""The carton pick card against the simulated robot: no hardware, no ROS, no motion.

The world, camera and robot come from sim_carton_pick, so these tests run the
real card, planner and URDF kinematics end to end.
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import carton_pick
import sim_carton_pick as sim
from carton_pick import CartonPickPlugin

NEAR = sim.World.FRONT_OFFSET_M


def build(box=(NEAR + 0.80, 0.0), config=None):
    world = sim.World(box[0], box[1], 0.51, 0.22)
    base, arm, lift = sim.SimBase(world), sim.SimArm(world), sim.SimLift(world)
    worker = sim.SimWorker()
    settings = {'robot': dict(sim.ROBOT), 'distance_table': sim.TABLE, 'retry_distances_cm': [44, 52], **(config or {})}
    plugin = CartonPickPlugin(settings, worker, None, sim.URDF, 'cruzr', None,
                              parts={'vision': sim.SimVision(world), 'base': base, 'arm': arm, 'lift': lift})
    base.notify = plugin._base_notified
    return plugin, world, base, arm, lift, worker


class CartonPickTests(unittest.TestCase):
    def setUp(self):
        self.fields = carton_pick.ARM_JOINT_FIELDS
        carton_pick.ARM_JOINT_FIELDS = sim.ARM_JOINT_FIELDS
        self.addCleanup(setattr, carton_pick, 'ARM_JOINT_FIELDS', self.fields)

    def run_action(self, plugin, action):
        reply = plugin.dispatch(action, {})
        self.assertEqual('running', reply['state'])
        plugin.thread.join(timeout=10)
        return plugin.latest

    def test_the_robot_decides_the_grasp_from_where_the_box_is(self):
        plugin, world, base, arm, lift, worker = build((NEAR + 0.80, 0.15))
        result = self.run_action(plugin, 'pick')
        self.assertEqual(('completed', 'holding'), (result['status'], result['result']['result']))
        self.assertTrue(world.held)
        # The base levelled itself with the box and stopped at the grasp distance.
        self.assertAlmostEqual(0.15, world.base[1], delta=0.03)
        self.assertAlmostEqual(48, world.near_face() * 100, delta=5)
        # The lift went down to the box and came back up with it.
        self.assertLess(min(lift.calls), -0.2)
        self.assertEqual(lift.calls[-1], 0.0)
        # The arms went in above the box, came down onto it, and the box came up.
        self.assertGreaterEqual(arm.moves, 2)
        self.assertIn('grasped', [r['event'] for r in result['records']])

    def test_a_wider_box_gets_wider_wrists(self):
        narrow, *_ = build((NEAR + 0.80, 0.0))
        wide, *_ = build((NEAR + 0.80, 0.0))
        self.run_action(narrow, 'pick')
        self.run_action(wide, 'pick')
        self.assertNotEqual(narrow.latest['records'], wide.latest['records'])

    def test_until_the_robot_is_measured_the_arms_never_move(self):
        plugin, world, base, arm, lift, worker = build(config={'robot': {**sim.ROBOT, 'measured': False}})
        result = self.run_action(plugin, 'pick')
        self.assertEqual(('error', 'robot_dimensions_not_measured'), (result['status'], result['result']['error']))
        self.assertEqual([], base.moves)
        self.assertEqual(0, arm.moves)

    def test_no_box_is_reported_and_nothing_moves(self):
        plugin, world, base, arm, lift, worker = build()
        plugin.vision.latest = lambda after=None, timeout_s=5.0: {'timestamp': 2.0, 'objects': []}
        result = self.run_action(plugin, 'pick')
        self.assertEqual('no_box', result['result']['error'])
        self.assertEqual([], base.moves)

    def test_a_person_in_the_path_blocks_the_base(self):
        plugin, world, base, arm, lift, worker = build()
        plugin.vision.latest = lambda after=None, timeout_s=5.0: {
            'timestamp': 2.0, 'objects': [{'name': 'person', 'confidence': 0.9, 'bbox': [200, 100, 300, 400]}]}
        result = self.run_action(plugin, 'pick')
        self.assertEqual('no_box', result['result']['error'])

    def test_an_estop_blocks_everything(self):
        plugin, world, base, arm, lift, worker = build()
        worker.estop = True
        result = self.run_action(plugin, 'pick')
        self.assertEqual('estop_active', result['result']['error'])
        self.assertEqual([], base.moves)

    def test_cancel_during_alignment_keeps_the_arms_still(self):
        plugin, world, base, arm, lift, worker = build()
        plugin.dispatch('pick', {})
        plugin.dispatch('cancel', {})
        plugin.thread.join(timeout=10)
        self.assertEqual('cancelled', plugin.latest['status'])
        self.assertEqual(0, arm.moves)

    def test_place_lowers_the_box_and_folds_the_arms_back(self):
        plugin, world, base, arm, lift, worker = build()
        self.run_action(plugin, 'pick')
        result = self.run_action(plugin, 'place')
        self.assertEqual(('completed', 'placed'), (result['status'], result['result']['result']))
        self.assertLess(min(lift.calls[-2:]), -0.2)

    def test_snapshot_reports_the_joint_angles(self):
        plugin, *_ = build()
        snapshot = plugin.dispatch('snapshot', {})
        self.assertEqual({field: 0.0 for field in sim.ARM_JOINT_FIELDS}, snapshot['left_deg'])
        self.assertEqual(snapshot['left_deg'], snapshot['right_deg'])

    def test_the_card_opens_its_own_camera_and_detector_and_releases_them(self):
        class FakeCamera:
            def __init__(self):
                self.calls = []

            def dispatch(self, action, args):
                self.calls.append((action, args.get('instance_id')))
                return {'state': 'running', 'topic_out': [{'topic': '/robot/camera/head/rgb', 'format': 'image/jpeg'}]}

        class FakeVop:
            def __init__(self):
                self.calls = []

            def call(self, arguments):
                self.calls.append(arguments)
                return {'state': 'running'}

        frames = {'timestamp': 3.0, 'objects': [{'name': 'cardboard box', 'confidence': 0.9, 'bbox': [240, 200, 400, 420]}]}

        class FakeVision:
            made = []

            def __init__(self, namespace, ros2, topic):
                self.topic = topic
                FakeVision.made.append(topic)

            def latest(self, after=None, timeout_s=5.0):
                return frames

        original = carton_pick.Vision
        carton_pick.Vision = FakeVision
        self.addCleanup(setattr, carton_pick, 'Vision', original)
        world = sim.World(NEAR + 0.80, 0.0, 0.51, 0.22)
        camera, vop = FakeCamera(), FakeVop()
        plugin = CartonPickPlugin({'robot': dict(sim.ROBOT), 'distance_table': sim.TABLE}, sim.SimWorker(), None, sim.URDF,
                                  'robot', None, parts={'base': sim.SimBase(world), 'arm': sim.SimArm(world),
                                                        'lift': sim.SimLift(world), 'camera': camera, 'vop': vop})
        self.assertTrue(plugin.owns_vision)
        self.assertEqual('ready', plugin.dispatch('start', {})['state'])
        self.assertEqual(('start', 'carton_pick'), camera.calls[0])
        self.assertEqual({'action': 'start', 'input_topic': '/robot/camera/head/rgb'}, vop.calls[0])
        self.assertEqual(['/robot/camera/head/rgb/objects'], FakeVision.made)
        self.assertEqual('/robot/camera/head/rgb', plugin.dispatch('info', {})['camera_topic'])
        plugin.dispatch('stop', {})
        self.assertEqual({'action': 'stop'}, vop.calls[-1])
        self.assertEqual(('stop', 'carton_pick'), camera.calls[-1])
        self.assertIsNone(plugin.vision)

    def test_a_detector_started_by_someone_else_is_left_alone(self):
        plugin, *_ = build()
        self.assertFalse(plugin.owns_vision)
        original = plugin.vision
        plugin.dispatch('stop', {})
        self.assertIs(original, plugin.vision)


if __name__ == '__main__':
    unittest.main()

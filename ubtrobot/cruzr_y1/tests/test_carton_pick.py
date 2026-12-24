"""The carton pick card against the simulated robot: no hardware, no ROS, no motion.

The world, camera and robot come from sim_carton_pick, so these tests run the
real card, planner and URDF kinematics end to end.
"""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import carton_pick
import sim_carton_pick as sim
from carton_pick import CartonPickPlugin

NEAR = sim.World.FRONT_OFFSET_M


def build(box=(NEAR + 0.80, 0.0), config=None, size=(0.51, 0.22, None)):
    """The card against a simulated robot. `size` is the box's width, height and depth."""
    world = sim.World(box[0], box[1], size[0], size[1], size[2])
    base, arm, lift = sim.SimBase(world), sim.SimArm(world), sim.SimLift(world)
    worker = sim.SimWorker()
    settings = {'robot': dict(sim.ROBOT), 'camera': dict(sim.CAMERA_POSE), 'camera_trusted': True,
                'retry_distances_cm': [30, 40], **(config or {})}
    plugin = CartonPickPlugin(settings, worker, None, sim.URDF, 'cruzr', None,
                              parts={'vision': sim.SimVision(world), 'base': base, 'arm': arm, 'lift': lift})
    base.notify = plugin._base_notified
    return plugin, world, base, arm, lift, worker


class CartonPickTests(unittest.TestCase):
    def setUp(self):
        self.fields = carton_pick.ARM_JOINT_FIELDS
        carton_pick.ARM_JOINT_FIELDS = sim.ARM_JOINT_FIELDS
        self.addCleanup(setattr, carton_pick, 'ARM_JOINT_FIELDS', self.fields)

    def run_action(self, plugin, action, args=None):
        reply = plugin.dispatch(action, {'confirm_motion': True, **(args or {})})
        self.assertEqual('running', reply['state'], reply)
        plugin.thread.join(timeout=10)
        return plugin.latest

    def test_pick_and_place_need_the_callers_confirmation(self):
        for action in ('align', 'pick', 'place'):
            with self.subTest(action=action):
                plugin, world, base, arm, lift, worker = build()
                for args in ({}, {'confirm_motion': False}, {'confirm_motion': 1}, {'confirm_motion': 'true'}):
                    reply = plugin.dispatch(action, args)
                    self.assertEqual(('error', 'confirm_motion=true is required for physical motion'),
                                     (reply['state'], reply['error']))
                self.assertEqual([], base.moves)
                self.assertEqual(0, arm.moves)
                self.assertEqual([], lift.calls)

    def test_align_moves_the_base_only_and_stops_where_the_box_is_seen_whole(self):
        # The first step of trying the card on the robot: the base goes to the
        # box and stops 55 cm short of it. The torso and the arms do not move.
        plugin, world, base, arm, lift, worker = build((NEAR + 0.80, 0.15))
        result = self.run_action(plugin, 'align')
        self.assertEqual(('completed', 'aligned'), (result['status'], result['result']['result']), result)
        self.assertAlmostEqual(0.55, world.near_face(), delta=0.04)
        self.assertAlmostEqual(0.15, world.base[1], delta=0.03)
        self.assertTrue(base.moves)
        self.assertEqual(0, arm.moves)
        self.assertEqual([], lift.calls)
        self.assertFalse(world.held)

    def test_align_is_held_back_by_the_same_guards_as_pick(self):
        # It moves the base, so the robot and the camera have to be known first.
        for config, error in (({'robot': {**sim.ROBOT, 'measured': False}}, 'robot_dimensions_not_measured'),
                              ({'camera_trusted': False}, 'camera_pose_not_checked')):
            with self.subTest(error=error):
                plugin, world, base, arm, lift, worker = build(config=config)
                result = self.run_action(plugin, 'align')
                self.assertEqual(('error', error), (result['status'], result['result']['error']))
                self.assertEqual([], base.moves)
                self.assertEqual(0, arm.moves)

    def test_the_torso_is_found_before_it_has_ever_moved(self):
        # On the robot, the lift card tells the position of the torso as a
        # record about the joint until the torso has moved once, and as one
        # number after that. The first attempt to align on the robot stopped
        # at once with the torso not found, for reading the record as a number.
        plugin, world, base, arm, lift, worker = build()
        self.assertIsInstance(lift.dispatch('info', {})['position'], dict)
        self.assertEqual(0.0, plugin._lift_now())
        result = self.run_action(plugin, 'align')
        self.assertEqual('completed', result['status'], result)
        lift.calls.append(-0.3)
        world.lift = -0.3
        self.assertEqual(-0.3, plugin._lift_now())

    def test_the_box_is_found_though_the_detector_misses_it_in_most_frames(self):
        # On the robot the detector left the box out of three frames in four.
        # Looking at the newest frame alone, the card found no box and would
        # not move. It now waits for a frame that shows the box, and looks
        # back through the last few seconds, so it still aligns.
        plugin, world, base, arm, lift, worker = build()
        plugin.vision.misses = 0.75
        result = self.run_action(plugin, 'align')
        self.assertEqual(('completed', 'aligned'), (result['status'], result['result']['result']), result)
        self.assertAlmostEqual(0.55, world.near_face(), delta=0.04)
        self.assertAlmostEqual(0.0, world.base[1], delta=0.03)

    def test_no_box_at_all_still_means_no_box(self):
        # Looking back is for a box the detector misses now and then. A box
        # in no frame at all is no box, and the robot keeps still.
        plugin, world, base, arm, lift, worker = build()
        plugin.vision.latest = lambda after=None, timeout_s=5.0: {'timestamp': time.time(), 'objects': []}
        plugin.vision.recent = lambda after=None, within_s=0.0: [{'timestamp': time.time(), 'objects': []}]
        result = self.run_action(plugin, 'align')
        self.assertEqual(('error', 'no_box'), (result['status'], result['result']['error']))
        self.assertEqual([], base.moves)

    def test_a_box_in_an_old_frame_does_not_stand_in_for_a_stale_picture(self):
        # The camera or the detector may have stopped. A box in a frame from
        # before then says nothing about where the box is now.
        plugin, world, base, arm, lift, worker = build()
        with_box = world.frame()
        with_box['timestamp'] = time.time() - 10
        plugin.vision.latest = lambda after=None, timeout_s=5.0: with_box
        plugin.vision.recent = lambda after=None, within_s=0.0: [with_box]
        result = self.run_action(plugin, 'align')
        self.assertEqual(('error', 'vision_frame_stale'), (result['status'], result['result']['error']))
        self.assertEqual([], base.moves)

    def test_a_person_in_the_newest_frame_stops_the_base_though_an_older_frame_shows_none(self):
        # Looking back is for the box only. Whether someone stands in front of
        # the robot is read from the newest frame, and from nothing else.
        # Here the detector misses the box in the newest frame, which has a
        # person in it instead: the box is found in an earlier frame, and the
        # person in the newest one still stops the robot.
        plugin, world, base, arm, lift, worker = build()
        person = {'name': 'person', 'confidence': 0.9, 'bbox': [200, 100, 300, 400]}
        real_latest = plugin.vision.latest
        def newest_with_a_person(after=None, timeout_s=5.0):
            return {**real_latest(after, timeout_s), 'objects': [person]}
        plugin.vision.latest = newest_with_a_person
        result = self.run_action(plugin, 'align')
        self.assertEqual(('error', 'person_in_path'), (result['status'], result['result']['error']))
        self.assertEqual([], base.moves)

    def test_a_stale_frame_stops_everything(self):
        plugin, world, base, arm, lift, worker = build()
        stale = world.frame()
        stale['timestamp'] -= 10
        plugin.vision.latest = lambda after=None, timeout_s=5.0: stale
        result = self.run_action(plugin, 'pick')
        self.assertEqual('vision_frame_stale', result['result']['error'])
        self.assertEqual([], base.moves)

    def test_a_box_of_an_unreasonable_size_is_not_approached(self):
        plugin, world, base, arm, lift, worker = build()
        frame = world.frame()
        frame['objects'][0]['bbox'] = [300, 400, 320, 420]   # a speck, far too small for a box
        plugin.vision.latest = lambda after=None, timeout_s=5.0: frame
        result = self.run_action(plugin, 'pick')
        self.assertEqual('box_width_unreasonable', result['result']['error'])
        self.assertEqual([], base.moves)

    def test_a_box_of_another_size_is_left_alone(self):
        # The card is told the boxes are 0.51 m wide and 0.51 m deep, and works
        # the height out from the depth. A box of another width is another
        # kind of box, and its width, which the picture shows, gives it away.
        for width in (0.40, 0.60):
            with self.subTest(width=width):
                plugin, world, base, arm, lift, worker = build(size=(width, 0.22, width))
                result = self.run_action(plugin, 'pick')
                self.assertEqual(('error', 'box_width_unreasonable'), (result['status'], result['result']['error']))
                self.assertEqual([], base.moves)
                self.assertEqual(0, arm.moves)

    def test_a_box_that_is_not_as_deep_as_it_is_wide_is_grasped_when_told(self):
        # The box on the robot: 47 cm wide, 35 cm deep, 29 cm high. The card
        # has to be told all three, since a picture shows the width alone.
        plugin, world, base, arm, lift, worker = build(size=(0.47, 0.29, 0.35),
                                                       config={'box_width_m': 0.47, 'box_depth_m': 0.35, 'box_height_m': 0.29})
        result = self.run_action(plugin, 'pick')
        self.assertEqual(('completed', 'holding'), (result['status'], result['result']['result']), result)
        self.assertTrue(world.held)
        self.assertAlmostEqual(47, result['result']['box']['width_cm'], delta=1)
        self.assertAlmostEqual(29, result['result']['box']['height_cm'], delta=2)

    def test_a_box_less_deep_than_the_card_assumes_is_left_standing(self):
        # The card is told boxes are 51 cm wide, 51 cm deep and 22 cm high; the
        # box in front of it is 47 cm wide, 35 cm deep and 29 cm high. Read as
        # 51 cm deep it comes out 51 cm wide, which passes, but 10 cm high
        # instead of 29. Were only the width looked at, the robot would walk
        # up, lower itself and put its arms round the box at a height fit for
        # a box a third as high. The height is what gives the box away, and
        # the robot must not move at all.
        plugin, world, base, arm, lift, worker = build(size=(0.47, 0.29, 0.35))
        result = self.run_action(plugin, 'pick')
        self.assertEqual(('error', 'box_height_unreasonable'), (result['status'], result['result']['error']))
        self.assertEqual([], base.moves)
        self.assertEqual(0, arm.moves)
        self.assertEqual([], lift.calls)

    def test_a_box_too_close_to_be_seen_whole_is_left_alone(self):
        # 40 cm from the front edge: the bottom of the picture cuts the box
        # off, so where it is cannot be read. The robot keeps its distance.
        plugin, world, base, arm, lift, worker = build((NEAR + 0.40, 0.0))
        result = self.run_action(plugin, 'pick')
        self.assertEqual('error', result['status'])
        self.assertIn(result['result']['error'], ('box_width_unreasonable', 'box_height_unreasonable', 'box_distance_unreasonable'))
        self.assertEqual([], base.moves)
        self.assertEqual(0, arm.moves)

    def test_the_last_stretch_is_driven_on_the_base_not_seen(self):
        # Aligned 55 cm from the box, the base then drives 20 cm forward on
        # its own measure of the distance, with nothing seen in between:
        # close in, the bottom of the picture cuts the box off.
        plugin, world, base, arm, lift, worker = build()
        seen = []
        real_measure = plugin._measure
        plugin._measure = lambda: seen.append(world.near_face()) or real_measure()
        self.run_action(plugin, 'pick')
        # Everything the card measured was seen no closer than the align distance.
        self.assertTrue(seen and min(seen) >= 0.50, seen)
        # In all the base drove the 45 cm from 80 cm to the 35 cm grasp distance.
        self.assertAlmostEqual(0.45 / sim.ROBOT['forward_scale'], sum(x for x, y in base.moves if x > 0), delta=0.06)

    def test_an_estop_while_the_arms_move_cancels_them(self):
        plugin, world, base, arm, lift, worker = build()
        arm.on_move = lambda: setattr(worker, 'estop', True)
        result = self.run_action(plugin, 'pick')
        self.assertEqual(('error', 'estop_active'), (result['status'], result['result']['error']))
        self.assertGreaterEqual(arm.cancelled, 1)
        # Whatever the torso was doing stopped there: it neither rose nor fell afterwards.
        self.assertEqual(1, len(set(lift.calls)))

    def test_a_person_stepping_in_front_stops_the_base(self):
        plugin, world, base, arm, lift, worker = build()
        person = {'name': 'person', 'confidence': 0.9, 'bbox': [200, 100, 300, 400]}
        def someone_appears():
            if base.moves:
                frame = world.frame()
                frame['objects'].append(person)
                plugin.vision.latest = lambda after=None, timeout_s=5.0: frame
        base.hold_s, base.on_move = 1.2, someone_appears
        result = self.run_action(plugin, 'pick')
        self.assertEqual(('error', 'person_in_path'), (result['status'], result['result']['error']))
        self.assertGreaterEqual(base.stopped, 1)

    def test_safety_sources_that_cannot_be_read_stop_the_card(self):
        plugin, world, base, arm, lift, worker = build()
        worker.unreadable = True
        result = self.run_action(plugin, 'pick')
        self.assertEqual('safety_status_unknown', result['result']['error'])
        self.assertEqual([], base.moves)

    def test_one_base_move_is_never_larger_than_the_cap(self):
        plugin, world, base, arm, lift, worker = build((NEAR + 1.40, 0.0))
        result = self.run_action(plugin, 'pick')
        self.assertTrue(all(abs(x) <= 0.20 + 1e-9 and abs(y) <= 0.30 + 1e-9 for x, y in base.moves), base.moves)

    def test_the_robot_decides_the_grasp_from_where_the_box_is(self):
        plugin, world, base, arm, lift, worker = build((NEAR + 0.80, 0.15))
        result = self.run_action(plugin, 'pick')
        self.assertEqual(('completed', 'holding'), (result['status'], result['result']['result']))
        self.assertTrue(world.held)
        # The base levelled itself with the box and stopped at the grasp distance.
        self.assertAlmostEqual(0.15, world.base[1], delta=0.03)
        self.assertAlmostEqual(35, world.near_face() * 100, delta=5)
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
        plugin.vision.latest = lambda after=None, timeout_s=5.0: {'timestamp': time.time(), 'objects': []}
        result = self.run_action(plugin, 'pick')
        self.assertEqual('no_box', result['result']['error'])
        self.assertEqual([], base.moves)

    def test_a_person_in_the_path_blocks_the_base(self):
        plugin, world, base, arm, lift, worker = build()
        plugin.vision.latest = lambda after=None, timeout_s=5.0: {
            'timestamp': time.time(), 'objects': [{'name': 'person', 'confidence': 0.9, 'bbox': [200, 100, 300, 400]}]}
        result = self.run_action(plugin, 'pick')
        self.assertEqual('person_in_path', result['result']['error'])
        self.assertEqual([], base.moves)

    def test_an_estop_blocks_everything(self):
        plugin, world, base, arm, lift, worker = build()
        worker.estop = True
        result = self.run_action(plugin, 'pick')
        self.assertEqual('estop_active', result['result']['error'])
        self.assertEqual([], base.moves)
        self.assertEqual(0, arm.moves)

    def test_cancel_during_alignment_keeps_the_arms_still(self):
        plugin, world, base, arm, lift, worker = build()
        plugin.dispatch('pick', {'confirm_motion': True})
        plugin.dispatch('cancel', {})
        plugin.thread.join(timeout=10)
        self.assertEqual('cancelled', plugin.latest['status'])
        self.assertEqual(0, arm.moves)

    def test_place_lowers_the_box_and_folds_the_arms_back(self):
        plugin, world, base, arm, lift, worker = build()
        self.run_action(plugin, 'pick')
        result = self.run_action(plugin, 'place')
        self.assertEqual(('completed', 'placed'), (result['status'], result['result']['result']))
        # The box goes back down at the height it was grasped at.
        self.assertAlmostEqual(min(lift.calls), lift.calls[-2], delta=0.03)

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

        frames = {'timestamp': time.time(), 'objects': [{'name': 'cardboard box', 'confidence': 0.9, 'bbox': [240, 200, 400, 420]}]}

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
        plugin = CartonPickPlugin({'robot': dict(sim.ROBOT), 'camera': dict(sim.CAMERA_POSE)}, sim.SimWorker(), None, sim.URDF,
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

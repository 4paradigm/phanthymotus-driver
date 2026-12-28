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
INITIAL_LIFT = 0.38


def build(box=(NEAR + 0.80, 0.0), config=None, size=(0.51, 0.22, None), arms_hanging=True):
    """The card against a simulated robot. `size` is the box's width, height and depth.

    `arms_hanging` starts with the arms at the robot's sides, as they are after
    the robot is switched on, instead of stretched out straight ahead.
    """
    world = sim.World(box[0], box[1], size[0], size[1], size[2])
    world.lift = INITIAL_LIFT
    base, arm, lift = sim.SimBase(world), sim.SimArm(world, hanging=arms_hanging), sim.SimLift(world)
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
        for action in ('align', 'raise', 'approach', 'pick', 'retract', 'place'):
            with self.subTest(action=action):
                plugin, world, base, arm, lift, worker = build()
                for args in ({}, {'confirm_motion': False}, {'confirm_motion': 1}, {'confirm_motion': 'true'}):
                    reply = plugin.dispatch(action, args)
                    self.assertEqual(('error', 'confirm_motion=true is required for physical motion'),
                                     (reply['state'], reply['error']))
                self.assertEqual([], base.moves)
                self.assertEqual(0, arm.moves)
                self.assertEqual([], lift.calls)

    def test_approach_puts_the_clamps_above_the_box_walls_and_does_not_grasp(self):
        # The second step of trying the card on the robot: the arms come near
        # the box for the first time. The clamps end over the top edges of its
        # two side walls, a little higher than they would to grasp, trays up,
        # and the box is left on the floor.
        plugin, world, base, arm, lift, worker = build((NEAR + 0.70, 0.15))
        result = self.run_action(plugin, 'approach')
        self.assertEqual(('completed', 'over_the_box'), (result['status'], result['result']['result']), result)
        self.assertAlmostEqual(0.35, world.near_face(), delta=0.04)
        self.assertFalse(world.held)
        self.assertLess(result['result']['torso_m'], -0.1)
        centre = world.box['y'] - world.base[1]
        for (held, axes), side in zip(sim.clamps_now(world), (1, -1)):
            self.assertAlmostEqual(centre + side * world.box['width'] / 2, held[1], delta=0.02)
            self.assertAlmostEqual(world.box['height'] + 0.10, held[2], delta=0.02)
            self.assertTrue(sim.tray_level(axes))
        self.assertNotIn('grasp', [record['event'] for record in result['records']])

    def test_retract_after_an_approach_puts_the_arms_and_the_torso_back(self):
        plugin, world, base, arm, lift, worker = build(arms_hanging=True)
        began = {side: list(world.joints[side]) for side in ('left', 'right')}
        self.run_action(plugin, 'approach')
        self.assertLess(world.lift, INITIAL_LIFT)
        # As the torso goes back up, the arms are to be raised, not hanging or reaching out.
        arms_when_the_torso_rose = []
        real_lift = plugin._lift
        def lift_noting_the_arms(position):
            arms_when_the_torso_rose.append(plugin._arms_up())
            return real_lift(position)
        plugin._lift = lift_noting_the_arms
        result = self.run_action(plugin, 'retract')
        self.assertEqual(('completed', 'retracted'), (result['status'], result['result']['result']), result)
        self.assertTrue(result['result']['torso_was_low'])
        self.assertEqual([True], arms_when_the_torso_rose)
        # The torso is back where it was, and the arms are back where they were.
        self.assertEqual(INITIAL_LIFT, world.lift)
        for side in ('left', 'right'):
            for before, after in zip(began[side], world.joints[side]):
                self.assertAlmostEqual(before, after, delta=1e-6)
        self.assertFalse(world.held)

    def test_retract_with_nothing_to_put_back_moves_nothing(self):
        plugin, world, base, arm, lift, worker = build()
        result = self.run_action(plugin, 'retract')
        self.assertEqual(('error', 'nothing_to_put_back'), (result['status'], result['result']['error']))
        self.assertEqual(0, arm.moves)
        self.assertEqual([], lift.calls)

    def test_approach_is_held_back_by_the_same_guards_as_pick(self):
        for config, error in (({'robot': {**sim.ROBOT, 'measured': False}}, 'robot_dimensions_not_measured'),
                              ({'camera_trusted': False}, 'camera_pose_not_checked')):
            with self.subTest(error=error):
                plugin, world, base, arm, lift, worker = build(config=config)
                result = self.run_action(plugin, 'approach')
                self.assertEqual(('error', error), (result['status'], result['result']['error']))
                self.assertEqual([], base.moves)
                self.assertEqual(0, arm.moves)
                self.assertEqual([], lift.calls)

    def test_arms_hanging_at_the_sides_are_raised_before_the_torso_goes_down(self):
        # After the robot is switched on its arms hang at its sides. On the
        # robot the torso used to go down with them so, and the e-stop was
        # pressed: the card looked at how far forward the wrists were, and
        # hung they are as far forward as arms held up. The card now raises
        # the arms to the factory box handling preparation, joint by joint,
        # and reads the angles back, before the torso moves.
        plugin, world, base, arm, lift, worker = build(arms_hanging=True)
        self.assertFalse(plugin._arms_up(), 'arms hanging at the sides are not raised')
        result = self.run_action(plugin, 'approach')
        self.assertEqual(('completed', 'over_the_box'), (result['status'], result['result']['result']), result)
        events = [record['event'] for record in result['records']]
        # The arms were raised before the torso moved, and not after.
        self.assertIn('arms_up', events)
        self.assertLess(events.index('arms_up'), events.index('lift'))

    def test_the_torso_does_not_go_down_unless_the_arms_are_really_raised(self):
        # The angles are read after the arms are told to rise. If an arm has
        # not come to the pose, the card finds it in one of two places, both
        # before the torso moves: as the joints are stepped towards the pose,
        # or reading the angles back afterwards. Which one depends on how
        # far the arm is from the pose; that the torso stays put is what counts.
        for stuck in ({'shoulder_pitch': -75.6}, {'wrist_pitch': 0.0}, {'elbow_yaw': 17.1 - 1.5}):
            with self.subTest(joint_stuck_at=stuck):
                plugin, world, base, arm, lift, worker = build(arms_hanging=True)
                real_apply = arm._apply
                def apply_but_leave_one_joint_stuck(real_apply=real_apply, stuck=stuck):
                    real_apply()
                    for side in ('left', 'right'):
                        for field, value in stuck.items():
                            arm.current[side][field] = value
                    real_apply()
                arm._apply = apply_but_leave_one_joint_stuck
                result = self.run_action(plugin, 'approach')
                self.assertEqual('error', result['status'])
                self.assertIn(result['result'].get('error'), ('arms_not_raised', 'joints_not_reached'), result)
                self.assertEqual([], lift.calls, 'the torso did not move')
                self.assertFalse(world.held)

    def test_arms_already_raised_are_left_alone(self):
        plugin, world, base, arm, lift, worker = build()
        for side in ('left', 'right'):
            arm.current[side] = dict(zip(sim.ARM_JOINT_FIELDS, carton_pick.ARMS_UP_DEG))
        arm._apply()
        self.assertTrue(plugin._arms_up())
        result = self.run_action(plugin, 'approach')
        self.assertEqual('completed', result['status'], result)
        self.assertNotIn('arms_up', [record['event'] for record in result['records']])

    def test_raise_moves_the_arms_only_and_brings_them_to_the_pose(self):
        # For trying the pose on the robot on its own: the arms rise from
        # hanging at the robot's sides, and neither the base nor the torso
        # moves. Nothing is looked for in the picture, so there need be no
        # box in it.
        plugin, world, base, arm, lift, worker = build(arms_hanging=True)
        plugin.vision.latest = lambda after=None, timeout_s=5.0: {'timestamp': time.time(), 'objects': []}
        result = self.run_action(plugin, 'raise')
        self.assertEqual(('completed', 'raised'), (result['status'], result['result']['result']), result)
        self.assertEqual([], base.moves)
        self.assertEqual([], lift.calls)
        self.assertEqual(INITIAL_LIFT, world.lift)
        for side in ('left', 'right'):
            for field, wanted in zip(sim.ARM_JOINT_FIELDS, carton_pick.ARMS_UP_DEG):
                self.assertAlmostEqual(wanted, arm.current[side][field], delta=carton_pick.JOINT_TOLERANCE_DEG + 0.01)
        self.assertTrue(plugin._arms_up())
        # And the arms go back to hanging when asked.
        back = self.run_action(plugin, 'retract')
        self.assertEqual(('completed', 'retracted'), (back['status'], back['result']['result']), back)
        for side in ('left', 'right'):
            self.assertEqual(list(sim.SimArm.HANGING), [arm.current[side][field] for field in sim.ARM_JOINT_FIELDS])

    def test_raise_is_held_back_by_the_same_guards_as_pick(self):
        for config, error in (({'robot': {**sim.ROBOT, 'measured': False}}, 'robot_dimensions_not_measured'),
                              ({'camera_trusted': False}, 'camera_pose_not_checked')):
            with self.subTest(error=error):
                plugin, world, base, arm, lift, worker = build(arms_hanging=True, config=config)
                result = self.run_action(plugin, 'raise')
                self.assertEqual(('error', error), (result['status'], result['result']['error']))
                self.assertEqual(0, arm.moves)

    def test_raise_leaves_the_arms_where_they_are_if_they_do_not_reach_the_pose(self):
        # An e-stop as the arms rise stops them at once, and the card does not
        # go on to say they are raised.
        plugin, world, base, arm, lift, worker = build(arms_hanging=True)
        arm.on_move = lambda: setattr(worker, 'estop', True)
        result = self.run_action(plugin, 'raise')
        self.assertEqual(('error', 'estop_active'), (result['status'], result['result']['error']))
        self.assertEqual(1, arm.moves)
        self.assertFalse(plugin._arms_up())

    def test_an_action_begins_though_the_arms_have_moved_before(self):
        # On the robot the arm card, once it has run a move, tells the id of
        # its action even when it is idle, as None. The card took any id at
        # all for an action still running, and after a raise and a retract
        # would begin nothing more. An arm card that is idle is idle, and a
        # new action begins.
        plugin, world, base, arm, lift, worker = build(arms_hanging=True)
        self.run_action(plugin, 'raise')
        self.run_action(plugin, 'retract')
        # The arm card, started again as the card starts it, is idle, and tells
        # the id of no action.
        arm.dispatch('start', {})
        status = arm.dispatch('action_status', {})
        self.assertEqual(('idle', None), (status.get('state'), status.get('action_id')))
        self.assertIsNone(plugin._require_arms_idle())
        result = self.run_action(plugin, 'approach')
        self.assertEqual(('completed', 'over_the_box'), (result['status'], result['result']['result']), result)

    def test_nothing_begins_while_the_arms_are_moving(self):
        plugin, world, base, arm, lift, worker = build(arms_hanging=True)
        real_status = arm.dispatch
        def status_of_a_move_in_progress(action, args):
            if action == 'action_status':
                return {'state': 'running', 'action_id': 'arm-7'}
            return real_status(action, args)
        arm.dispatch = status_of_a_move_in_progress
        for action in ('raise', 'approach', 'pick'):
            with self.subTest(action=action):
                result = self.run_action(plugin, action)
                self.assertEqual(('error', 'arm_action_active'), (result['status'], result['result']['error']))
        self.assertEqual([], base.moves)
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
        self.assertEqual(INITIAL_LIFT, plugin._lift_now())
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

    def test_an_estop_while_the_arms_are_raised_cancels_them_and_the_torso_never_moves(self):
        # The arms are raised before the torso goes down. An e-stop as they
        # begin to move stops them, and the torso, which has not moved yet,
        # does not move at all.
        plugin, world, base, arm, lift, worker = build()
        arm.on_move = lambda: setattr(worker, 'estop', True)
        result = self.run_action(plugin, 'pick')
        self.assertEqual(('error', 'estop_active'), (result['status'], result['result']['error']))
        self.assertGreaterEqual(arm.cancelled, 1)
        self.assertEqual([], lift.calls)

    def test_an_estop_while_the_arms_reach_for_the_box_leaves_the_torso_where_it_is(self):
        # An e-stop later, as the arms go out over the box: the torso is down
        # by then, and neither rises nor falls afterwards.
        plugin, world, base, arm, lift, worker = build()
        def estop_once_the_torso_is_down():
            if lift.calls:
                worker.estop = True
        arm.on_move = estop_once_the_torso_is_down
        result = self.run_action(plugin, 'pick')
        self.assertEqual(('error', 'estop_active'), (result['status'], result['result']['error']))
        self.assertGreaterEqual(arm.cancelled, 1)
        self.assertEqual(1, len(set(lift.calls)), lift.calls)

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
        self.assertEqual(lift.calls[-1], INITIAL_LIFT)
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

    def test_place_from_hanging_clears_chassis_in_five_layouts(self):
        for distance, offset in ((.8, 0), (.8, .15), (.8, -.2), (.6, .05), (1.1, .3)):
            with self.subTest(distance=distance, offset=offset):
                card, world, base, arm, lift, _ = build((NEAR + distance, offset), arms_hanging=True)
                world.lift = .38
                picked = self.run_action(card, 'pick')
                self.assertEqual('completed', picked['status'], picked)
                self.assertTrue(world.held)
                placed = self.run_action(card, 'place')
                self.assertEqual('completed', placed['status'], placed)
                self.assertAlmostEqual(.38, world.lift)
                self.assertFalse(world.held)
                for angles in arm.current.values():
                    for field, angle in zip(sim.ARM_JOINT_FIELDS, arm.HANGING):
                        self.assertAlmostEqual(angle, angles[field], delta=.3)

    def test_unsafe_return_blocks_last_approach_before_motion(self):
        for hanging, obstacle in ((False, 'right arm'), (True, 'chassis')):
            with self.subTest(obstacle=obstacle):
                card, world, base, arm, lift, _ = build((NEAR + .55, 0), arms_hanging=hanging)
                world.lift = 0.0
                result = self.run_action(card, 'pick')
                self.assertIn('preflight:home:self_collision', result['result']['error'])
                self.assertIn(obstacle, result['result']['error'])
                self.assertEqual(([], 0, []), (base.moves, arm.moves, lift.calls))

    def test_place_lowers_the_box_and_folds_the_arms_back(self):
        plugin, world, base, arm, lift, worker = build()
        self.run_action(plugin, 'pick')
        result = self.run_action(plugin, 'place')
        self.assertEqual(('completed', 'placed'), (result['status'], result['result']['result']))
        # The box goes back down at the height it was grasped at.
        self.assertAlmostEqual(min(lift.calls), lift.calls[-2], delta=0.03)

    def test_snapshot_reports_the_joint_angles(self):
        plugin, *_ = build(arms_hanging=False)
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
